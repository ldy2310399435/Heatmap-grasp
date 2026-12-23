#!/usr/bin/env python3
"""Perception-only GraspNet CUDA node publishing 3D pointcloud + Z-EFG-C50 candidates for dashboard.

Runs inside /home/lenovo/venvs/graspnet.
Never sends robot trajectories or gripper commands.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time
from pathlib import Path
from typing import Optional

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String

from grasp_core import (
    GraspStabilizer,
    RobotModel,
    adapt_graspnet_candidates,
    build_and_filter_pointcloud,
    calibration_transforms,
    load_simple_yaml,
)

JOINT_ORDER = ("Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6")
# Calibrated real observation pose (HE1 from hand-eye session) used as fallback if /joint_states absent
DEFAULT_OBS_JOINTS_DEG = [70.69, 22.23, 40.49, -14.65, 73.59, 78.06]


def parse_args() -> argparse.Namespace:
    here = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description="GraspNet live perception node for 3-in-1 dashboard")
    parser.add_argument("--config", default=str(here / "config" / "grasp_pipeline.yaml"))
    parser.add_argument("--checkpoint", default="~/models/graspnet/checkpoint-rs.tar")
    parser.add_argument("--baseline-dir", default="~/third_party/graspnet-baseline")
    parser.add_argument("--model-points", type=int, default=20000)
    parser.add_argument("--viz-points", type=int, default=8000)
    parser.add_argument("--top-k", type=int, default=25)
    parser.add_argument("--collision-thresh", type=float, default=0.01)
    parser.add_argument("--voxel-size", type=float, default=0.01)
    parser.add_argument("--rate-hz", type=float, default=1.0)
    parser.add_argument("--color-topic", default="/camera/camera/color/image_raw")
    parser.add_argument("--depth-topic", default="/camera/camera/aligned_depth_to_color/image_raw")
    parser.add_argument("--camera-info-topic", default="/camera/camera/color/camera_info")
    return parser.parse_args()


class GraspNetEngine:
    def __init__(self, args: argparse.Namespace) -> None:
        baseline = Path(args.baseline_dir).expanduser().resolve()
        checkpoint = Path(args.checkpoint).expanduser().resolve()
        for rel in ("", "models", "dataset", "utils", "pointnet2", "knn"):
            sys.path.insert(0, str(baseline / rel))
        import torch
        from graspnet import GraspNet, pred_decode

        self.torch = torch
        self.pred_decode = pred_decode
        self.device = torch.device("cuda:0" if torch.cuda.is_available() else "cpu")
        self.model_points = args.model_points
        self.top_k = args.top_k
        self.collision_thresh = args.collision_thresh
        self.voxel_size = args.voxel_size

        self.net = GraspNet(
            input_feature_dim=0,
            num_view=300,
            num_angle=12,
            num_depth=4,
            cylinder_radius=0.05,
            hmin=-0.02,
            hmax_list=[0.01, 0.02, 0.03, 0.04],
            is_training=False,
        ).to(self.device)
        ckpt = torch.load(checkpoint, map_location=self.device)
        self.net.load_state_dict(ckpt["model_state_dict"], strict=True)
        self.net.eval()

    def infer(self, xyz_cam: np.ndarray, rgb: np.ndarray) -> np.ndarray:
        from collision_detector import ModelFreeCollisionDetector
        from graspnetAPI import GraspGroup

        if len(xyz_cam) < 200:
            return np.zeros((0, 17), dtype=np.float32)

        rng = np.random.default_rng(0)
        idx = rng.choice(len(xyz_cam), self.model_points, replace=len(xyz_cam) < self.model_points)
        end_points = {
            "point_clouds": self.torch.from_numpy(xyz_cam[idx][None]).to(self.device),
            "cloud_colors": rgb[idx].astype(np.float32) / 255.0,
        }
        with self.torch.no_grad():
            pred = self.pred_decode(self.net(end_points))[0]
        group = GraspGroup(pred.detach().cpu().numpy())
        if self.collision_thresh > 0:
            det = ModelFreeCollisionDetector(xyz_cam, voxel_size=self.voxel_size)
            coll = det.detect(group, approach_dist=0.05, collision_thresh=self.collision_thresh)
            group = group[~coll]
        group.nms()
        group.sort_by_score()
        return np.asarray(group[: self.top_k].grasp_group_array, dtype=np.float32)


class GraspNetVizNode(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("estun_graspnet_viz_node")
        self.args = args
        self.cfg = load_simple_yaml(Path(args.config))
        self.robot_model = RobotModel()
        self.T_link6_tcp, self.T_link6_cam = calibration_transforms(self.cfg)
        scfg = self.cfg.get("stabilizer", {})
        self.stabilizer = GraspStabilizer(
            window_frames=scfg.get("window_frames", 5),
            min_cluster_hits=scfg.get("min_cluster_hits", 3),
            pos_tol_m=scfg.get("pos_tol_m", 0.020),
            rot_tol_deg=scfg.get("rot_tol_deg", 20.0),
        )
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.color: Optional[np.ndarray] = None
        self.depth: Optional[np.ndarray] = None
        self.intrinsics = None
        self.joints_rad = None
        self.joints_time = 0.0
        self.frame_seq = 0

        self.get_logger().info("Loading GraspNet CUDA model for dashboard...")
        self.engine = GraspNetEngine(args)
        self.get_logger().info(f"GraspNet ready on {self.engine.device} (perception-only).")

        reliable = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
        self.viz_pub = self.create_publisher(String, "/estun/grasp/viz_state", reliable)

        self.create_subscription(Image, args.color_topic, self._on_color, qos_profile_sensor_data)
        self.create_subscription(Image, args.depth_topic, self._on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, args.camera_info_topic, self._on_info, qos_profile_sensor_data)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10)
        self.create_timer(1.0 / max(0.25, args.rate_hz), self._tick)

    def _on_color(self, msg: Image) -> None:
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8")
        with self.lock:
            self.color = np.asarray(img).copy()

    def _on_depth(self, msg: Image) -> None:
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        with self.lock:
            self.depth = np.asarray(img).copy()

    def _on_info(self, msg: CameraInfo) -> None:
        with self.lock:
            self.intrinsics = (float(msg.k[0]), float(msg.k[4]), float(msg.k[2]), float(msg.k[5]))

    def _on_joints(self, msg: JointState) -> None:
        name_map = {n: float(v) for n, v in zip(msg.name, msg.position)}
        if all(k in name_map for k in JOINT_ORDER):
            q = [name_map[k] for k in JOINT_ORDER]
        elif len(msg.position) >= 6:
            q = [float(x) for x in msg.position[:6]]
        else:
            return
        with self.lock:
            self.joints_rad = q
            self.joints_time = time.monotonic()

    def _tick(self) -> None:
        now = time.monotonic()
        with self.lock:
            if self.color is None or self.depth is None or self.intrinsics is None:
                return
            color = self.color.copy()
            depth = self.depth.copy()
            intr = self.intrinsics
            if self.joints_rad is not None and (now - self.joints_time) < 2.5:
                q = list(self.joints_rad)
                joint_source = "live_joint_states"
            else:
                q = [math.radians(v) for v in DEFAULT_OBS_JOINTS_DEG]
                joint_source = "default_obs_pose"

        t0 = time.monotonic()
        T_base_link6 = self.robot_model.fk(q, "base_link", "link6")
        T_base_cam = T_base_link6 @ self.T_link6_cam

        xyz_cam, rgb, cloud_stats = build_and_filter_pointcloud(
            color, depth, intr, T_base_cam, self.cfg, yolo_mask=None
        )
        raw_grasps = self.engine.infer(xyz_cam, rgb) if len(xyz_cam) >= 200 else np.zeros((0, 17), dtype=np.float32)
        candidates, counts = adapt_graspnet_candidates(raw_grasps, T_base_cam, self.T_link6_tcp, self.cfg)
        locked = self.stabilizer.update(candidates)
        infer_ms = round((time.monotonic() - t0) * 1000.0, 1)

        # Random uniform downsample in base_link (mm) so browser 3D cloud has no scanline holes
        pts_base_mm = []
        pts_rgb = []
        cloud_center_mm = [-80.0, 540.0, 20.0]
        if len(xyz_cam) > 0:
            rng_viz = np.random.default_rng(42)
            if len(xyz_cam) > self.args.viz_points:
                vidx = rng_viz.choice(len(xyz_cam), self.args.viz_points, replace=False)
                sub_cam = xyz_cam[vidx]
                sub_rgb = rgb[vidx]
            else:
                sub_cam = xyz_cam
                sub_rgb = rgb
            R = T_base_cam[:3, :3]
            t = T_base_cam[:3, 3]
            sub_base = (sub_cam @ R.T + t) * 1000.0
            cloud_center_mm = [round(float(v), 1) for v in np.median(sub_base, axis=0)]
            pts_base_mm = [[round(float(a), 1), round(float(b), 1), round(float(c), 1)] for a, b, c in sub_base]
            pts_rgb = [[int(r), int(g), int(b)] for r, g, b in sub_rgb]

        # Also transform top-5 raw GraspNet poses (even if rejected by Z-EFG-C50 width) for transparent visualization
        raw_preview = []
        if len(raw_grasps) > 0:
            from grasp_core import R_GRASPNET_TO_TCP, make_transform, pose_dict_from_matrix

            for row in raw_grasps[:5]:
                R_cg = np.asarray(row[4:13], dtype=np.float64).reshape(3, 3)
                t_cg = np.asarray(row[13:16], dtype=np.float64)
                R_ct = R_cg @ R_GRASPNET_TO_TCP
                t_ct = t_cg + R_ct[:, 2] * float(row[3])
                T_bt = T_base_cam @ make_transform(R_ct, t_ct)
                raw_preview.append(
                    {
                        "score": round(float(row[0]), 3),
                        "width_mm": round(float(row[1]) * 1000.0, 1),
                        "tcp_grasp": pose_dict_from_matrix(T_bt),
                    }
                )

        self.frame_seq += 1
        payload = {
            "seq": self.frame_seq,
            "infer_ms": infer_ms,
            "joint_source": joint_source,
            "joints_rad": [round(x, 6) for x in q],
            "joints_deg": [round(math.degrees(x), 2) for x in q],
            "cloud_stats": cloud_stats,
            "filter_counts": counts,
            "cloud_center_mm": cloud_center_mm,
            "points_base_mm": pts_base_mm,
            "points_rgb": pts_rgb,
            "raw_preview": raw_preview,
            "candidates": candidates[:12],
            "locked": locked,
        }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.viz_pub.publish(msg)
        if self.frame_seq == 1 or self.frame_seq % 5 == 0:
            self.get_logger().info(
                f"frame={self.frame_seq} ({infer_ms}ms) cloud={len(xyz_cam)}pts "
                f"graspnet={counts['input']}->valid={counts['accepted']} locked={locked is not None}"
            )


def main() -> None:
    args = parse_args()
    rclpy.init()
    node = GraspNetVizNode(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
