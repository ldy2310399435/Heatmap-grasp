#!/usr/bin/env python3
"""YOLO-masked + Table-removed GraspNet -> Z-EFG-C50 base_link grasp planner node.

Run inside the GraspNet virtual environment:
  source ~/ESTUN_ros_ws/estun_env.sh
  ~/venvs/graspnet/bin/python3 graspnet_planner_node.py

Perception & grasp-planning only: publishes locked safe candidates on
  /estun/grasp/locked_candidate (std_msgs/String JSON)
  /estun/grasp/target_pose      (geometry_msgs/PoseStamped, base_link)
  /estun/grasp/pregrasp_pose    (geometry_msgs/PoseStamped, base_link)
Never sends robot trajectories or gripper I/O.
"""

from __future__ import annotations

import argparse
import json
import sys
import threading
import time
from pathlib import Path
from typing import Optional

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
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


def parse_args() -> argparse.Namespace:
    here = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description="GraspNet + Z-EFG-C50 safe grasp candidate planner")
    parser.add_argument("--config", default=str(here / "config" / "grasp_pipeline.yaml"))
    parser.add_argument("--checkpoint", default="~/models/graspnet/checkpoint-rs.tar")
    parser.add_argument("--baseline-dir", default="~/third_party/graspnet-baseline")
    parser.add_argument("--model-points", type=int, default=20000)
    parser.add_argument("--top-k", type=int, default=30)
    parser.add_argument("--collision-thresh", type=float, default=0.01)
    parser.add_argument("--voxel-size", type=float, default=0.01)
    parser.add_argument("--rate-hz", type=float, default=1.5)
    parser.add_argument("--use-yolo-mask", action="store_true", default=True)
    parser.add_argument("--no-yolo-mask", dest="use_yolo_mask", action="store_false")
    parser.add_argument("--max-mask-age-s", type=float, default=2.0)
    parser.add_argument("--color-topic", default="/camera/camera/color/image_raw")
    parser.add_argument("--depth-topic", default="/camera/camera/aligned_depth_to_color/image_raw")
    parser.add_argument("--camera-info-topic", default="/camera/camera/color/camera_info")
    return parser.parse_args()


class GraspNetInference:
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
        replace = len(xyz_cam) < self.model_points
        idx = rng.choice(len(xyz_cam), self.model_points, replace=replace)
        sampled = xyz_cam[idx]
        end_points = {
            "point_clouds": self.torch.from_numpy(sampled[None]).to(self.device),
            "cloud_colors": rgb[idx].astype(np.float32) / 255.0,
        }
        with self.torch.no_grad():
            pred = self.pred_decode(self.net(end_points))[0]
        group = GraspGroup(pred.detach().cpu().numpy())
        if self.collision_thresh > 0:
            detector = ModelFreeCollisionDetector(xyz_cam, voxel_size=self.voxel_size)
            collision = detector.detect(
                group, approach_dist=0.05, collision_thresh=self.collision_thresh
            )
            group = group[~collision]
        group.nms()
        group.sort_by_score()
        return np.asarray(group[: self.top_k].grasp_group_array, dtype=np.float32)


def _pose_stamped(frame_id: str, stamp, pose_dict: dict) -> PoseStamped:
    msg = PoseStamped()
    msg.header.frame_id = frame_id
    msg.header.stamp = stamp
    x, y, z = pose_dict["xyz_m"]
    qx, qy, qz, qw = pose_dict["quat_xyzw"]
    msg.pose.position.x = float(x)
    msg.pose.position.y = float(y)
    msg.pose.position.z = float(z)
    msg.pose.orientation.x = float(qx)
    msg.pose.orientation.y = float(qy)
    msg.pose.orientation.z = float(qz)
    msg.pose.orientation.w = float(qw)
    return msg


class GraspNetPlannerNode(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("estun_graspnet_planner_node")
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
        self.mask: Optional[np.ndarray] = None
        self.mask_time = 0.0
        self.target_meta: dict = {}

        self.get_logger().info("Loading GraspNet CUDA model...")
        self.engine = GraspNetInference(args)
        self.get_logger().info("GraspNet ready (perception/planning only).")

        reliable_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self.locked_pub = self.create_publisher(String, "/estun/grasp/locked_candidate", reliable_qos)
        self.target_pose_pub = self.create_publisher(PoseStamped, "/estun/grasp/target_pose", reliable_qos)
        self.pregrasp_pose_pub = self.create_publisher(PoseStamped, "/estun/grasp/pregrasp_pose", reliable_qos)

        self.create_subscription(Image, args.color_topic, self._on_color, qos_profile_sensor_data)
        self.create_subscription(Image, args.depth_topic, self._on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, args.camera_info_topic, self._on_info, qos_profile_sensor_data)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10)
        self.create_subscription(Image, "/estun/grasp/target_mask", self._on_mask, reliable_qos)
        self.create_subscription(String, "/estun/grasp/target_meta", self._on_meta, reliable_qos)

        self.create_timer(1.0 / max(0.2, args.rate_hz), self._tick)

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

    def _on_mask(self, msg: Image) -> None:
        m = self.bridge.imgmsg_to_cv2(msg, desired_encoding="mono8")
        with self.lock:
            self.mask = np.asarray(m).copy()
            self.mask_time = time.monotonic()

    def _on_meta(self, msg: String) -> None:
        try:
            with self.lock:
                self.target_meta = json.loads(msg.data)
        except Exception:
            pass

    def _tick(self) -> None:
        now = time.monotonic()
        with self.lock:
            if self.color is None or self.depth is None or self.intrinsics is None:
                return
            if self.joints_rad is None or (now - self.joints_time) > 2.0:
                self.get_logger().warn("Waiting for fresh /joint_states...", throttle_duration_sec=5.0)
                return
            color = self.color.copy()
            depth = self.depth.copy()
            intr = self.intrinsics
            q = list(self.joints_rad)
            mask = None
            if self.args.use_yolo_mask:
                if self.mask is None or (now - self.mask_time) > self.args.max_mask_age_s:
                    self.get_logger().info("Waiting for fresh YOLO /estun/grasp/target_mask...", throttle_duration_sec=5.0)
                    return
                mask = self.mask.copy()
            meta = dict(self.target_meta)

        T_base_link6 = self.robot_model.fk(q, "base_link", "link6")
        T_base_cam = T_base_link6 @ self.T_link6_cam

        xyz_cam, rgb, cloud_stats = build_and_filter_pointcloud(
            color, depth, intr, T_base_cam, self.cfg, yolo_mask=mask
        )
        if len(xyz_cam) < 200:
            self.get_logger().info(
                f"Filtered cloud too small ({len(xyz_cam)} pts; raw={cloud_stats['raw_points']})",
                throttle_duration_sec=3.0,
            )
            return

        raw_grasps = self.engine.infer(xyz_cam, rgb)
        candidates, filt_counts = adapt_graspnet_candidates(
            raw_grasps, T_base_cam, self.T_link6_tcp, self.cfg
        )
        locked = self.stabilizer.update(candidates)

        if locked is None:
            self.get_logger().info(
                f"Cloud={len(xyz_cam)} pts | GraspNet={filt_counts['input']} -> valid={filt_counts['accepted']} "
                f"(rej width={filt_counts['rej_width']}, tilt={filt_counts['rej_tilt']}, floorZ={filt_counts['rej_floor_z']}) | stabilizing..."
            )
            return

        stamp = self.get_clock().now().to_msg()
        base_frame = self.cfg["frames"]["base_frame"]
        self.target_pose_pub.publish(_pose_stamped(base_frame, stamp, locked["tcp_grasp"]))
        self.pregrasp_pose_pub.publish(_pose_stamped(base_frame, stamp, locked["tcp_pregrasp"]))

        payload = {
            "locked": True,
            "target_meta": meta,
            "cloud_stats": cloud_stats,
            "filter_counts": filt_counts,
            "candidate": locked,
        }
        out = String()
        out.data = json.dumps(payload, ensure_ascii=False)
        self.locked_pub.publish(out)
        g = locked["tcp_grasp"]["xyz_mm"]
        self.get_logger().info(
            f"LOCKED ({locked['stability_hits']}/{locked['stability_window']} hits) "
            f"class={meta.get('class_name', '?')} score={locked['score']:.3f} width={locked['width_mm']:.1f}mm "
            f"TCP=[{g[0]:.1f}, {g[1]:.1f}, {g[2]:.1f}]mm tilt={locked['tilt_from_down_deg']:.1f}deg"
        )


def main() -> None:
    args = parse_args()
    rclpy.init()
    node = GraspNetPlannerNode(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
