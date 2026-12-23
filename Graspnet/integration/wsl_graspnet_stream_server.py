#!/usr/bin/env python3
"""RealSense RGB-D -> optional GraspNet -> local TCP visualization stream.

This process is perception-only. It creates ROS subscriptions but no ROS
publishers and contains no robot, trajectory, MoveIt, gripper, suction, servo,
or controller-output interfaces.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import socket
import sys
import threading
import time

import numpy as np

from graspnet_stream_protocol import send_frame


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=("pointcloud", "graspnet"), default="pointcloud")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8767)
    parser.add_argument("--fps", type=float, default=2.0)
    parser.add_argument("--viewer-points", type=int, default=30000)
    parser.add_argument("--model-points", type=int, default=20000)
    parser.add_argument("--top-k", type=int, default=20)
    parser.add_argument("--depth-min", type=float, default=0.20)
    parser.add_argument("--depth-max", type=float, default=1.20)
    parser.add_argument("--roi", default="0.05,0.05,0.95,0.95")
    parser.add_argument("--max-sync-ms", type=float, default=100.0)
    parser.add_argument("--checkpoint", default="~/models/graspnet/checkpoint-rs.tar")
    parser.add_argument("--baseline-dir", default="~/third_party/graspnet-baseline")
    parser.add_argument("--collision-thresh", type=float, default=0.01)
    parser.add_argument("--voxel-size", type=float, default=0.01)
    parser.add_argument("--color-topic", default="/camera/camera/color/image_raw")
    parser.add_argument(
        "--depth-topic",
        default="/camera/camera/aligned_depth_to_color/image_raw",
    )
    parser.add_argument(
        "--camera-info-topic",
        default="/camera/camera/color/camera_info",
    )
    return parser.parse_args()


def parse_roi(value: str):
    numbers = tuple(float(item.strip()) for item in value.split(","))
    if len(numbers) != 4:
        raise ValueError("ROI must be x0,y0,x1,y1")
    x0, y0, x1, y1 = numbers
    if not (0 <= x0 < x1 <= 1 and 0 <= y0 < y1 <= 1):
        raise ValueError("ROI values must satisfy 0<=x0<x1<=1 and 0<=y0<y1<=1")
    return numbers


class LatestRgbdNode:
    def __init__(self, args):
        import rclpy
        from cv_bridge import CvBridge
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image

        class NodeImpl(Node):
            pass

        self.node = NodeImpl("graspnet_rgbd_stream_source")
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.color = None
        self.depth = None
        self.intrinsics = None
        self.color_stamp_ns = 0
        self.depth_stamp_ns = 0

        def stamp_ns(message) -> int:
            return int(message.header.stamp.sec) * 1_000_000_000 + int(
                message.header.stamp.nanosec
            )

        def on_color(message):
            image = self.bridge.imgmsg_to_cv2(message, desired_encoding="rgb8")
            with self.lock:
                self.color = np.asarray(image).copy()
                self.color_stamp_ns = stamp_ns(message)

        def on_depth(message):
            image = self.bridge.imgmsg_to_cv2(message, desired_encoding="passthrough")
            with self.lock:
                self.depth = np.asarray(image).copy()
                self.depth_stamp_ns = stamp_ns(message)

        def on_info(message):
            with self.lock:
                self.intrinsics = (
                    float(message.k[0]),
                    float(message.k[4]),
                    float(message.k[2]),
                    float(message.k[5]),
                    int(message.width),
                    int(message.height),
                )

        self.subscriptions = (
            self.node.create_subscription(
                Image, args.color_topic, on_color, qos_profile_sensor_data
            ),
            self.node.create_subscription(
                Image, args.depth_topic, on_depth, qos_profile_sensor_data
            ),
            self.node.create_subscription(
                CameraInfo, args.camera_info_topic, on_info, qos_profile_sensor_data
            ),
        )
        self.rclpy = rclpy

    def snapshot(self, max_sync_ms: float):
        with self.lock:
            if self.color is None or self.depth is None or self.intrinsics is None:
                return None
            difference_ms = abs(self.color_stamp_ns - self.depth_stamp_ns) / 1e6
            if difference_ms > max_sync_ms:
                return None
            return (
                self.color.copy(),
                self.depth.copy(),
                self.intrinsics,
                max(self.color_stamp_ns, self.depth_stamp_ns),
                difference_ms,
            )


def make_cloud(color, depth, intrinsics, roi, depth_min, depth_max):
    fx, fy, cx, cy, info_width, info_height = intrinsics
    height, width = depth.shape[:2]
    if color.shape[:2] != (height, width):
        raise ValueError(f"color/depth shape mismatch: {color.shape} vs {depth.shape}")
    if info_width != width or info_height != height:
        raise ValueError(
            f"camera_info size {info_width}x{info_height} does not match {width}x{height}"
        )
    if depth.dtype == np.uint16:
        z = depth.astype(np.float32) * 0.001
    else:
        z = depth.astype(np.float32)
    rows, columns = np.indices((height, width), dtype=np.float32)
    x = (columns - cx) * z / fx
    y = (rows - cy) * z / fy
    x0, y0, x1, y1 = roi
    roi_mask = (
        (columns >= int(x0 * width))
        & (columns < int(x1 * width))
        & (rows >= int(y0 * height))
        & (rows < int(y1 * height))
    )
    mask = roi_mask & np.isfinite(z) & (z >= depth_min) & (z <= depth_max)
    xyz = np.stack((x[mask], y[mask], z[mask]), axis=1).astype(np.float32)
    rgb = color[mask].astype(np.uint8)
    return xyz, rgb


def stable_limit(xyz, rgb, maximum):
    if len(xyz) <= maximum:
        return xyz, rgb
    stride = max(1, len(xyz) // maximum)
    return xyz[::stride][:maximum], rgb[::stride][:maximum]


class GraspNetEngine:
    def __init__(self, args):
        baseline = Path(args.baseline_dir).expanduser().resolve()
        checkpoint = Path(args.checkpoint).expanduser().resolve()
        for relative in ("", "models", "dataset", "utils", "pointnet2", "knn"):
            sys.path.insert(0, str(baseline / relative))
        import torch
        from graspnet import GraspNet, pred_decode

        self.torch = torch
        self.pred_decode = pred_decode
        self.device = torch.device("cuda:0")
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
        data = torch.load(checkpoint, map_location=self.device)
        self.net.load_state_dict(data["model_state_dict"], strict=True)
        self.net.eval()
        print(f"GraspNet loaded: epoch={data.get('epoch')} device={self.device}")

    def predict(self, xyz, rgb):
        from collision_detector import ModelFreeCollisionDetector
        from graspnetAPI import GraspGroup

        rng = np.random.default_rng(0)
        if len(xyz) >= self.model_points:
            indices = rng.choice(len(xyz), self.model_points, replace=False)
        else:
            indices = rng.choice(len(xyz), self.model_points, replace=True)
        sampled = xyz[indices]
        end_points = {
            "point_clouds": self.torch.from_numpy(sampled[None]).to(self.device),
            "cloud_colors": rgb[indices].astype(np.float32) / 255.0,
        }
        with self.torch.no_grad():
            prediction = self.pred_decode(self.net(end_points))[0]
        group = GraspGroup(prediction.detach().cpu().numpy())
        if self.collision_thresh > 0:
            detector = ModelFreeCollisionDetector(xyz, voxel_size=self.voxel_size)
            collision = detector.detect(
                group,
                approach_dist=0.05,
                collision_thresh=self.collision_thresh,
            )
            group = group[~collision]
        group.nms()
        group.sort_by_score()
        return np.asarray(group[: self.top_k].grasp_group_array, dtype=np.float32)


class SingleClientServer:
    def __init__(self, host, port):
        self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server.bind((host, port))
        self.server.listen(1)
        self.server.settimeout(0.2)
        self.client = None
        print(f"Visualization stream listening on {host}:{port}")

    def ensure_client(self):
        if self.client is not None:
            return True
        try:
            client, address = self.server.accept()
            client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.client = client
            print(f"Windows viewer connected: {address}")
        except socket.timeout:
            return False
        return True

    def send(self, sequence, xyz, rgb, grasps):
        try:
            send_frame(self.client, sequence, xyz, rgb, grasps)
            return True
        except (BrokenPipeError, ConnectionResetError, ConnectionError, OSError) as exc:
            print(f"Windows viewer disconnected: {exc}")
            try:
                self.client.close()
            except Exception:
                pass
            self.client = None
            return False

    def close(self):
        if self.client is not None:
            self.client.close()
        self.server.close()


def main() -> None:
    args = parse_args()
    roi = parse_roi(args.roi)
    import rclpy
    from rclpy.executors import MultiThreadedExecutor

    rclpy.init()
    source = LatestRgbdNode(args)
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(source.node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    engine = GraspNetEngine(args) if args.mode == "graspnet" else None
    server = SingleClientServer(args.host, args.port)
    sequence = 0
    last_stamp = None
    period = 1.0 / max(args.fps, 0.1)
    last_process_time = 0.0
    waiting_report = 0.0
    previous_top = None
    print(
        f"Mode={args.mode}; depth={args.depth_min:.2f}-{args.depth_max:.2f}m; "
        f"ROI={roi}; target={args.fps:.1f}Hz"
    )
    try:
        while rclpy.ok():
            if not server.ensure_client():
                time.sleep(0.02)
                continue
            snapshot = source.snapshot(args.max_sync_ms)
            now = time.monotonic()
            if snapshot is None:
                if now - waiting_report > 2.0:
                    print("Waiting for synchronized RGB, aligned depth and camera_info...")
                    waiting_report = now
                time.sleep(0.02)
                continue
            color, depth, intrinsics, stamp, sync_ms = snapshot
            if stamp == last_stamp or now - last_process_time < period:
                time.sleep(0.005)
                continue
            started = time.perf_counter()
            xyz, rgb = make_cloud(
                color,
                depth,
                intrinsics,
                roi,
                args.depth_min,
                args.depth_max,
            )
            if len(xyz) < 1000:
                print(f"Too few valid workspace points: {len(xyz)}")
                last_stamp = stamp
                continue
            grasps = (
                engine.predict(xyz, rgb)
                if engine is not None
                else np.empty((0, 17), dtype=np.float32)
            )
            top_status = ""
            if len(grasps):
                top = grasps[0]
                translation = top[13:16].copy()
                rotation = top[4:13].reshape(3, 3).copy()
                if previous_top is None:
                    delta_mm = 0.0
                    delta_deg = 0.0
                else:
                    previous_translation, previous_rotation = previous_top
                    delta_mm = float(
                        np.linalg.norm(translation - previous_translation) * 1000.0
                    )
                    relative = previous_rotation.T @ rotation
                    cosine = np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0)
                    delta_deg = float(np.degrees(np.arccos(cosine)))
                previous_top = (translation, rotation)
                top_status = (
                    f" top_score={top[0]:.3f} top_xyz_m="
                    f"[{translation[0]:.3f},{translation[1]:.3f},{translation[2]:.3f}]"
                    f" top_delta={delta_mm:.1f}mm/{delta_deg:.1f}deg"
                )
            viewer_xyz, viewer_rgb = stable_limit(
                xyz, rgb, args.viewer_points
            )
            if server.send(sequence, viewer_xyz, viewer_rgb, grasps):
                elapsed_ms = (time.perf_counter() - started) * 1000.0
                if sequence % max(1, int(args.fps * 2)) == 0:
                    print(
                        f"seq={sequence} points={len(viewer_xyz)} grasps={len(grasps)} "
                        f"sync={sync_ms:.1f}ms process={elapsed_ms:.1f}ms{top_status}"
                    )
                sequence = (sequence + 1) & 0xFFFFFFFF
            last_stamp = stamp
            last_process_time = now
    except KeyboardInterrupt:
        pass
    finally:
        server.close()
        executor.shutdown()
        source.node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
