#!/usr/bin/env python3
"""YOLOv8 segmentation + RealSense depth localization.

This node deliberately stops at perception.  It publishes detections and
points for RViz/MoveIt validation, but never sends a trajectory or I/O command.
"""

import json
import math
from typing import Dict, List, Optional, Tuple

import cv2
import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped, Pose, PoseArray
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener

from estun_vision.model_path import DEFAULT_MODEL_PATH, resolve_model_path


class YoloRgbdNode(Node):
    """Run the trained segmentation model on synchronized RGB-D frames."""

    def __init__(self) -> None:
        super().__init__("estun_vision_node")

        self.declare_parameter("model_path", DEFAULT_MODEL_PATH)
        self.declare_parameter("image_topic", "/camera/camera/color/image_raw")
        self.declare_parameter(
            "depth_topic", "/camera/camera/aligned_depth_to_color/image_raw"
        )
        self.declare_parameter(
            "camera_info_topic", "/camera/camera/color/camera_info"
        )
        self.declare_parameter("confidence", 0.35)
        self.declare_parameter("iou", 0.45)
        self.declare_parameter("device", "auto")
        self.declare_parameter("depth_scale", 0.001)
        self.declare_parameter("min_depth_m", 0.10)
        self.declare_parameter("max_depth_m", 3.00)
        self.declare_parameter("sync_queue", 10)
        self.declare_parameter("sync_slop_s", 0.10)
        self.declare_parameter("publish_base_points", False)
        self.declare_parameter("target_frame", "base_link")

        self.model_path = str(
            resolve_model_path(str(self.get_parameter("model_path").value))
        )
        self.image_topic = str(self.get_parameter("image_topic").value)
        self.depth_topic = str(self.get_parameter("depth_topic").value)
        self.camera_info_topic = str(self.get_parameter("camera_info_topic").value)
        self.confidence = float(self.get_parameter("confidence").value)
        self.iou = float(self.get_parameter("iou").value)
        self.device_param = str(self.get_parameter("device").value)
        self.depth_scale = float(self.get_parameter("depth_scale").value)
        self.min_depth_m = float(self.get_parameter("min_depth_m").value)
        self.max_depth_m = float(self.get_parameter("max_depth_m").value)
        self.sync_queue = int(self.get_parameter("sync_queue").value)
        self.sync_slop_s = float(self.get_parameter("sync_slop_s").value)
        self.publish_base_points = bool(
            self.get_parameter("publish_base_points").value
        )
        self.target_frame = str(self.get_parameter("target_frame").value)

        try:
            from ultralytics import YOLO
        except ImportError as exc:
            raise RuntimeError(
                "ultralytics is not installed. Install it in the WSL vision "
                "environment before starting this node."
            ) from exc

        self.device = self._resolve_device()
        self.get_logger().info(f"Loading YOLO model: {self.model_path}")
        self.model = YOLO(self.model_path)
        names = getattr(self.model, "names", {})
        self.class_names: Dict[int, str] = {
            int(key): str(value) for key, value in dict(names).items()
        }
        self.get_logger().info(
            f"Model task={getattr(self.model, 'task', 'unknown')}, "
            f"classes={self.class_names}, device={self.device}"
        )

        self.bridge = CvBridge()
        self.camera_info: Optional[CameraInfo] = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            self.camera_info_topic,
            self._camera_info_callback,
            qos_profile_sensor_data,
        )
        # RealSense publishes sensor data with a BEST_EFFORT QoS profile.  Using
        # the matching profile is required for DDS discovery in ROS 2.
        color_sub = message_filters.Subscriber(
            self, Image, self.image_topic, qos_profile=qos_profile_sensor_data
        )
        depth_sub = message_filters.Subscriber(
            self, Image, self.depth_topic, qos_profile=qos_profile_sensor_data
        )
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [color_sub, depth_sub], self.sync_queue, self.sync_slop_s
        )
        self.sync.registerCallback(self._image_callback)

        self.debug_pub = self.create_publisher(
            Image, "/estun/vision/debug_image", 10
        )
        self.detections_pub = self.create_publisher(
            String, "/estun/vision/detections", 10
        )
        self.camera_point_pub = self.create_publisher(
            PointStamped, "/estun/vision/target_points_camera", 10
        )
        self.base_point_pub = self.create_publisher(
            PointStamped, "/estun/vision/target_points_base", 10
        )
        self.pose_pub = self.create_publisher(
            PoseArray, "/estun/vision/target_poses", 10
        )

        self.frame_count = 0
        self.get_logger().info(
            "Perception-only mode: no trajectory, gripper or suction commands are used."
        )

    def _resolve_device(self):
        if self.device_param.lower() != "auto":
            return self.device_param
        try:
            import torch

            return 0 if torch.cuda.is_available() else "cpu"
        except ImportError:
            return "cpu"

    def _camera_info_callback(self, msg: CameraInfo) -> None:
        self.camera_info = msg

    def _depth_to_meters(self, msg: Image) -> np.ndarray:
        if msg.encoding in ("32FC1", "32FC"):
            depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="32FC1")
            return np.asarray(depth, dtype=np.float32)
        depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        return np.asarray(depth, dtype=np.float32) * self.depth_scale

    def _image_callback(self, color_msg: Image, depth_msg: Image) -> None:
        self.frame_count += 1
        try:
            color = self.bridge.imgmsg_to_cv2(color_msg, desired_encoding="bgr8")
            depth_m = self._depth_to_meters(depth_msg)
        except Exception as exc:  # cv_bridge exceptions vary by version
            self.get_logger().error(f"RGB-D conversion failed: {exc}")
            return

        if self.camera_info is None:
            self.get_logger().warn("Waiting for CameraInfo", throttle_duration_sec=2.0)

        try:
            result = self.model.predict(
                source=color,
                conf=self.confidence,
                iou=self.iou,
                device=self.device,
                verbose=False,
            )[0]
        except Exception as exc:
            self.get_logger().error(f"YOLO inference failed: {exc}")
            return

        debug = color.copy()
        records: List[dict] = []
        poses = PoseArray()
        poses.header = color_msg.header

        boxes = getattr(result, "boxes", None)
        if boxes is None or len(boxes) == 0:
            self._publish_debug(debug, color_msg)
            self._publish_records(records)
            self.pose_pub.publish(poses)
            return

        masks = getattr(result, "masks", None)
        mask_data = None if masks is None else masks.data
        if mask_data is not None:
            mask_data = mask_data.detach().cpu().numpy()

        xyxy = boxes.xyxy.detach().cpu().numpy()
        confidences = boxes.conf.detach().cpu().numpy()
        classes = boxes.cls.detach().cpu().numpy().astype(int)

        for index, (box, score, class_id) in enumerate(
            zip(xyxy, confidences, classes)
        ):
            x1, y1, x2, y2 = self._clip_box(box, color.shape[1], color.shape[0])
            mask = self._make_mask(mask_data, index, color.shape[:2], (x1, y1, x2, y2))
            u, v = self._mask_centroid(mask, (x1, y1, x2, y2))
            depth_value, valid_ratio = self._robust_depth(depth_m, mask)
            label = self.class_names.get(int(class_id), str(class_id))

            record = {
                "label": label,
                "class_id": int(class_id),
                "confidence": round(float(score), 5),
                "bbox_xyxy": [x1, y1, x2, y2],
                "pixel_uv": [u, v],
                "depth_m": None if depth_value is None else round(depth_value, 5),
                "depth_valid_ratio": round(valid_ratio, 4),
                "frame": color_msg.header.frame_id,
                "stamp": {
                    "sec": int(color_msg.header.stamp.sec),
                    "nanosec": int(color_msg.header.stamp.nanosec),
                },
            }

            point = None
            if self.camera_info is not None and depth_value is not None:
                point = self._deproject(u, v, depth_value)
                if point is not None:
                    record["point_camera_m"] = [round(float(value), 5) for value in point]
                    point_msg = self._point_msg(point, color_msg.header)
                    self.camera_point_pub.publish(point_msg)
                    pose = Pose()
                    pose.position.x, pose.position.y, pose.position.z = point
                    pose.orientation.w = 1.0
                    poses.poses.append(pose)

                    if self.publish_base_points:
                        base_point = self._transform_to_base(point_msg)
                        if base_point is not None:
                            record["point_base_m"] = [
                                round(float(base_point.point.x), 5),
                                round(float(base_point.point.y), 5),
                                round(float(base_point.point.z), 5),
                            ]
                            self.base_point_pub.publish(base_point)

            records.append(record)
            self._draw_detection(debug, (x1, y1, x2, y2), mask, label, score, depth_value)

        self._publish_debug(debug, color_msg)
        self._publish_records(records)
        self.pose_pub.publish(poses)

        if self.frame_count % 30 == 0:
            self.get_logger().info(f"Detected {len(records)} target(s)")

    @staticmethod
    def _clip_box(box, width: int, height: int) -> Tuple[int, int, int, int]:
        x1, y1, x2, y2 = [int(round(value)) for value in box]
        x1 = max(0, min(width - 1, x1))
        y1 = max(0, min(height - 1, y1))
        x2 = max(x1 + 1, min(width, x2))
        y2 = max(y1 + 1, min(height, y2))
        return x1, y1, x2, y2

    @staticmethod
    def _make_mask(mask_data, index: int, shape, box) -> np.ndarray:
        height, width = shape
        if mask_data is not None and index < len(mask_data):
            mask = (mask_data[index] > 0.5).astype(np.uint8)
            if mask.shape != (height, width):
                mask = cv2.resize(mask, (width, height), interpolation=cv2.INTER_NEAREST)
            return mask.astype(bool)
        x1, y1, x2, y2 = box
        mask = np.zeros((height, width), dtype=bool)
        mask[y1:y2, x1:x2] = True
        return mask

    @staticmethod
    def _mask_centroid(mask: np.ndarray, box) -> Tuple[int, int]:
        moments = cv2.moments(mask.astype(np.uint8))
        if moments["m00"] > 0:
            return (
                int(round(moments["m10"] / moments["m00"])),
                int(round(moments["m01"] / moments["m00"])),
            )
        x1, y1, x2, y2 = box
        return ((x1 + x2) // 2, (y1 + y2) // 2)

    def _robust_depth(
        self, depth_m: np.ndarray, mask: np.ndarray
    ) -> Tuple[Optional[float], float]:
        if depth_m.shape[:2] != mask.shape[:2]:
            return None, 0.0
        values = depth_m[mask]
        valid = values[
            np.isfinite(values)
            & (values >= self.min_depth_m)
            & (values <= self.max_depth_m)
        ]
        if values.size == 0:
            return None, 0.0
        valid_ratio = float(valid.size) / float(values.size)
        if valid.size < 5:
            return None, valid_ratio
        return float(np.median(valid)), valid_ratio

    def _deproject(self, u: int, v: int, depth_m: float):
        fx = float(self.camera_info.k[0])
        fy = float(self.camera_info.k[4])
        cx = float(self.camera_info.k[2])
        cy = float(self.camera_info.k[5])
        if fx <= 0.0 or fy <= 0.0:
            return None
        return (
            (float(u) - cx) * depth_m / fx,
            (float(v) - cy) * depth_m / fy,
            depth_m,
        )

    @staticmethod
    def _point_msg(point, header) -> PointStamped:
        msg = PointStamped()
        msg.header = header
        msg.point.x, msg.point.y, msg.point.z = [float(value) for value in point]
        return msg

    def _transform_to_base(self, point_msg: PointStamped) -> Optional[PointStamped]:
        try:
            transform = self.tf_buffer.lookup_transform(
                self.target_frame,
                point_msg.header.frame_id,
                rclpy.time.Time.from_msg(point_msg.header.stamp),
                timeout=Duration(seconds=0.10),
            )
            return do_transform_point(point_msg, transform)
        except TransformException as exc:
            self.get_logger().warn(
                f"TF {point_msg.header.frame_id} -> {self.target_frame} unavailable: {exc}",
                throttle_duration_sec=2.0,
            )
            return None

    @staticmethod
    def _draw_detection(debug, box, mask, label, score, depth_value) -> None:
        x1, y1, x2, y2 = box
        color = (0, 220, 0)
        if mask is not None:
            overlay = debug.copy()
            overlay[mask] = (0, 80, 255)
            cv2.addWeighted(overlay, 0.25, debug, 0.75, 0.0, debug)
        cv2.rectangle(debug, (x1, y1), (x2, y2), color, 2)
        depth_text = "depth=NA" if depth_value is None else f"depth={depth_value:.2f}m"
        text = f"{label} {score:.2f} {depth_text}"
        cv2.putText(
            debug,
            text,
            (x1, max(20, y1 - 8)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            color,
            2,
            cv2.LINE_AA,
        )

    def _publish_debug(self, debug, color_msg: Image) -> None:
        try:
            msg = self.bridge.cv2_to_imgmsg(debug, encoding="bgr8")
            msg.header = color_msg.header
            self.debug_pub.publish(msg)
        except Exception as exc:
            self.get_logger().error(f"Debug image publish failed: {exc}")

    def _publish_records(self, records: List[dict]) -> None:
        msg = String()
        msg.data = json.dumps(records, ensure_ascii=False)
        self.detections_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = YoloRgbdNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, RuntimeError) as exc:
        if not isinstance(exc, KeyboardInterrupt):
            print(f"estun_vision_node stopped: {exc}")
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
