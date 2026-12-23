#!/usr/bin/env python3
"""YOLOv8 instance segmentation mask publisher for GraspNet target filtering.

Run inside the YOLO virtual environment:
  source ~/ESTUN_ros_ws/estun_env.sh
  ~/venvs/estun_vision/bin/python3 yolo_mask_node.py --model yoloPT(czx)/best(4).pt

Perception-only node: publishes /estun/grasp/target_mask (mono8) and
/estun/grasp/target_meta (JSON). Never commands the robot or gripper.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Optional

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


def parse_args() -> argparse.Namespace:
    ws = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description="YOLO segmentation mask publisher for GraspNet")
    parser.add_argument(
        "--model",
        default=str(ws / "yoloPT(czx)" / "best(4).pt"),
        help="Path to YOLOv8-seg checkpoint",
    )
    parser.add_argument("--image-topic", default="/camera/camera/color/image_raw")
    parser.add_argument("--target-class", default="", help="Optional class name filter (empty = highest conf)")
    parser.add_argument("--conf", type=float, default=0.35)
    parser.add_argument("--iou", type=float, default=0.45)
    parser.add_argument("--dilate-px", type=int, default=8, help="Mask dilation pixels to keep object border points")
    parser.add_argument("--device", default="0")
    return parser.parse_args()


class YoloMaskNode(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("estun_yolo_grasp_mask_node")
        from ultralytics import YOLO

        self.args = args
        self.bridge = CvBridge()
        self.model = YOLO(args.model)
        self.names = {int(k): str(v) for k, v in dict(getattr(self.model, "names", {})).items()}
        self.get_logger().info(
            f"Loaded YOLO-seg: {args.model} | device={args.device} | target_class='{args.target_class or '*'}'"
        )

        reliable_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self.mask_pub = self.create_publisher(Image, "/estun/grasp/target_mask", reliable_qos)
        self.meta_pub = self.create_publisher(String, "/estun/grasp/target_meta", reliable_qos)
        self.create_subscription(Image, args.image_topic, self._on_image, qos_profile_sensor_data)

    def _on_image(self, msg: Image) -> None:
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        h, w = bgr.shape[:2]

        results = self.model.predict(
            bgr,
            conf=self.args.conf,
            iou=self.args.iou,
            device=self.args.device,
            verbose=False,
        )
        if not results:
            return
        res = results[0]
        boxes = res.boxes
        masks = res.masks
        if boxes is None or len(boxes) == 0 or masks is None:
            return

        best_idx: Optional[int] = None
        best_conf = -1.0
        target_filter = self.args.target_class.strip().lower()

        for i in range(len(boxes)):
            cls_id = int(boxes.cls[i].item())
            cls_name = self.names.get(cls_id, str(cls_id))
            conf = float(boxes.conf[i].item())
            if target_filter and cls_name.lower() != target_filter:
                continue
            if conf > best_conf:
                best_conf = conf
                best_idx = i

        if best_idx is None:
            return

        raw_mask = masks.data[best_idx].detach().cpu().numpy()
        mask_u8 = (cv2.resize(raw_mask, (w, h), interpolation=cv2.INTER_NEAREST) > 0.5).astype(np.uint8) * 255
        if self.args.dilate_px > 0:
            k = self.args.dilate_px * 2 + 1
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
            mask_u8 = cv2.dilate(mask_u8, kernel, iterations=1)

        mask_msg = self.bridge.cv2_to_imgmsg(mask_u8, encoding="mono8")
        mask_msg.header = msg.header
        self.mask_pub.publish(mask_msg)

        cls_id = int(boxes.cls[best_idx].item())
        meta = {
            "class_id": cls_id,
            "class_name": self.names.get(cls_id, str(cls_id)),
            "confidence": round(best_conf, 4),
            "mask_pixels": int(np.count_nonzero(mask_u8)),
            "stamp_sec": int(msg.header.stamp.sec),
            "stamp_nanosec": int(msg.header.stamp.nanosec),
        }
        out_str = String()
        out_str.data = json.dumps(meta, ensure_ascii=False)
        self.meta_pub.publish(out_str)


def main() -> None:
    args = parse_args()
    rclpy.init()
    node = YoloMaskNode(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
