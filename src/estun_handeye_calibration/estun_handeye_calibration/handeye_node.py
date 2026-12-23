"""Read-only ChArUco eye-in-hand calibration node.

This node never publishes robot trajectories or actuator commands.  Samples are
created only by an explicit Trigger service call after the operator has stopped
the robot.
"""

from __future__ import annotations

from collections import deque
from datetime import datetime
import json
import math
import os
from pathlib import Path
import shutil
from typing import Optional

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
import tf2_ros
from geometry_msgs.msg import TransformStamped
import yaml

from .solver import (
    make_transform,
    matrix_to_quaternion,
    motion_diversity,
    quaternion_to_matrix,
    rotation_error_deg,
    select_result,
    solve_all_methods,
)


class HandEyeNode(Node):
    def __init__(self):
        super().__init__("estun_handeye_calibration")
        self._declare_parameters()
        self._read_parameters()

        if not hasattr(cv2, "aruco"):
            raise RuntimeError("OpenCV aruco module is unavailable; install opencv-contrib")
        dictionary_id = getattr(cv2.aruco, self.dictionary_name, None)
        if dictionary_id is None:
            raise ValueError(f"Unknown ArUco dictionary: {self.dictionary_name}")
        self.dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
        self.board = cv2.aruco.CharucoBoard_create(
            self.squares_x,
            self.squares_y,
            self.square_length_m,
            self.marker_length_m,
            self.dictionary,
        )
        self.detector_parameters = cv2.aruco.DetectorParameters_create()

        self.bridge = CvBridge()
        self.camera_matrix: Optional[np.ndarray] = None
        self.distortion: Optional[np.ndarray] = None
        self.camera_info_frame = ""
        self.latest = None
        self.motion_history = deque(maxlen=10)
        self.samples = []
        self.validations = []
        self.selected_solution = None

        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        session_name = self.session_name.strip() or f"session_{timestamp}"
        self.session_dir = Path(os.path.expanduser(self.session_root)) / session_name
        self.session_dir.mkdir(parents=True, exist_ok=True)
        (self.session_dir / "captures").mkdir(exist_ok=True)
        self._load_existing_samples()

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.static_broadcaster = tf2_ros.StaticTransformBroadcaster(self)
        self.sensor_callback_group = MutuallyExclusiveCallbackGroup()
        self.service_callback_group = MutuallyExclusiveCallbackGroup()

        self.create_subscription(
            CameraInfo,
            self.camera_info_topic,
            self._camera_info_callback,
            qos_profile_sensor_data,
            callback_group=self.sensor_callback_group,
        )
        self.create_subscription(
            Image,
            self.image_topic,
            self._image_callback,
            qos_profile_sensor_data,
            callback_group=self.sensor_callback_group,
        )
        self.debug_publisher = self.create_publisher(
            Image, self.debug_image_topic, qos_profile_sensor_data
        )
        self.create_service(
            Trigger, "~/capture", self._capture_callback,
            callback_group=self.service_callback_group,
        )
        self.create_service(
            Trigger, "~/solve", self._solve_callback,
            callback_group=self.service_callback_group,
        )
        self.create_service(
            Trigger, "~/validate", self._validate_callback,
            callback_group=self.service_callback_group,
        )
        self.create_service(
            Trigger, "~/status", self._status_callback,
            callback_group=self.service_callback_group,
        )
        self.create_service(
            Trigger, "~/reset", self._reset_callback,
            callback_group=self.service_callback_group,
        )

        self.get_logger().info("Eye-in-hand collector is read-only: no motion or I/O publishers")
        self.get_logger().info(
            f"Frames: {self.base_frame} -> {self.gripper_frame} -> {self.camera_frame}"
        )
        self.get_logger().info(f"Session directory: {self.session_dir}")
        self.get_logger().info(f"Loaded samples: {len(self.samples)}")

    def _declare_parameters(self):
        defaults = {
            "base_frame": "base_link",
            "gripper_frame": "link_e",
            "camera_frame": "camera_color_optical_frame",
            "image_topic": "/camera/camera/color/image_raw",
            "camera_info_topic": "/camera/camera/color/camera_info",
            "debug_image_topic": "/estun/handeye/debug_image",
            "dictionary": "DICT_5X5_1000",
            "squares_x": 5,
            "squares_y": 7,
            "square_length_m": 0.020,
            "marker_length_m": 0.015,
            "min_charuco_corners": 12,
            "max_reprojection_error_px": 1.5,
            "max_detection_age_s": 0.5,
            "tf_lookup_timeout_s": 0.35,
            "min_sample_translation_m": 0.015,
            "min_sample_rotation_deg": 8.0,
            "max_capture_motion_mm": 1.0,
            "max_capture_motion_deg": 0.5,
            "minimum_samples": 12,
            "preferred_method": "PARK",
            "max_solution_translation_rms_mm": 10.0,
            "max_solution_rotation_rms_deg": 2.0,
            "session_root": "~/ESTUN_ros_ws/handeye_data",
            "session_name": "",
            "publish_result_tf": False,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

    def _read_parameters(self):
        value = lambda name: self.get_parameter(name).value
        self.base_frame = value("base_frame")
        self.gripper_frame = value("gripper_frame")
        self.camera_frame = value("camera_frame")
        self.image_topic = value("image_topic")
        self.camera_info_topic = value("camera_info_topic")
        self.debug_image_topic = value("debug_image_topic")
        self.dictionary_name = value("dictionary")
        self.squares_x = int(value("squares_x"))
        self.squares_y = int(value("squares_y"))
        self.square_length_m = float(value("square_length_m"))
        self.marker_length_m = float(value("marker_length_m"))
        self.min_charuco_corners = int(value("min_charuco_corners"))
        self.max_reprojection_error_px = float(value("max_reprojection_error_px"))
        self.max_detection_age_s = float(value("max_detection_age_s"))
        self.tf_lookup_timeout_s = float(value("tf_lookup_timeout_s"))
        self.min_sample_translation_m = float(value("min_sample_translation_m"))
        self.min_sample_rotation_deg = float(value("min_sample_rotation_deg"))
        self.max_capture_motion_mm = float(value("max_capture_motion_mm"))
        self.max_capture_motion_deg = float(value("max_capture_motion_deg"))
        self.minimum_samples = int(value("minimum_samples"))
        self.preferred_method = str(value("preferred_method")).upper()
        self.max_solution_translation_rms_mm = float(
            value("max_solution_translation_rms_mm")
        )
        self.max_solution_rotation_rms_deg = float(value("max_solution_rotation_rms_deg"))
        self.session_root = value("session_root")
        self.session_name = value("session_name")
        self.publish_result_tf = bool(value("publish_result_tf"))

    def _camera_info_callback(self, message: CameraInfo):
        self.camera_matrix = np.asarray(message.k, dtype=np.float64).reshape(3, 3)
        self.distortion = np.asarray(message.d, dtype=np.float64)
        self.camera_info_frame = message.header.frame_id

    @staticmethod
    def _transform_message_to_matrix(message: TransformStamped) -> np.ndarray:
        translation = message.transform.translation
        rotation = message.transform.rotation
        return make_transform(
            quaternion_to_matrix([rotation.x, rotation.y, rotation.z, rotation.w]),
            [translation.x, translation.y, translation.z],
        )

    def _lookup_robot_pose(self, stamp) -> Optional[np.ndarray]:
        try:
            transform = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.gripper_frame,
                Time.from_msg(stamp),
                timeout=Duration(seconds=self.tf_lookup_timeout_s),
            )
            return self._transform_message_to_matrix(transform)
        except Exception as error:  # tf2 exception classes vary across ROS releases
            self._last_tf_error = str(error)
            return None

    def _board_object_points(self, ids: np.ndarray) -> np.ndarray:
        if hasattr(self.board, "getChessboardCorners"):
            all_points = self.board.getChessboardCorners()
        else:
            all_points = self.board.chessboardCorners
        return np.asarray(all_points, dtype=np.float32)[ids.reshape(-1)]

    def _image_callback(self, message: Image):
        image = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        debug = image.copy()
        latest = {
            "valid": False,
            "reason": "waiting for camera_info",
            "stamp": message.header.stamp,
            "raw_image": image,
            "debug_image": debug,
        }

        if self.camera_matrix is not None:
            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            marker_corners, marker_ids, _ = cv2.aruco.detectMarkers(
                gray, self.dictionary, parameters=self.detector_parameters
            )
            if marker_ids is not None and len(marker_ids):
                cv2.aruco.drawDetectedMarkers(debug, marker_corners, marker_ids)
                count, charuco_corners, charuco_ids = cv2.aruco.interpolateCornersCharuco(
                    marker_corners,
                    marker_ids,
                    gray,
                    self.board,
                    cameraMatrix=self.camera_matrix,
                    distCoeffs=self.distortion,
                )
            else:
                count, charuco_corners, charuco_ids = 0, None, None

            corner_count = int(count or 0)
            latest["corner_count"] = corner_count
            latest["reason"] = f"only {corner_count} ChArUco corners"
            if charuco_ids is not None and corner_count >= self.min_charuco_corners:
                cv2.aruco.drawDetectedCornersCharuco(debug, charuco_corners, charuco_ids)
                valid_pose, rvec, tvec = cv2.aruco.estimatePoseCharucoBoard(
                    charuco_corners,
                    charuco_ids,
                    self.board,
                    self.camera_matrix,
                    self.distortion,
                    None,
                    None,
                )
                if valid_pose:
                    object_points = self._board_object_points(charuco_ids)
                    projected, _ = cv2.projectPoints(
                        object_points,
                        rvec,
                        tvec,
                        self.camera_matrix,
                        self.distortion,
                    )
                    observed = np.asarray(charuco_corners).reshape(-1, 2)
                    projected = projected.reshape(-1, 2)
                    reprojection = float(
                        np.sqrt(np.mean(np.sum((observed - projected) ** 2, axis=1)))
                    )
                    rotation, _ = cv2.Rodrigues(rvec)
                    camera_t_target = make_transform(rotation, tvec)
                    base_t_gripper = self._lookup_robot_pose(message.header.stamp)
                    cv2.drawFrameAxes(
                        debug,
                        self.camera_matrix,
                        self.distortion,
                        rvec,
                        tvec,
                        self.square_length_m * 2.0,
                    )
                    if base_t_gripper is None:
                        latest["reason"] = "board detected but synchronized robot TF unavailable"
                    elif reprojection > self.max_reprojection_error_px:
                        latest["reason"] = f"reprojection {reprojection:.2f}px exceeds limit"
                    else:
                        latest.update(
                            {
                                "valid": True,
                                "reason": "ready",
                                "reprojection_error_px": reprojection,
                                "camera_T_target": camera_t_target,
                                "base_T_gripper": base_t_gripper,
                                "corner_count": corner_count,
                            }
                        )
                        self.motion_history.append(base_t_gripper)

        status_color = (0, 190, 0) if latest["valid"] else (0, 0, 230)
        cv2.putText(
            debug,
            f"{latest['reason']} | samples={len(self.samples)}",
            (12, 28),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.58,
            status_color,
            2,
            cv2.LINE_AA,
        )
        latest["debug_image"] = debug
        self.latest = latest
        debug_message = self.bridge.cv2_to_imgmsg(debug, encoding="bgr8")
        debug_message.header = message.header
        self.debug_publisher.publish(debug_message)

    def _detection_age(self) -> float:
        if self.latest is None:
            return math.inf
        stamp = self.latest["stamp"]
        stamp_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
        return max(0.0, (self.get_clock().now().nanoseconds - stamp_ns) / 1e9)

    def _motion_is_stable(self):
        if len(self.motion_history) < 4:
            return False, math.inf, math.inf
        reference = self.motion_history[0]
        translation_mm = max(
            np.linalg.norm(pose[:3, 3] - reference[:3, 3]) * 1000.0
            for pose in self.motion_history
        )
        rotation_deg = max(
            rotation_error_deg(reference[:3, :3], pose[:3, :3])
            for pose in self.motion_history
        )
        stable = (
            translation_mm <= self.max_capture_motion_mm
            and rotation_deg <= self.max_capture_motion_deg
        )
        return stable, float(translation_mm), float(rotation_deg)

    def _check_capture_ready(self):
        if self.latest is None or not self.latest.get("valid", False):
            reason = "no valid synchronized detection"
            if self.latest is not None:
                reason += f": {self.latest.get('reason', 'unknown')}"
                if self.latest.get("reason") == "board detected but synchronized robot TF unavailable":
                    reason += f" ({getattr(self, '_last_tf_error', 'no TF error recorded')})"
            return False, reason
        age = self._detection_age()
        if age > self.max_detection_age_s:
            return False, f"detection is stale ({age:.3f}s)"
        stable, translation_mm, rotation_deg = self._motion_is_stable()
        if not stable:
            return (
                False,
                f"robot/camera not stable ({translation_mm:.2f}mm, {rotation_deg:.2f}deg)",
            )
        return True, "ready"

    def _capture_callback(self, _request, response):
        ready, reason = self._check_capture_ready()
        if not ready:
            response.success = False
            response.message = reason
            return response

        if self.samples:
            previous = np.asarray(self.samples[-1]["base_T_gripper"])
            current = self.latest["base_T_gripper"]
            translation = float(np.linalg.norm(previous[:3, 3] - current[:3, 3]))
            rotation = rotation_error_deg(previous[:3, :3], current[:3, :3])
            if (
                translation < self.min_sample_translation_m
                and rotation < self.min_sample_rotation_deg
            ):
                response.success = False
                response.message = (
                    f"pose too similar to previous sample: {translation*1000:.1f}mm, "
                    f"{rotation:.1f}deg"
                )
                return response

        index = len(self.samples) + 1
        stamp = self.latest["stamp"]
        sample = {
            "index": index,
            "image_stamp": {"sec": int(stamp.sec), "nanosec": int(stamp.nanosec)},
            "base_frame": self.base_frame,
            "gripper_frame": self.gripper_frame,
            "camera_frame": self.camera_frame,
            "target_frame": "charuco_board",
            "base_T_gripper": self.latest["base_T_gripper"].tolist(),
            "camera_T_target": self.latest["camera_T_target"].tolist(),
            "corner_count": int(self.latest["corner_count"]),
            "reprojection_error_px": float(self.latest["reprojection_error_px"]),
        }
        self.samples.append(sample)
        self._write_json_atomic(self.session_dir / "samples.json", self.samples)
        stem = f"sample_{index:03d}"
        cv2.imwrite(str(self.session_dir / "captures" / f"{stem}_raw.png"), self.latest["raw_image"])
        cv2.imwrite(
            str(self.session_dir / "captures" / f"{stem}_debug.png"),
            self.latest["debug_image"],
        )
        response.success = True
        response.message = (
            f"captured sample {index}; corners={sample['corner_count']}, "
            f"reprojection={sample['reprojection_error_px']:.3f}px"
        )
        self.get_logger().info(response.message)
        return response

    def _solve_callback(self, _request, response):
        if len(self.samples) < self.minimum_samples:
            response.success = False
            response.message = f"need {self.minimum_samples} samples, currently {len(self.samples)}"
            return response
        diversity = motion_diversity(self.samples)
        if diversity["rotation_span_deg"] < 25.0:
            response.success = False
            response.message = (
                f"insufficient rotation diversity: {diversity['rotation_span_deg']:.1f}deg; "
                "collect tilted views around multiple axes"
            )
            return response
        try:
            results = solve_all_methods(self.samples)
            selected_name, selected = select_result(results, self.preferred_method)
        except Exception as error:
            response.success = False
            response.message = f"solve failed: {error}"
            return response

        metrics = selected["metrics"]
        passed = (
            metrics["translation_rms_mm"] <= self.max_solution_translation_rms_mm
            and metrics["rotation_rms_deg"] <= self.max_solution_rotation_rms_deg
        )
        gripper_t_camera = selected["gripper_T_camera"]
        quaternion = matrix_to_quaternion(gripper_t_camera[:3, :3])
        translation = gripper_t_camera[:3, 3]
        serializable_methods = {
            name: {
                "gripper_T_camera": value["gripper_T_camera"].tolist(),
                "metrics": value["metrics"],
            }
            for name, value in results.items()
        }
        result_data = {
            "mode": "eye_in_hand",
            "sample_count": len(self.samples),
            "preferred_method": self.preferred_method,
            "selected_method": selected_name,
            "passed_training_consistency_thresholds": bool(passed),
            "frames": {
                "base": self.base_frame,
                "gripper": self.gripper_frame,
                "camera": self.camera_frame,
                "target": "charuco_board",
            },
            "gripper_T_camera": gripper_t_camera.tolist(),
            "translation_xyz_m": [float(value) for value in translation],
            "quaternion_xyzw": [float(value) for value in quaternion],
            "base_T_target_reference": selected["base_T_target_reference"].tolist(),
            "metrics": metrics,
            "motion_diversity": diversity,
            "all_methods": serializable_methods,
            "publish_result_tf": self.publish_result_tf,
        }
        result_path = self.session_dir / "handeye_result.yaml"
        result_path.write_text(
            yaml.safe_dump(result_data, sort_keys=False, allow_unicode=True),
            encoding="utf-8",
        )
        self.selected_solution = selected

        if passed and self.publish_result_tf:
            self._broadcast_transform(gripper_t_camera)

        response.success = bool(passed)
        response.message = (
            f"{selected_name}: translation RMS={metrics['translation_rms_mm']:.2f}mm, "
            f"rotation RMS={metrics['rotation_rms_deg']:.2f}deg, passed={passed}; "
            f"saved {result_path}"
        )
        self.get_logger().info(response.message)
        return response

    def _validate_callback(self, _request, response):
        if self.selected_solution is None:
            response.success = False
            response.message = "solve first; no selected calibration in memory"
            return response
        ready, reason = self._check_capture_ready()
        if not ready:
            response.success = False
            response.message = reason
            return response
        current_target = (
            self.latest["base_T_gripper"]
            @ self.selected_solution["gripper_T_camera"]
            @ self.latest["camera_T_target"]
        )
        reference = self.selected_solution["base_T_target_reference"]
        translation_mm = float(
            np.linalg.norm(current_target[:3, 3] - reference[:3, 3]) * 1000.0
        )
        rotation_deg = rotation_error_deg(reference[:3, :3], current_target[:3, :3])
        record = {
            "index": len(self.validations) + 1,
            "translation_error_mm": translation_mm,
            "rotation_error_deg": rotation_deg,
            "base_T_target": current_target.tolist(),
        }
        self.validations.append(record)
        self._write_json_atomic(self.session_dir / "validation.json", self.validations)
        response.success = (
            translation_mm <= self.max_solution_translation_rms_mm
            and rotation_deg <= self.max_solution_rotation_rms_deg
        )
        response.message = (
            f"validation {record['index']}: {translation_mm:.2f}mm, "
            f"{rotation_deg:.2f}deg, passed={response.success}"
        )
        return response

    def _status_callback(self, _request, response):
        ready, reason = self._check_capture_ready()
        diversity = motion_diversity(self.samples)
        response.success = ready
        response.message = (
            f"ready={ready}; reason={reason}; samples={len(self.samples)}/"
            f"{self.minimum_samples}; translation_span={diversity['translation_span_mm']:.1f}mm; "
            f"rotation_span={diversity['rotation_span_deg']:.1f}deg; session={self.session_dir}"
        )
        return response

    def _reset_callback(self, _request, response):
        samples_path = self.session_dir / "samples.json"
        if samples_path.exists():
            backup = self.session_dir / (
                "samples_before_reset_" + datetime.now().strftime("%Y%m%d_%H%M%S") + ".json"
            )
            shutil.copy2(samples_path, backup)
        self.samples = []
        self.validations = []
        self.selected_solution = None
        self._write_json_atomic(samples_path, self.samples)
        response.success = True
        response.message = "samples reset; previous samples.json was backed up"
        return response

    def _broadcast_transform(self, transform: np.ndarray):
        message = TransformStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.gripper_frame
        message.child_frame_id = self.camera_frame
        message.transform.translation.x = float(transform[0, 3])
        message.transform.translation.y = float(transform[1, 3])
        message.transform.translation.z = float(transform[2, 3])
        quaternion = matrix_to_quaternion(transform[:3, :3])
        message.transform.rotation.x = float(quaternion[0])
        message.transform.rotation.y = float(quaternion[1])
        message.transform.rotation.z = float(quaternion[2])
        message.transform.rotation.w = float(quaternion[3])
        self.static_broadcaster.sendTransform(message)

    def _load_existing_samples(self):
        path = self.session_dir / "samples.json"
        if path.exists():
            try:
                self.samples = json.loads(path.read_text(encoding="utf-8"))
            except Exception as error:
                self.get_logger().warning(f"Could not load existing samples: {error}")

    @staticmethod
    def _write_json_atomic(path: Path, data):
        temporary = path.with_suffix(path.suffix + ".tmp")
        temporary.write_text(
            json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        os.replace(temporary, path)


def main(args=None):
    rclpy.init(args=args)
    node = HandEyeNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
