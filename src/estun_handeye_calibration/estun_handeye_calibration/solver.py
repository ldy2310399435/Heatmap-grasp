"""Pure transform and OpenCV hand-eye solving utilities.

Conventions use ``parent_T_child``: a matrix transforms coordinates expressed
in ``child`` into ``parent``.  For the eye-in-hand problem:

    base_T_target = base_T_gripper @ gripper_T_camera @ camera_T_target
"""

from __future__ import annotations

import math
from typing import Dict, Iterable, List, Tuple

import cv2
import numpy as np


def make_transform(rotation: np.ndarray, translation: np.ndarray) -> np.ndarray:
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
    transform[:3, 3] = np.asarray(translation, dtype=np.float64).reshape(3)
    return transform


def invert_transform(transform: np.ndarray) -> np.ndarray:
    transform = np.asarray(transform, dtype=np.float64).reshape(4, 4)
    result = np.eye(4, dtype=np.float64)
    result[:3, :3] = transform[:3, :3].T
    result[:3, 3] = -result[:3, :3] @ transform[:3, 3]
    return result


def quaternion_to_matrix(quaternion: Iterable[float]) -> np.ndarray:
    x, y, z, w = np.asarray(list(quaternion), dtype=np.float64)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-12:
        raise ValueError("Quaternion norm is zero")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def matrix_to_quaternion(rotation: np.ndarray) -> np.ndarray:
    matrix = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
    trace = float(np.trace(matrix))
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (matrix[2, 1] - matrix[1, 2]) / s
        y = (matrix[0, 2] - matrix[2, 0]) / s
        z = (matrix[1, 0] - matrix[0, 1]) / s
    else:
        diagonal = np.diag(matrix)
        index = int(np.argmax(diagonal))
        if index == 0:
            s = math.sqrt(max(0.0, 1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2])) * 2.0
            x = 0.25 * s
            y = (matrix[0, 1] + matrix[1, 0]) / s
            z = (matrix[0, 2] + matrix[2, 0]) / s
            w = (matrix[2, 1] - matrix[1, 2]) / s
        elif index == 1:
            s = math.sqrt(max(0.0, 1.0 + matrix[1, 1] - matrix[0, 0] - matrix[2, 2])) * 2.0
            x = (matrix[0, 1] + matrix[1, 0]) / s
            y = 0.25 * s
            z = (matrix[1, 2] + matrix[2, 1]) / s
            w = (matrix[0, 2] - matrix[2, 0]) / s
        else:
            s = math.sqrt(max(0.0, 1.0 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1])) * 2.0
            x = (matrix[0, 2] + matrix[2, 0]) / s
            y = (matrix[1, 2] + matrix[2, 1]) / s
            z = 0.25 * s
            w = (matrix[1, 0] - matrix[0, 1]) / s
    quaternion = np.array([x, y, z, w], dtype=np.float64)
    return quaternion / np.linalg.norm(quaternion)


def rotation_error_deg(first: np.ndarray, second: np.ndarray) -> float:
    relative = np.asarray(first).reshape(3, 3).T @ np.asarray(second).reshape(3, 3)
    cosine = np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0)
    return math.degrees(math.acos(float(cosine)))


def average_rotation(rotations: Iterable[np.ndarray]) -> np.ndarray:
    accumulator = np.sum([np.asarray(r).reshape(3, 3) for r in rotations], axis=0)
    u_matrix, _, v_transpose = np.linalg.svd(accumulator)
    correction = np.eye(3)
    correction[2, 2] = np.linalg.det(u_matrix @ v_transpose)
    return u_matrix @ correction @ v_transpose


def target_consistency(
    samples: List[dict], gripper_t_camera: np.ndarray
) -> Tuple[dict, np.ndarray]:
    base_t_targets = []
    for sample in samples:
        base_t_gripper = np.asarray(sample["base_T_gripper"], dtype=np.float64)
        camera_t_target = np.asarray(sample["camera_T_target"], dtype=np.float64)
        base_t_targets.append(base_t_gripper @ gripper_t_camera @ camera_t_target)

    translations = np.stack([pose[:3, 3] for pose in base_t_targets])
    mean_translation = np.mean(translations, axis=0)
    mean_rotation = average_rotation([pose[:3, :3] for pose in base_t_targets])
    reference = make_transform(mean_rotation, mean_translation)

    translation_errors_mm = np.linalg.norm(translations - mean_translation, axis=1) * 1000.0
    rotation_errors_deg = np.array(
        [rotation_error_deg(mean_rotation, pose[:3, :3]) for pose in base_t_targets]
    )
    metrics = {
        "translation_rms_mm": float(np.sqrt(np.mean(translation_errors_mm**2))),
        "translation_max_mm": float(np.max(translation_errors_mm)),
        "rotation_rms_deg": float(np.sqrt(np.mean(rotation_errors_deg**2))),
        "rotation_max_deg": float(np.max(rotation_errors_deg)),
    }
    return metrics, reference


def motion_diversity(samples: List[dict]) -> dict:
    if len(samples) < 2:
        return {"translation_span_mm": 0.0, "rotation_span_deg": 0.0}
    poses = [np.asarray(sample["base_T_gripper"], dtype=np.float64) for sample in samples]
    max_translation = 0.0
    max_rotation = 0.0
    for index, first in enumerate(poses):
        for second in poses[index + 1 :]:
            max_translation = max(
                max_translation,
                float(np.linalg.norm(first[:3, 3] - second[:3, 3]) * 1000.0),
            )
            max_rotation = max(
                max_rotation, rotation_error_deg(first[:3, :3], second[:3, :3])
            )
    return {
        "translation_span_mm": max_translation,
        "rotation_span_deg": max_rotation,
    }


def available_methods() -> Dict[str, int]:
    names = ["TSAI", "PARK", "HORAUD", "ANDREFF", "DANIILIDIS"]
    methods = {}
    for name in names:
        constant = getattr(cv2, "CALIB_HAND_EYE_" + name, None)
        if constant is not None:
            methods[name] = constant
    return methods


def solve_all_methods(samples: List[dict]) -> Dict[str, dict]:
    if len(samples) < 3:
        raise ValueError("OpenCV hand-eye calibration requires at least 3 poses")

    rotations_gripper_to_base = []
    translations_gripper_to_base = []
    rotations_target_to_camera = []
    translations_target_to_camera = []
    for sample in samples:
        base_t_gripper = np.asarray(sample["base_T_gripper"], dtype=np.float64)
        camera_t_target = np.asarray(sample["camera_T_target"], dtype=np.float64)
        rotations_gripper_to_base.append(base_t_gripper[:3, :3])
        translations_gripper_to_base.append(base_t_gripper[:3, 3].reshape(3, 1))
        rotations_target_to_camera.append(camera_t_target[:3, :3])
        translations_target_to_camera.append(camera_t_target[:3, 3].reshape(3, 1))

    results = {}
    for method_name, method_value in available_methods().items():
        try:
            rotation, translation = cv2.calibrateHandEye(
                rotations_gripper_to_base,
                translations_gripper_to_base,
                rotations_target_to_camera,
                translations_target_to_camera,
                method=method_value,
            )
            gripper_t_camera = make_transform(rotation, translation)
            if not np.all(np.isfinite(gripper_t_camera)):
                continue
            metrics, base_t_target_reference = target_consistency(samples, gripper_t_camera)
            results[method_name] = {
                "gripper_T_camera": gripper_t_camera,
                "base_T_target_reference": base_t_target_reference,
                "metrics": metrics,
            }
        except cv2.error:
            continue
    if not results:
        raise RuntimeError("All OpenCV hand-eye methods failed; collect more diverse poses")
    return results


def select_result(results: Dict[str, dict], preferred_method: str) -> Tuple[str, dict]:
    preferred_method = preferred_method.upper()
    if preferred_method in results:
        return preferred_method, results[preferred_method]
    best_name = min(
        results,
        key=lambda name: results[name]["metrics"]["translation_rms_mm"]
        + 2.0 * results[name]["metrics"]["rotation_rms_deg"],
    )
    return best_name, results[best_name]
