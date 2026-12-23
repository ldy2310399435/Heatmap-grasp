import math

import numpy as np

from estun_handeye_calibration.solver import (
    make_transform,
    matrix_to_quaternion,
    quaternion_to_matrix,
    rotation_error_deg,
    select_result,
    solve_all_methods,
)


def rotation_xyz(rx, ry, rz):
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    rx_matrix = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]], dtype=float)
    ry_matrix = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]], dtype=float)
    rz_matrix = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]], dtype=float)
    return rz_matrix @ ry_matrix @ rx_matrix


def invert(transform):
    result = np.eye(4)
    result[:3, :3] = transform[:3, :3].T
    result[:3, 3] = -result[:3, :3] @ transform[:3, 3]
    return result


def test_quaternion_round_trip():
    rotation = rotation_xyz(0.3, -0.5, 1.0)
    quaternion = matrix_to_quaternion(rotation)
    recovered = quaternion_to_matrix(quaternion)
    assert rotation_error_deg(rotation, recovered) < 1e-6


def test_eye_in_hand_solver_recovers_known_transform():
    gripper_t_camera = make_transform(
        rotation_xyz(0.12, -0.18, 0.07), [0.035, -0.022, 0.105]
    )
    base_t_target = make_transform(rotation_xyz(0.05, 0.02, -0.1), [0.52, 0.08, 0.16])
    pose_values = [
        (-0.35, -0.20, -0.45, 0.32, -0.18, 0.52),
        (-0.20, 0.15, -0.15, 0.36, -0.12, 0.48),
        (0.10, -0.30, 0.20, 0.40, -0.05, 0.45),
        (0.25, 0.10, 0.45, 0.35, 0.02, 0.50),
        (0.40, -0.10, -0.25, 0.30, 0.08, 0.55),
        (-0.15, 0.35, 0.30, 0.42, 0.12, 0.46),
        (0.30, 0.25, -0.40, 0.38, 0.17, 0.51),
        (-0.40, 0.20, 0.10, 0.29, 0.05, 0.47),
        (0.05, -0.40, 0.50, 0.33, -0.02, 0.57),
        (0.45, 0.05, 0.15, 0.44, 0.03, 0.49),
        (-0.30, -0.35, 0.35, 0.37, 0.10, 0.54),
        (0.20, 0.40, -0.05, 0.41, -0.15, 0.53),
    ]
    samples = []
    for rx, ry, rz, x, y, z in pose_values:
        base_t_gripper = make_transform(rotation_xyz(rx, ry, rz), [x, y, z])
        camera_t_target = invert(gripper_t_camera) @ invert(base_t_gripper) @ base_t_target
        samples.append(
            {
                "base_T_gripper": base_t_gripper.tolist(),
                "camera_T_target": camera_t_target.tolist(),
            }
        )

    results = solve_all_methods(samples)
    method, selected = select_result(results, "PARK")
    assert method == "PARK"
    estimate = selected["gripper_T_camera"]
    assert np.linalg.norm(estimate[:3, 3] - gripper_t_camera[:3, 3]) < 1e-6
    assert rotation_error_deg(estimate[:3, :3], gripper_t_camera[:3, :3]) < 1e-5
    assert selected["metrics"]["translation_rms_mm"] < 1e-5
    assert selected["metrics"]["rotation_rms_deg"] < 1e-5
