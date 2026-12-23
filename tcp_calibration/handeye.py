"""Eye-in-Hand ChArUco 5x7 calibration solver (base_link -> link6 -> cam).

Uses OpenCV CharucoBoard (5x7, 20mm squares, 15mm markers, DICT_5X5_1000),
joint camera intrinsics calibration (or user-supplied K/dist), solvePnP,
multi-method cv2.calibrateHandEye, fixed-board consistency check, and
end-to-end comparison against a TCP-touched board point (e.g. marker id=8).
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

from kinematics import (
    make_transform,
    pose_dict_from_matrix,
    rotation_angle_deg,
)

try:
    import cv2  # type: ignore

    HAS_CV2 = True
except Exception:
    cv2 = None
    HAS_CV2 = False


BOARD_SQUARES_X = 5
BOARD_SQUARES_Y = 7
SQUARE_LENGTH_M = 0.020
MARKER_LENGTH_M = 0.015
# Geometric center of marker id=8 (center square col=2, row=3 of 5x7 board)
MARKER_ID8_CENTER_BOARD_M = np.array([2.5 * SQUARE_LENGTH_M, 3.5 * SQUARE_LENGTH_M, 0.0], dtype=np.float64)


def _build_board():
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)
    board = cv2.aruco.CharucoBoard(
        (BOARD_SQUARES_X, BOARD_SQUARES_Y), SQUARE_LENGTH_M, MARKER_LENGTH_M, aruco_dict
    )
    detector = cv2.aruco.CharucoDetector(board) if hasattr(cv2.aruco, "CharucoDetector") else None
    params = cv2.aruco.DetectorParameters()
    return aruco_dict, board, detector, params


def detect_charuco_in_frame(frame_bgr: np.ndarray) -> Dict[str, Any]:
    """Detect ChArUco 5x7 corners on a raw BGR frame."""
    if not HAS_CV2:
        raise RuntimeError("OpenCV (cv2) 不可用")
    aruco_dict, board, detector, params = _build_board()
    gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
    h, w = gray.shape[:2]

    if detector is not None:
        c_corners, c_ids, m_corners, m_ids = detector.detectBoard(gray)
    else:
        m_corners, m_ids, _ = cv2.aruco.detectMarkers(gray, aruco_dict, parameters=params)
        c_corners, c_ids = None, None
        if m_ids is not None and len(m_ids) > 0:
            _, c_corners, c_ids = cv2.aruco.interpolateCornersCharuco(m_corners, m_ids, gray, board)

    n_markers = int(len(m_ids)) if (m_ids is not None) else 0
    n_corners = int(len(c_ids)) if (c_ids is not None) else 0
    if n_corners == 0 or c_corners is None or c_ids is None:
        return {
            "ok": False,
            "marker_count": n_markers,
            "corner_count": 0,
            "image_size": [w, h],
            "corners_px": [],
            "ids": [],
        }

    corners_2d = np.asarray(c_corners, dtype=np.float64).reshape(-1, 2)
    ids_1d = np.asarray(c_ids, dtype=np.int32).reshape(-1)
    return {
        "ok": True,
        "marker_count": n_markers,
        "corner_count": n_corners,
        "image_size": [w, h],
        "corners_px": [[round(float(x), 3), round(float(y), 3)] for x, y in corners_2d],
        "ids": [int(i) for i in ids_1d],
    }


def _mean_rotation(rotations: List[np.ndarray]) -> np.ndarray:
    """Compute chordal L2 mean rotation via SVD projection onto SO(3)."""
    M = np.zeros((3, 3), dtype=np.float64)
    for R in rotations:
        M += R
    U, _, Vt = np.linalg.svd(M)
    R_mean = U @ Vt
    if np.linalg.det(R_mean) < 0:
        U[:, -1] *= -1
        R_mean = U @ Vt
    return R_mean


def _charuco_board_corners_3d() -> np.ndarray:
    """Return all 24 inner ChArUco corner 3D coordinates (meters) matching OpenCV ID order."""
    if HAS_CV2:
        _, board, _, _ = _build_board()
        if hasattr(board, "getChessboardCorners"):
            return np.asarray(board.getChessboardCorners(), dtype=np.float64).reshape(-1, 3)
    # Fallback matching OpenCV row-major inner corners
    pts = []
    for r in range(1, BOARD_SQUARES_Y):
        for c in range(1, BOARD_SQUARES_X):
            pts.append([c * SQUARE_LENGTH_M, r * SQUARE_LENGTH_M, 0.0])
    return np.asarray(pts, dtype=np.float64)


def solve_eye_in_hand(
    samples: List[Dict[str, Any]],
    preferred_method: str = "PARK",
    camera_matrix_override: Optional[List[List[float]]] = None,
    dist_coeffs_override: Optional[List[float]] = None,
    tcp_offset_m: Optional[Sequence[float]] = None,
    touched_id8_world_m: Optional[Sequence[float]] = None,
) -> Dict[str, Any]:
    """Solve Eye-in-Hand T_{link6}^{camera_color_optical_frame} from ChArUco samples.

    Each enabled sample must contain:
      - id, label
      - base_T_link6 (4x4 list)
      - corners_px (Nx2), ids (N), image_size ([w, h])
    """
    if not HAS_CV2:
        return {"ok": False, "error": "OpenCV (cv2) 不可用"}

    enabled = [s for s in samples if s.get("enabled", True)]
    if len(enabled) < 6:
        return {
            "ok": False,
            "error": f"至少需要 6 组有效手眼样本（强烈建议 15~20 组），当前仅 {len(enabled)} 组",
            "enabled_count": len(enabled),
            "total_count": len(samples),
        }

    all_board_pts = _charuco_board_corners_3d()
    obj_pts_list: List[np.ndarray] = []
    img_pts_list: List[np.ndarray] = []
    img_size: Optional[Tuple[int, int]] = None

    for s in enabled:
        ids = np.asarray(s["ids"], dtype=np.int32).reshape(-1)
        cpx = np.asarray(s["corners_px"], dtype=np.float32).reshape(-1, 1, 2)
        if len(ids) < 6:
            return {"ok": False, "error": f"样本 {s.get('label', s.get('id'))} 角点数不足 (<6)"}
        obj = all_board_pts[ids].astype(np.float32)
        obj_pts_list.append(obj)
        img_pts_list.append(cpx)
        if img_size is None:
            w, h = s.get("image_size", [640, 480])
            img_size = (int(w), int(h))

    assert img_size is not None

    # Step 1: Camera intrinsics
    if camera_matrix_override is not None:
        K = np.asarray(camera_matrix_override, dtype=np.float64).reshape(3, 3)
        dist = (
            np.asarray(dist_coeffs_override, dtype=np.float64).reshape(-1, 1)
            if dist_coeffs_override is not None
            else np.zeros((5, 1), dtype=np.float64)
        )
        intrinsics_rms_px = None
        intrinsics_source = "override"
    else:
        rms_cal, K, dist, _, _ = cv2.calibrateCamera(
            obj_pts_list, img_pts_list, img_size, None, None
        )
        intrinsics_rms_px = float(rms_cal)
        intrinsics_source = "charuco_auto"

    # Step 2: Per-sample solvePnP -> T_cam_board
    R_g2b_list: List[np.ndarray] = []
    t_g2b_list: List[np.ndarray] = []
    R_t2c_list: List[np.ndarray] = []
    t_t2c_list: List[np.ndarray] = []
    T_g2b_list: List[np.ndarray] = []
    T_t2c_list: List[np.ndarray] = []
    reproj_list: List[float] = []

    for s, obj, img in zip(enabled, obj_pts_list, img_pts_list):
        ok_pnp, rvec, tvec = cv2.solvePnP(
            obj.astype(np.float64),
            img.astype(np.float64),
            K,
            dist,
            flags=cv2.SOLVEPNP_ITERATIVE,
        )
        if not ok_pnp:
            return {"ok": False, "error": f"样本 {s.get('label', s.get('id'))} solvePnP 失败"}
        proj, _ = cv2.projectPoints(obj.astype(np.float64), rvec, tvec, K, dist)
        err_px = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img.reshape(-1, 2)) ** 2, axis=1))))
        reproj_list.append(err_px)

        R_tc, _ = cv2.Rodrigues(rvec)
        t_tc = tvec.reshape(3)
        T_tc = make_transform(R_tc, t_tc)

        T_gb = np.asarray(s["base_T_link6"], dtype=np.float64).reshape(4, 4)
        R_gb = T_gb[:3, :3]
        t_gb = T_gb[:3, 3]

        T_g2b_list.append(T_gb)
        T_t2c_list.append(T_tc)
        R_g2b_list.append(R_gb)
        t_g2b_list.append(t_gb.reshape(3, 1))
        R_t2c_list.append(R_tc)
        t_t2c_list.append(t_tc.reshape(3, 1))

    # Orientation spread across robot poses
    max_pair_deg = 0.0
    for i in range(len(R_g2b_list)):
        for j in range(i + 1, len(R_g2b_list)):
            ang = rotation_angle_deg(R_g2b_list[i], R_g2b_list[j])
            if ang > max_pair_deg:
                max_pair_deg = ang

    # Step 3: Solve Eye-in-Hand across all 5 OpenCV methods
    method_map = {
        "PARK": cv2.CALIB_HAND_EYE_PARK,
        "TSAI": cv2.CALIB_HAND_EYE_TSAI,
        "HORAUD": cv2.CALIB_HAND_EYE_HORAUD,
        "ANDREFF": cv2.CALIB_HAND_EYE_ANDREFF,
        "DANIILIDIS": cv2.CALIB_HAND_EYE_DANIILIDIS,
    }
    preferred = preferred_method.upper() if preferred_method.upper() in method_map else "PARK"

    methods_summary: Dict[str, Any] = {}
    selected_T_6_cam: Optional[np.ndarray] = None
    selected_per_sample: List[Dict[str, Any]] = []
    selected_mean_T_base_board: Optional[np.ndarray] = None

    for name, flag in method_map.items():
        try:
            R_c2g, t_c2g = cv2.calibrateHandEye(
                R_g2b_list, t_g2b_list, R_t2c_list, t_t2c_list, method=flag
            )
            T_6_c = make_transform(R_c2g, t_c2g.reshape(3))

            # Evaluate fixed-board consistency: T_base_board_i = T_base_6_i @ T_6_c @ T_c_board_i
            board_Ts = [T_gb @ T_6_c @ T_tc for T_gb, T_tc in zip(T_g2b_list, T_t2c_list)]
            board_ts = np.array([T[:3, 3] for T in board_Ts], dtype=np.float64)
            mean_t = np.mean(board_ts, axis=0)
            mean_R = _mean_rotation([T[:3, :3] for T in board_Ts])
            mean_T = make_transform(mean_R, mean_t)

            t_errs_mm = [float(np.linalg.norm(T[:3, 3] - mean_t) * 1000.0) for T in board_Ts]
            r_errs_deg = [float(rotation_angle_deg(T[:3, :3], mean_R)) for T in board_Ts]
            t_rms = float(np.sqrt(np.mean(np.square(t_errs_mm))))
            t_max = float(np.max(t_errs_mm))
            r_rms = float(np.sqrt(np.mean(np.square(r_errs_deg))))
            r_max = float(np.max(r_errs_deg))

            methods_summary[name] = {
                "ok": True,
                "board_trans_rms_mm": round(t_rms, 3),
                "board_trans_max_mm": round(t_max, 3),
                "board_rot_rms_deg": round(r_rms, 3),
                "board_rot_max_deg": round(r_max, 3),
                "T_link6_cam": pose_dict_from_matrix(T_6_c),
            }

            if name == preferred:
                selected_T_6_cam = T_6_c
                selected_mean_T_base_board = mean_T
                median_t = float(np.median(t_errs_mm))
                out_th = max(6.0, median_t * 2.5)
                selected_per_sample = []
                for idx, (s, te, re_deg, rp) in enumerate(zip(enabled, t_errs_mm, r_errs_deg, reproj_list)):
                    selected_per_sample.append(
                        {
                            "id": s.get("id", idx + 1),
                            "label": s.get("label", f"HE{idx + 1}"),
                            "corner_count": len(s["ids"]),
                            "reproj_px": round(rp, 3),
                            "board_trans_err_mm": round(te, 3),
                            "board_rot_err_deg": round(re_deg, 3),
                            "is_outlier": bool(len(enabled) >= 8 and te > out_th),
                        }
                    )
        except Exception as exc:
            methods_summary[name] = {"ok": False, "error": str(exc)}

    if selected_T_6_cam is None or selected_mean_T_base_board is None:
        return {"ok": False, "error": f"首选方法 {preferred} 求解失败", "methods": methods_summary}

    p6c = pose_dict_from_matrix(selected_T_6_cam)
    x, y, z = p6c["xyz_m"]
    qx, qy, qz, qw = p6c["quat_xyzw"]
    r_rad, p_rad, y_rad = p6c["rpy_rad"]
    tf_cmd = (
        f"ros2 run tf2_ros static_transform_publisher "
        f"--x {x:.6f} --y {y:.6f} --z {z:.6f} "
        f"--qx {qx:.6f} --qy {qy:.6f} --qz {qz:.6f} --qw {qw:.6f} "
        f"--frame-id link6 --child-frame-id camera_color_optical_frame"
    )
    urdf_xml = (
        f'<joint name="camera_mount_joint" type="fixed">\n'
        f'  <origin xyz="{x:.6f} {y:.6f} {z:.6f}" rpy="{r_rad:.6f} {p_rad:.6f} {y_rad:.6f}"/>\n'
        f'  <parent link="link6"/>\n'
        f'  <child link="camera_color_optical_frame"/>\n'
        f'</joint>'
    )

    # Optional: T_new_tcp_cam
    tcp_cam_pose = None
    if tcp_offset_m is not None and len(tcp_offset_m) == 3:
        T_6_tcp = make_transform(np.eye(3), tcp_offset_m)
        tcp_cam_pose = pose_dict_from_matrix(np.linalg.inv(T_6_tcp) @ selected_T_6_cam)

    # Optional: End-to-end validation against TCP-touched id=8 world position
    vision_id8_base = (
        selected_mean_T_base_board @ np.array([MARKER_ID8_CENTER_BOARD_M[0], MARKER_ID8_CENTER_BOARD_M[1], 0.0, 1.0])
    )[:3]
    e2e_check = {
        "vision_id8_base_mm": [round(float(v * 1000.0), 3) for v in vision_id8_base],
        "touched_id8_base_mm": None,
        "error_xyz_mm": None,
        "error_3d_mm": None,
    }
    if touched_id8_world_m is not None and len(touched_id8_world_m) == 3:
        touched = np.asarray(touched_id8_world_m, dtype=np.float64)
        diff = (vision_id8_base - touched) * 1000.0
        e2e_check["touched_id8_base_mm"] = [round(float(v * 1000.0), 3) for v in touched]
        e2e_check["error_xyz_mm"] = [round(float(v), 3) for v in diff]
        e2e_check["error_3d_mm"] = round(float(np.linalg.norm(diff)), 3)

    sel_sum = methods_summary[preferred]
    warnings: List[str] = []
    if len(enabled) < 12:
        warnings.append(f"当前有效样本仅 {len(enabled)} 组，建议采集 15~20 组多轴大角度姿态以压低手眼误差。")
    if max_pair_deg < 35.0:
        warnings.append(f"最大姿态夹角仅 {max_pair_deg:.1f}°，请增加绕 X/Y/Z 不同轴的显著旋转（≥ 40°）。")
    if sel_sum["board_trans_rms_mm"] > 8.0:
        warnings.append(f"固定标定板位置一致性 RMS={sel_sum['board_trans_rms_mm']:.2f} mm 偏大，请剔除红标离群点或补采清晰样本。")
    if intrinsics_rms_px is not None and intrinsics_rms_px > 1.5:
        warnings.append(f"自标定相机内参重投影误差 {intrinsics_rms_px:.2f} px 偏高，请检查是否有模糊/反光样本。")

    quality = (
        "excellent"
        if (sel_sum["board_trans_rms_mm"] <= 3.5 and sel_sum["board_rot_rms_deg"] <= 1.2 and len(enabled) >= 12)
        else "good"
        if (sel_sum["board_trans_rms_mm"] <= 7.0 and sel_sum["board_rot_rms_deg"] <= 2.5 and len(enabled) >= 8)
        else "warn"
    )

    return {
        "ok": True,
        "method": preferred,
        "enabled_count": len(enabled),
        "total_count": len(samples),
        "max_pair_angle_deg": round(max_pair_deg, 2),
        "quality": quality,
        "warnings": warnings,
        "intrinsics": {
            "source": intrinsics_source,
            "image_size": list(img_size),
            "rms_px": round(intrinsics_rms_px, 4) if intrinsics_rms_px is not None else None,
            "fx": round(float(K[0, 0]), 3),
            "fy": round(float(K[1, 1]), 3),
            "cx": round(float(K[0, 2]), 3),
            "cy": round(float(K[1, 2]), 3),
            "camera_matrix": [[round(float(v), 5) for v in row] for row in K],
            "dist_coeffs": [round(float(v), 6) for v in dist.reshape(-1)],
        },
        "board_trans_rms_mm": sel_sum["board_trans_rms_mm"],
        "board_trans_max_mm": sel_sum["board_trans_max_mm"],
        "board_rot_rms_deg": sel_sum["board_rot_rms_deg"],
        "board_rot_max_deg": sel_sum["board_rot_max_deg"],
        "mean_reproj_px": round(float(np.mean(reproj_list)), 3),
        "T_link6_cam": p6c,
        "T_new_tcp_cam": tcp_cam_pose,
        "mean_T_base_board": pose_dict_from_matrix(selected_mean_T_base_board),
        "tf_cmd": tf_cmd,
        "urdf_xml": urdf_xml,
        "e2e_id8_check": e2e_check,
        "methods": methods_summary,
        "per_sample": selected_per_sample,
    }
