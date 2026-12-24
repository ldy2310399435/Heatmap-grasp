"""Core geometry, table-plane removal, Z-EFG-C50 adaptation, and grasp stabilization.

Pure NumPy module (no ROS/CUDA dependencies) so it can be unit-tested anywhere
and shared identically by perception and execution nodes.
"""

from __future__ import annotations

import collections
import math
import sys
from pathlib import Path
from typing import Any, Deque, Dict, List, Optional, Sequence, Tuple

import numpy as np

# Reuse exact SE(3) & URDF FK utilities from tcp_calibration/kinematics.py
_TCP_CAL_DIR = Path(__file__).resolve().parent.parent / "tcp_calibration"
if str(_TCP_CAL_DIR) not in sys.path:
    sys.path.insert(0, str(_TCP_CAL_DIR))

from kinematics import (  # noqa: E402
    RobotModel,
    make_transform,
    pose_dict_from_matrix,
    rot_from_quat_xyzw,
    rot_from_rpy_rad,
    rotation_angle_deg,
)

# Right-handed rotation mapping MoveIt/ESTUN TCP frame (+Z approach, +Y closing, -X normal)
# into GraspNet frame (+X approach, +Y closing, +Z normal).
# Verified against real Z-EFG-C50 + D435i mounting: the two parallel fingers open/close
# along the D435i long axis (camera +X), which aligns with link6 +Y (hand-eye yaw ~+94 deg):
#   R_grasp_tcp @ [0, 0, 1]^T = [1, 0, 0]^T   (TCP +Z -> GraspNet +X approach)
#   R_grasp_tcp @ [0, 1, 0]^T = [0, 1, 0]^T   (TCP +Y -> GraspNet +Y closing)
#   R_grasp_tcp @ [-1, 0, 0]^T = [0, 0, 1]^T  (TCP -X -> GraspNet +Z normal)
R_GRASPNET_TO_TCP = np.array(
    [
        [0.0, 0.0, 1.0],
        [0.0, 1.0, 0.0],
        [-1.0, 0.0, 0.0],
    ],
    dtype=np.float64,
)


def load_simple_yaml(path: Path) -> Dict[str, Any]:
    """Load YAML via PyYAML if installed, else raise clear error."""
    import yaml  # type: ignore

    return yaml.safe_load(Path(path).read_text(encoding="utf-8"))


def calibration_transforms(cfg: Dict[str, Any]) -> Tuple[np.ndarray, np.ndarray]:
    """Return (T_link6_tcp, T_link6_cam) from pipeline config."""
    cal = cfg["calibration"]
    tcp_cfg = cal["tcp_link6_to_link_e"]
    T_6_tcp = make_transform(
        rot_from_rpy_rad(*tcp_cfg.get("rpy_rad", [0.0, 0.0, 0.0])),
        tcp_cfg["xyz_m"],
    )
    he_cfg = cal["handeye_link6_to_camera"]
    T_6_cam = make_transform(
        rot_from_quat_xyzw(he_cfg["quat_xyzw"]),
        he_cfg["xyz_m"],
    )
    return T_6_tcp, T_6_cam


def build_and_filter_pointcloud(
    color_rgb: np.ndarray,
    depth_img: np.ndarray,
    intrinsics: Tuple[float, float, float, float],
    T_base_cam: np.ndarray,
    cfg: Dict[str, Any],
    yolo_mask: Optional[np.ndarray] = None,
    depth_min_m: float = 0.15,
    depth_max_m: float = 1.20,
) -> Tuple[np.ndarray, np.ndarray, Dict[str, Any]]:
    """Back-project RGB-D, remove table plane & out-of-workspace points, apply optional YOLO mask.

    Returns:
      (xyz_cam_filtered [N,3] float32, rgb_filtered [N,3] uint8, stats dict)
    """
    fx, fy, cx, cy = intrinsics
    h, w = depth_img.shape[:2]
    if depth_img.dtype == np.uint16:
        z = depth_img.astype(np.float32) * 0.001
    else:
        z = depth_img.astype(np.float32)

    valid = np.isfinite(z) & (z >= depth_min_m) & (z <= depth_max_m)
    if yolo_mask is not None:
        m = yolo_mask
        if m.shape[:2] != (h, w):
            raise ValueError(f"YOLO mask shape {m.shape[:2]} != depth shape {(h, w)}")
        valid &= m > 0

    rows, cols = np.nonzero(valid)
    raw_count = int(len(rows))
    if raw_count == 0:
        return (
            np.zeros((0, 3), dtype=np.float32),
            np.zeros((0, 3), dtype=np.uint8),
            {"raw_points": 0, "after_table_crop": 0, "removed_table_or_oob": 0},
        )

    zv = z[rows, cols]
    xv = (cols.astype(np.float32) - fx * 0.0 - float(cx)) * zv / float(fx)
    yv = (rows.astype(np.float32) - float(cy)) * zv / float(fy)
    xyz_cam = np.stack((xv, yv, zv), axis=1)  # (N, 3)
    rgb = color_rgb[rows, cols].astype(np.uint8)

    # Transform to base_link for exact calibrated table removal & workspace cropping
    R = T_base_cam[:3, :3].astype(np.float32)
    t = T_base_cam[:3, 3].astype(np.float32)
    xyz_base = xyz_cam @ R.T + t

    tw = cfg["table_and_workspace"]
    z_cut = float(tw["table_z_avg_m"]) + float(tw.get("table_remove_margin_m", 0.006))
    z_max = float(tw.get("max_object_z_m", 0.35))
    x_min, x_max = float(tw["x_min_m"]), float(tw["x_max_m"])
    y_min, y_max = float(tw["y_min_m"]), float(tw["y_max_m"])

    keep = (
        (xyz_base[:, 2] > z_cut)
        & (xyz_base[:, 2] <= z_max)
        & (xyz_base[:, 0] >= x_min)
        & (xyz_base[:, 0] <= x_max)
        & (xyz_base[:, 1] >= y_min)
        & (xyz_base[:, 1] <= y_max)
    )
    xyz_kept = xyz_cam[keep]
    rgb_kept = rgb[keep]
    stats = {
        "raw_points": raw_count,
        "after_table_crop": int(len(xyz_kept)),
        "removed_table_or_oob": int(raw_count - len(xyz_kept)),
        "table_z_cut_m": round(z_cut, 5),
        "used_yolo_mask": bool(yolo_mask is not None),
    }
    return xyz_kept, rgb_kept, stats


def estimate_object_centroids_base(
    depth_mm: np.ndarray,
    intrinsics: Tuple[float, float, float, float],
    T_base_cam: np.ndarray,
    cfg: Dict[str, Any],
    stride: int = 4,
    min_pixels: int = 22,
) -> List[Dict[str, Any]]:
    """Estimate 3D volumetric centroids (CoM) of objects using 2-pass local table plane fit (<1.5 ms)."""
    tw = cfg["table_and_workspace"]
    rcfg = cfg.get("ranking", {})
    z_table_fallback = float(tw["table_z_avg_m"])
    h_margin = float(rcfg.get("centroid_z_margin_m", 0.018))
    h_max = float(tw.get("max_object_z_m", 0.35))
    x_min, x_max = float(tw["x_min_m"]), float(tw["x_max_m"])
    y_min, y_max = float(tw["y_min_m"]), float(tw["y_max_m"])

    fx, fy, cx, cy = intrinsics
    h, w = depth_mm.shape[:2]
    d_sub = depth_mm[::stride, ::stride]
    if d_sub.dtype == np.uint16:
        z_m = d_sub.astype(np.float32) * 0.001
    else:
        arr = np.nan_to_num(d_sub.astype(np.float32), nan=0.0, posinf=0.0, neginf=0.0)
        z_m = arr * (0.001 if float(arr.max()) > 20.0 else 1.0)

    hs, ws = z_m.shape
    uu = (np.arange(ws, dtype=np.float32) * stride)[None, :]
    vv = (np.arange(hs, dtype=np.float32) * stride)[:, None]

    valid = (z_m > 0.10) & (z_m < 1.50)
    if not np.any(valid):
        return []

    x_cam = (uu - cx) * z_m / fx
    y_cam = (vv - cy) * z_m / fy
    R = T_base_cam[:3, :3].astype(np.float32)
    t = T_base_cam[:3, 3].astype(np.float32)

    bx = R[0, 0] * x_cam + R[0, 1] * y_cam + R[0, 2] * z_m + t[0]
    by = R[1, 0] * x_cam + R[1, 1] * y_cam + R[1, 2] * z_m + t[1]
    bz = R[2, 0] * x_cam + R[2, 1] * y_cam + R[2, 2] * z_m + t[2]

    ws_m = valid & (bx >= x_min) & (bx <= x_max) & (by >= y_min) & (by <= y_max)
    if int(np.count_nonzero(ws_m)) < 100:
        return []

    # 2-pass robust local table plane fit: z_table(x, y) = a*x + b*y + c
    px_ws, py_ws, pz_ws = bx[ws_m], by[ws_m], bz[ws_m]
    try:
        z70 = float(np.percentile(pz_ws, 70))
        inl1 = pz_ws <= z70
        if int(np.count_nonzero(inl1)) >= 50:
            A1 = np.column_stack([px_ws[inl1], py_ws[inl1], np.ones(int(inl1.sum()), dtype=np.float32)])
            coef, *_ = np.linalg.lstsq(A1, pz_ws[inl1], rcond=None)
            res1 = pz_ws - (coef[0] * px_ws + coef[1] * py_ws + coef[2])
            inl2 = np.abs(res1) < 0.012
            if int(np.count_nonzero(inl2)) >= 50:
                A2 = np.column_stack([px_ws[inl2], py_ws[inl2], np.ones(int(inl2.sum()), dtype=np.float32)])
                coef, *_ = np.linalg.lstsq(A2, pz_ws[inl2], rcond=None)
            plane_z = coef[0] * bx + coef[1] * by + coef[2]
        else:
            plane_z = np.full_like(bz, z_table_fallback)
    except Exception:
        plane_z = np.full_like(bz, z_table_fallback)

    height_above_table = bz - plane_z
    fg = ws_m & (height_above_table > h_margin) & (height_above_table < h_max)
    if int(np.count_nonzero(fg)) < min_pixels:
        return []

    centroids: List[Dict[str, Any]] = []
    try:
        import cv2  # type: ignore

        num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(fg.astype(np.uint8), connectivity=8)
        for lbl in range(1, num_labels):
            area = int(stats[lbl, cv2.CC_STAT_AREA])
            if area < min_pixels:
                continue
            m = labels == lbl
            px = bx[m]
            py = by[m]
            p_tab = plane_z[m]
            h_col = np.clip(height_above_table[m], 0.005, 0.30)
            # Column volume/mass proxy: mass ~ h_col, vertical center of column = p_tab + 0.5 * h_col
            w_sum = float(h_col.sum())
            cx_m = float((px * h_col).sum() / w_sum)
            cy_m = float((py * h_col).sum() / w_sum)
            cz_m = float(((p_tab + 0.5 * h_col) * h_col).sum() / w_sum)
            dx = float(px.max() - px.min())
            dy = float(py.max() - py.min())
            radius_xy = max(0.015, 0.5 * math.hypot(dx, dy))
            u_grid = np.broadcast_to(uu, (hs, ws))[m]
            v_grid = np.broadcast_to(vv, (hs, ws))[m]
            centroids.append(
                {
                    "xyz_m": [round(cx_m, 5), round(cy_m, 5), round(cz_m, 5)],
                    "xyz_mm": [round(cx_m * 1000.0, 1), round(cy_m * 1000.0, 1), round(cz_m * 1000.0, 1)],
                    "max_height_mm": round(float(h_col.max()) * 1000.0, 1),
                    "radius_xy_m": round(radius_xy, 4),
                    "pixel_uv": [
                        round(float((u_grid * h_col).sum() / w_sum), 1),
                        round(float((v_grid * h_col).sum() / w_sum), 1),
                    ],
                    "num_pts": area,
                }
            )
    except Exception:
        px, py, p_tab = bx[fg], by[fg], plane_z[fg]
        h_col = np.clip(height_above_table[fg], 0.005, 0.30)
        w_sum = float(h_col.sum())
        cx_m = float((px * h_col).sum() / w_sum)
        cy_m = float((py * h_col).sum() / w_sum)
        cz_m = float(((p_tab + 0.5 * h_col) * h_col).sum() / w_sum)
        radius_xy = max(0.015, 0.5 * math.hypot(float(px.max() - px.min()), float(py.max() - py.min())))
        centroids.append(
            {
                "xyz_m": [round(cx_m, 5), round(cy_m, 5), round(cz_m, 5)],
                "xyz_mm": [round(cx_m * 1000.0, 1), round(cy_m * 1000.0, 1), round(cz_m * 1000.0, 1)],
                "max_height_mm": round(float(h_col.max()) * 1000.0, 1),
                "radius_xy_m": round(radius_xy, 4),
                "pixel_uv": [round(float(w * 0.5), 1), round(float(h * 0.5), 1)],
                "num_pts": int(px.size),
            }
        )

    centroids.sort(key=lambda c: c["num_pts"], reverse=True)
    return centroids


def adapt_graspnet_candidates(
    grasp_array_17: np.ndarray,
    T_base_cam: np.ndarray,
    T_link6_tcp: np.ndarray,
    cfg: Dict[str, Any],
    object_centroids_base: Optional[List[Dict[str, Any]]] = None,
) -> Tuple[List[Dict[str, Any]], Dict[str, int]]:
    """Filter and transform GraspNet/HGGD candidates into safe base_link TCP/pregrasp/lift poses."""
    gcfg = cfg["gripper_z_efg_c50"]
    tw = cfg["table_and_workspace"]
    rcfg = cfg.get("ranking", {})

    max_w = float(gcfg["max_width_m"]) - float(gcfg.get("width_safety_margin_m", 0.004))
    min_w = float(gcfg.get("min_width_m", 0.004))
    depth_off = float(gcfg.get("approach_depth_offset_m", 0.0))
    max_tilt_deg = float(gcfg.get("max_tilt_from_down_deg", 45.0))
    force_topdown = bool(gcfg.get("force_topdown_approach", False))
    pre_backoff = float(gcfg.get("pregrasp_backoff_m", 0.080))
    lift_h = float(gcfg.get("lift_height_m", 0.120))
    z_floor = float(tw["safe_grasp_z_min_m"])
    x_min, x_max = float(tw["x_min_m"]), float(tw["x_max_m"])
    y_min, y_max = float(tw["y_min_m"]), float(tw["y_max_m"])
    min_score = float(cfg.get("stabilizer", {}).get("min_score", 0.10))

    w_score = float(rcfg.get("score_weight", 1.0))
    w_com_xy = float(rcfg.get("com_xy_weight", 8.0))
    w_width = float(rcfg.get("width_weight", 0.8))
    w_tilt = float(rcfg.get("tilt_weight", 0.010))
    com_match_r = float(rcfg.get("com_match_radius_m", 0.14))

    centroids_xy = [
        np.asarray(c["xyz_m"][:2], dtype=np.float64)
        for c in (object_centroids_base or [])
        if "xyz_m" in c
    ]

    T_tcp_link6 = np.linalg.inv(T_link6_tcp)

    counts = {
        "input": int(len(grasp_array_17)),
        "rej_score": 0,
        "rej_width": 0,
        "rej_tilt": 0,
        "rej_floor_z": 0,
        "rej_xy_bounds": 0,
        "accepted": 0,
    }
    accepted: List[Dict[str, Any]] = []
    down_vec = np.array([0.0, 0.0, -1.0], dtype=np.float64)

    for row in grasp_array_17:
        score = float(row[0])
        width = float(row[1])
        height = float(row[2])
        depth = float(row[3])
        R_cam_grasp = np.asarray(row[4:13], dtype=np.float64).reshape(3, 3)
        t_cam_grasp = np.asarray(row[13:16], dtype=np.float64)

        if score < min_score:
            counts["rej_score"] += 1
            continue
        if width < min_w or width > max_w:
            counts["rej_width"] += 1
            continue

        # GraspNet/HGGD pose -> TCP pose in camera frame (+Z = approach, +Y = closing)
        R_cam_tcp = R_cam_grasp @ R_GRASPNET_TO_TCP
        # Raw surface-level TCP before extra penetration offset
        t_cam_tcp_raw = t_cam_grasp + R_cam_tcp[:, 2] * depth
        T_base_tcp_raw = T_base_cam @ make_transform(R_cam_tcp, t_cam_tcp_raw)
        raw_z = float(T_base_tcp_raw[2, 3])

        # Apply fingertip penetration shift along TCP +Z (GraspNet +X) so fingertips reach object mid-body
        t_cam_tcp = t_cam_grasp + R_cam_tcp[:, 2] * (depth + depth_off)
        T_cam_tcp = make_transform(R_cam_tcp, t_cam_tcp)

        # Transform to base_link
        T_base_tcp = T_base_cam @ T_cam_tcp
        pos = T_base_tcp[:3, 3].copy()
        approach_base = T_base_tcp[:3, 2]

        # Enforce downward-ish approach angle
        cos_ang = max(-1.0, min(1.0, float(np.dot(approach_base, down_vec))))
        tilt_deg = math.degrees(math.acos(cos_ang))
        if tilt_deg > max_tilt_deg:
            counts["rej_tilt"] += 1
            continue

        # Enforce calibrated XY task bounds
        if not (x_min <= pos[0] <= x_max and y_min <= pos[1] <= y_max):
            counts["rej_xy_bounds"] += 1
            continue

        # Reject genuinely below-table raw grasps; otherwise clamp depth-offset grasps to safe Z floor
        if raw_z < z_floor - 0.015:
            counts["rej_floor_z"] += 1
            continue
        if pos[2] < z_floor:
            pos[2] = z_floor
            T_base_tcp = make_transform(T_base_tcp[:3, :3], pos)

        # Optionally project to pure vertical top-down approach (base_link -Z) while keeping closing yaw (+Y)
        if force_topdown:
            z_td = np.array([0.0, 0.0, -1.0], dtype=np.float64)
            y_proj = np.array([T_base_tcp[0, 1], T_base_tcp[1, 1], 0.0], dtype=np.float64)
            yn = float(np.linalg.norm(y_proj))
            y_td = (y_proj / yn) if yn > 1e-4 else np.array([0.0, 1.0, 0.0], dtype=np.float64)
            x_td = np.cross(y_td, z_td)
            R_td = np.column_stack((x_td, y_td, z_td))
            T_base_tcp = make_transform(R_td, pos)

        # Pre-grasp: strictly ABOVE the object in base_link +Z so arm approaches cleanly from top
        pre_pos = pos + np.array([0.0, 0.0, pre_backoff], dtype=np.float64)
        pre_pos[2] = max(pre_pos[2], z_floor + 0.040)
        T_base_pre = make_transform(T_base_tcp[:3, :3], pre_pos)

        # Lift: vertical +Z in base_link
        lift_pos = pos + np.array([0.0, 0.0, lift_h], dtype=np.float64)
        T_base_lift = make_transform(T_base_tcp[:3, :3], lift_pos)

        # Corresponding flange (link6) poses (for controllers planning link6 directly)
        T_base_link6_grasp = T_base_tcp @ T_tcp_link6
        T_base_link6_pre = T_base_pre @ T_tcp_link6
        T_base_link6_lift = T_base_lift @ T_tcp_link6

        # Horizontal lever arm from nearest object 3D center-of-mass (anti-slip torque penalty)
        com_offset_xy_m: Optional[float] = None
        if centroids_xy:
            dists = [float(np.linalg.norm(pos[:2] - cxy)) for cxy in centroids_xy]
            nearest_d = min(dists)
            if nearest_d <= com_match_r:
                com_offset_xy_m = nearest_d

        rank_score = (
            w_score * score
            - (w_com_xy * com_offset_xy_m if com_offset_xy_m is not None else 0.0)
            - w_width * width
            - w_tilt * tilt_deg
        )

        counts["accepted"] += 1
        accepted.append(
            {
                "score": round(score, 4),
                "rank_score": round(rank_score, 4),
                "com_offset_mm": round(com_offset_xy_m * 1000.0, 1) if com_offset_xy_m is not None else None,
                "width_m": round(width, 5),
                "width_mm": round(width * 1000.0, 2),
                "height_m": round(height, 5),
                "depth_m": round(depth, 5),
                "tilt_from_down_deg": round(tilt_deg, 2),
                "tcp_grasp": pose_dict_from_matrix(T_base_tcp),
                "tcp_pregrasp": pose_dict_from_matrix(T_base_pre),
                "tcp_lift": pose_dict_from_matrix(T_base_lift),
                "flange_grasp": pose_dict_from_matrix(T_base_link6_grasp),
                "flange_pregrasp": pose_dict_from_matrix(T_base_link6_pre),
                "flange_lift": pose_dict_from_matrix(T_base_link6_lift),
            }
        )

    # Sort by CoM-balanced composite rank score (high confidence, small CoM lever arm, moderate width, vertical)
    accepted.sort(key=lambda item: item["rank_score"], reverse=True)
    return accepted, counts


class GraspStabilizer:
    """Multi-frame temporal clustering to prevent single-frame Top-1 jitter."""

    def __init__(
        self,
        window_frames: int = 5,
        min_cluster_hits: int = 3,
        pos_tol_m: float = 0.020,
        rot_tol_deg: float = 20.0,
    ) -> None:
        self.window_frames = max(1, int(window_frames))
        self.min_cluster_hits = max(1, int(min_cluster_hits))
        self.pos_tol_m = float(pos_tol_m)
        self.rot_tol_deg = float(rot_tol_deg)
        self._history: Deque[List[Dict[str, Any]]] = collections.deque(maxlen=self.window_frames)

    def clear(self) -> None:
        self._history.clear()

    def update(self, candidates: List[Dict[str, Any]]) -> Optional[Dict[str, Any]]:
        """Push one frame's adapted candidates and return a locked stable grasp if ready."""
        self._history.append(candidates[:10])
        if len(self._history) < self.min_cluster_hits:
            return None

        # Flatten latest frame's candidates as cluster seeds
        if not candidates:
            return None

        best_lock: Optional[Dict[str, Any]] = None
        best_rank = (-1, -1.0)  # (hits, mean_score)

        for seed in candidates[:10]:
            seed_T = np.asarray(seed["tcp_grasp"]["matrix"], dtype=np.float64)
            seed_p = seed_T[:3, 3]
            seed_R = seed_T[:3, :3]

            matched_frames = 0
            matched_scores: List[float] = []
            for frame_cands in self._history:
                frame_best = None
                for cand in frame_cands:
                    cT = np.asarray(cand["tcp_grasp"]["matrix"], dtype=np.float64)
                    dp = float(np.linalg.norm(cT[:3, 3] - seed_p))
                    if dp > self.pos_tol_m:
                        continue
                    ang = rotation_angle_deg(cT[:3, :3], seed_R)
                    if ang <= self.rot_tol_deg:
                        c_rk = cand.get("rank_score", cand["score"])
                        b_rk = frame_best.get("rank_score", frame_best["score"]) if frame_best is not None else -1e9
                        if frame_best is None or c_rk > b_rk:
                            frame_best = cand
                if frame_best is not None:
                    matched_frames += 1
                    matched_scores.append(frame_best.get("rank_score", frame_best["score"]))

            if matched_frames >= self.min_cluster_hits:
                mean_score = float(np.mean(matched_scores))
                rank = (matched_frames, mean_score)
                if rank > best_rank:
                    best_rank = rank
                    locked = dict(seed)
                    locked["stability_hits"] = matched_frames
                    locked["stability_window"] = len(self._history)
                    locked["stability_mean_score"] = round(mean_score, 4)
                    best_lock = locked

        return best_lock


def make_table_collision_box(cfg: Dict[str, Any]) -> Dict[str, Any]:
    """Return MoveIt PlanningScene collision box dict for the calibrated desk."""
    tw = cfg["table_and_workspace"]
    sx, sy, sz = [float(v) for v in tw.get("collision_box_size_m", [0.80, 0.80, 0.04])]
    surface_z = float(tw["table_z_avg_m"])
    return {
        "id": "calibrated_work_table",
        "frame_id": cfg["frames"]["base_frame"],
        "size_xyz_m": [sx, sy, sz],
        "center_xyz_m": [0.0, 0.52, round(surface_z - sz * 0.5, 6)],
        "surface_z_m": surface_z,
    }
