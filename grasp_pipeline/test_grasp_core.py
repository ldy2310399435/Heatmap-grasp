"""Unit tests for YOLO+GraspNet -> Z-EFG-C50 -> MoveIt grasp pipeline core."""

import math
import unittest
from pathlib import Path

import numpy as np

from grasp_core import (
    R_GRASPNET_TO_TCP,
    GraspStabilizer,
    adapt_graspnet_candidates,
    build_and_filter_pointcloud,
    calibration_transforms,
    load_simple_yaml,
    make_table_collision_box,
    make_transform,
    rot_from_rpy_rad,
)

CFG_PATH = Path(__file__).resolve().parent / "config" / "grasp_pipeline.yaml"


class TestGraspPipelineCore(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.cfg = load_simple_yaml(CFG_PATH)
        cls.T_6_tcp, cls.T_6_cam = calibration_transforms(cls.cfg)

    def test_rotation_alignment_is_right_handed(self) -> None:
        self.assertAlmostEqual(float(np.linalg.det(R_GRASPNET_TO_TCP)), 1.0, places=6)
        # TCP +Z maps to GraspNet +X (approach)
        np.testing.assert_allclose(R_GRASPNET_TO_TCP @ np.array([0, 0, 1]), np.array([1, 0, 0]))
        # TCP +X maps to GraspNet +Y (closing)
        np.testing.assert_allclose(R_GRASPNET_TO_TCP @ np.array([1, 0, 0]), np.array([0, 1, 0]))

    def test_table_removal_and_yolo_mask(self) -> None:
        # Camera at [-0.10, 0.55, 0.36] looking straight down (-Z base = +Z cam)
        R_b_c = rot_from_rpy_rad(math.pi, 0.0, 0.0)
        T_b_c = make_transform(R_b_c, [-0.10, 0.55, 0.36])
        h, w = 20, 20
        color = np.full((h, w, 3), 128, dtype=np.uint8)
        depth = np.zeros((h, w), dtype=np.uint16)
        # Top half: table surface at z_base = -0.042 m -> depth = 0.36 - (-0.042) = 0.402 m (402 mm)
        depth[:10, :] = 402
        # Bottom half: object at z_base = +0.020 m -> depth = 0.36 - 0.020 = 0.340 m (340 mm)
        depth[10:, :] = 340

        intr = (600.0, 600.0, 10.0, 10.0)
        xyz, rgb, stats = build_and_filter_pointcloud(color, depth, intr, T_b_c, self.cfg)
        self.assertEqual(stats["raw_points"], 400)
        self.assertEqual(stats["after_table_crop"], 200)  # All 200 table points removed!
        self.assertEqual(len(xyz), 200)

        # With YOLO mask selecting only 50 object pixels
        mask = np.zeros((h, w), dtype=np.uint8)
        mask[10:15, 5:15] = 255
        xyz_m, _, stats_m = build_and_filter_pointcloud(color, depth, intr, T_b_c, self.cfg, yolo_mask=mask)
        self.assertTrue(stats_m["used_yolo_mask"])
        self.assertEqual(len(xyz_m), 50)

    def test_z_efg_c50_width_tilt_and_floor_filters(self) -> None:
        # Camera at [-0.10, 0.55, 0.36] looking straight down (+Z cam = -Z base)
        R_b_c = rot_from_rpy_rad(math.pi, 0.0, 0.0)
        T_b_c = make_transform(R_b_c, [-0.10, 0.55, 0.36])

        # GraspNet pose where GraspNet +X (approach) = +Z cam (= -Z base, straight down!)
        R_cam_grasp_down = np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]], dtype=np.float64)
        # GraspNet pose tilted 80 deg sideways (should be rejected)
        R_cam_grasp_side = np.eye(3, dtype=np.float64)

        def make_row(score, width, depth, R, t):
            row = np.zeros(17, dtype=np.float64)
            row[0], row[1], row[2], row[3] = score, width, 0.02, depth
            row[4:13] = R.reshape(-1)
            row[13:16] = t
            return row

        rows = np.vstack(
            [
                # Valid grasp: width=35mm, z_base = 0.36 - 0.34 = +0.02m (> -0.033m)
                make_row(0.85, 0.035, 0.01, R_cam_grasp_down, [0.0, 0.0, 0.33]),
                # Too wide for Z-EFG-C50 (52mm > 46mm)
                make_row(0.95, 0.052, 0.01, R_cam_grasp_down, [0.0, 0.0, 0.33]),
                # Below safety floor: z_base = 0.36 - 0.405 = -0.045m (< -0.033m)
                make_row(0.90, 0.030, 0.01, R_cam_grasp_down, [0.0, 0.0, 0.395]),
                # Too tilted (90 deg > 45 deg)
                make_row(0.92, 0.030, 0.01, R_cam_grasp_side, [0.0, 0.0, 0.33]),
            ]
        )

        accepted, counts = adapt_graspnet_candidates(rows, T_b_c, self.T_6_tcp, self.cfg)
        self.assertEqual(counts["accepted"], 1)
        self.assertEqual(counts["rej_width"], 1)
        self.assertEqual(counts["rej_floor_z"], 1)
        self.assertEqual(counts["rej_tilt"], 1)

        g = accepted[0]
        self.assertAlmostEqual(g["tcp_grasp"]["xyz_m"][2], 0.02, places=4)
        self.assertAlmostEqual(g["tcp_pregrasp"]["xyz_m"][2], 0.10, places=4)  # +80 mm backoff
        self.assertAlmostEqual(g["tcp_lift"]["xyz_m"][2], 0.14, places=4)      # +120 mm lift
        self.assertAlmostEqual(g["tilt_from_down_deg"], 0.0, places=3)

        # Verify flange_grasp * T_link6_tcp == tcp_grasp
        T_b_6 = np.array(g["flange_grasp"]["matrix"])
        T_b_tcp = np.array(g["tcp_grasp"]["matrix"])
        self.assertLess(float(np.linalg.norm(T_b_6 @ self.T_6_tcp - T_b_tcp)), 1e-5)

    def test_stabilizer_and_table_box(self) -> None:
        box = make_table_collision_box(self.cfg)
        self.assertAlmostEqual(box["surface_z_m"], -0.041915, places=6)
        self.assertAlmostEqual(box["center_xyz_m"][2], -0.061915, places=6)

        stab = GraspStabilizer(window_frames=4, min_cluster_hits=3, pos_tol_m=0.015, rot_tol_deg=15.0)
        cand = {
            "score": 0.8,
            "tcp_grasp": {
                "matrix": make_transform(rot_from_rpy_rad(math.pi, 0, 0), [-0.1, 0.55, 0.02]).tolist()
            },
        }
        self.assertIsNone(stab.update([cand]))
        self.assertIsNone(stab.update([cand]))
        locked = stab.update([cand])
        self.assertIsNotNone(locked)
        self.assertEqual(locked["stability_hits"], 3)


if __name__ == "__main__":
    unittest.main()
