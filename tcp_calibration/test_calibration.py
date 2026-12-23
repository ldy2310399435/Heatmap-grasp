"""Unit tests for TCP calibration kinematics and solvers."""

import math
import unittest

import numpy as np

from kinematics import (
    RobotModel,
    generate_demo_samples,
    make_transform,
    matrix_from_pose_input,
    preserve_handeye_extrinsic,
    rot_from_rpy_rad,
    rpy_rad_from_rot,
    solve_task_frame,
    solve_tcp_orientation,
    solve_tcp_pivot,
)


class TestTcpCalibration(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.model = RobotModel()

    def test_urdf_chain_and_default_joint_e(self) -> None:
        meta = self.model.metadata()
        self.assertEqual(len(meta["chain_joints"]), 6)
        T0 = self.model.fk([0.0] * 6, "base_link", "link6")
        self.assertEqual(T0.shape, (4, 4))
        self.assertAlmostEqual(float(np.linalg.det(T0[:3, :3])), 1.0, places=6)
        def_e = meta["default_joint_e"]
        self.assertAlmostEqual(def_e["xyz_mm"][2], 220.0, places=3)

    def test_rpy_roundtrip(self) -> None:
        r0, p0, y0 = 0.4, -0.3, 1.1
        R = rot_from_rpy_rad(r0, p0, y0)
        r1, p1, y1 = rpy_rad_from_rot(R)
        R2 = rot_from_rpy_rad(r1, p1, y1)
        self.assertLess(float(np.linalg.norm(R - R2)), 1e-10)

    def test_pivot_solver_exact_recovery_and_outlier(self) -> None:
        true_tcp = (-0.4, -10.0, 224.5)
        pivot_w = (380.0, 25.0, 115.0)
        samples = generate_demo_samples(
            self.model, true_tcp_mm=true_tcp, pivot_world_mm=pivot_w, noise_mm=0.0, seed=7
        )
        res = solve_tcp_pivot(samples, self.model)
        self.assertTrue(res["ok"])
        self.assertLess(res["rms_error_mm"], 1e-6)
        for k in range(3):
            self.assertAlmostEqual(res["tcp_offset_mm"][k], true_tcp[k], places=4)
            self.assertAlmostEqual(res["pivot_world_mm"][k], pivot_w[k], places=4)

        # Inject a 12 mm outlier on sample 3 and confirm detection
        bad = dict(samples[2])
        bad["flange_pose"] = {
            "xyz_mm": [
                samples[2]["flange_pose"]["xyz_mm"][0] + 12.0,
                samples[2]["flange_pose"]["xyz_mm"][1],
                samples[2]["flange_pose"]["xyz_mm"][2],
            ],
            "rpy_deg": list(samples[2]["flange_pose"]["rpy_deg"]),
        }
        samples_with_bad = list(samples)
        samples_with_bad[2] = bad
        res_bad = solve_tcp_pivot(samples_with_bad, self.model)
        self.assertTrue(res_bad["ok"])
        flagged = [s["id"] for s in res_bad["per_sample"] if s["is_outlier"]]
        self.assertIn(3, flagged)

    def test_tcp_orientation_solver(self) -> None:
        R_ref = rot_from_rpy_rad(math.pi, 0.0, 0.0)  # Flange pointing down (-Z world)
        p_tcp = [0.0, -0.01, 0.22]
        p0 = [0.38, 0.0, 0.12]
        t_ref = np.array(p0) - R_ref @ np.array(p_tcp)
        T_ref = make_transform(R_ref, t_ref)
        res = solve_tcp_orientation(
            p_tcp_m=p_tcp,
            ref_pose_T=T_ref,
            p_origin_world_m=p0,
            p_axis1_world_m=[0.38, 0.0, 0.02],  # +Z tool straight down
            p_axis2_world_m=[0.48, 0.0, 0.12],  # +X tool along +X world
            convention="z_then_xz",
        )
        self.assertTrue(res["ok"])
        self.assertAlmostEqual(res["input_orthogonality_err_deg"], 0.0, places=4)
        self.assertAlmostEqual(res["T_link6_tcp"]["xyz_mm"][2], 220.0, places=3)

    def test_handeye_preservation_identity(self) -> None:
        old_e = {"xyz_mm": [-0.39438, -10.0, 220.0], "rpy_deg": [0.0, 0.0, 0.0]}
        old_cam = {"xyz_m": [0.012, -0.055, -0.148], "rpy_deg": [1.5, -2.0, 89.5]}
        new_tcp = {"xyz_mm": [2.1, -8.4, 231.7], "rpy_deg": [0.5, -0.4, 2.0]}
        res = preserve_handeye_extrinsic(old_e, old_cam, new_tcp)
        self.assertTrue(res["ok"])
        self.assertLess(res["round_trip_frobenius_err"], 1e-10)
        T_6_e = matrix_from_pose_input(old_e)
        T_e_c = matrix_from_pose_input(old_cam)
        T_6_c_direct = T_6_e @ T_e_c
        T_6_c_calc = np.array(res["T_link6_cam"]["matrix"])
        self.assertLess(float(np.linalg.norm(T_6_c_direct - T_6_c_calc)), 1e-5)

    def test_task_frame_charuco(self) -> None:
        res = solve_task_frame(
            p_origin_mm=[300.0, -70.0, 5.0],
            p_x_mm=[400.0, -70.0, 5.0],
            p_y_mm=[300.0, 70.0, 5.0],
            p_diag_mm=[400.0, 70.0, 5.5],
            expected_x_mm=100.0,
            expected_y_mm=140.0,
            board_thickness_mm=3.0,
        )
        self.assertTrue(res["ok"])
        self.assertTrue(res["z_points_up"])
        self.assertAlmostEqual(res["length_x_mm"], 100.0, places=3)
        self.assertAlmostEqual(res["length_y_mm"], 140.0, places=3)
        self.assertAlmostEqual(res["table_z_mm"], 2.125, places=3)
        self.assertAlmostEqual(res["diag_check"]["planarity_error_mm"], 0.5, places=3)

    def test_batch_parser_and_offline_compare(self) -> None:
        from server import compare_robot_and_vision_points, parse_batch_samples

        txt = "J1,J2,J3,J4,J5,J6\nP1: 10, -20, 30, 0, 45, 5\nP2, 12, -22, 32, 10, 40, -5\n"
        parsed = parse_batch_samples(txt, mode="joints_deg")
        self.assertEqual(len(parsed), 2)
        self.assertEqual(parsed[0]["label"], "P1")
        self.assertEqual(parsed[1]["label"], "P2")

        yaml_txt = "position:\n- 0.1\n- -0.2\n- 0.3\n- 0.0\n- 0.4\n- -0.1\n- 0.0\n"
        yp = parse_batch_samples(yaml_txt, mode="joints_rad")
        self.assertEqual(len(yp), 1)
        self.assertEqual(yp[0]["input_type"], "joints_rad")
        self.assertAlmostEqual(yp[0]["joints_rad"][2], 0.3, places=6)

        cmp_res = compare_robot_and_vision_points(
            [
                {"label": "A", "robot_mm": [300, 0, 10], "vision_mm": [301, 0, 10]},
                {"label": "B", "robot_mm": [400, 0, 10], "vision_mm": [400, 4, 13]},
            ],
            threshold_mm=5.0,
        )
        self.assertTrue(cmp_res["ok"])
        self.assertTrue(cmp_res["passed_all"])
        self.assertAlmostEqual(cmp_res["max_error_mm"], 5.0, places=3)

    def test_synthetic_eye_in_hand_recovery(self) -> None:
        import cv2
        from handeye import MARKER_ID8_CENTER_BOARD_M, _charuco_board_corners_3d, solve_eye_in_hand

        K = np.array([[610.0, 0.0, 320.0], [0.0, 610.0, 240.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        dist = np.zeros((5, 1), dtype=np.float64)
        T_6_cam_true = make_transform(rot_from_rpy_rad(0.05, -0.04, 1.57), [0.015, -0.065, 0.080])
        T_base_board_true = make_transform(rot_from_rpy_rad(0.0, 0.0, 0.0), [-0.15, 0.48, -0.036])
        board_pts = _charuco_board_corners_3d()

        # Generate 10 diverse poses viewing the fixed board from above
        poses = [
            (-0.10, 0.55, 0.36, 180, 0, 0),
            (-0.18, 0.50, 0.34, 162, 12, 20),
            (-0.02, 0.52, 0.35, 198, -10, -15),
            (-0.10, 0.42, 0.33, 175, 22, 35),
            (-0.12, 0.62, 0.34, 185, -20, -30),
            (-0.20, 0.46, 0.38, 165, -18, 50),
            (0.00, 0.58, 0.37, 195, 18, -50),
            (-0.08, 0.54, 0.30, 170, 15, 75),
            (-0.14, 0.50, 0.40, 190, -14, -75),
            (-0.06, 0.48, 0.35, 160, 20, 10),
        ]
        samples = []
        for idx, (x, y, z, r, p, ya) in enumerate(poses, start=1):
            T_b_6 = make_transform(
                rot_from_rpy_rad(math.radians(r), math.radians(p), math.radians(ya)), [x, y, z]
            )
            T_cam_board = np.linalg.inv(T_b_6 @ T_6_cam_true) @ T_base_board_true
            rvec, _ = cv2.Rodrigues(T_cam_board[:3, :3])
            tvec = T_cam_board[:3, 3].reshape(3, 1)
            img_pts, _ = cv2.projectPoints(board_pts, rvec, tvec, K, dist)
            samples.append(
                {
                    "id": idx,
                    "label": f"HE{idx}",
                    "enabled": True,
                    "base_T_link6": T_b_6.tolist(),
                    "image_size": [640, 480],
                    "corners_px": img_pts.reshape(-1, 2).tolist(),
                    "ids": list(range(len(board_pts))),
                }
            )

        id8_true = (T_base_board_true @ np.array([MARKER_ID8_CENTER_BOARD_M[0], MARKER_ID8_CENTER_BOARD_M[1], 0.0, 1.0]))[:3]
        res = solve_eye_in_hand(
            samples,
            preferred_method="PARK",
            camera_matrix_override=K.tolist(),
            dist_coeffs_override=[0.0] * 5,
            touched_id8_world_m=id8_true.tolist(),
        )
        self.assertTrue(res["ok"])
        self.assertLess(res["board_trans_rms_mm"], 0.1)
        self.assertLess(res["e2e_id8_check"]["error_3d_mm"], 0.1)
        for k in range(3):
            self.assertAlmostEqual(res["T_link6_cam"]["xyz_m"][k], T_6_cam_true[k, 3], places=4)


if __name__ == "__main__":
    unittest.main()
