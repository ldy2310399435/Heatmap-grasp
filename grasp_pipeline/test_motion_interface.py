"""Unit tests for pure-Python motion-control helpers in estun_motion_interface.py.

Runs without ROS 2 / MoveIt / hardware so core safety invariants can be verified anywhere.
"""

from __future__ import annotations

import sys
import types
import unittest
from pathlib import Path

# Stub ROS 2 imports if running in plain Windows Python outside ROS 2 Humble
if "rclpy" not in sys.modules:
    for mod_name in (
        "rclpy",
        "rclpy.action",
        "rclpy.node",
        "builtin_interfaces",
        "builtin_interfaces.msg",
        "geometry_msgs",
        "geometry_msgs.msg",
        "moveit_msgs",
        "moveit_msgs.action",
        "moveit_msgs.msg",
        "moveit_msgs.srv",
        "sensor_msgs",
        "sensor_msgs.msg",
        "shape_msgs",
        "shape_msgs.msg",
        "std_msgs",
        "std_msgs.msg",
        "trajectory_msgs",
        "trajectory_msgs.msg",
    ):
        m = types.ModuleType(mod_name)
        sys.modules[mod_name] = m
    sys.modules["rclpy.action"].ActionClient = object
    sys.modules["rclpy.node"].Node = object
    sys.modules["builtin_interfaces.msg"].Duration = object
    sys.modules["geometry_msgs.msg"].Pose = object
    sys.modules["moveit_msgs.action"].ExecuteTrajectory = object
    sys.modules["moveit_msgs.action"].MoveGroup = object
    for cls in (
        "BoundingVolume",
        "CollisionObject",
        "Constraints",
        "JointConstraint",
        "MotionPlanRequest",
        "OrientationConstraint",
        "PlanningOptions",
        "PlanningScene",
        "PositionConstraint",
        "RobotState",
    ):
        setattr(sys.modules["moveit_msgs.msg"], cls, object)
    sys.modules["moveit_msgs.srv"].GetCartesianPath = object
    sys.modules["moveit_msgs.srv"].GetPositionIK = object
    sys.modules["sensor_msgs.msg"].JointState = object
    sys.modules["shape_msgs.msg"].SolidPrimitive = object
    sys.modules["std_msgs.msg"].UInt8 = object
    sys.modules["trajectory_msgs.msg"].JointTrajectory = object
    sys.modules["trajectory_msgs.msg"].JointTrajectoryPoint = object

sys.path.insert(0, str(Path(__file__).resolve().parent))
from estun_motion_interface import (  # noqa: E402
    build_exec_points,
    build_reverse_lift_points,
    map_joint_state_by_name,
)


class TestEstunMotionInterfaceHelpers(unittest.TestCase):
    def test_scrambled_joint_order_mapped_strictly_by_name(self):
        # Exact non-standard order published by subscribe_joint_states_from_controller.cpp
        names = ["Joint2", "Joint3", "Joint1", "Joint4", "Joint5", "Joint6", "Joint_q"]
        pos = [0.2, 0.3, 0.1, 0.4, 0.5, 0.6, 0.0]
        mapped = map_joint_state_by_name(names, pos)
        self.assertEqual(mapped, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6])

    def test_downsample_respects_test_out_buffer_limit_and_monotonic_time(self):
        raw_pos = [[i * 0.01, 0.0, 0.0, 0.0, 0.0, 0.0] for i in range(150)]
        pts = build_exec_points(raw_pos, max_pts=80, max_vel_rad_s=0.25)
        self.assertLessEqual(len(pts), 80)
        self.assertEqual(pts[0]["q"], raw_pos[0])
        self.assertEqual(pts[-1]["q"], raw_pos[-1])
        for i in range(1, len(pts)):
            self.assertGreater(pts[i]["time_ms"], pts[i - 1]["time_ms"])

    def test_reverse_lift_has_monotonic_timestamps_and_nonzero_mid_vel(self):
        approach = build_exec_points([[0.0, 0.1 * i, 0.0, 0.0, 0.0, 0.0] for i in range(6)])
        lift = build_reverse_lift_points(approach)
        self.assertEqual(len(lift), len(approach))
        self.assertEqual(lift[0]["q"], approach[-1]["q"])
        self.assertEqual(lift[-1]["q"], approach[0]["q"])
        self.assertEqual(lift[0]["time_ms"], 0.0)
        for i in range(1, len(lift)):
            self.assertGreater(lift[i]["time_ms"], lift[i - 1]["time_ms"])
        # Midpoint should have negative velocity along J2 (reversing positive J2 approach)
        self.assertLess(lift[2]["vel"][1], 0.0)


if __name__ == "__main__":
    unittest.main()
