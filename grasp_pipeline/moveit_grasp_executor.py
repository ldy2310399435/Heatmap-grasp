#!/usr/bin/env python3
"""Safe MoveIt 2 Pick-and-Place executor for ESTUN S3-60 + Z-EFG-C50.

Features:
  - Injects calibrated work-table collision box into MoveIt /planning_scene.
  - Enforces hard TCP Z safety floor (defense-in-depth).
  - Plans directly to calibrated `link6` flange poses by default so it works
    accurately even before editing `Joint_e` in s360eco.xacro (or use `--target-link link_e`
    after updating URDF).
  - SAFE BY DEFAULT: `plan_only=True` (dry-run) unless `--execute` is explicitly passed.
  - Triggerable via `ros2 service call /estun/grasp/trigger_pick std_srvs/srv/Trigger "{}"`
    or `--once`.
"""

from __future__ import annotations

import argparse
import json
import math
import threading
import time
from pathlib import Path
from typing import Any, Dict, Optional

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    BoundingVolume,
    CollisionObject,
    Constraints,
    MotionPlanRequest,
    OrientationConstraint,
    PlanningOptions,
    PlanningScene,
    PositionConstraint,
)
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String, UInt8
from std_srvs.srv import Trigger

from grasp_core import (
    calibration_transforms,
    load_simple_yaml,
    make_table_collision_box,
    make_transform,
    pose_dict_from_matrix,
    rot_from_rpy_rad,
)


def parse_args() -> argparse.Namespace:
    here = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description="Safe MoveIt 2 Pick-and-Place Executor")
    parser.add_argument("--config", default=str(here / "config" / "grasp_pipeline.yaml"))
    parser.add_argument(
        "--execute",
        action="store_true",
        default=False,
        help="Enable REAL robot execution & gripper I/O (default: False = Plan-Only dry-run)",
    )
    parser.add_argument(
        "--target-link",
        choices=("link6", "link_e"),
        default="link6",
        help="Planning target link (default: link6 using calibrated TCP offset; use link_e after URDF update)",
    )
    parser.add_argument("--once", action="store_true", help="Wait for one locked candidate, run sequence once, then exit")
    return parser.parse_args()


class MoveItGraspExecutor(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("estun_moveit_grasp_executor")
        self.args = args
        self.cfg = load_simple_yaml(Path(args.config))
        self.execute_motion = bool(args.execute)
        self.target_link = args.target_link
        self.T_link6_tcp, _ = calibration_transforms(self.cfg)
        self.T_tcp_link6 = np.linalg.inv(self.T_link6_tcp)

        self.lock = threading.Lock()
        self.latest_locked: Optional[Dict[str, Any]] = None
        self.latest_locked_time = 0.0
        self.busy = False

        reliable_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, "/estun/grasp/locked_candidate", self._on_locked, reliable_qos)
        self.scene_pub = self.create_publisher(PlanningScene, "/planning_scene", 10)
        self.gripper_pub = self.create_publisher(UInt8, "/float_input", 10)
        self.move_client = ActionClient(self, MoveGroup, "/move_action")
        self.trigger_srv = self.create_service(Trigger, "/estun/grasp/trigger_pick", self._on_trigger)

        mode_str = "REAL EXECUTE (LOW SPEED)" if self.execute_motion else "DRY-RUN (PLAN ONLY - SAFE)"
        self.get_logger().info(
            f"Executor ready | mode={mode_str} | target_link={self.target_link} | "
            f"vel={self.cfg['safety']['velocity_scaling']} acc={self.cfg['safety']['acceleration_scaling']}"
        )
        # Publish table collision object periodically for first few seconds
        self._table_pub_count = 0
        self.create_timer(1.0, self._publish_table_scene)

    def _publish_table_scene(self) -> None:
        if self._table_pub_count >= 5:
            return
        self._table_pub_count += 1
        box = make_table_collision_box(self.cfg)
        co = CollisionObject()
        co.header.frame_id = box["frame_id"]
        co.header.stamp = self.get_clock().now().to_msg()
        co.id = box["id"]
        co.operation = CollisionObject.ADD

        prim = SolidPrimitive()
        prim.type = SolidPrimitive.BOX
        prim.dimensions = [float(x) for x in box["size_xyz_m"]]
        pose = Pose()
        pose.position.x = float(box["center_xyz_m"][0])
        pose.position.y = float(box["center_xyz_m"][1])
        pose.position.z = float(box["center_xyz_m"][2])
        pose.orientation.w = 1.0
        co.primitives.append(prim)
        co.primitive_poses.append(pose)

        ps = PlanningScene()
        ps.is_diff = True
        ps.world.collision_objects.append(co)
        self.scene_pub.publish(ps)
        if self._table_pub_count == 1:
            self.get_logger().info(
                f"Published MoveIt table collision box '{box['id']}' at surface_z={box['surface_z_m']:.5f} m"
            )

    def _on_locked(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            if data.get("locked") and "candidate" in data:
                with self.lock:
                    self.latest_locked = data
                    self.latest_locked_time = time.monotonic()
        except Exception:
            pass

    def _send_gripper(self, close: bool) -> None:
        gcfg = self.cfg["gripper_z_efg_c50"]
        val = int(gcfg["io_close_value"] if close else gcfg["io_open_value"])
        action_name = "CLOSE" if close else "OPEN"
        if not self.execute_motion:
            self.get_logger().info(f"[DRY-RUN] Would send gripper {action_name} (/float_input={val})")
            return
        msg = UInt8()
        msg.data = val
        self.gripper_pub.publish(msg)
        self.get_logger().info(f"Sent gripper {action_name} (/float_input={val})")
        time.sleep(float(gcfg.get("gripper_settle_s", 0.8)))

    def _move_to_pose(self, stage_name: str, pose_dict: Dict[str, Any]) -> bool:
        if not self.move_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("MoveGroup /move_action server unavailable!")
            return False

        scfg = self.cfg["safety"]
        base_frame = self.cfg["frames"]["base_frame"]
        x, y, z = [float(v) for v in pose_dict["xyz_m"]]
        qx, qy, qz, qw = [float(v) for v in pose_dict["quat_xyzw"]]

        req = MotionPlanRequest()
        req.group_name = str(scfg["planning_group"])
        req.num_planning_attempts = 5
        req.allowed_planning_time = float(scfg.get("planning_time_s", 5.0))
        req.max_velocity_scaling_factor = float(scfg["velocity_scaling"])
        req.max_acceleration_scaling_factor = float(scfg["acceleration_scaling"])

        c = Constraints()
        pc = PositionConstraint()
        pc.header.frame_id = base_frame
        pc.link_name = self.target_link
        pc.weight = 1.0
        bv = BoundingVolume()
        sp = SolidPrimitive()
        sp.type = SolidPrimitive.SPHERE
        sp.dimensions = [0.005]  # 5 mm position tolerance
        p = Pose()
        p.position.x, p.position.y, p.position.z = x, y, z
        p.orientation.w = 1.0
        bv.primitives.append(sp)
        bv.primitive_poses.append(p)
        pc.constraint_region = bv
        c.position_constraints.append(pc)

        oc = OrientationConstraint()
        oc.header.frame_id = base_frame
        oc.link_name = self.target_link
        oc.orientation.x, oc.orientation.y, oc.orientation.z, oc.orientation.w = qx, qy, qz, qw
        oc.absolute_x_axis_tolerance = 0.08
        oc.absolute_y_axis_tolerance = 0.08
        oc.absolute_z_axis_tolerance = 0.08
        oc.weight = 1.0
        c.orientation_constraints.append(oc)

        req.goal_constraints.append(c)

        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options = PlanningOptions()
        goal.planning_options.plan_only = not self.execute_motion
        goal.planning_options.replan = False

        self.get_logger().info(
            f"[{stage_name}] {'EXEC' if self.execute_motion else 'PLAN-ONLY'} -> "
            f"{self.target_link} xyz=[{x*1000:.1f}, {y*1000:.1f}, {z*1000:.1f}] mm"
        )
        send_future = self.move_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=10.0)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(f"[{stage_name}] MoveGroup rejected goal!")
            return False

        res_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_future, timeout_sec=30.0)
        result = res_future.result()
        if result is None:
            self.get_logger().error(f"[{stage_name}] Timed out waiting for MoveGroup result!")
            return False

        err_code = int(result.result.error_code.val)
        if err_code != 1:  # MoveItErrorCodes.SUCCESS == 1
            self.get_logger().error(f"[{stage_name}] Failed with MoveIt error_code={err_code}")
            return False

        self.get_logger().info(f"[{stage_name}] SUCCESS")
        return True

    def run_pick_and_place_once(self) -> tuple[bool, str]:
        with self.lock:
            if self.busy:
                return False, "Executor is busy"
            if self.latest_locked is None or (time.monotonic() - self.latest_locked_time) > 5.0:
                return False, "No fresh locked grasp candidate on /estun/grasp/locked_candidate"
            snap = dict(self.latest_locked)
            self.busy = True

        try:
            cand = snap["candidate"]
            # Defense-in-depth hard TCP Z floor check
            z_floor = float(self.cfg["table_and_workspace"]["safe_grasp_z_min_m"])
            tcp_z = float(cand["tcp_grasp"]["xyz_m"][2])
            if tcp_z < z_floor:
                return False, f"Safety abort: TCP z={tcp_z:.4f} m < floor {z_floor:.4f} m"

            key_prefix = "flange" if self.target_link == "link6" else "tcp"
            pose_pre = cand[f"{key_prefix}_pregrasp"]
            pose_grasp = cand[f"{key_prefix}_grasp"]
            pose_lift = cand[f"{key_prefix}_lift"]

            # Build place pose in same target_link frame
            pcfg = self.cfg["place_pose_base"]
            r, p, y = [math.radians(float(v)) for v in pcfg["rpy_deg"]]
            T_base_place_tcp = make_transform(rot_from_rpy_rad(r, p, y), pcfg["xyz_m"])
            T_base_place_target = (
                T_base_place_tcp @ self.T_tcp_link6 if self.target_link == "link6" else T_base_place_tcp
            )
            pose_place = pose_dict_from_matrix(T_base_place_target)

            # Sequence
            self._send_gripper(close=False)
            if not self._move_to_pose("1_PREGRASP", pose_pre):
                return False, "PREGRASP planning/execution failed"
            if not self._move_to_pose("2_APPROACH", pose_grasp):
                return False, "APPROACH planning/execution failed"
            self._send_gripper(close=True)
            if not self._move_to_pose("3_LIFT", pose_lift):
                return False, "LIFT planning/execution failed"
            if not self._move_to_pose("4_PLACE", pose_place):
                return False, "PLACE planning/execution failed"
            self._send_gripper(close=False)
            return True, "Pick-and-place sequence completed"
        finally:
            with self.lock:
                self.busy = False

    def _on_trigger(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        ok, msg = self.run_pick_and_place_once()
        response.success = ok
        response.message = msg
        return response


def main() -> None:
    args = parse_args()
    rclpy.init()
    node = MoveItGraspExecutor(args)
    try:
        if args.once:
            node.get_logger().info("Waiting for a locked candidate on /estun/grasp/locked_candidate...")
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.2)
                if node.latest_locked is not None:
                    ok, msg = node.run_pick_and_place_once()
                    node.get_logger().info(f"Result: ok={ok} msg={msg}")
                    break
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
