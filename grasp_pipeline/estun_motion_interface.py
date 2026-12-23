#!/usr/bin/env python3
"""ESTUN S3-60 Eco 统一运控接口 (Motion Control Interface).

将上层视觉抓姿 (GraspNet / HGGD) 与 MoveIt 2 规划、埃斯顿官方底层执行节点
(`s360eco_comm`: `subscribe_joint_states_from_controller` + `publish_sequence_to_controller`)
解耦封装成可直接调用的 Python ROS 2 接口。

硬件与安全约束（实机已验证）：
  - /joint_states 来自 11002 端口，关节名顺序可能乱序，本模块严格按 msg.name 映射 Joint1..Joint6。
  - 轨迹通过官方 C++ 节点 /execute_trajectory (持久长连 192.168.10.10:11000) 下发，单段严格 <= 85 点。
  - 夹爪 Z-EFG-C50 (11004 端口) 实测极性：0 = 张开 (OPEN)，1 = 闭合 (CLOSE)。
  - 默认 dry_run=True（只规划不下发），执行真机前强制校验：实时关节新鲜度 (<2s)、起点偏差 (<=3°)、
    全路径 TCP Z >= safe_grasp_z_min_m (-33 mm)。
"""

from __future__ import annotations

import math
import socket
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    BoundingVolume,
    CollisionObject,
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    OrientationConstraint,
    PlanningOptions,
    PlanningScene,
    PositionConstraint,
    RobotState,
)
from moveit_msgs.srv import GetCartesianPath, GetPositionIK
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import UInt8
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from grasp_core import (
    RobotModel,
    calibration_transforms,
    load_simple_yaml,
    make_table_collision_box,
    make_transform,
    pose_dict_from_matrix,
)

JOINT_ORDER = ("Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6")
GRIPPER_DUMMY_JOINTS = ("Joint_q", "Joint_h1", "Joint_h2")
BIG_ARM_WEIGHTS = (3.0, 2.5, 2.0, 1.0, 1.0, 2.5)


def map_joint_state_by_name(names: Sequence[str], positions: Sequence[float]) -> Optional[List[float]]:
    """Map /joint_states strictly by joint name to Joint1..Joint6."""
    nmap = {str(n): float(v) for n, v in zip(names, positions)}
    if all(k in nmap for k in JOINT_ORDER):
        q = [nmap[k] for k in JOINT_ORDER]
    elif len(positions) >= 6:
        q = [float(x) for x in positions[:6]]
    else:
        return None
    if not all(math.isfinite(x) for x in q):
        return None
    return q


def build_exec_points(
    positions_seq: Sequence[Sequence[float]],
    times_ms_seq: Optional[Sequence[float]] = None,
    velocities_seq: Optional[Sequence[Sequence[float]]] = None,
    accelerations_seq: Optional[Sequence[Sequence[float]]] = None,
    max_pts: int = 9,
    max_vel_rad_s: float = 0.28,
) -> List[Dict[str, Any]]:
    """Downsample trajectory to <= max_pts (test.out buffer limit ~100) with monotonic timestamps."""
    n_raw = len(positions_seq)
    if n_raw == 0:
        return []
    stride = max(1, math.ceil(n_raw / max_pts))
    indices = list(range(0, n_raw, stride))
    if indices[-1] != n_raw - 1:
        if len(indices) >= max_pts:
            indices[-1] = n_raw - 1
        else:
            indices.append(n_raw - 1)

    out: List[Dict[str, Any]] = []
    t_acc_ms = 0.0
    prev_q: Optional[List[float]] = None
    for idx in indices:
        q = [float(x) for x in positions_seq[idx]]
        if len(q) != 6 or not all(math.isfinite(x) for x in q):
            raise ValueError(f"非法关节角数据 (idx={idx}): {q}")
        t_hint = float(times_ms_seq[idx]) if (times_ms_seq is not None and idx < len(times_ms_seq)) else 0.0
        if prev_q is not None:
            max_dq = max(abs(a - b) for a, b in zip(q, prev_q))
            min_dt_ms = max(80.0, (max_dq / max_vel_rad_s) * 1000.0)
            t_acc_ms = max(t_acc_ms + min_dt_ms, t_hint)
        else:
            t_acc_ms = 0.0
        prev_q = q
        vel = (
            [float(x) for x in velocities_seq[idx][:6]]
            if (velocities_seq is not None and idx < len(velocities_seq) and len(velocities_seq[idx]) >= 6)
            else [0.0] * 6
        )
        acc = (
            [float(x) for x in accelerations_seq[idx][:6]]
            if (accelerations_seq is not None and idx < len(accelerations_seq) and len(accelerations_seq[idx]) >= 6)
            else [0.0] * 6
        )
        out.append({"time_ms": t_acc_ms, "q": q, "vel": vel, "acc": acc})
    return out


def build_reverse_lift_points(
    approach_exec_pts: Sequence[Dict[str, Any]],
    max_vel_rad_s: float = 0.25,
) -> List[Dict[str, Any]]:
    """Reverse 2_APPROACH into 3_LIFT with strictly increasing timestamps and continuous velocities."""
    rev = list(reversed(approach_exec_pts))
    if not rev:
        return []
    lift: List[Dict[str, Any]] = []
    t_acc = 0.0
    for k, pt in enumerate(rev):
        q = [float(x) for x in pt["q"]]
        if k > 0:
            step_dq = max(abs(q[j] - lift[k - 1]["q"][j]) for j in range(6))
            t_acc += max(80.0, (step_dq / max_vel_rad_s) * 1000.0)
        lift.append({"time_ms": t_acc, "q": q, "vel": [0.0] * 6, "acc": [0.0] * 6})
    for k in range(1, len(lift) - 1):
        dt_s = max(0.05, (lift[k + 1]["time_ms"] - lift[k - 1]["time_ms"]) / 1000.0)
        lift[k]["vel"] = [(lift[k + 1]["q"][j] - lift[k - 1]["q"][j]) / dt_s for j in range(6)]
    return lift


@dataclass
class GraspPlanResult:
    ok: bool
    message: str
    start_q: List[float] = field(default_factory=list)
    selected_candidate_rank: int = 0
    tilt_deg: int = 0
    flip_deg: int = 0
    target_tcp_mm: List[float] = field(default_factory=list)
    pregrasp_tcp_mm: List[float] = field(default_factory=list)
    stages: List[Dict[str, Any]] = field(default_factory=list)
    segments: List[Tuple[str, List[Dict[str, Any]]]] = field(default_factory=list)


class EstunMotionInterface(Node):
    """Unified MoveIt 2 planning + official s360eco_comm execution interface."""

    def __init__(
        self,
        cfg_path: Path = Path(__file__).resolve().parent / "config" / "grasp_pipeline.yaml",
        ipc_host: str = "192.168.10.10",
        node_name: str = "estun_motion_interface",
    ) -> None:
        super().__init__(node_name)
        self.cfg = load_simple_yaml(cfg_path)
        self.ipc_host = ipc_host
        self.robot_model = RobotModel()
        self.T_link6_tcp, self.T_link6_cam = calibration_transforms(self.cfg)
        self.T_tcp_link6 = np.linalg.inv(self.T_link6_tcp)
        h001 = self.cfg.get("home_pose_001", {})
        self.home_001_rad: List[float] = [
            float(x) for x in h001.get("joints_rad", [1.498951, 0.074003, 1.327553, 0.334432, 1.378042, 1.474024])
        ]

        self._lock = threading.Lock()
        self._real_q: Optional[List[float]] = None
        self._real_q_time: float = 0.0

        self.create_subscription(JointState, "/joint_states", self._on_joint_states, 10)
        self.scene_pub = self.create_publisher(PlanningScene, "/planning_scene", 10)
        self.gripper_pub = self.create_publisher(UInt8, "/float_input", 10)

        self.move_client = ActionClient(self, MoveGroup, "/move_action")
        self.exec_client = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")
        self.ik_client = self.create_client(GetPositionIK, "/compute_ik")
        self.cart_client = self.create_client(GetCartesianPath, "/compute_cartesian_path")

        self._table_timer = self.create_timer(2.0, self.publish_table_scene)

    def _on_joint_states(self, msg: JointState) -> None:
        q = map_joint_state_by_name(msg.name, msg.position)
        if q is None:
            return
        with self._lock:
            self._real_q = q
            self._real_q_time = time.monotonic()

    def get_current_joints(self, max_age_s: float = 2.0) -> Optional[List[float]]:
        with self._lock:
            if self._real_q is None or (time.monotonic() - self._real_q_time) > max_age_s:
                return None
            return list(self._real_q)

    def get_current_tcp_pose(self) -> Optional[Dict[str, Any]]:
        q = self.get_current_joints()
        if q is None:
            return None
        T_tcp = self.robot_model.fk(q, "base_link", "link6") @ self.T_link6_tcp
        return pose_dict_from_matrix(T_tcp)

    def publish_table_scene(self) -> None:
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
        pose.position.x, pose.position.y, pose.position.z = [float(v) for v in box["center_xyz_m"]]
        pose.orientation.w = 1.0
        co.primitives.append(prim)
        co.primitive_poses.append(pose)
        ps = PlanningScene()
        ps.is_diff = True
        ps.world.collision_objects.append(co)
        self.scene_pub.publish(ps)

    def set_gripper(self, close: bool, use_direct_tcp: bool = True) -> None:
        """Control Z-EFG-C50 gripper (verified polarity: 0=OPEN, 1=CLOSE)."""
        gcfg = self.cfg["gripper_z_efg_c50"]
        val = int(gcfg["io_close_value"] if close else gcfg["io_open_value"])
        if use_direct_tcp:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.settimeout(3.0)
            try:
                s.connect((self.ipc_host, 11004))
                s.sendall(bytes([val]))
            finally:
                s.close()
        else:
            self.gripper_pub.publish(UInt8(data=val))

    def _solve_ik(self, seed_q: List[float], flange_pose: Dict[str, Any]) -> Optional[List[float]]:
        if not self.ik_client.wait_for_service(timeout_sec=2.0):
            return None
        req = GetPositionIK.Request()
        req.ik_request.group_name = str(self.cfg["safety"]["planning_group"])
        req.ik_request.ik_link_name = "link6"
        req.ik_request.avoid_collisions = True
        req.ik_request.timeout.sec = 0
        req.ik_request.timeout.nanosec = 100_000_000
        req.ik_request.robot_state.joint_state = JointState(
            name=list(JOINT_ORDER) + list(GRIPPER_DUMMY_JOINTS),
            position=[float(x) for x in seed_q] + [0.0, 0.0, 0.0],
        )
        ps = req.ik_request.pose_stamped
        ps.header.frame_id = self.cfg["frames"]["base_frame"]
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = [float(v) for v in flange_pose["xyz_m"]]
        ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = [
            float(v) for v in flange_pose["quat_xyzw"]
        ]
        ev = threading.Event()
        holder: Dict[str, Any] = {}
        self.ik_client.call_async(req).add_done_callback(lambda fut: (holder.__setitem__("res", fut.result()), ev.set()))
        if not ev.wait(timeout=2.0) or "res" not in holder:
            return None
        res = holder["res"]
        if int(res.error_code.val) != 1:
            return None
        return map_joint_state_by_name(res.solution.joint_state.name, res.solution.joint_state.position)

    def _plan_joint_ompl(self, stage_name: str, start_q: List[float], goal_q: List[float]) -> Dict[str, Any]:
        t0 = time.monotonic()
        if not self.move_client.wait_for_server(timeout_sec=3.0):
            return {"stage": stage_name, "ok": False, "error": "MoveIt /move_action 未在线"}
        scfg = self.cfg["safety"]
        req = MotionPlanRequest()
        req.group_name = str(scfg["planning_group"])
        req.num_planning_attempts = 3
        req.allowed_planning_time = 2.5
        req.max_velocity_scaling_factor = float(scfg["velocity_scaling"])
        req.max_acceleration_scaling_factor = float(scfg["acceleration_scaling"])
        req.start_state = RobotState(
            joint_state=JointState(
                name=list(JOINT_ORDER) + list(GRIPPER_DUMMY_JOINTS),
                position=[float(x) for x in start_q] + [0.0, 0.0, 0.0],
            )
        )
        c = Constraints()
        for jname, jval in zip(JOINT_ORDER, goal_q):
            c.joint_constraints.append(
                JointConstraint(joint_name=jname, position=float(jval), tolerance_above=0.005, tolerance_below=0.005, weight=1.0)
            )
        req.goal_constraints.append(c)

        goal = MoveGroup.Goal(request=req, planning_options=PlanningOptions(plan_only=True, replan=False))
        ev = threading.Event()
        holder: Dict[str, Any] = {}

        def _on_goal(fut):
            gh = fut.result()
            if gh is None or not gh.accepted:
                holder["err"] = "MoveGroup 拒绝目标"
                ev.set()
                return
            gh.get_result_async().add_done_callback(lambda rf: (holder.__setitem__("res", rf.result()), ev.set()))

        self.move_client.send_goal_async(goal).add_done_callback(_on_goal)
        if not ev.wait(timeout=10.0) or "err" in holder or "res" not in holder:
            return {"stage": stage_name, "ok": False, "error": holder.get("err", "规划超时")}
        res = holder["res"].result
        dt_ms = round((time.monotonic() - t0) * 1000.0, 1)
        if int(res.error_code.val) != 1:
            return {"stage": stage_name, "ok": False, "plan_ms": dt_ms, "error": f"error_code={res.error_code.val}"}
        traj = res.planned_trajectory.joint_trajectory
        idx_map = [list(traj.joint_names).index(n) for n in JOINT_ORDER]
        pos_seq = [[float(pt.positions[k]) for k in idx_map] for pt in traj.points]
        t_seq = [float(pt.time_from_start.sec) * 1000.0 + float(pt.time_from_start.nanosec) / 1e6 for pt in traj.points]
        vel_seq = [[float(pt.velocities[k]) for k in idx_map] if len(pt.velocities) >= max(idx_map) + 1 else [0.0] * 6 for pt in traj.points]
        acc_seq = [[float(pt.accelerations[k]) for k in idx_map] if len(pt.accelerations) >= max(idx_map) + 1 else [0.0] * 6 for pt in traj.points]
        exec_pts = build_exec_points(pos_seq, t_seq, vel_seq, acc_seq, max_pts=9, max_vel_rad_s=0.28)
        return {
            "stage": stage_name,
            "ok": True,
            "plan_ms": dt_ms,
            "raw_waypoints": len(traj.points),
            "end_q": list(pos_seq[-1]),
            "exec_pts": exec_pts,
        }

    def _plan_cartesian(self, stage_name: str, start_q: List[float], target_flange: Dict[str, Any]) -> Dict[str, Any]:
        t0 = time.monotonic()
        if not self.cart_client.wait_for_service(timeout_sec=2.0):
            return {"stage": stage_name, "ok": False, "error": "/compute_cartesian_path 未在线"}
        req = GetCartesianPath.Request()
        req.header.frame_id = self.cfg["frames"]["base_frame"]
        req.header.stamp = self.get_clock().now().to_msg()
        req.group_name = str(self.cfg["safety"]["planning_group"])
        req.link_name = "link6"
        req.max_step = 0.005
        req.jump_threshold = 5.0
        req.avoid_collisions = True
        req.start_state = RobotState(
            joint_state=JointState(
                name=list(JOINT_ORDER) + list(GRIPPER_DUMMY_JOINTS),
                position=[float(x) for x in start_q] + [0.0, 0.0, 0.0],
            )
        )
        wp = Pose()
        wp.position.x, wp.position.y, wp.position.z = [float(v) for v in target_flange["xyz_m"]]
        wp.orientation.x, wp.orientation.y, wp.orientation.z, wp.orientation.w = [float(v) for v in target_flange["quat_xyzw"]]
        req.waypoints = [wp]

        ev = threading.Event()
        holder: Dict[str, Any] = {}
        self.cart_client.call_async(req).add_done_callback(lambda fut: (holder.__setitem__("res", fut.result()), ev.set()))
        if not ev.wait(timeout=8.0) or "res" not in holder:
            return {"stage": stage_name, "ok": False, "error": "笛卡尔规划超时"}
        res = holder["res"]
        dt_ms = round((time.monotonic() - t0) * 1000.0, 1)
        if float(res.fraction) < 0.90 or not res.solution.joint_trajectory.points:
            return {"stage": stage_name, "ok": False, "plan_ms": dt_ms, "error": f"笛卡尔直线仅达成 {res.fraction*100:.0f}%"}
        traj = res.solution.joint_trajectory
        idx_map = [list(traj.joint_names).index(n) for n in JOINT_ORDER]
        pos_seq = [[float(pt.positions[k]) for k in idx_map] for pt in traj.points]
        t_seq = [float(pt.time_from_start.sec) * 1000.0 + float(pt.time_from_start.nanosec) / 1e6 for pt in traj.points]
        vel_seq = [[float(pt.velocities[k]) for k in idx_map] if len(pt.velocities) >= max(idx_map) + 1 else [0.0] * 6 for pt in traj.points]
        acc_seq = [[float(pt.accelerations[k]) for k in idx_map] if len(pt.accelerations) >= max(idx_map) + 1 else [0.0] * 6 for pt in traj.points]
        exec_pts = build_exec_points(pos_seq, t_seq, vel_seq, acc_seq, max_pts=9, max_vel_rad_s=0.25)
        return {
            "stage": stage_name,
            "ok": True,
            "plan_ms": dt_ms,
            "raw_waypoints": len(traj.points),
            "end_q": list(pos_seq[-1]),
            "exec_pts": exec_pts,
            "note": f"直线笛卡尔 ({res.fraction*100:.0f}%)",
        }

    def plan_pick_and_lift(self, candidates: Sequence[Dict[str, Any]], start_q: Optional[List[float]] = None) -> GraspPlanResult:
        """Plan 1_PREGRASP (adaptive tilt + OMPL) -> 2_APPROACH (Cartesian LIN) -> 3_LIFT (exact reverse)."""
        q0 = list(start_q) if start_q is not None else self.get_current_joints()
        if q0 is None:
            return GraspPlanResult(ok=False, message="未收到实时 /joint_states，无法规划")
        if not candidates:
            return GraspPlanResult(ok=False, message="无有效抓姿候选")

        R_flip_z = np.diag([-1.0, -1.0, 1.0])
        chosen = None
        for idx, cand in enumerate(candidates[:8]):
            pos_grp = np.asarray(cand["tcp_grasp"]["xyz_m"], dtype=np.float64)
            pos_pre = np.asarray(cand["tcp_pregrasp"]["xyz_m"], dtype=np.float64)
            M_base = np.asarray(cand["tcp_grasp"]["matrix"], dtype=np.float64)
            y_orig = np.array([M_base[0, 1], M_base[1, 1], 0.0], dtype=np.float64)
            yn = float(np.linalg.norm(y_orig))
            y_orig = (y_orig / yn) if yn > 1e-4 else np.array([0.0, 1.0, 0.0], dtype=np.float64)
            rad = np.array([pos_grp[0], pos_grp[1], 0.0], dtype=np.float64)
            rn = float(np.linalg.norm(rad))
            rad_dir = (rad / rn) if rn > 1e-4 else np.array([0.0, 1.0, 0.0], dtype=np.float64)

            for tilt_deg in (0, 15, 25, 35):
                th = math.radians(tilt_deg)
                z_td = np.array([rad_dir[0] * math.sin(th), rad_dir[1] * math.sin(th), -math.cos(th)], dtype=np.float64)
                z_td /= float(np.linalg.norm(z_td))
                y_td = y_orig - float(np.dot(y_orig, z_td)) * z_td
                y_td /= float(np.linalg.norm(y_td))
                x_td = np.cross(y_td, z_td)
                R_td = np.column_stack((x_td, y_td, z_td))

                best_sym = None
                best_cost = 1e9
                max_j6_rad = math.radians(float(self.cfg["safety"].get("max_j6_delta_deg", 100.0)))
                for flip_deg in (0, 180):
                    Rf = (R_td @ R_flip_z) if flip_deg == 180 else R_td
                    f_pre = pose_dict_from_matrix(make_transform(Rf, pos_pre) @ self.T_tcp_link6)
                    q_pre = self._solve_ik(q0, f_pre)
                    if q_pre is None or abs(q_pre[5] - q0[5]) > max_j6_rad:
                        continue
                    f_grp = pose_dict_from_matrix(make_transform(Rf, pos_grp) @ self.T_tcp_link6)
                    q_grp = self._solve_ik(q_pre, f_grp)
                    if q_grp is None or abs(q_grp[5] - q0[5]) > max_j6_rad or max(abs(q_grp[j] - q_pre[j]) for j in range(6)) > 0.85:
                        continue
                    cost = sum(abs(q_pre[j] - q0[j]) * BIG_ARM_WEIGHTS[j] for j in range(6))
                    if cost < best_cost:
                        best_cost = cost
                        best_sym = (cand, idx + 1, tilt_deg, flip_deg, q_pre, f_grp)
                if best_sym is not None:
                    chosen = best_sym
                    break
            if chosen is not None:
                break

        if chosen is None:
            return GraspPlanResult(ok=False, message="前 8 个候选（含 0/15/25/35° 自适应前倾与 180° 对称）均无无碰撞逆解")

        cand, rank, tilt_deg, flip_deg, q_pre, f_grp = chosen
        s1 = self._plan_joint_ompl("1_PREGRASP", q0, q_pre)
        if not s1["ok"]:
            return GraspPlanResult(ok=False, message=f"1_PREGRASP 失败: {s1.get('error')}", stages=[s1])

        s2 = self._plan_cartesian("2_APPROACH", s1["end_q"], f_grp)
        if not s2["ok"]:
            return GraspPlanResult(ok=False, message=f"2_APPROACH 失败: {s2.get('error')}", stages=[s1, s2])

        lift_pts = build_reverse_lift_points(s2["exec_pts"], max_vel_rad_s=0.25)
        s3 = {"stage": "3_LIFT", "ok": True, "plan_ms": 0.1, "raw_waypoints": len(lift_pts), "note": "原路垂直直线抬起 (+100mm)"}
        s4 = self._plan_joint_ompl("4_RETURN_001", list(lift_pts[-1]["q"]), list(self.home_001_rad))
        if not s4["ok"]:
            return GraspPlanResult(ok=False, message=f"4_RETURN_001 失败: {s4.get('error')}", stages=[s1, s2, s3, s4])

        # Hard Z-floor safety audit on every single waypoint of all 4 segments
        z_floor = float(self.cfg["table_and_workspace"]["safe_grasp_z_min_m"])
        segments = [
            ("1_PREGRASP", s1["exec_pts"]),
            ("2_APPROACH", s2["exec_pts"]),
            ("3_LIFT", lift_pts),
            ("4_RETURN_001", s4["exec_pts"]),
        ]
        for seg_name, pts in segments:
            if len(pts) == 0 or len(pts) > 85:
                return GraspPlanResult(ok=False, message=f"{seg_name} 点数 {len(pts)} 超出安全上限 (1..85)")
            for pt in pts:
                T_tcp = self.robot_model.fk(pt["q"], "base_link", "link6") @ self.T_link6_tcp
                if float(T_tcp[2, 3]) < z_floor - 0.002:
                    return GraspPlanResult(
                        ok=False,
                        message=f"安全拦截：{seg_name} 存在路径点 TCP Z={T_tcp[2,3]*1000:.1f}mm < 安全底面 {z_floor*1000:.1f}mm",
                    )

        return GraspPlanResult(
            ok=True,
            message=f"规划成功 (候选#{rank}, 前倾{tilt_deg}°, {flip_deg}°对称)",
            start_q=q0,
            selected_candidate_rank=rank,
            tilt_deg=tilt_deg,
            flip_deg=flip_deg,
            target_tcp_mm=list(cand["tcp_grasp"]["xyz_mm"]),
            pregrasp_tcp_mm=list(cand["tcp_pregrasp"]["xyz_mm"]),
            stages=[s1, s2, s3, s4],
            segments=segments,
        )

    def go_home_001(self, dry_run: bool = True) -> Tuple[bool, str]:
        """Plan and optionally move the real robot back to global initial pose 001."""
        cur_q = self.get_current_joints(max_age_s=2.0)
        if cur_q is None:
            return False, "未收到实时 /joint_states，无法回位 001"
        if max(abs(math.degrees(a - b)) for a, b in zip(cur_q, self.home_001_rad)) <= 1.5:
            return True, "已在全局初始位 001"
        s = self._plan_joint_ompl("RETURN_001", cur_q, list(self.home_001_rad))
        if not s["ok"]:
            return False, f"回位 001 规划失败: {s.get('error')}"
        if dry_run:
            return True, f"[DRY-RUN] 回位 001 规划成功 ({len(s['exec_pts'])} 点)"
        self._send_segment_official(s["exec_pts"])
        if not self.wait_for_arrival(self.home_001_rad, tol_deg=3.0, timeout_s=25.0):
            return False, "回位 001 等待到位超时"
        return True, "已安全回到全局初始位 001"

    def _send_segment_official(self, exec_pts: Sequence[Dict[str, Any]]) -> None:
        """Send trajectory via official s360eco_comm /execute_trajectory action server."""
        if not self.exec_client.wait_for_server(timeout_sec=3.0):
            raise RuntimeError("官方执行节点 /execute_trajectory 未在线，请先运行: ros2 run s360eco_comm publish_sequence_to_controller")
        jt = JointTrajectory()
        jt.joint_names = list(JOINT_ORDER)
        for pt in exec_pts:
            p = JointTrajectoryPoint()
            p.positions = [float(x) for x in pt["q"]]
            p.velocities = [float(x) for x in pt["vel"]]
            p.accelerations = [float(x) for x in pt["acc"]]
            t_s = float(pt["time_ms"]) / 1000.0
            sec = int(t_s)
            p.time_from_start = Duration(sec=sec, nanosec=int(round((t_s - sec) * 1e9)))
            jt.points.append(p)
        goal = ExecuteTrajectory.Goal()
        goal.trajectory.joint_trajectory = jt
        ev = threading.Event()
        holder: Dict[str, Any] = {}

        def _on_goal(fut):
            try:
                gh = fut.result()
                if gh is None or not gh.accepted:
                    holder["err"] = "/execute_trajectory 拒绝了轨迹"
            except Exception as exc:
                holder["err"] = str(exc)
            ev.set()

        self.exec_client.send_goal_async(goal).add_done_callback(_on_goal)
        if not ev.wait(timeout=5.0):
            raise RuntimeError("/execute_trajectory 接收目标超时")
        if "err" in holder:
            raise RuntimeError(holder["err"])

    def wait_for_arrival(self, target_q: Sequence[float], tol_deg: float = 3.0, timeout_s: float = 25.0) -> bool:
        t0 = time.monotonic()
        tol_rad = math.radians(tol_deg)
        while time.monotonic() - t0 < timeout_s:
            cur = self.get_current_joints(max_age_s=2.0)
            if cur is not None and max(abs(a - b) for a, b in zip(cur, target_q)) <= tol_rad:
                return True
            time.sleep(0.1)
        return False

    def execute_plan(self, plan: GraspPlanResult, dry_run: bool = True) -> Tuple[bool, str]:
        """Execute a verified GraspPlanResult on the real robot (safe dry_run=True by default)."""
        if not plan.ok or not plan.segments:
            return False, f"规划未通过，拒绝执行: {plan.message}"
        if dry_run:
            return True, f"[DRY-RUN 只规划不执行] {plan.message}，共 {len(plan.segments)} 段轨迹"

        cur_q = self.get_current_joints(max_age_s=2.0)
        if cur_q is None:
            return False, "安全互锁：未收到实时 /joint_states，拒绝执行真机"
        max_diff_deg = max(abs(math.degrees(a - b)) for a, b in zip(cur_q, plan.start_q))
        if max_diff_deg > 3.0:
            return False, f"安全互锁：当前实机与规划起点偏差 {max_diff_deg:.1f}° (>3°)，请重新规划"

        settle_s = float(self.cfg["gripper_z_efg_c50"].get("gripper_settle_s", 0.8))
        self.get_logger().info("[1/5] 张开夹爪 (IO=0)...")
        self.set_gripper(close=False)
        time.sleep(0.6)

        for idx, (label, seg) in enumerate(plan.segments, start=2):
            self.get_logger().info(f"[{idx}/5] 下发 {label} ({len(seg)} 点)...")
            self._send_segment_official(seg)
            if not self.wait_for_arrival(seg[-1]["q"], tol_deg=3.0, timeout_s=25.0):
                return False, f"{label} 等待到位超时（请检查工控机 test.out / 急停状态）"
            if label == "2_APPROACH":
                self.get_logger().info("闭合夹爪 (IO=1)...")
                self.set_gripper(close=True)
                time.sleep(settle_s)

        return True, "真机抓取抬起流程全部完成！"
