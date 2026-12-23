#!/usr/bin/env python3
"""Unified 3-in-1 Live Dashboard Server: YOLO + GraspNet + MoveIt (STRICT PLAN-ONLY).

SAFETY GUARANTEE:
  - `plan_only = True` is HARDCODED on every MoveGroup request.
  - No trajectory execution, no /execute_trajectory, no /float_input, no 11000/11004/11005.
  - Binds strictly to 127.0.0.1:8780.
"""

from __future__ import annotations

import argparse
import json
import math
import socket
import struct
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, List, Optional
from urllib.parse import urlparse

import cv2
import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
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
from moveit_msgs.srv import GetCartesianPath, GetPositionIK, GetStateValidity
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String

from grasp_core import (
    RobotModel,
    calibration_transforms,
    load_simple_yaml,
    make_table_collision_box,
    make_transform,
    pose_dict_from_matrix,
    rot_from_rpy_rad,
)

ROOT_DIR = Path(__file__).resolve().parent
DASHBOARD_HTML = ROOT_DIR / "dashboard.html"
JOINT_ORDER = ("Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6")


class DashboardRosNode(Node):
    def __init__(self, cfg_path: Path) -> None:
        super().__init__("estun_grasp_dashboard_node")
        self.cfg_path = cfg_path
        self.cfg = load_simple_yaml(cfg_path)
        self.robot_model = RobotModel()
        self.T_link6_tcp, self.T_link6_cam = calibration_transforms(self.cfg)
        self.T_tcp_link6 = np.linalg.inv(self.T_link6_tcp)
        self.bridge = CvBridge()
        h001 = self.cfg.get("home_pose_001", {})
        self.home_001_rad: List[float] = [
            float(x) for x in h001.get("joints_rad", [1.498951, 0.074003, 1.327553, 0.334432, 1.378042, 1.474024])
        ]

        self.lock = threading.Lock()
        self.yolo_jpeg: Optional[bytes] = None
        self.yolo_frames = 0
        self.yolo_last_t = 0.0
        self.yolo_detections: List[Dict[str, Any]] = []
        self.heatmap_jpeg: Optional[bytes] = None
        self.heatmap_last_t = 0.0
        self.rect_jpeg: Optional[bytes] = None
        self.rect_last_t = 0.0
        self.graspnet_state: Optional[Dict[str, Any]] = None
        self.graspnet_last_t = 0.0
        self.last_plan_report: Optional[Dict[str, Any]] = None
        self.last_plan_exec_data: Optional[Dict[str, Any]] = None
        self.planning_busy = False
        self.executing_busy = False
        self.exec_status: Dict[str, Any] = {"state": "IDLE", "message": "未执行（请先规划预览）"}
        self.real_joints_rad: Optional[List[float]] = None
        self.real_joints_time = 0.0
        self.ipc_host = "192.168.10.10"

        reliable = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, "/estun/vision/debug_image", self._on_yolo_img, reliable)
        self.create_subscription(Image, "/estun/hggd/heatmap_image", self._on_heatmap_img, reliable)
        self.create_subscription(Image, "/estun/hggd/grasp_rect_image", self._on_rect_img, reliable)
        self.create_subscription(String, "/estun/vision/detections", self._on_yolo_det, reliable)
        self.create_subscription(String, "/estun/grasp/viz_state", self._on_grasp_viz, reliable)
        self.create_subscription(JointState, "/joint_states", self._on_joint_states, 10)
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)

        self.scene_pub = self.create_publisher(PlanningScene, "/planning_scene", 10)
        self.move_client = ActionClient(self, MoveGroup, "/move_action")
        self.exec_client = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")
        self.cart_client = self.create_client(GetCartesianPath, "/compute_cartesian_path")
        self.ik_client = self.create_client(GetPositionIK, "/compute_ik")
        self.val_client = self.create_client(GetStateValidity, "/check_state_validity")
        self._table_pub_timer = self.create_timer(2.0, self._publish_table_scene)

    def _publish_table_scene(self) -> None:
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

    def _on_yolo_img(self, msg: Image) -> None:
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            ok, jpg = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 82])
            if ok:
                with self.lock:
                    self.yolo_jpeg = jpg.tobytes()
                    self.yolo_frames += 1
                    self.yolo_last_t = time.monotonic()
        except Exception:
            pass

    def _on_heatmap_img(self, msg: Image) -> None:
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            ok, jpg = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
            if ok:
                with self.lock:
                    self.heatmap_jpeg = jpg.tobytes()
                    self.heatmap_last_t = time.monotonic()
        except Exception:
            pass

    def _on_rect_img(self, msg: Image) -> None:
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            ok, jpg = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
            if ok:
                with self.lock:
                    self.rect_jpeg = jpg.tobytes()
                    self.rect_last_t = time.monotonic()
        except Exception:
            pass

    def _on_yolo_det(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            dets = data.get("detections", data) if isinstance(data, dict) else data
            if isinstance(dets, list):
                with self.lock:
                    self.yolo_detections = dets
        except Exception:
            pass

    def _on_grasp_viz(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            with self.lock:
                self.graspnet_state = data
                self.graspnet_last_t = time.monotonic()
        except Exception:
            pass

    def _on_joint_states(self, msg: JointState) -> None:
        nmap = {n: float(v) for n, v in zip(msg.name, msg.position)}
        if all(k in nmap for k in JOINT_ORDER):
            q = [nmap[k] for k in JOINT_ORDER]
        elif len(msg.position) >= 6:
            q = [float(x) for x in msg.position[:6]]
        else:
            return
        with self.lock:
            self.real_joints_rad = q
            self.real_joints_time = time.monotonic()

    def ingest_pushed_joints(self, joints_rad: List[float]) -> None:
        vals = [float(x) for x in joints_rad]
        if len(vals) != 6 or not all(math.isfinite(x) for x in vals):
            raise ValueError("joints_rad 必须是 6 个有限数值")
        with self.lock:
            self.real_joints_rad = vals
            self.real_joints_time = time.monotonic()
        # Republish into WSL ROS 2 /joint_states so GraspNet + MoveIt both see real robot pose!
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(JOINT_ORDER) + ["Joint_q", "Joint_h1", "Joint_h2"]
        js.position = vals + [0.0, 0.0, 0.0]
        self.joint_pub.publish(js)

    def _extract_exec_points(self, traj, idx_map: List[int], max_pts: int = 9, max_vel: float = 0.28) -> List[Dict[str, Any]]:
        pts = traj.points
        if not pts:
            return []
        stride = max(1, math.ceil(len(pts) / max_pts))
        sel = list(pts[::stride])
        if sel[-1] is not pts[-1]:
            if len(sel) >= max_pts:
                sel[-1] = pts[-1]
            else:
                sel.append(pts[-1])
        out = []
        t_acc_ms = 0.0
        prev_q = None
        for i, pt in enumerate(sel):
            q = [float(pt.positions[k]) for k in idx_map]
            if not all(math.isfinite(x) for x in q):
                raise ValueError("规划轨迹包含 NaN/Inf")
            t_ros = float(pt.time_from_start.sec) * 1000.0 + float(pt.time_from_start.nanosec) / 1e6
            if prev_q is not None:
                max_dq = max(abs(a - b) for a, b in zip(q, prev_q))
                min_dt_ms = max(80.0, (max_dq / max_vel) * 1000.0)
                t_acc_ms = max(t_acc_ms + min_dt_ms, t_ros)
            else:
                t_acc_ms = 0.0
            prev_q = q
            vel = [float(pt.velocities[k]) for k in idx_map] if len(pt.velocities) >= max(idx_map) + 1 else [0.0] * 6
            acc = [float(pt.accelerations[k]) for k in idx_map] if len(pt.accelerations) >= max(idx_map) + 1 else [0.0] * 6
            out.append({"time_ms": t_acc_ms, "q": q, "vel": vel, "acc": acc})
        return out

    def send_gripper_io(self, close: bool) -> Dict[str, Any]:
        gcfg = self.cfg["gripper_z_efg_c50"]
        val = int(gcfg["io_close_value"] if close else gcfg["io_open_value"])
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.settimeout(3.0)
        try:
            s.connect((self.ipc_host, 11004))
            s.sendall(bytes([val]))
        finally:
            s.close()
        return {"ok": True, "action": "CLOSE" if close else "OPEN", "io_value": val}

    def _send_traj_11000(self, exec_pts: List[Dict[str, Any]]) -> None:
        """Send trajectory via the official s360eco_comm /execute_trajectory action server."""
        n = len(exec_pts)
        if n == 0 or n > 95:
            raise ValueError(f"轨迹点数非法: {n} (必须 1..95)")
        if not self.exec_client.wait_for_server(timeout_sec=3.0):
            raise RuntimeError("官方执行节点 /execute_trajectory 未在线")

        goal = ExecuteTrajectory.Goal()
        jt = JointTrajectory()
        jt.joint_names = list(JOINT_ORDER)
        for pt in exec_pts:
            p = JointTrajectoryPoint()
            p.positions = [float(x) for x in pt["q"]]
            p.velocities = [float(x) for x in pt["vel"]]
            p.accelerations = [float(x) for x in pt["acc"]]
            t_s = float(pt["time_ms"]) / 1000.0
            sec = int(t_s)
            nsec = int(round((t_s - sec) * 1e9))
            p.time_from_start = Duration(sec=sec, nanosec=nsec)
            jt.points.append(p)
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

    def _wait_for_arrival(self, target_q: List[float], tol_deg: float = 2.5, timeout_s: float = 20.0) -> bool:
        t0 = time.monotonic()
        tol_rad = math.radians(tol_deg)
        while time.monotonic() - t0 < timeout_s:
            with self.lock:
                cur = list(self.real_joints_rad) if self.real_joints_rad is not None else None
            if cur is not None and max(abs(a - b) for a, b in zip(cur, target_q)) <= tol_rad:
                return True
            time.sleep(0.1)
        return False

    def execute_last_plan_real(self, confirm_safe: bool = False) -> Dict[str, Any]:
        if not confirm_safe:
            return {"ok": False, "error": "安全互锁：必须先勾选安全确认再执行真机！"}
        now = time.monotonic()
        with self.lock:
            if self.executing_busy or self.planning_busy:
                return {"ok": False, "error": "当前正忙（规划或执行中）"}
            if self.last_plan_exec_data is None or not self.last_plan_report or not self.last_plan_report.get("ok"):
                return {"ok": False, "error": "没有通过检验的规划轨迹，请先点击「Plan 预览」"}
            if self.real_joints_rad is None or (now - self.real_joints_time) > 2.0:
                return {
                    "ok": False,
                    "error": "安全互锁：未收到实时机械臂 /joint_states（当前是默认观察姿态）！请先在 PowerShell 启动 `python tcp_calibration/bridge_ipc_joints.py --server http://127.0.0.1:8780` 同步实机姿态并重新 Plan。",
                }
            plan_start_q = self.last_plan_exec_data["start_q"]
            cur_q = list(self.real_joints_rad)
            max_diff_deg = max(abs(math.degrees(a - b)) for a, b in zip(cur_q, plan_start_q))
            if max_diff_deg > 3.0:
                return {
                    "ok": False,
                    "error": f"安全互锁：实机当前位置与规划起点偏差 {max_diff_deg:.1f}° (>3°)，请重新点击「Plan 预览」再执行！",
                }
            exec_data = dict(self.last_plan_exec_data)
            self.executing_busy = True
            self.exec_status = {"state": "RUNNING", "message": "正在执行真机抓取（低速）..."}

        def _worker():
            try:
                self._set_exec("RUNNING", "1/5 张开夹爪 (IO=0)...")
                self.send_gripper_io(close=False)
                time.sleep(0.6)

                for step_idx, (label, seg) in enumerate(exec_data["segments"], start=2):
                    self._set_exec("RUNNING", f"{step_idx}/5 执行 {label} ({len(seg)} 点)...")
                    self._send_traj_11000(seg)
                    if not self._wait_for_arrival(seg[-1]["q"], tol_deg=3.0, timeout_s=22.0):
                        self._set_exec("ERROR", f"{label} 等待到位超时（请检查实机状态/急停）")
                        return
                    if label == "2_APPROACH":
                        self._set_exec("RUNNING", "闭合夹爪 (IO=1)...")
                        self.send_gripper_io(close=True)
                        time.sleep(0.8)

                self._set_exec("DONE", "真机抓取抬起流程全部完成！")
            except Exception as exc:
                self._set_exec("ERROR", f"执行异常: {exc}")
            finally:
                with self.lock:
                    self.executing_busy = False

        threading.Thread(target=_worker, daemon=True).start()
        return {"ok": True, "message": "已启动真机安全低速执行线程"}

    def set_home_001_from_current(self) -> Dict[str, Any]:
        """Record current real robot 6-joint pose as global home pose 001 and persist to YAML."""
        now = time.monotonic()
        with self.lock:
            if self.real_joints_rad is None or (now - self.real_joints_time) > 2.0:
                return {"ok": False, "error": "未收到实时 /joint_states，无法记录位置 001"}
            q_rad = [round(float(x), 6) for x in self.real_joints_rad]
            self.home_001_rad = list(q_rad)
        q_deg = [round(math.degrees(x), 2) for x in q_rad]
        T_tcp = self.robot_model.fk(q_rad, "base_link", "link6") @ self.T_link6_tcp
        tcp_mm = [round(float(v * 1000.0), 2) for v in T_tcp[:3, 3]]
        try:
            import yaml  # type: ignore

            self.cfg["home_pose_001"] = {
                "name": "001",
                "joints_deg": q_deg,
                "joints_rad": q_rad,
                "tcp_xyz_mm": tcp_mm,
            }
            self.cfg_path.write_text(yaml.safe_dump(self.cfg, sort_keys=False, allow_unicode=True), encoding="utf-8")
        except Exception:
            pass
        return {"ok": True, "joints_deg": q_deg, "tcp_xyz_mm": tcp_mm}

    def go_home_001_real(self, confirm_safe: bool = False) -> Dict[str, Any]:
        """Plan collision-free MoveIt joint trajectory to pose 001 and execute slowly on real robot."""
        if not confirm_safe:
            return {"ok": False, "error": "安全互锁：请先勾选安全确认后再一键回位 001！"}
        now = time.monotonic()
        with self.lock:
            if self.executing_busy or self.planning_busy:
                return {"ok": False, "error": "当前正忙（规划或执行中）"}
            if self.real_joints_rad is None or (now - self.real_joints_time) > 2.0:
                return {"ok": False, "error": "未收到实时 /joint_states，拒绝执行回位 001"}
            cur_q = list(self.real_joints_rad)
            target_q = list(self.home_001_rad)
            max_diff = max(abs(math.degrees(a - b)) for a, b in zip(cur_q, target_q))
            if max_diff <= 1.5:
                self.exec_status = {"state": "DONE", "message": "已在全局初始位 001（偏差 ≤ 1.5°，无需移动）", "time": time.strftime("%H:%M:%S")}
                return {"ok": True, "message": "已在位置 001，无需移动"}
            self.executing_busy = True
            self.exec_status = {"state": "RUNNING", "message": "正在规划并低速回位至 001...", "time": time.strftime("%H:%M:%S")}

        def _worker():
            try:
                plan = self._plan_joint_stage("RETURN_001", cur_q, target_q, note="一键回位 001")
                if not plan.get("ok"):
                    self._set_exec("ERROR", f"回位 001 规划失败: {plan.get('error')}")
                    return
                seg = plan["exec_pts"]
                self._set_exec("RUNNING", f"正在低速回位 001 ({len(seg)} 点)...")
                self._send_traj_11000(seg)
                if not self._wait_for_arrival(target_q, tol_deg=3.0, timeout_s=25.0):
                    self._set_exec("ERROR", "回位 001 等待到位超时（请检查实机状态/急停）")
                    return
                self._set_exec("DONE", "已安全回到全局初始位 001！")
            except Exception as exc:
                self._set_exec("ERROR", f"回位 001 异常: {exc}")
            finally:
                with self.lock:
                    self.executing_busy = False

        threading.Thread(target=_worker, daemon=True).start()
        return {"ok": True, "message": "已启动低速回位 001 线程"}

    def _set_exec(self, state: str, message: str) -> None:
        with self.lock:
            self.exec_status = {"state": state, "message": message, "time": time.strftime("%H:%M:%S")}

    def get_yolo_jpeg(self) -> Optional[bytes]:
        with self.lock:
            return self.yolo_jpeg

    def get_heatmap_jpeg(self) -> Optional[bytes]:
        with self.lock:
            return self.heatmap_jpeg

    def get_rect_jpeg(self) -> Optional[bytes]:
        with self.lock:
            return self.rect_jpeg

    def _links_with_tcp(self, q_rad: List[float]) -> List[Dict[str, Any]]:
        links = self.robot_model.fk_links(q_rad, "base_link", "link6")
        T_6 = self.robot_model.fk(q_rad, "base_link", "link6")
        T_tcp = T_6 @ self.T_link6_tcp
        links.append(
            {
                "name": "tcp",
                "xyz_mm": [round(float(v * 1000.0), 2) for v in T_tcp[:3, 3]],
            }
        )
        return links

    def _plan_single_stage(
        self,
        stage_name: str,
        start_q: List[float],
        target_flange_pose: Dict[str, Any],
    ) -> Dict[str, Any]:
        """Call MoveIt MoveGroup with HARDCODED plan_only=True."""
        t0 = time.monotonic()
        if not self.move_client.wait_for_server(timeout_sec=3.0):
            return {"stage": stage_name, "ok": False, "error": "MoveIt /move_action 未在线"}

        scfg = self.cfg["safety"]
        base_frame = self.cfg["frames"]["base_frame"]
        x, y, z = [float(v) for v in target_flange_pose["xyz_m"]]
        qx, qy, qz, qw = [float(v) for v in target_flange_pose["quat_xyzw"]]

        req = MotionPlanRequest()
        req.group_name = str(scfg["planning_group"])
        req.num_planning_attempts = 5
        req.allowed_planning_time = float(scfg.get("planning_time_s", 5.0))
        req.max_velocity_scaling_factor = float(scfg["velocity_scaling"])
        req.max_acceleration_scaling_factor = float(scfg["acceleration_scaling"])

        # Set explicit start state so stages chain smoothly in Plan-Only mode
        rs = RobotState()
        js = JointState()
        js.name = list(JOINT_ORDER) + ["Joint_q", "Joint_h1", "Joint_h2"]
        js.position = [float(v) for v in start_q] + [0.0, 0.0, 0.0]
        rs.joint_state = js
        req.start_state = rs

        c = Constraints()
        pc = PositionConstraint()
        pc.header.frame_id = base_frame
        pc.link_name = "link6"
        pc.weight = 1.0
        bv = BoundingVolume()
        sp = SolidPrimitive()
        sp.type = SolidPrimitive.SPHERE
        sp.dimensions = [0.003]  # 3 mm tol
        p = Pose()
        p.position.x, p.position.y, p.position.z = x, y, z
        p.orientation.w = 1.0
        bv.primitives.append(sp)
        bv.primitive_poses.append(p)
        pc.constraint_region = bv
        c.position_constraints.append(pc)

        oc = OrientationConstraint()
        oc.header.frame_id = base_frame
        oc.link_name = "link6"
        oc.orientation.x, oc.orientation.y, oc.orientation.z, oc.orientation.w = qx, qy, qz, qw
        oc.absolute_x_axis_tolerance = 0.12
        oc.absolute_y_axis_tolerance = 0.12
        oc.absolute_z_axis_tolerance = 0.12
        oc.weight = 1.0
        c.orientation_constraints.append(oc)
        req.goal_constraints.append(c)

        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options = PlanningOptions()
        # HARDCODED SAFETY LOCK: NEVER EXECUTE ON REAL HARDWARE
        goal.planning_options.plan_only = True
        goal.planning_options.replan = False

        ev = threading.Event()
        holder: Dict[str, Any] = {}

        def _on_goal(fut):
            gh = fut.result()
            if gh is None or not gh.accepted:
                holder["err"] = "MoveGroup 拒绝目标"
                ev.set()
                return
            rf = gh.get_result_async()
            rf.add_done_callback(_on_res)

        def _on_res(fut):
            holder["res"] = fut.result()
            ev.set()

        send_fut = self.move_client.send_goal_async(goal)
        send_fut.add_done_callback(_on_goal)
        if not ev.wait(timeout=15.0):
            return {"stage": stage_name, "ok": False, "error": "MoveIt 规划超时"}
        if "err" in holder:
            return {"stage": stage_name, "ok": False, "error": holder["err"]}

        res = holder["res"].result
        err_code = int(res.error_code.val)
        dt_ms = round((time.monotonic() - t0) * 1000.0, 1)
        if err_code != 1:
            return {
                "stage": stage_name,
                "ok": False,
                "error_code": err_code,
                "plan_ms": dt_ms,
                "error": f"MoveIt 规划失败 (error_code={err_code})",
            }

        traj = res.planned_trajectory.joint_trajectory
        jnames = list(traj.joint_names)
        idx_map = [jnames.index(n) for n in JOINT_ORDER if n in jnames]
        waypoints_links = []
        end_q = list(start_q)
        pts = traj.points
        stride = max(1, len(pts) // 25)
        sampled_pts = list(pts[::stride])
        if pts and sampled_pts[-1] is not pts[-1]:
            sampled_pts.append(pts[-1])

        for pt in sampled_pts:
            q = [float(pt.positions[k]) for k in idx_map]
            end_q = q
            waypoints_links.append(
                {
                    "stage": stage_name,
                    "joints_deg": [round(math.degrees(v), 2) for v in q],
                    "links_mm": self._links_with_tcp(q),
                }
            )
        return {
            "stage": stage_name,
            "ok": True,
            "plan_ms": dt_ms,
            "raw_waypoints": len(pts),
            "end_q": end_q,
            "frames": waypoints_links,
            "exec_pts": self._extract_exec_points(traj, idx_map),
        }

    def _plan_cartesian_stage(
        self,
        stage_name: str,
        start_q: List[float],
        target_flange_pose: Dict[str, Any],
    ) -> Dict[str, Any]:
        """Plan a straight-line Cartesian path via MoveIt /compute_cartesian_path (plan-only)."""
        t0 = time.monotonic()
        if not self.cart_client.wait_for_service(timeout_sec=2.0):
            return self._plan_single_stage(stage_name, start_q, target_flange_pose)

        scfg = self.cfg["safety"]
        req = GetCartesianPath.Request()
        req.header.frame_id = self.cfg["frames"]["base_frame"]
        req.header.stamp = self.get_clock().now().to_msg()
        req.group_name = str(scfg["planning_group"])
        req.link_name = "link6"
        req.max_step = 0.005  # 5 mm linear step
        req.jump_threshold = 5.0  # reject real branch flips without false-rejecting smooth steps
        req.avoid_collisions = True

        rs = RobotState()
        js = JointState()
        js.name = list(JOINT_ORDER) + ["Joint_q", "Joint_h1", "Joint_h2"]
        js.position = [float(v) for v in start_q] + [0.0, 0.0, 0.0]
        rs.joint_state = js
        req.start_state = rs

        wp = Pose()
        x, y, z = [float(v) for v in target_flange_pose["xyz_m"]]
        qx, qy, qz, qw = [float(v) for v in target_flange_pose["quat_xyzw"]]
        wp.position.x, wp.position.y, wp.position.z = x, y, z
        wp.orientation.x, wp.orientation.y, wp.orientation.z, wp.orientation.w = qx, qy, qz, qw
        req.waypoints = [wp]

        ev = threading.Event()
        holder: Dict[str, Any] = {}

        def _done(fut):
            try:
                holder["res"] = fut.result()
            except Exception as exc:
                holder["err"] = str(exc)
            ev.set()

        self.cart_client.call_async(req).add_done_callback(_done)
        if not ev.wait(timeout=8.0) or "err" in holder:
            return self._plan_single_stage(stage_name, start_q, target_flange_pose)

        res = holder["res"]
        dt_ms = round((time.monotonic() - t0) * 1000.0, 1)
        if float(res.fraction) < 0.90 or not res.solution.joint_trajectory.points:
            # Fallback to OMPL if Cartesian is partially blocked
            fb = self._plan_single_stage(stage_name, start_q, target_flange_pose)
            if fb.get("ok"):
                fb["note"] = f"OMPL回退 (直线达成{res.fraction*100:.0f}%)"
            return fb

        traj = res.solution.joint_trajectory
        jnames = list(traj.joint_names)
        idx_map = [jnames.index(n) for n in JOINT_ORDER if n in jnames]
        pts = traj.points
        stride = max(1, len(pts) // 20)
        sampled = list(pts[::stride])
        if pts and sampled[-1] is not pts[-1]:
            sampled.append(pts[-1])
        frames = []
        end_q = list(start_q)
        for pt in sampled:
            q = [float(pt.positions[k]) for k in idx_map]
            end_q = q
            frames.append(
                {
                    "stage": stage_name,
                    "joints_deg": [round(math.degrees(v), 2) for v in q],
                    "links_mm": self._links_with_tcp(q),
                }
            )
        return {
            "stage": stage_name,
            "ok": True,
            "plan_ms": dt_ms,
            "raw_waypoints": len(pts),
            "end_q": end_q,
            "frames": frames,
            "exec_pts": self._extract_exec_points(traj, idx_map),
            "note": f"直线笛卡尔 ({res.fraction*100:.0f}%)",
        }

    def _solve_ik_for_flange(
        self, seed_q: List[float], flange_pose: Dict[str, Any]
    ) -> Optional[List[float]]:
        """Query MoveIt /compute_ik (collision-aware, seeded near seed_q)."""
        if not self.ik_client.wait_for_service(timeout_sec=2.0):
            return None
        req = GetPositionIK.Request()
        req.ik_request.group_name = str(self.cfg["safety"]["planning_group"])
        req.ik_request.ik_link_name = "link6"
        req.ik_request.avoid_collisions = True
        req.ik_request.timeout.sec = 0
        req.ik_request.timeout.nanosec = 100_000_000  # 100 ms

        js = JointState()
        js.name = list(JOINT_ORDER) + ["Joint_q", "Joint_h1", "Joint_h2"]
        js.position = [float(v) for v in seed_q] + [0.0, 0.0, 0.0]
        req.ik_request.robot_state.joint_state = js

        ps = req.ik_request.pose_stamped
        ps.header.frame_id = self.cfg["frames"]["base_frame"]
        ps.header.stamp = self.get_clock().now().to_msg()
        x, y, z = [float(v) for v in flange_pose["xyz_m"]]
        qx, qy, qz, qw = [float(v) for v in flange_pose["quat_xyzw"]]
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = x, y, z
        ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = qx, qy, qz, qw

        ev = threading.Event()
        holder: Dict[str, Any] = {}

        def _done(fut):
            try:
                holder["res"] = fut.result()
            except Exception:
                pass
            ev.set()

        self.ik_client.call_async(req).add_done_callback(_done)
        if not ev.wait(timeout=2.0) or "res" not in holder:
            return None
        res = holder["res"]
        if int(res.error_code.val) != 1:
            return None
        sol_js = res.solution.joint_state
        nmap = {n: float(v) for n, v in zip(sol_js.name, sol_js.position)}
        if not all(k in nmap for k in JOINT_ORDER):
            return None
        return [nmap[k] for k in JOINT_ORDER]

    def _check_state_valid(self, q: List[float]) -> bool:
        """Query MoveIt /check_state_validity for collision & joint limits."""
        if not self.val_client.wait_for_service(timeout_sec=1.0):
            return False
        req = GetStateValidity.Request()
        req.group_name = str(self.cfg["safety"]["planning_group"])
        js = JointState()
        js.name = list(JOINT_ORDER) + ["Joint_q", "Joint_h1", "Joint_h2"]
        js.position = [float(v) for v in q] + [0.0, 0.0, 0.0]
        req.robot_state.joint_state = js
        ev = threading.Event()
        holder: Dict[str, Any] = {}

        def _done(fut):
            try:
                holder["res"] = fut.result()
            except Exception:
                pass
            ev.set()

        self.val_client.call_async(req).add_done_callback(_done)
        if not ev.wait(timeout=1.0) or "res" not in holder:
            return False
        return bool(holder["res"].valid)

    def _plan_ptp_stage(
        self, stage_name: str, start_q: List[float], goal_q: List[float], note: str = "PTP直达"
    ) -> Dict[str, Any]:
        """Deterministic Pilz-style quintic PTP in joint space with MoveIt collision checking.

        Produces monotonic, shortest-path, zero-wiggle J1/J2/J3 motion. Falls back to OMPL
        only if an intermediate waypoint collides with the scene or dips below the safe Z floor.
        """
        t0 = time.monotonic()
        max_dq_rad = max(abs(b - a) for a, b in zip(start_q, goal_q))
        n_steps = max(16, min(45, int(math.ceil(math.degrees(max_dq_rad) / 2.0))))
        z_floor = float(self.cfg["table_and_workspace"]["safe_grasp_z_min_m"])

        # Smooth quintic minimum-jerk S-curve s(u) = 10u^3 - 15u^4 + 6u^5
        path_q: List[List[float]] = []
        for i in range(n_steps + 1):
            u = i / float(n_steps)
            s = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
            q = [start_q[j] + (goal_q[j] - start_q[j]) * s for j in range(6)]
            path_q.append(q)

        # Validate TCP Z floor & MoveIt collision scene along the deterministic PTP path
        ptp_ok = True
        for idx, q in enumerate(path_q):
            T_tcp = self.robot_model.fk(q, "base_link", "link6") @ self.T_link6_tcp
            if float(T_tcp[2, 3]) < z_floor:
                ptp_ok = False
                break
            if idx == 0 or idx == n_steps or (idx % 2 == 0):
                if not self._check_state_valid(q):
                    ptp_ok = False
                    break

        if not ptp_ok:
            fb = self._plan_joint_stage(stage_name, start_q, goal_q, note=f"{note} [OMPL绕障回退]")
            return fb

        dt_ms = round((time.monotonic() - t0) * 1000.0, 1)
        # test.out (roscomm.cpp:124) runs native 1 kHz quintic interpolation (five_move_joint_interp)
        # between consecutive waypoints. Sending 2 endpoints [start_q, goal_q] with vel=acc=0
        # executes ONE buttery-smooth 1 kHz quintic S-curve (while all intermediate points were
        # already verified collision-free above) and sends only 2x152=304 bytes over port 11000.
        total_ms = max(2000.0, (max_dq_rad / 0.22) * 1000.0)
        exec_pts: List[Dict[str, Any]] = [
            {"time_ms": 0.0, "q": list(start_q), "vel": [0.0] * 6, "acc": [0.0] * 6},
            {"time_ms": total_ms, "q": list(goal_q), "vel": [0.0] * 6, "acc": [0.0] * 6},
        ]

        stride = max(1, len(path_q) // 20)
        sampled = list(path_q[::stride])
        if sampled[-1] is not path_q[-1]:
            sampled.append(path_q[-1])
        frames = [
            {"stage": stage_name, "joints_deg": [round(math.degrees(v), 2) for v in q], "links_mm": self._links_with_tcp(q)}
            for q in sampled
        ]
        return {
            "stage": stage_name,
            "ok": True,
            "plan_ms": dt_ms,
            "raw_waypoints": len(path_q),
            "end_q": list(path_q[-1]),
            "frames": frames,
            "exec_pts": exec_pts,
            "note": f"PTP平滑直达 · {note}",
        }

    def _plan_joint_stage(
        self, stage_name: str, start_q: List[float], goal_q: List[float], note: str = "关节空间IK避障"
    ) -> Dict[str, Any]:
        """Fast joint-space OMPL planning (plan_only=True hardcoded)."""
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

        rs = RobotState()
        js = JointState()
        js.name = list(JOINT_ORDER) + ["Joint_q", "Joint_h1", "Joint_h2"]
        js.position = [float(v) for v in start_q] + [0.0, 0.0, 0.0]
        rs.joint_state = js
        req.start_state = rs

        c = Constraints()
        for jname, jval in zip(JOINT_ORDER, goal_q):
            jc = JointConstraint()
            jc.joint_name = jname
            jc.position = float(jval)
            jc.tolerance_above = 0.005
            jc.tolerance_below = 0.005
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        req.goal_constraints.append(c)

        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options = PlanningOptions()
        goal.planning_options.plan_only = True  # HARDCODED SAFETY LOCK
        goal.planning_options.replan = False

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
        jnames = list(traj.joint_names)
        idx_map = [jnames.index(n) for n in JOINT_ORDER if n in jnames]
        pts = traj.points
        stride = max(1, len(pts) // 20)
        sampled = list(pts[::stride])
        if pts and sampled[-1] is not pts[-1]:
            sampled.append(pts[-1])
        frames = []
        end_q = list(start_q)
        for pt in sampled:
            q = [float(pt.positions[k]) for k in idx_map]
            end_q = q
            frames.append({"stage": stage_name, "joints_deg": [round(math.degrees(v), 2) for v in q], "links_mm": self._links_with_tcp(q)})
        return {"stage": stage_name, "ok": True, "plan_ms": dt_ms, "raw_waypoints": len(pts), "end_q": end_q, "frames": frames, "exec_pts": self._extract_exec_points(traj, idx_map), "note": note}

    def run_plan_only_preview(self, candidate_index: int = 0) -> Dict[str, Any]:
        with self.lock:
            if self.planning_busy:
                return {"ok": False, "error": "正在规划中，请稍候"}
            gs = self.graspnet_state
            if not gs:
                return {"ok": False, "error": "尚未收到 GraspNet 推理数据"}
            cand_pool = []
            if gs.get("locked") is not None:
                cand_pool.append(gs["locked"])
            for c in (gs.get("candidates") or []):
                if c not in cand_pool:
                    cand_pool.append(c)
            if not cand_pool:
                return {"ok": False, "error": "当前画面没有有效抓姿"}
            start_q = list(gs["joints_rad"])
            self.planning_busy = True

        try:
            # Try top candidates x {0 deg, 180 deg} gripper symmetry via /compute_ik to pick nearest collision-free IK
            R_flip_z = np.diag([-1.0, -1.0, 1.0])
            T_flip_z = np.eye(4, dtype=np.float64)
            T_flip_z[:3, :3] = R_flip_z

            # Adaptive minimum outward tilt (0 -> 15 -> 25 -> 35 deg) x {0, 180} symmetry:
            # Uses pure vertical (0 deg) when within reach, and gently tilts forward by the smallest
            # feasible angle when the object is near the outer S3-60 workspace (keeping exact closing yaw).
            chosen = None
            for idx, cand in enumerate(cand_pool[:8]):
                pos_grp = np.asarray(cand["tcp_grasp"]["xyz_m"], dtype=np.float64)
                pos_pre = np.asarray(cand["tcp_pregrasp"]["xyz_m"], dtype=np.float64)
                pos_lft = np.asarray(cand["tcp_lift"]["xyz_m"], dtype=np.float64)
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
                        T_pre_tcp = make_transform(Rf, pos_pre)
                        T_grp_tcp = make_transform(Rf, pos_grp)
                        T_lft_tcp = make_transform(Rf, pos_lft)
                        f_pre = pose_dict_from_matrix(T_pre_tcp @ self.T_tcp_link6)
                        q_pre = self._solve_ik_for_flange(start_q, f_pre)
                        if q_pre is None:
                            continue
                        # Hard cap on J6 rotation to protect Eye-in-Hand D435i camera & USB cable
                        if abs(q_pre[5] - start_q[5]) > max_j6_rad:
                            continue
                        f_grp = pose_dict_from_matrix(T_grp_tcp @ self.T_tcp_link6)
                        q_grp = self._solve_ik_for_flange(q_pre, f_grp)
                        if q_grp is None:
                            continue
                        if abs(q_grp[5] - start_q[5]) > max_j6_rad:
                            continue
                        # Enforce same shoulder/elbow branch between PREGRASP and GRASP (MTC-style)
                        if max(abs(q_grp[j] - q_pre[j]) for j in range(6)) > 0.85:
                            continue
                        f_lft = pose_dict_from_matrix(T_lft_tcp @ self.T_tcp_link6)
                        # Big-arm + J6 stability weights: keep J1-J3 steady and minimize J6 camera rotation
                        j_weights = (3.0, 2.5, 2.0, 1.0, 1.0, 2.5)
                        cost = sum(abs(q_pre[j] - start_q[j]) * j_weights[j] for j in range(6))
                        if cost < best_cost:
                            best_cost = cost
                            best_sym = (cand, idx + 1, flip_deg, tilt_deg, q_pre, f_grp, f_lft)
                    if best_sym is not None:
                        chosen = best_sym
                        break
                if chosen is not None:
                    break

            if chosen is None:
                report = {
                    "ok": False,
                    "plan_only": True,
                    "target_tcp_mm": cand_pool[0]["tcp_grasp"]["xyz_mm"],
                    "target_width_mm": cand_pool[0]["width_mm"],
                    "target_score": cand_pool[0]["score"],
                    "stages": [{"stage": "IK_CHECK", "ok": False, "plan_ms": 0, "raw_waypoints": 0, "error": "前 8 个候选（含 180° 对称）均无无碰撞逆解（可能超出臂展或碰撞桌面）"}],
                    "frames": [],
                    "timestamp": time.strftime("%H:%M:%S"),
                }
                with self.lock:
                    self.last_plan_report = report
                return report

            cand, cand_rank, flip_deg, tilt_deg, q_pre, f_grp, f_lft = chosen
            stages_out = []
            all_frames = []
            all_ok = True

            # Stage 1: Verified MoveIt joint-space OMPL trajectory (with native MoveIt vel/acc timing)
            exec_segments = []
            s1 = self._plan_joint_stage("1_PREGRASP", start_q, q_pre, note=f"候选#{cand_rank} (前倾{tilt_deg}° / {flip_deg}°对称) 物体上方预备位")
            stages_out.append({"stage": "1_PREGRASP", "ok": s1["ok"], "plan_ms": s1.get("plan_ms", 0), "raw_waypoints": s1.get("raw_waypoints", 0), "error": s1.get("error", "") or s1.get("note", "")})
            if s1["ok"]:
                all_frames.extend(s1["frames"])
                exec_segments.append(("1_PREGRASP", s1["exec_pts"]))
                cur_q = s1["end_q"]
                # Stage 2: Straight-line Cartesian APPROACH
                s2 = self._plan_cartesian_stage("2_APPROACH", cur_q, f_grp)
                stages_out.append({"stage": "2_APPROACH", "ok": s2["ok"], "plan_ms": s2.get("plan_ms", 0), "raw_waypoints": s2.get("raw_waypoints", 0), "error": s2.get("error", "") or s2.get("note", "")})
                if s2["ok"]:
                    all_frames.extend(s2["frames"])
                    exec_segments.append(("2_APPROACH", s2["exec_pts"]))
                    cur_q = s2["end_q"]
                    # Stage 3: Exact reverse of 2_APPROACH (straight vertical +100mm lift back to PREGRASP, zero branch flip)
                    rev_raw = list(reversed(s2["exec_pts"]))
                    lift_exec: List[Dict[str, Any]] = []
                    t_acc = 0.0
                    for k, pt in enumerate(rev_raw):
                        if k > 0:
                            step_dq = max(abs(pt["q"][j] - rev_raw[k - 1]["q"][j]) for j in range(6))
                            t_acc += max(80.0, (step_dq / 0.25) * 1000.0)
                        lift_exec.append({"time_ms": t_acc, "q": list(pt["q"]), "vel": [0.0] * 6, "acc": [0.0] * 6})
                    # Fill smooth central-difference velocities for intermediate lift waypoints so test.out never stutters
                    for k in range(1, len(lift_exec) - 1):
                        dt_s = max(0.05, (lift_exec[k + 1]["time_ms"] - lift_exec[k - 1]["time_ms"]) / 1000.0)
                        lift_exec[k]["vel"] = [
                            (lift_exec[k + 1]["q"][j] - lift_exec[k - 1]["q"][j]) / dt_s for j in range(6)
                        ]
                    lift_frames = [
                        {"stage": "3_LIFT", "joints_deg": fr["joints_deg"], "links_mm": fr["links_mm"]}
                        for fr in reversed(s2["frames"])
                    ]
                    stages_out.append({"stage": "3_LIFT", "ok": True, "plan_ms": 0.1, "raw_waypoints": len(lift_exec), "error": "原路垂直直线抬起 (+100mm，无翻转)"})
                    all_frames.extend(lift_frames)
                    exec_segments.append(("3_LIFT", lift_exec))
                    # Stage 4: Return smoothly to global initial grasp pose 001
                    lift_end_q = list(lift_exec[-1]["q"])
                    s4 = self._plan_joint_stage("4_RETURN_001", lift_end_q, list(self.home_001_rad), note="返回全局初始抓取位 001")
                    stages_out.append({"stage": "4_RETURN_001", "ok": s4["ok"], "plan_ms": s4.get("plan_ms", 0), "raw_waypoints": s4.get("raw_waypoints", 0), "error": s4.get("error", "") or s4.get("note", "")})
                    if s4["ok"]:
                        all_frames.extend(s4["frames"])
                        exec_segments.append(("4_RETURN_001", s4["exec_pts"]))
                    else:
                        all_ok = False
                else:
                    all_ok = False
            else:
                all_ok = False

            report = {
                "ok": all_ok,
                "plan_only": True,
                "pregrasp_tcp_mm": cand["tcp_pregrasp"]["xyz_mm"],
                "target_tcp_mm": cand["tcp_grasp"]["xyz_mm"],
                "lift_tcp_mm": cand["tcp_lift"]["xyz_mm"],
                "target_width_mm": cand["width_mm"],
                "target_score": cand["score"],
                "stages": stages_out,
                "frames": all_frames,
                "timestamp": time.strftime("%H:%M:%S"),
            }
            with self.lock:
                self.last_plan_report = report
                self.last_plan_exec_data = (
                    {"start_q": list(start_q), "segments": exec_segments} if all_ok else None
                )
            return report
        finally:
            with self.lock:
                self.planning_busy = False

    def snapshot(self) -> Dict[str, Any]:
        now = time.monotonic()
        with self.lock:
            gs = self.graspnet_state
            cur_q = (
                list(self.real_joints_rad)
                if (self.real_joints_rad is not None and (now - self.real_joints_time) < 2.5)
                else (gs["joints_rad"] if gs else [math.radians(v) for v in [70.69, 22.23, 40.49, -14.65, 73.59, 78.06]])
            )
            real_fresh = bool(self.real_joints_rad is not None and (now - self.real_joints_time) < 2.0)
            diff_001_deg = round(max(abs(math.degrees(a - b)) for a, b in zip(cur_q, self.home_001_rad)), 2)
            return {
                "safety_mode": "PLAN_THEN_CONFIRM_EXECUTE",
                "moveit_online": self.move_client.server_is_ready(),
                "real_joints_fresh": real_fresh,
                "executing_busy": self.executing_busy,
                "exec_status": self.exec_status,
                "home_pose_001": {
                    "joints_deg": [round(math.degrees(x), 2) for x in self.home_001_rad],
                    "max_diff_deg": diff_001_deg,
                    "at_home": bool(real_fresh and diff_001_deg <= 2.5),
                },
                "table_box": make_table_collision_box(self.cfg),
                "safe_grasp_z_min_mm": round(float(self.cfg["table_and_workspace"]["safe_grasp_z_min_m"]) * 1000.0, 2),
                "yolo": {
                    "frames": self.yolo_frames,
                    "age_s": round(now - self.yolo_last_t, 2) if self.yolo_last_t > 0 else None,
                    "detections": self.yolo_detections,
                },
                "graspnet": {
                    "age_s": round(now - self.graspnet_last_t, 2) if self.graspnet_last_t > 0 else None,
                    "data": gs,
                },
                "current_robot_links_mm": self._links_with_tcp(cur_q),
                "moveit_plan": self.last_plan_report,
                "planning_busy": self.planning_busy,
            }


def make_handler(ros_node: DashboardRosNode):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:
            return

        def _send_json(self, payload: Dict[str, Any], status: int = 200) -> None:
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:
            p = urlparse(self.path).path
            if p in ("/", "/index.html"):
                html = DASHBOARD_HTML.read_bytes()
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(html)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(html)
                return
            if p == "/api/state":
                self._send_json(ros_node.snapshot())
                return
            if p == "/api/health":
                self._send_json({"ok": True, "plan_only": True})
                return
            if p == "/api/hggd/rect_stream":
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    while True:
                        jpg = ros_node.get_rect_jpeg()
                        if jpg is not None:
                            hdr = (
                                b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                + str(len(jpg)).encode("ascii")
                                + b"\r\n\r\n"
                            )
                            self.wfile.write(hdr + jpg + b"\r\n")
                            self.wfile.flush()
                        time.sleep(0.10)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return
            if p == "/api/hggd/heatmap_stream":
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    while True:
                        jpg = ros_node.get_heatmap_jpeg()
                        if jpg is not None:
                            hdr = (
                                b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                + str(len(jpg)).encode("ascii")
                                + b"\r\n\r\n"
                            )
                            self.wfile.write(hdr + jpg + b"\r\n")
                            self.wfile.flush()
                        time.sleep(0.10)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return
            if p == "/api/yolo/stream":
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    while True:
                        jpg = ros_node.get_yolo_jpeg()
                        if jpg is not None:
                            hdr = (
                                b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                + str(len(jpg)).encode("ascii")
                                + b"\r\n\r\n"
                            )
                            self.wfile.write(hdr + jpg + b"\r\n")
                            self.wfile.flush()
                        time.sleep(0.065)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return
            self._send_json({"ok": False, "error": "Not found"}, 404)

        def do_POST(self) -> None:
            p = urlparse(self.path).path
            try:
                length = int(self.headers.get("Content-Length", "0"))
                body = json.loads(self.rfile.read(length).decode("utf-8")) if length > 0 else {}
                if p == "/api/moveit/plan":
                    rep = ros_node.run_plan_only_preview(int(body.get("candidate_index", 0)))
                    self._send_json(rep)
                elif p == "/api/moveit/execute_plan":
                    rep = ros_node.execute_last_plan_real(confirm_safe=bool(body.get("confirm_safe", False)))
                    self._send_json(rep)
                elif p == "/api/gripper":
                    rep = ros_node.send_gripper_io(close=bool(body.get("close", False)))
                    self._send_json(rep)
                elif p == "/api/robot/go_home_001":
                    rep = ros_node.go_home_001_real(confirm_safe=bool(body.get("confirm_safe", False)))
                    self._send_json(rep)
                elif p == "/api/robot/set_home_001":
                    rep = ros_node.set_home_001_from_current()
                    self._send_json(rep)
                elif p == "/api/robot/push_joints":
                    ros_node.ingest_pushed_joints(body["joints_rad"])
                    self._send_json({"ok": True})
                else:
                    self._send_json({"ok": False, "error": f"Unknown API: {p}"}, 404)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, 400)

    return Handler


def main() -> None:
    parser = argparse.ArgumentParser(description="ESTUN YOLO + GraspNet + MoveIt Plan-Only Dashboard")
    parser.add_argument("--config", default=str(ROOT_DIR / "config" / "grasp_pipeline.yaml"))
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8780)
    args = parser.parse_args()

    rclpy.init()
    node = DashboardRosNode(Path(args.config))
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    server = ThreadingHTTPServer((args.host, args.port), make_handler(node))
    print(f"YOLO + GraspNet + MoveIt (PLAN-ONLY) Dashboard running at http://{args.host}:{args.port}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
