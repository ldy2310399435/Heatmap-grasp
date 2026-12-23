#!/usr/bin/env python3
"""ESTUN S3-60 Eco 完整端到端抓取运行入口 (感知 -> 规划 -> 安全确认 -> 官方运控执行).

默认安全模式 (--dry-run)：只等待稳定抓姿并完成 MoveIt 三段规划，绝不下发真机。
真机执行模式 (--execute)：规划通过后打印目标坐标与各段耗时，等待操作员手动输入 `yes` 确认后再低速执行。

用法示例:
  # 1. 安全只规划预览 (推荐先跑)
  source ~/ESTUN_ros_ws/estun_env.sh
  /usr/bin/python3 grasp_pipeline/run_full_grasp.py

  # 2. 真机低速执行一次完整抓取抬起 (需人工输入 yes 确认)
  /usr/bin/python3 grasp_pipeline/run_full_grasp.py --execute
"""

from __future__ import annotations

import argparse
import json
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Optional

import rclpy
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import String

from estun_motion_interface import EstunMotionInterface


class EndToEndGraspRunner:
    def __init__(self, motion: EstunMotionInterface, viz_topic: str = "/estun/grasp/viz_state") -> None:
        self.motion = motion
        self._lock = threading.Lock()
        self._latest_viz: Optional[Dict[str, Any]] = None
        self._latest_time: float = 0.0
        self.motion.create_subscription(String, viz_topic, self._on_viz, 5)

    def _on_viz(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            with self._lock:
                self._latest_viz = data
                self._latest_time = time.monotonic()
        except Exception:
            pass

    def wait_for_candidates(self, timeout_s: float = 15.0) -> Optional[List[Dict[str, Any]]]:
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            with self._lock:
                if self._latest_viz is not None and (time.monotonic() - self._latest_time) < 2.0:
                    cands: List[Dict[str, Any]] = []
                    locked = self._latest_viz.get("locked")
                    if locked:
                        cands.append(locked)
                    for c in self._latest_viz.get("candidates") or []:
                        if locked is None or c is not locked:
                            cands.append(c)
                    if cands:
                        return cands
            time.sleep(0.2)
        return None


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="ESTUN S3-60 端到端视觉抓取主程序")
    p.add_argument("--config", type=Path, default=Path(__file__).resolve().parent / "config" / "grasp_pipeline.yaml")
    p.add_argument("--ipc-host", default="192.168.10.10")
    p.add_argument("--viz-topic", default="/estun/grasp/viz_state")
    p.add_argument("--execute", action="store_true", help="允许下发真机执行（默认仅规划预览）")
    p.add_argument("--wait-timeout", type=float, default=15.0, help="等待视觉抓姿与关节状态的超时时间(秒)")
    return p.parse_args()


def main() -> None:
    args = parse_args()
    rclpy.init()
    motion = EstunMotionInterface(cfg_path=args.config, ipc_host=args.ipc_host)
    runner = EndToEndGraspRunner(motion, viz_topic=args.viz_topic)

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(motion)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        print("=== [1/4] 等待实时机械臂关节状态 (/joint_states) ===")
        t0 = time.monotonic()
        joints = None
        while time.monotonic() - t0 < args.wait_timeout:
            joints = motion.get_current_joints(max_age_s=2.0)
            if joints is not None:
                break
            time.sleep(0.2)
        if joints is None:
            print("[ERROR] 未收到 /joint_states，请先确认工控机 test.out 与本机 subscribe_joint_states_from_controller 已运行。")
            return
        tcp = motion.get_current_tcp_pose()
        print(f"[OK] 当前实机 TCP: {tcp['xyz_mm']} mm")

        print("=== [2/4] 等待视觉候选抓姿 (/estun/grasp/viz_state) ===")
        cands = runner.wait_for_candidates(timeout_s=args.wait_timeout)
        if not cands:
            print("[ERROR] 未收到有效抓姿，请确认 RealSense + GraspNet/HGGD 节点已运行且物体在任务区内。")
            return
        print(f"[OK] 收到 {len(cands)} 个候选，Top1 宽度={cands[0]['width_mm']}mm 得分={cands[0]['score']}")

        print("=== [3/4] 调用 MoveIt 2 规划三段抓取抬起轨迹 ===")
        plan = motion.plan_pick_and_lift(cands, start_q=joints)
        if not plan.ok:
            print(f"[FAIL] 规划未通过: {plan.message}")
            return
        print(f"[OK] {plan.message}")
        print(f"     预备位 TCP: {plan.pregrasp_tcp_mm} mm")
        print(f"     抓取位 TCP: {plan.target_tcp_mm} mm")
        for st in plan.stages:
            print(f"     - {st['stage']}: ok={st['ok']} ({st.get('plan_ms', 0)} ms, {st.get('raw_waypoints', 0)} pts)")

        print("=== [4/4] 执行阶段 ===")
        if not args.execute:
            ok, msg = motion.execute_plan(plan, dry_run=True)
            print(msg)
            print("提示：确认上述坐标与轨迹安全后，加参数 `--execute` 即可低速执行真机。")
            return

        ans = input("⚠️ 即将低速执行真机抓取抬起！请确认急停在手、桌面净空，输入 yes 继续: ").strip().lower()
        if ans != "yes":
            print("已取消真机执行。")
            return

        ok, msg = motion.execute_plan(plan, dry_run=False)
        print(f"[{'DONE' if ok else 'ERROR'}] {msg}")
    finally:
        executor.shutdown()
        motion.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
