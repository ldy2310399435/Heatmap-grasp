"""Read-only SSH bridge: subscribes to /joint_states on the IPC and streams to local 8775.

Use this when MoveIt / subscribe_joint_states is ALREADY running on the IPC
(so port 11002 is legitimately occupied by the IPC itself for teaching).
Strictly read-only: only subscribes to /joint_states, never publishes or writes.
"""

from __future__ import annotations

import argparse
import base64
import json
import subprocess
import sys
import urllib.request

REMOTE_PY = r'''
import glob, json, os, sys, time

# Auto-detect ROS_DOMAIN_ID and RMW_IMPLEMENTATION from running subscribe_joint / move_group / rviz2
for p in glob.glob("/proc/[0-9]*/cmdline"):
    try:
        cmd = open(p, "rb").read().decode("utf-8", "ignore")
        if any(k in cmd for k in ("subscribe_joint_states", "move_group", "rviz2")):
            pid = p.split("/")[2]
            env_raw = open(f"/proc/{pid}/environ", "rb").read().split(b"\x00")
            for item in env_raw:
                if b"=" in item:
                    k, v = item.decode("utf-8", "ignore").split("=", 1)
                    if k in ("ROS_DOMAIN_ID", "RMW_IMPLEMENTATION", "ROS_LOCALHOST_ONLY"):
                        os.environ[k] = v
            break
    except Exception:
        pass

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

WANTED = ("Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6")

class Bridge(Node):
    def __init__(self):
        super().__init__("estun_readonly_calib_bridge")
        self.last_t = 0.0
        self.create_subscription(JointState, "/joint_states", self.cb, 10)
        sys.stdout.write(json.dumps({"event": "ready", "domain": os.environ.get("ROS_DOMAIN_ID", "0")}) + "\n")
        sys.stdout.flush()

    def cb(self, msg: JointState):
        now = time.monotonic()
        if now - self.last_t < 0.08:
            return
        name_map = {n: float(v) for n, v in zip(msg.name, msg.position)}
        if all(k in name_map for k in WANTED):
            joints = [name_map[k] for k in WANTED]
        elif len(msg.position) >= 6:
            joints = [float(x) for x in msg.position[:6]]
        else:
            return
        self.last_t = now
        sys.stdout.write(json.dumps({"joints_rad": joints}) + "\n")
        sys.stdout.flush()

rclpy.init()
node = Bridge()
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    rclpy.shutdown()
'''


def main() -> None:
    parser = argparse.ArgumentParser(description="Bridge IPC /joint_states over SSH to local calibration server")
    parser.add_argument("--ipc", default="seuauto@192.168.10.10", help="SSH user@host (default: seuauto@192.168.10.10)")
    parser.add_argument("--server", default="http://127.0.0.1:8775", help="Local calibration server URL")
    args = parser.parse_args()

    b64 = base64.b64encode(REMOTE_PY.encode("utf-8")).decode("ascii")
    remote_cmd = (
        f"source /opt/ros/humble/setup.bash && echo {b64} | base64 -d | python3 -u -"
    )
    print(f"正在通过 SSH 连接工控机 ({args.ipc}) 只读订阅 /joint_states ...")
    print("提示：输入一次工控机密码后即可保持实时同步（按 Ctrl+C 结束，不会影响工控机 MoveIt）。")

    proc = subprocess.Popen(
        ["ssh", args.ipc, f"bash -lc '{remote_cmd}'"],
        stdout=subprocess.PIPE,
        stderr=sys.stderr,
        text=True,
        bufsize=1,
    )
    push_url = args.server.rstrip("/") + "/api/robot/push_joints"
    count = 0
    try:
        assert proc.stdout is not None
        for line in proc.stdout:
            s = line.strip()
            if not s or not s.startswith("{"):
                continue
            try:
                data = json.loads(s)
            except json.JSONDecodeError:
                continue
            if data.get("event") == "ready":
                print(f"已连接工控机 ROS 2 (ROS_DOMAIN_ID={data.get('domain')})，等待 /joint_states 数据...")
                continue
            if "joints_rad" in data:
                body = json.dumps({"joints_rad": data["joints_rad"]}).encode("utf-8")
                req = urllib.request.Request(
                    push_url, data=body, headers={"Content-Type": "application/json"}, method="POST"
                )
                try:
                    urllib.request.urlopen(req, timeout=1.0).read()
                    count += 1
                    if count == 1 or count % 50 == 0:
                        print(f"已同步 {count} 帧实时关节状态 -> {args.server}")
                except Exception as exc:
                    print(f"推送到本地标定平台失败: {exc}")
    except KeyboardInterrupt:
        print("\n已停止关节状态桥接。")
    finally:
        proc.terminate()


if __name__ == "__main__":
    main()
