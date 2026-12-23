#!/usr/bin/env python3
"""
直连工控机 11000 端口的单轴小步测试(不经 MoveIt)。

协议(与 ESTUN_control/roscomm.cpp 的 msg_joint_data 一致):
  每个轨迹点 152 字节,小端:
  <4i = header(msg_length=148, msg_type=14, comm_type=1, reply_code=0)
   3i = robot_id=0, sequence_id, valid_fields=0
   f  = time(毫秒)
   31f = joints(6f,rad) + ext_axes(4f,0) + rob_vel(6f,0) + ext_vel(4f,0) + rob_acc(6f,0) + ext_acc(4f,0)

用法:
  python3 send_traj.py --dry-run               # 连本地假服务器,只打印将发送的字节(验证打包)
  python3 send_traj.py --axis 4 --delta 0.1    # Joint4 +0.1 rad,10 秒
  python3 send_traj.py --axis 1 --delta -0.05 --duration 15  # Joint1 -0.05 rad,15 秒
默认 delta=0(空轨迹,机器人不动),用于链路验证。
"""
import argparse
import socket
import struct
import sys
import time

IPC_IP = "192.168.10.10"
PORT_MOTION = 11000
PORT_STATE = 11002
HEADER = (148, 14, 1, 0)
# <4i 3i f 6f 4f 6f 4f 6f 4f = 7 个 int + 31 个 float = 152 字节
POINT_FMT = "<4i3if" + "6f4f" * 3
assert struct.calcsize(POINT_FMT) == 152, struct.calcsize(POINT_FMT)


def pack_point(joints_rad, sequence_id, time_ms):
    """打包一个轨迹点:joints_rad 为 6 轴角度(rax_1..rax_6 顺序,单位 rad)"""
    vals = list(HEADER) + [0, sequence_id, 0] + [float(time_ms)] + \
        [float(j) for j in joints_rad] + [0.0] * 4 + \
        [0.0] * 6 + [0.0] * 4 + [0.0] * 6 + [0.0] * 4
    return struct.pack(POINT_FMT, *vals)


def read_current_joints(ip=IPC_IP, port=PORT_STATE):
    """从 11002 读一帧关节状态,返回 6 轴角度(rad,rax_1..rax_6 顺序)"""
    s = socket.create_connection((ip, port), timeout=5)
    try:
        # 状态消息 60 字节:<4i(header 56,10,1,0) i(seq) 6f(joints,rad) 4f(ext)
        data = b""
        while len(data) < 60:
            chunk = s.recv(60 - len(data))
            if not chunk:
                raise RuntimeError("11002 连接被关闭")
            data += chunk
        header = struct.unpack("<4i", data[:16])
        if header[1] != 10:  # msg_type 应为 10 (joint position)
            raise RuntimeError(f"状态帧头异常: {header}")
        joints = struct.unpack("<6f", data[20:44])
        return list(joints)
    finally:
        s.close()


def send_trajectory(axis, delta, duration_s, dry_run=False):
    cur = read_current_joints()
    print("当前六轴角度 (rad):")
    for i, v in enumerate(cur, 1):
        print(f"  轴{i}: {v:+.4f} rad ({v*57.2958:+.2f} deg)")
    print()

    target = list(cur)
    if delta != 0.0:
        target[axis - 1] += delta

    p1 = pack_point(cur, sequence_id=0, time_ms=0)
    p2 = pack_point(target, sequence_id=-3, time_ms=int(duration_s * 1000))

    if dry_run:
        print(f"[DRY-RUN] 将发送 2 个轨迹点(共 {len(p1)+len(p2)} 字节),axis={axis}, delta={delta}, 时长={duration_s}s")
        print("  point1(起点, seq=0):", p1.hex())
        print("  point2(终点, seq=-3):", p2.hex())
        return

    print(f"目标:轴{axis} 在 {duration_s}s 内移动 {delta:+.4f} rad ({delta*57.2958:+.2f} deg)")
    if delta == 0.0:
        print(">>> delta=0:空轨迹验证,机器人不会移动 <<<")
    input("按回车发送(立即中止请 Ctrl+C)... ")

    print("连接 11000 ...")
    s = socket.create_connection((IPC_IP, PORT_MOTION), timeout=10)
    print("已连接。工控机 accept 后有 5 秒延时,等待中...")
    time.sleep(6)
    s.sendall(p1)
    print(f"已发送 point1 (seq=0, {len(p1)}B)")
    s.sendall(p2)
    print(f"已发送 point2 (seq=-3, {len(p2)}B) —— 工控机应开始插补执行")
    print("保持连接,等待执行结束(Ctrl+C 退出)...")
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        print("\n用户中断")
    finally:
        s.close()


def main():
    ap = argparse.ArgumentParser(description="ESTUN 单轴小步测试(直连 11000)")
    ap.add_argument("--axis", type=int, default=1, help="轴号 1-6(默认 1)")
    ap.add_argument("--delta", type=float, default=0.0, help="目标角度增量,rad(默认 0=不动)")
    ap.add_argument("--duration", type=float, default=10.0, help="运动时长,秒(默认 10)")
    ap.add_argument("--dry-run", action="store_true", help="只打印将发送的字节,不连接工控机")
    args = ap.parse_args()

    if not 1 <= args.axis <= 6:
        sys.exit("轴号必须在 1-6 之间")

    # 读取当前角度需要连 11002;dry-run 模式下用固定测试值验证打包
    if args.dry_run:
        test_cur = [1.4717, 0.3161, 0.6949, -0.1464, 1.6810, -1.7619]
        target = list(test_cur)
        target[args.axis - 1] += args.delta
        p1 = pack_point(test_cur, 0, 0)
        p2 = pack_point(target, -3, int(args.duration * 1000))
        print(f"[DRY-RUN] 打包验证 (axis={args.axis}, delta={args.delta}, duration={args.duration}s)")
        print("  point1:", p1.hex())
        print("  point2:", p2.hex())
        # 反解验证
        vals = struct.unpack(POINT_FMT, p2)
        print(f"  反解 p2: header={vals[:4]}, robot_id={vals[4]}, seq={vals[5]}, valid={vals[6]}, time_ms={vals[7]}")
        print(f"          joints={[round(x,4) for x in vals[8:14]]}")
        return

    send_trajectory(args.axis, args.delta, args.duration)


if __name__ == "__main__":
    main()
