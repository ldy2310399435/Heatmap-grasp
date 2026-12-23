#!/usr/bin/env python3
"""Replay saved GraspNet results as a local TCP stream for UI testing."""

from __future__ import annotations

import argparse
import socket
import time
from pathlib import Path

import numpy as np
import open3d as o3d

from graspnet_stream_protocol import send_frame


def parse_args() -> argparse.Namespace:
    root = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser()
    parser.add_argument("--result-dir", type=Path, default=root / "results")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8767)
    parser.add_argument("--fps", type=float, default=5.0)
    parser.add_argument("--points", type=int, default=30000)
    parser.add_argument("--top-k", type=int, default=20)
    return parser.parse_args()


def load_frame(result_dir: Path, point_limit: int, top_k: int):
    cloud = o3d.io.read_point_cloud(str(result_dir / "scene.ply"))
    if cloud.is_empty():
        raise RuntimeError(f"empty or missing point cloud: {result_dir / 'scene.ply'}")
    xyz = np.asarray(cloud.points, dtype=np.float32)
    rgb = np.asarray(cloud.colors, dtype=np.float32)
    grasps = np.asarray(np.load(result_dir / "grasps.npy"), dtype=np.float32)
    if len(xyz) > point_limit:
        indices = np.random.default_rng(31).choice(len(xyz), point_limit, replace=False)
        xyz, rgb = xyz[indices], rgb[indices]
    grasps = grasps[:top_k]
    return xyz, rgb, grasps


def main() -> None:
    args = parse_args()
    xyz, rgb, grasps = load_frame(args.result_dir.resolve(), args.points, args.top_k)
    period = 1.0 / max(args.fps, 0.1)
    print(f"Replay frame: points={len(xyz):,}, grasps={len(grasps)}")
    print(f"Listening on {args.host}:{args.port} at {args.fps:.1f} Hz")
    sequence = 0
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((args.host, args.port))
        server.listen(1)
        while True:
            print("Waiting for Windows viewer...")
            connection, address = server.accept()
            print(f"Viewer connected: {address}")
            connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            try:
                with connection:
                    deadline = time.monotonic()
                    while True:
                        sent = send_frame(connection, sequence, xyz, rgb, grasps)
                        if sequence % max(1, int(args.fps * 2)) == 0:
                            print(f"seq={sequence} bytes={sent:,}")
                        sequence = (sequence + 1) & 0xFFFFFFFF
                        deadline += period
                        time.sleep(max(0.0, deadline - time.monotonic()))
            except (BrokenPipeError, ConnectionError, ConnectionResetError) as exc:
                print(f"Viewer disconnected: {exc}")


if __name__ == "__main__":
    main()
