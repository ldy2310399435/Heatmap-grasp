#!/usr/bin/env python3
"""Windows-native live Open3D viewer for WSL GraspNet TCP frames."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
import socket
import sys
import threading
import time

import numpy as np
import open3d as o3d

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from graspnet_stream_protocol import GraspFrame, ProtocolError, receive_frame
from viewer import official_gripper_mesh


@dataclass
class ReceiverStats:
    frames: int = 0
    reconnects: int = 0
    errors: int = 0
    sequence_gaps: int = 0
    last_sequence: int | None = None
    last_receive_time: float = 0.0


class LatestFrameReceiver:
    def __init__(self, host: str, port: int):
        self.host = host
        self.port = port
        self.frame: GraspFrame | None = None
        self.stats = ReceiverStats()
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self) -> None:
        self.thread.start()

    def stop(self) -> None:
        self.stop_event.set()

    def snapshot(self):
        with self.lock:
            return self.frame, ReceiverStats(**vars(self.stats))

    def _run(self) -> None:
        while not self.stop_event.is_set():
            try:
                with socket.create_connection((self.host, self.port), timeout=2.0) as sock:
                    # The first CUDA inference includes kernel/model warm-up and
                    # can take several seconds.  Keep the connection alive long
                    # enough for that first frame; steady-state frames are much
                    # faster.
                    sock.settimeout(10.0)
                    with self.lock:
                        self.stats.reconnects += 1
                    while not self.stop_event.is_set():
                        frame = receive_frame(sock)
                        now = time.monotonic()
                        with self.lock:
                            previous = self.stats.last_sequence
                            if previous is not None and frame.sequence != ((previous + 1) & 0xFFFFFFFF):
                                self.stats.sequence_gaps += 1
                            self.stats.last_sequence = frame.sequence
                            self.stats.frames += 1
                            self.stats.last_receive_time = now
                            self.frame = frame
            except (OSError, ConnectionError, ProtocolError) as exc:
                with self.lock:
                    self.stats.errors += 1
                print(f"receiver: {type(exc).__name__}: {exc}")
                self.stop_event.wait(1.0)


def combined_grippers(grasps: np.ndarray) -> o3d.geometry.TriangleMesh:
    if len(grasps) == 0:
        return o3d.geometry.TriangleMesh.create_box(0.0001, 0.0001, 0.0001)
    combined = official_gripper_mesh(grasps[0], 0, len(grasps))
    for index, grasp in enumerate(grasps[1:], start=1):
        combined += official_gripper_mesh(grasp, index, len(grasps))
    combined.compute_vertex_normals()
    return combined


def copy_mesh(target: o3d.geometry.TriangleMesh, source: o3d.geometry.TriangleMesh) -> None:
    target.vertices = o3d.utility.Vector3dVector(np.asarray(source.vertices).copy())
    target.triangles = o3d.utility.Vector3iVector(np.asarray(source.triangles).copy())
    target.vertex_colors = o3d.utility.Vector3dVector(np.asarray(source.vertex_colors).copy())
    target.vertex_normals = o3d.utility.Vector3dVector(np.asarray(source.vertex_normals).copy())


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8767)
    parser.add_argument("--top-k", type=int, default=20)
    parser.add_argument("--first-frame-timeout", type=float, default=20.0)
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    # A minimized native window can make Open3D emit the same ViewControl
    # warning on every render tick.  It is harmless, so keep the runtime log
    # focused on transport/inference health metrics.
    o3d.utility.set_verbosity_level(o3d.utility.VerbosityLevel.Error)
    receiver = LatestFrameReceiver(args.host, args.port)
    receiver.start()
    print(f"Connecting to WSL stream at {args.host}:{args.port}")
    deadline = time.monotonic() + args.first_frame_timeout
    frame = None
    while frame is None and time.monotonic() < deadline:
        frame, _ = receiver.snapshot()
        time.sleep(0.05)
    if frame is None:
        receiver.stop()
        raise SystemExit("No valid frame received before timeout")

    cloud = o3d.geometry.PointCloud()
    cloud.points = o3d.utility.Vector3dVector(frame.xyz)
    cloud.colors = o3d.utility.Vector3dVector(frame.rgb.astype(np.float32) / 255.0)
    grippers = combined_grippers(frame.grasps[: args.top_k])
    axis = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.08)
    visualizer = o3d.visualization.Visualizer()
    if not visualizer.create_window(
        window_name=f"GraspNet Realtime Viewer - {args.host}:{args.port}",
        width=1500,
        height=900,
        left=80,
        top=60,
        visible=True,
    ):
        receiver.stop()
        raise SystemExit("Open3D could not create the native Windows window")
    visualizer.add_geometry(cloud)
    visualizer.add_geometry(grippers)
    visualizer.add_geometry(axis)
    render = visualizer.get_render_option()
    render.point_size = 2.0
    render.background_color = np.array([0.015, 0.025, 0.04])
    last_sequence = None
    last_report = time.monotonic()
    report_frames = 0
    try:
        while visualizer.poll_events():
            latest, stats = receiver.snapshot()
            if latest is not None and latest.sequence != last_sequence:
                cloud.points = o3d.utility.Vector3dVector(latest.xyz)
                cloud.colors = o3d.utility.Vector3dVector(
                    latest.rgb.astype(np.float32) / 255.0
                )
                updated_grippers = combined_grippers(latest.grasps[: args.top_k])
                copy_mesh(grippers, updated_grippers)
                visualizer.update_geometry(cloud)
                visualizer.update_geometry(grippers)
                last_sequence = latest.sequence
                report_frames += 1
            visualizer.update_renderer()
            now = time.monotonic()
            if now - last_report >= 2.0:
                fps = report_frames / (now - last_report)
                age = now - stats.last_receive_time if stats.last_receive_time else -1.0
                print(
                    f"viewer_fps={fps:.2f} seq={stats.last_sequence} "
                    f"age={age:.3f}s gaps={stats.sequence_gaps} errors={stats.errors}"
                )
                last_report, report_frames = now, 0
            time.sleep(0.005)
    finally:
        receiver.stop()
        visualizer.destroy_window()


if __name__ == "__main__":
    main()
