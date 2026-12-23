"""ESTUN S3-60 Live TCP & Task-Frame Calibration Workbench.

Features:
  - Strictly READ-ONLY TCP client for ESTUN port 11002 (60-byte joint frames).
    Never connects to trajectory (11000) or I/O (11004/11005) ports and never
    writes any bytes to the robot controller.
  - Live OpenCV camera MJPEG streamer (e.g. Intel RealSense D435i RGB on Windows)
    with optional crosshair and real-time ChArUco 5x7 (DICT_5X5_1000, 20/15mm)
    detection overlay, plus snapshot saving.
  - Also supports batch paste / CSV / JSON / ROS YAML import and manual entry.
  - Full calibration solvers: N-point pivot TCP, 6-point orientation,
    eye-in-hand extrinsic preservation, ChArUco task frame, and offline
    robot-vs-vision error comparison.
"""

from __future__ import annotations

import argparse
import collections
import json
import math
import re
import socket
import struct
import threading
import time
from datetime import datetime
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Deque, Dict, List, Optional, Sequence
from urllib.parse import urlparse

import numpy as np

try:
    import cv2  # type: ignore

    HAS_CV2 = True
except Exception:
    cv2 = None
    HAS_CV2 = False

from kinematics import (
    RobotModel,
    generate_demo_samples,
    matrix_from_pose_input,
    pose_dict_from_matrix,
    preserve_handeye_extrinsic,
    sample_flange_transform,
    solve_task_frame,
    solve_tcp_orientation,
    solve_tcp_pivot,
)
from handeye import detect_charuco_in_frame, solve_eye_in_hand

ROOT_DIR = Path(__file__).resolve().parent
RESULTS_DIR = ROOT_DIR / "results"
SNAPSHOT_DIR = ROOT_DIR / "snapshots"
INDEX_HTML = ROOT_DIR / "index.html"

HEADER_BYTES = struct.pack("<4i", 56, 10, 1, 0)
FRAME_SIZE = 60
_FLOAT_RE = re.compile(
    r"(?<![A-Za-z0-9_])[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?(?![A-Za-z0-9_])"
)


# ---------------------------------------------------------------------------
# Batch Parser & Offline Comparison
# ---------------------------------------------------------------------------


def _sample_from_6_nums(nums: List[float], mode: str, label: str, note: str) -> Dict[str, Any]:
    if mode == "flange_pose":
        return {
            "input_type": "flange_pose",
            "flange_pose": {"xyz_mm": nums[:3], "rpy_deg": nums[3:6]},
            "label": label,
            "note": note,
            "source": "import",
        }
    if mode == "joints_rad":
        return {
            "input_type": "joints_rad",
            "joints_rad": nums[:6],
            "label": label,
            "note": note,
            "source": "import",
        }
    return {
        "input_type": "joints_deg",
        "joints_deg": nums[:6],
        "label": label,
        "note": note,
        "source": "import",
    }


def parse_batch_samples(text: str, mode: str = "joints_deg") -> List[Dict[str, Any]]:
    raw = (text or "").strip()
    if not raw:
        raise ValueError("粘贴内容为空")
    results: List[Dict[str, Any]] = []

    if raw[0] in "[{":
        try:
            obj = json.loads(raw)
            items = obj if isinstance(obj, list) else obj.get("samples", [obj])
            for idx, it in enumerate(items, start=1):
                if isinstance(it, dict):
                    if "joints_rad" in it and it["joints_rad"]:
                        results.append(
                            {
                                "input_type": "joints_rad",
                                "joints_rad": [float(x) for x in it["joints_rad"][:6]],
                                "label": str(it.get("label", "")).strip(),
                                "note": str(it.get("note", "JSON导入")).strip(),
                                "source": "import",
                            }
                        )
                    elif "joints_deg" in it and it["joints_deg"]:
                        results.append(
                            {
                                "input_type": "joints_deg",
                                "joints_deg": [float(x) for x in it["joints_deg"][:6]],
                                "label": str(it.get("label", "")).strip(),
                                "note": str(it.get("note", "JSON导入")).strip(),
                                "source": "import",
                            }
                        )
                    elif "flange_pose" in it and isinstance(it["flange_pose"], dict):
                        results.append(
                            {
                                "input_type": "flange_pose",
                                "flange_pose": it["flange_pose"],
                                "label": str(it.get("label", "")).strip(),
                                "note": str(it.get("note", "JSON导入")).strip(),
                                "source": "import",
                            }
                        )
                    else:
                        raise ValueError(f"JSON 第 {idx} 项缺少 joints_deg / joints_rad / flange_pose")
                elif isinstance(it, list) and len(it) >= 6:
                    results.append(_sample_from_6_nums([float(x) for x in it[:6]], mode, "", "JSON导入"))
                else:
                    raise ValueError(f"JSON 第 {idx} 项格式无效")
            if results:
                return results
        except json.JSONDecodeError:
            pass

    if "position:" in raw:
        lines = raw.splitlines()
        i = 0
        while i < len(lines):
            line = lines[i].strip()
            if line.startswith("position:"):
                after = line[len("position:") :].strip()
                nums: List[float] = []
                if after.startswith("["):
                    block = after
                    while "]" not in block and i + 1 < len(lines):
                        i += 1
                        block += " " + lines[i].strip()
                    nums = [float(x) for x in _FLOAT_RE.findall(block)]
                else:
                    j = i + 1
                    while j < len(lines):
                        nxt = lines[j].strip()
                        if nxt.startswith("-"):
                            m = _FLOAT_RE.search(nxt[1:])
                            if m:
                                nums.append(float(m.group(0)))
                            j += 1
                        elif not nxt:
                            j += 1
                        else:
                            break
                    i = j - 1
                if len(nums) >= 6:
                    results.append(
                        {
                            "input_type": "joints_rad",
                            "joints_rad": nums[:6],
                            "label": "",
                            "note": "YAML /joint_states 导入",
                            "source": "import",
                        }
                    )
            i += 1
        if results:
            return results

    for line_no, raw_line in enumerate(raw.splitlines(), start=1):
        line = raw_line.strip()
        if not line or line.startswith("#") or line.startswith("//"):
            continue
        label = ""
        rest = line
        m_label = re.match(
            r"^([A-Za-z\u4e00-\u9fff][A-Za-z0-9_\-\u4e00-\u9fff]*)\s*[:,\t; ]\s*(.+)$", line
        )
        if m_label and not re.match(r"^[-+]?\d", m_label.group(1)):
            label = m_label.group(1)
            rest = m_label.group(2)
        nums = [float(x) for x in _FLOAT_RE.findall(rest)]
        if len(nums) == 0:
            continue
        if len(nums) < 6:
            raise ValueError(f"第 {line_no} 行只解析到 {len(nums)} 个数字（至少需要 6 个）: {line}")
        results.append(_sample_from_6_nums(nums[:6], mode, label, "批量粘贴导入"))

    if not results:
        raise ValueError("未解析到有效采样点")
    return results


def compare_robot_and_vision_points(
    pairs: List[Dict[str, Any]], threshold_mm: float = 5.0
) -> Dict[str, Any]:
    if not pairs:
        raise ValueError("至少需要 1 组对比点")
    items, norms, dxs, dys, dzs = [], [], [], [], []
    for idx, p in enumerate(pairs, start=1):
        pr = np.asarray([float(x) for x in p["robot_mm"]], dtype=np.float64)
        pv = np.asarray([float(x) for x in p["vision_mm"]], dtype=np.float64)
        if pr.shape != (3,) or pv.shape != (3,):
            raise ValueError(f"第 {idx} 组点坐标必须包含 3 个数值")
        diff = pv - pr
        dist = float(np.linalg.norm(diff))
        norms.append(dist)
        dxs.append(float(diff[0]))
        dys.append(float(diff[1]))
        dzs.append(float(diff[2]))
        items.append(
            {
                "label": str(p.get("label") or f"V{idx}"),
                "robot_mm": [round(float(x), 3) for x in pr],
                "vision_mm": [round(float(x), 3) for x in pv],
                "diff_xyz_mm": [round(float(x), 3) for x in diff],
                "error_mm": round(dist, 3),
                "passed": bool(dist <= threshold_mm),
            }
        )
    arr = np.asarray(norms, dtype=np.float64)
    return {
        "ok": True,
        "count": len(items),
        "threshold_mm": round(threshold_mm, 2),
        "rms_error_mm": round(float(np.sqrt(np.mean(arr ** 2))), 3),
        "max_error_mm": round(float(np.max(arr)), 3),
        "mean_bias_xyz_mm": [
            round(float(np.mean(dxs)), 3),
            round(float(np.mean(dys)), 3),
            round(float(np.mean(dzs)), 3),
        ],
        "passed_all": bool(all(it["passed"] for it in items)),
        "items": items,
    }


# ---------------------------------------------------------------------------
# Strictly Read-Only ESTUN 11002 TCP Reader
# ---------------------------------------------------------------------------


class RobotStreamReader:
    def __init__(self, model: RobotModel) -> None:
        self.model = model
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._sock: Optional[socket.socket] = None

        self.host = "192.168.10.10"
        self.port = 11002
        self.running = False
        self.connected = False
        self.frames = 0
        self.last_rx_monotonic: Optional[float] = None
        self.last_rx_wall: Optional[str] = None
        self.last_error: Optional[str] = None
        self.rx_times: Deque[float] = collections.deque(maxlen=40)
        self.last_joints_rad: Optional[List[float]] = None
        self.last_seq: Optional[int] = None

    def start(self, host: str = "192.168.10.10", port: int = 11002) -> Dict[str, Any]:
        self.stop()
        with self._lock:
            self.host = str(host).strip() or "192.168.10.10"
            self.port = int(port)
            self.running = True
            self.connected = False
            self.frames = 0
            self.last_rx_monotonic = None
            self.last_rx_wall = None
            self.last_error = None
            self.rx_times.clear()
            self.last_joints_rad = None
            self._stop_event = threading.Event()
            self._thread = threading.Thread(
                target=self._run_loop, args=(self._stop_event,), daemon=True
            )
            self._thread.start()
        time.sleep(0.25)
        return self.status()

    def stop(self) -> Dict[str, Any]:
        self._stop_event.set()
        sock = self._sock
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                sock.close()
            except OSError:
                pass
        t = self._thread
        if t is not None and t.is_alive():
            t.join(timeout=1.5)
        with self._lock:
            self.running = False
            self.connected = False
            self._sock = None
            self._thread = None
        return self.status()

    def _run_loop(self, stop_event: threading.Event) -> None:
        buf = bytearray()
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.settimeout(2.5)
            with self._lock:
                self._sock = sock
            sock.connect((self.host, self.port))
            with self._lock:
                self.connected = True
                self.last_error = None
            while not stop_event.is_set():
                try:
                    chunk = sock.recv(4096)
                except socket.timeout:
                    with self._lock:
                        if self.frames == 0:
                            self.last_error = (
                                f"已连上 {self.host}:{self.port}，但持续超时未收到 60 字节关节帧"
                                "（请检查工控机 `sudo ss -tnp | grep :11002`，确认未被其他节点独占）。"
                            )
                        else:
                            self.last_error = "关节状态流暂时超时（>2.5s 无新帧）"
                    continue
                if not chunk:
                    with self._lock:
                        self.last_error = "工控机关闭了 11002 连接"
                    break
                buf.extend(chunk)
                while len(buf) >= FRAME_SIZE:
                    idx = buf.find(HEADER_BYTES)
                    if idx == -1:
                        if len(buf) > 15:
                            del buf[:-15]
                        break
                    if idx > 0:
                        del buf[:idx]
                    if len(buf) < FRAME_SIZE:
                        break
                    frame = bytes(buf[:FRAME_SIZE])
                    del buf[:FRAME_SIZE]
                    unpacked = struct.unpack("<5i6f4f", frame)
                    seq_id = int(unpacked[4])
                    joints = [float(x) for x in unpacked[5:11]]
                    if not all(math.isfinite(x) for x in joints):
                        continue
                    now_m = time.monotonic()
                    with self._lock:
                        self.last_joints_rad = joints
                        self.last_seq = seq_id
                        self.frames += 1
                        self.last_rx_monotonic = now_m
                        self.last_rx_wall = datetime.now().strftime("%H:%M:%S.%f")[:-3]
                        self.rx_times.append(now_m)
                        self.last_error = None
        except OSError as exc:
            if not stop_event.is_set():
                with self._lock:
                    self.last_error = f"连接 {self.host}:{self.port} 失败: {exc}"
        finally:
            with self._lock:
                self.connected = False
                self.running = False
                sock = self._sock
                self._sock = None
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass

    def ingest_external_joints(
        self,
        joints_rad: Sequence[float],
        source_label: str = "ipc_ros2_bridge",
    ) -> Dict[str, Any]:
        vals = [float(x) for x in joints_rad]
        if len(vals) != 6 or not all(math.isfinite(x) for x in vals):
            raise ValueError("joints_rad 必须是 6 个有限弧度值")
        now_m = time.monotonic()
        with self._lock:
            self.host = source_label
            self.running = True
            self.connected = True
            self.last_joints_rad = vals
            self.frames += 1
            self.last_rx_monotonic = now_m
            self.last_rx_wall = datetime.now().strftime("%H:%M:%S.%f")[:-3]
            self.rx_times.append(now_m)
            self.last_error = None
        return self.status()

    def status(self) -> Dict[str, Any]:
        with self._lock:
            now_m = time.monotonic()
            age_s = round(now_m - self.last_rx_monotonic, 3) if self.last_rx_monotonic is not None else None
            hz = 0.0
            if len(self.rx_times) >= 2:
                dt = self.rx_times[-1] - self.rx_times[0]
                if dt > 0:
                    hz = (len(self.rx_times) - 1) / dt
            joints_rad = list(self.last_joints_rad) if self.last_joints_rad is not None else None
            out: Dict[str, Any] = {
                "running": self.running,
                "connected": self.connected,
                "host": self.host,
                "port": self.port,
                "read_only": True,
                "frames": self.frames,
                "hz": round(hz, 2),
                "age_s": age_s,
                "last_rx_time": self.last_rx_wall,
                "seq_id": self.last_seq,
                "last_error": self.last_error,
                "has_fresh_frame": bool(age_s is not None and age_s < 1.5),
            }
        if joints_rad is not None:
            T = self.model.fk(joints_rad, "base_link", "link6")
            out["joints_rad"] = [round(x, 6) for x in joints_rad]
            out["joints_deg"] = [round(math.degrees(x), 4) for x in joints_rad]
            out["flange_pose"] = pose_dict_from_matrix(T)
            out["links_mm"] = self.model.fk_links(joints_rad, "base_link", "link6")
        else:
            out["joints_rad"] = None
            out["joints_deg"] = None
            out["flange_pose"] = None
            out["links_mm"] = self.model.fk_links([0.0] * 6, "base_link", "link6")
        return out


# ---------------------------------------------------------------------------
# Live OpenCV Camera Manager (RealSense D435i RGB / USB Camera)
# ---------------------------------------------------------------------------


class CameraManager:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self.running = False
        self.index = 2
        self.width = 640
        self.height = 480
        self.crosshair = True
        self.charuco_overlay = True
        self.frames = 0
        self.fps = 0.0
        self.last_error: Optional[str] = None
        self.last_jpeg: Optional[bytes] = None
        self.last_frame_bgr: Optional[np.ndarray] = None
        self.last_rx_mono: Optional[float] = None
        self.detected_markers = 0
        self.detected_corners = 0
        self._rx_times: Deque[float] = collections.deque(maxlen=30)

        self._aruco_dict = None
        self._charuco_board = None
        self._aruco_params = None
        self._charuco_detector = None
        if HAS_CV2 and hasattr(cv2, "aruco"):
            try:
                self._aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)
                self._charuco_board = cv2.aruco.CharucoBoard(
                    (5, 7), 0.020, 0.015, self._aruco_dict
                )
                self._aruco_params = cv2.aruco.DetectorParameters()
                if hasattr(cv2.aruco, "CharucoDetector"):
                    self._charuco_detector = cv2.aruco.CharucoDetector(self._charuco_board)
            except Exception:
                pass

    def start(self, index: int = 2, width: int = 640, height: int = 480) -> Dict[str, Any]:
        if not HAS_CV2:
            raise RuntimeError("当前 Python 环境未安装 OpenCV (cv2)")
        self.stop()
        with self._lock:
            self.index = int(index)
            self.width = int(width)
            self.height = int(height)
            self.running = True
            self.frames = 0
            self.fps = 0.0
            self.last_error = None
            self.last_jpeg = None
            self.last_frame_bgr = None
            self.last_rx_mono = None
            self.detected_markers = 0
            self.detected_corners = 0
            self._rx_times.clear()
            self._stop_event = threading.Event()
            self._thread = threading.Thread(
                target=self._loop, args=(self._stop_event, self.index, self.width, self.height), daemon=True
            )
            self._thread.start()
        time.sleep(0.5)
        return self.status()

    def stop(self) -> Dict[str, Any]:
        self._stop_event.set()
        t = self._thread
        if t is not None and t.is_alive():
            t.join(timeout=2.0)
        with self._lock:
            self.running = False
            self._thread = None
        return self.status()

    def set_options(self, crosshair: Optional[bool] = None, charuco_overlay: Optional[bool] = None) -> Dict[str, Any]:
        with self._lock:
            if crosshair is not None:
                self.crosshair = bool(crosshair)
            if charuco_overlay is not None:
                self.charuco_overlay = bool(charuco_overlay)
        return self.status()

    def _draw_overlays(self, frame: np.ndarray, draw_cross: bool, draw_charuco: bool) -> tuple[np.ndarray, int, int]:
        out = frame.copy()
        n_markers = 0
        n_corners = 0
        if draw_charuco and self._aruco_dict is not None:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            try:
                if self._charuco_detector is not None:
                    c_corners, c_ids, m_corners, m_ids = self._charuco_detector.detectBoard(gray)
                else:
                    m_corners, m_ids, _ = cv2.aruco.detectMarkers(
                        gray, self._aruco_dict, parameters=self._aruco_params
                    )
                    c_corners, c_ids = None, None
                    if m_ids is not None and len(m_ids) > 0:
                        _, c_corners, c_ids = cv2.aruco.interpolateCornersCharuco(
                            m_corners, m_ids, gray, self._charuco_board
                        )
                if m_ids is not None and len(m_ids) > 0:
                    n_markers = int(len(m_ids))
                    cv2.aruco.drawDetectedMarkers(out, m_corners, m_ids)
                if c_ids is not None and len(c_ids) > 0:
                    n_corners = int(len(c_ids))
                    cv2.aruco.drawDetectedCornersCharuco(out, c_corners, c_ids, (255, 160, 0))
            except Exception:
                pass
            cv2.putText(
                out,
                f"ChArUco 5x7 | markers={n_markers} corners={n_corners}",
                (10, 24),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.58,
                (40, 240, 120) if n_corners >= 12 else (60, 190, 255),
                2,
                cv2.LINE_AA,
            )
        if draw_cross:
            h, w = out.shape[:2]
            cx, cy = w // 2, h // 2
            cv2.line(out, (cx - 28, cy), (cx + 28, cy), (0, 255, 180), 1)
            cv2.line(out, (cx, cy - 28), (cx, cy + 28), (0, 255, 180), 1)
            cv2.circle(out, (cx, cy), 4, (0, 255, 180), 1)
        return out, n_markers, n_corners

    def _loop(self, stop_event: threading.Event, index: int, width: int, height: int) -> None:
        cap = None
        try:
            cap = cv2.VideoCapture(index, cv2.CAP_DSHOW)
            if not cap.isOpened():
                cap = cv2.VideoCapture(index)
            if not cap.isOpened():
                with self._lock:
                    self.last_error = f"无法打开摄像头 index={index}（可能被其他程序占用或不存在）"
                    self.running = False
                return
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            cap.set(cv2.CAP_PROP_FPS, 15)

            while not stop_event.is_set():
                ok, frame = cap.read()
                if not ok or frame is None:
                    with self._lock:
                        self.last_error = f"读取摄像头 index={index} 帧失败"
                    time.sleep(0.1)
                    continue
                with self._lock:
                    draw_cross = self.crosshair
                    draw_charuco = self.charuco_overlay
                annotated, nm, nc = self._draw_overlays(frame, draw_cross, draw_charuco)
                ok_jpg, jpg = cv2.imencode(".jpg", annotated, [int(cv2.IMWRITE_JPEG_QUALITY), 82])
                if not ok_jpg:
                    continue
                now_m = time.monotonic()
                with self._lock:
                    self.last_frame_bgr = frame
                    self.last_jpeg = jpg.tobytes()
                    self.last_rx_mono = now_m
                    self.frames += 1
                    self._rx_times.append(now_m)
                    self.detected_markers = nm
                    self.detected_corners = nc
                    self.last_error = None
                    if len(self._rx_times) >= 2:
                        dt = self._rx_times[-1] - self._rx_times[0]
                        if dt > 0:
                            self.fps = (len(self._rx_times) - 1) / dt
                time.sleep(0.03)
        except Exception as exc:
            with self._lock:
                self.last_error = f"摄像头线程异常: {exc}"
        finally:
            if cap is not None:
                try:
                    cap.release()
                except Exception:
                    pass
            with self._lock:
                self.running = False

    def save_snapshot(self, label: str = "") -> Dict[str, Any]:
        with self._lock:
            frame = self.last_frame_bgr.copy() if self.last_frame_bgr is not None else None
        if frame is None:
            raise ValueError("当前没有可用画面，请先开启摄像头")
        SNAPSHOT_DIR.mkdir(parents=True, exist_ok=True)
        safe = "".join(c if (c.isalnum() or c in "-_") else "_" for c in (label or "snap"))
        fname = f"{datetime.now().strftime('%Y%m%d_%H%M%S')}_{safe}.png"
        out_path = SNAPSHOT_DIR / fname
        cv2.imwrite(str(out_path), frame)
        return {"ok": True, "filename": fname, "path": str(out_path)}

    def status(self) -> Dict[str, Any]:
        with self._lock:
            age_s = round(time.monotonic() - self.last_rx_mono, 3) if self.last_rx_mono is not None else None
            return {
                "cv2_available": HAS_CV2,
                "running": self.running,
                "index": self.index,
                "width": self.width,
                "height": self.height,
                "crosshair": self.crosshair,
                "charuco_overlay": self.charuco_overlay,
                "frames": self.frames,
                "fps": round(self.fps, 1),
                "age_s": age_s,
                "has_frame": bool(self.last_jpeg is not None and age_s is not None and age_s < 2.0),
                "detected_markers": self.detected_markers,
                "detected_corners": self.detected_corners,
                "last_error": self.last_error,
            }

    def get_jpeg(self) -> Optional[bytes]:
        with self._lock:
            return self.last_jpeg

    def get_raw_frame(self) -> Optional[np.ndarray]:
        with self._lock:
            return self.last_frame_bgr.copy() if self.last_frame_bgr is not None else None


# ---------------------------------------------------------------------------
# App State & HTTP Server
# ---------------------------------------------------------------------------


class CalibrationAppState:
    def __init__(self, model: RobotModel, bind_host: str, bind_port: int) -> None:
        self.model = model
        self.bind_host = bind_host
        self.bind_port = bind_port
        self.robot = RobotStreamReader(model)
        self.camera = CameraManager()
        self.lock = threading.Lock()
        self.samples: List[Dict[str, Any]] = []
        self.next_id = 1
        self.session_name = f"tcp_session_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
        self.handeye_samples: List[Dict[str, Any]] = []
        self.handeye_next_id = 1
        self.handeye_method = "PARK"
        self.handeye_result: Optional[Dict[str, Any]] = None
        RESULTS_DIR.mkdir(parents=True, exist_ok=True)
        SNAPSHOT_DIR.mkdir(parents=True, exist_ok=True)

    def _enrich_sample(self, s: Dict[str, Any]) -> Dict[str, Any]:
        T = sample_flange_transform(s, self.model)
        out = dict(s)
        out["resolved_flange"] = pose_dict_from_matrix(T)
        return out

    def snapshot(self) -> Dict[str, Any]:
        with self.lock:
            enriched = [self._enrich_sample(s) for s in self.samples]
            pivot = (
                solve_tcp_pivot(self.samples, self.model)
                if self.samples
                else {
                    "ok": False,
                    "error": "尚未采集点位（可连 11002 实时抓拍、批量粘贴导入，或点“加载演示数据”）",
                    "enabled_count": 0,
                    "total_count": 0,
                }
            )
            saved_files = sorted([p.name for p in RESULTS_DIR.glob("*.json")], reverse=True)[:30]
            he_compact = [
                {
                    "id": hs["id"],
                    "label": hs["label"],
                    "enabled": hs.get("enabled", True),
                    "timestamp": hs.get("timestamp", ""),
                    "marker_count": hs.get("marker_count", 0),
                    "corner_count": hs.get("corner_count", 0),
                    "flange_xyz_mm": hs.get("flange_xyz_mm", [0, 0, 0]),
                    "snapshot": hs.get("snapshot", ""),
                }
                for hs in self.handeye_samples
            ]
            return {
                "mode": "live_and_offline",
                "bind_host": self.bind_host,
                "bind_port": self.bind_port,
                "session_name": self.session_name,
                "model": self.model.metadata(),
                "robot": self.robot.status(),
                "camera": self.camera.status(),
                "samples": enriched,
                "pivot_result": pivot,
                "handeye": {
                    "method": self.handeye_method,
                    "samples": he_compact,
                    "result": self.handeye_result,
                },
                "saved_sessions": saved_files,
                "server_time": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
            }

    def _normalize_sample(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        input_type = payload.get("input_type", "joints_deg")
        sample: Dict[str, Any] = {
            "enabled": bool(payload.get("enabled", True)),
            "source": str(payload.get("source", "manual")),
            "note": str(payload.get("note", "")).strip(),
            "timestamp": datetime.now().strftime("%H:%M:%S"),
            "label": str(payload.get("label", "")).strip(),
        }
        if input_type == "joints_rad":
            vals = [float(x) for x in payload["joints_rad"]]
            if len(vals) != 6 or not all(math.isfinite(x) for x in vals):
                raise ValueError("joints_rad 必须是 6 个有限数值")
            sample["input_type"] = "joints_rad"
            sample["joints_rad"] = [round(x, 7) for x in vals]
            sample["joints_deg"] = [round(math.degrees(x), 4) for x in vals]
        elif input_type == "joints_deg":
            vals = [float(x) for x in payload["joints_deg"]]
            if len(vals) != 6 or not all(math.isfinite(x) for x in vals):
                raise ValueError("joints_deg 必须是 6 个有限数值")
            sample["input_type"] = "joints_rad"
            sample["joints_deg"] = [round(x, 4) for x in vals]
            sample["joints_rad"] = [round(math.radians(x), 7) for x in vals]
        elif input_type == "flange_pose":
            T = matrix_from_pose_input(payload["flange_pose"])
            pd = pose_dict_from_matrix(T)
            sample["input_type"] = "flange_pose"
            sample["flange_pose"] = {"xyz_mm": pd["xyz_mm"], "rpy_deg": pd["rpy_deg"]}
        else:
            raise ValueError(f"未知的 input_type: {input_type}")
        sample_flange_transform(sample, self.model)
        return sample

    def add_sample(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        sample = self._normalize_sample(payload)
        with self.lock:
            sid = self.next_id
            self.next_id += 1
            sample["id"] = sid
            if not sample["label"]:
                sample["label"] = f"P{sid}"
            self.samples.append(sample)
        return self.snapshot()

    def capture_live(self, label: str = "", note: str = "", save_snap: bool = False) -> Dict[str, Any]:
        st = self.robot.status()
        if not st["has_fresh_frame"] or st["joints_rad"] is None:
            raise ValueError("当前没有新鲜的 11002 关节状态帧，请先连接工控机并确认数据流正常。")
        snap_file = None
        if save_snap and self.camera.status()["has_frame"]:
            snap_file = self.camera.save_snapshot(label or f"P{self.next_id}")["filename"]
        note_str = note or f"11002 实时采集 ({st['last_rx_time']})"
        if snap_file:
            note_str += f" | 图: {snap_file}"
        return self.add_sample(
            {
                "input_type": "joints_rad",
                "joints_rad": st["joints_rad"],
                "label": label,
                "note": note_str,
                "source": "live_11002",
            }
        )

    def import_batch(self, text: str, mode: str = "joints_deg") -> Dict[str, Any]:
        normalized = [self._normalize_sample(item) for item in parse_batch_samples(text, mode=mode)]
        with self.lock:
            for sample in normalized:
                sid = self.next_id
                self.next_id += 1
                sample["id"] = sid
                if not sample["label"]:
                    sample["label"] = f"P{sid}"
                self.samples.append(sample)
        return {"imported_count": len(normalized), "state": self.snapshot()}

    def update_sample(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        sid = int(payload["id"])
        with self.lock:
            for s in self.samples:
                if int(s["id"]) == sid:
                    if "enabled" in payload:
                        s["enabled"] = bool(payload["enabled"])
                    if "label" in payload:
                        s["label"] = str(payload["label"]).strip() or s["label"]
                    if "note" in payload:
                        s["note"] = str(payload["note"]).strip()
                    break
        return self.snapshot()

    def delete_sample(self, sid: int) -> Dict[str, Any]:
        with self.lock:
            self.samples = [s for s in self.samples if int(s["id"]) != int(sid)]
        return self.snapshot()

    def clear_samples(self) -> Dict[str, Any]:
        with self.lock:
            self.samples = []
            self.next_id = 1
            self.session_name = f"tcp_session_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
        return self.snapshot()

    def load_demo(self) -> Dict[str, Any]:
        demo = generate_demo_samples(self.model)
        with self.lock:
            self.samples = demo
            self.next_id = len(demo) + 1
            self.session_name = f"demo_session_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
        return self.snapshot()

    def save_session(self, name: str = "") -> Dict[str, Any]:
        snap = self.snapshot()
        safe_name = "".join(
            c if (c.isalnum() or c in "-_") else "_" for c in (name or snap["session_name"]).strip()
        )
        if not safe_name:
            safe_name = f"tcp_session_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
        filename = safe_name if safe_name.endswith(".json") else f"{safe_name}.json"
        out_path = RESULTS_DIR / filename
        out_path.write_text(
            json.dumps(
                {
                    "saved_at": datetime.now().isoformat(timespec="seconds"),
                    "session_name": safe_name,
                    "samples": self.samples,
                    "pivot_result": snap["pivot_result"],
                    "model_default_joint_e": snap["model"]["default_joint_e"],
                },
                ensure_ascii=False,
                indent=2,
            ),
            encoding="utf-8",
        )
        return {"ok": True, "filename": filename, "path": str(out_path), "state": self.snapshot()}

    def _recompute_handeye_locked(self) -> None:
        enabled = [s for s in self.handeye_samples if s.get("enabled", True)]
        if len(enabled) < 6:
            self.handeye_result = {
                "ok": False,
                "error": f"已采集 {len(enabled)} 组有效手眼样本（最少 6 组可试算，强烈建议 15~20 组多角度姿态）",
                "enabled_count": len(enabled),
                "total_count": len(self.handeye_samples),
            }
            return
        tcp_m = None
        world_m = None
        if self.samples:
            piv = solve_tcp_pivot(self.samples, self.model)
            if piv.get("ok"):
                tcp_m = piv.get("tcp_offset_m")
                world_m = piv.get("pivot_world_m")
        self.handeye_result = solve_eye_in_hand(
            self.handeye_samples,
            preferred_method=self.handeye_method,
            tcp_offset_m=tcp_m,
            touched_id8_world_m=world_m,
        )

    def handeye_capture(self, label: str = "") -> Dict[str, Any]:
        rst = self.robot.status()
        if not rst["has_fresh_frame"] or rst["joints_rad"] is None:
            raise ValueError("当前没有新鲜的机械臂关节状态，请确认 bridge_ipc_joints.py 或 11002 在线。")
        frame = self.camera.get_raw_frame()
        if frame is None:
            raise ValueError("当前没有可用相机画面，请先点右上角「开画面」。")
        det = detect_charuco_in_frame(frame)
        if not det["ok"] or det["corner_count"] < 8:
            raise ValueError(
                f"当前画面仅检测到 {det['corner_count']} 个 ChArUco 角点（至少需要 8 个，建议 ≥ 12 个），请调整角度或避开反光。"
            )
        T_6 = self.model.fk(rst["joints_rad"], "base_link", "link6")
        pd = pose_dict_from_matrix(T_6)
        with self.lock:
            sid = self.handeye_next_id
            self.handeye_next_id += 1
            lbl = (label or f"HE{sid}").strip()
            snap_info = self.camera.save_snapshot(f"he_{lbl}")
            self.handeye_samples.append(
                {
                    "id": sid,
                    "label": lbl,
                    "enabled": True,
                    "timestamp": datetime.now().strftime("%H:%M:%S"),
                    "joints_rad": rst["joints_rad"],
                    "joints_deg": rst["joints_deg"],
                    "base_T_link6": pd["matrix"],
                    "flange_xyz_mm": pd["xyz_mm"],
                    "marker_count": det["marker_count"],
                    "corner_count": det["corner_count"],
                    "image_size": det["image_size"],
                    "corners_px": det["corners_px"],
                    "ids": det["ids"],
                    "snapshot": snap_info["filename"],
                }
            )
            self._recompute_handeye_locked()
        return self.snapshot()

    def handeye_update(self, sid: int, enabled: bool) -> Dict[str, Any]:
        with self.lock:
            for s in self.handeye_samples:
                if int(s["id"]) == int(sid):
                    s["enabled"] = bool(enabled)
                    break
            self._recompute_handeye_locked()
        return self.snapshot()

    def handeye_delete(self, sid: int) -> Dict[str, Any]:
        with self.lock:
            self.handeye_samples = [s for s in self.handeye_samples if int(s["id"]) != int(sid)]
            self._recompute_handeye_locked()
        return self.snapshot()

    def handeye_clear(self) -> Dict[str, Any]:
        with self.lock:
            self.handeye_samples = []
            self.handeye_next_id = 1
            self.handeye_result = None
        return self.snapshot()

    def handeye_solve(self, method: str = "PARK") -> Dict[str, Any]:
        with self.lock:
            self.handeye_method = method.upper()
            self._recompute_handeye_locked()
        return self.snapshot()

    def handeye_save(self, name: str = "") -> Dict[str, Any]:
        with self.lock:
            self._recompute_handeye_locked()
            safe = "".join(
                c if (c.isalnum() or c in "-_") else "_"
                for c in (name or f"handeye_{datetime.now().strftime('%Y%m%d_%H%M%S')}").strip()
            )
            fname = safe if safe.endswith(".json") else f"{safe}.json"
            out_path = RESULTS_DIR / fname
            out_path.write_text(
                json.dumps(
                    {
                        "saved_at": datetime.now().isoformat(timespec="seconds"),
                        "method": self.handeye_method,
                        "samples": self.handeye_samples,
                        "result": self.handeye_result,
                    },
                    ensure_ascii=False,
                    indent=2,
                ),
                encoding="utf-8",
            )
        return {"ok": True, "filename": fname, "path": str(out_path), "state": self.snapshot()}

    def load_session(self, filename: str) -> Dict[str, Any]:
        safe = Path(filename).name
        target = RESULTS_DIR / safe
        if not target.exists():
            raise FileNotFoundError(f"找不到文件: {safe}")
        data = json.loads(target.read_text(encoding="utf-8"))
        samples = data.get("samples", [])
        if not isinstance(samples, list):
            raise ValueError("会话文件格式错误")
        max_id = 0
        for i, s in enumerate(samples, start=1):
            sid = int(s.get("id", i))
            s["id"] = sid
            max_id = max(max_id, sid)
        with self.lock:
            self.samples = samples
            self.next_id = max_id + 1
            self.session_name = data.get("session_name", safe.replace(".json", ""))
        return self.snapshot()


def make_handler(app: CalibrationAppState):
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

        def _read_json(self) -> Dict[str, Any]:
            length = int(self.headers.get("Content-Length", "0"))
            if length == 0:
                return {}
            return json.loads(self.rfile.read(length).decode("utf-8"))

        def do_GET(self) -> None:
            parsed = urlparse(self.path)
            if parsed.path in ("/", "/index.html"):
                html = INDEX_HTML.read_bytes()
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(html)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(html)
                return
            if parsed.path == "/api/state":
                self._send_json(app.snapshot())
                return
            if parsed.path == "/api/health":
                self._send_json({"ok": True, "mode": "live_and_offline", "cv2": HAS_CV2})
                return
            if parsed.path == "/api/camera/stream":
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
                self.end_headers()
                try:
                    while True:
                        jpg = app.camera.get_jpeg()
                        if jpg is not None:
                            header = (
                                b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                + str(len(jpg)).encode("ascii")
                                + b"\r\n\r\n"
                            )
                            self.wfile.write(header + jpg + b"\r\n")
                            self.wfile.flush()
                        time.sleep(0.065)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return
            if parsed.path == "/api/export/csv":
                snap = app.snapshot()
                lines = [
                    "id,label,enabled,source,flange_x_mm,flange_y_mm,flange_z_mm,flange_rx_deg,flange_ry_deg,flange_rz_deg,error_mm,note"
                ]
                err_map = {}
                if snap["pivot_result"].get("ok"):
                    for ps in snap["pivot_result"]["per_sample"]:
                        err_map[ps["id"]] = ps["error_mm"]
                for s in snap["samples"]:
                    rf = s["resolved_flange"]
                    e = err_map.get(s["id"], "")
                    note = s.get("note", "").replace(",", " ")
                    lines.append(
                        f"{s['id']},{s['label']},{s.get('enabled', True)},{s.get('source', '')},"
                        f"{rf['xyz_mm'][0]},{rf['xyz_mm'][1]},{rf['xyz_mm'][2]},"
                        f"{rf['rpy_deg'][0]},{rf['rpy_deg'][1]},{rf['rpy_deg'][2]},{e},{note}"
                    )
                csv_bytes = ("\ufeff" + "\n".join(lines)).encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/csv; charset=utf-8")
                self.send_header("Content-Disposition", 'attachment; filename="tcp_samples.csv"')
                self.send_header("Content-Length", str(len(csv_bytes)))
                self.end_headers()
                self.wfile.write(csv_bytes)
                return
            self._send_json({"ok": False, "error": "Not found"}, 404)

        def do_POST(self) -> None:
            parsed = urlparse(self.path)
            try:
                body = self._read_json()
                path = parsed.path

                if path == "/api/robot/connect":
                    st = app.robot.start(
                        host=body.get("host", "192.168.10.10"),
                        port=int(body.get("port", 11002)),
                    )
                    self._send_json({"ok": True, "robot": st})
                elif path == "/api/robot/disconnect":
                    self._send_json({"ok": True, "robot": app.robot.stop()})
                elif path == "/api/robot/push_joints":
                    st = app.robot.ingest_external_joints(
                        joints_rad=body["joints_rad"],
                        source_label=body.get("source", "ipc_ros2_bridge"),
                    )
                    self._send_json({"ok": True, "robot": st})
                elif path == "/api/camera/start":
                    st = app.camera.start(
                        index=int(body.get("index", 2)),
                        width=int(body.get("width", 640)),
                        height=int(body.get("height", 480)),
                    )
                    self._send_json({"ok": True, "camera": st})
                elif path == "/api/camera/stop":
                    self._send_json({"ok": True, "camera": app.camera.stop()})
                elif path == "/api/camera/options":
                    st = app.camera.set_options(
                        crosshair=body.get("crosshair"),
                        charuco_overlay=body.get("charuco_overlay"),
                    )
                    self._send_json({"ok": True, "camera": st})
                elif path == "/api/camera/snapshot":
                    self._send_json(app.camera.save_snapshot(body.get("label", "manual")))
                elif path == "/api/samples/capture_live":
                    state = app.capture_live(
                        label=body.get("label", ""),
                        note=body.get("note", ""),
                        save_snap=bool(body.get("save_snap", True)),
                    )
                    self._send_json({"ok": True, "state": state})
                elif path == "/api/samples/add":
                    self._send_json({"ok": True, "state": app.add_sample(body)})
                elif path == "/api/samples/import_text":
                    res = app.import_batch(body.get("text", ""), mode=body.get("mode", "joints_deg"))
                    self._send_json({"ok": True, **res})
                elif path == "/api/samples/update":
                    self._send_json({"ok": True, "state": app.update_sample(body)})
                elif path == "/api/samples/delete":
                    self._send_json({"ok": True, "state": app.delete_sample(int(body["id"]))})
                elif path == "/api/samples/clear":
                    self._send_json({"ok": True, "state": app.clear_samples()})
                elif path == "/api/samples/load_demo":
                    self._send_json({"ok": True, "state": app.load_demo()})
                elif path == "/api/solve/orientation":
                    if "ref_joints_deg" in body and body["ref_joints_deg"] is not None:
                        ref_T = app.model.fk(
                            [math.radians(float(x)) for x in body["ref_joints_deg"]],
                            "base_link",
                            "link6",
                        )
                    elif "ref_flange_pose" in body and body["ref_flange_pose"] is not None:
                        ref_T = matrix_from_pose_input(body["ref_flange_pose"])
                    else:
                        raise ValueError("缺少参考法兰位姿")
                    res = solve_tcp_orientation(
                        p_tcp_m=[float(x) / 1000.0 for x in body["tcp_offset_mm"]],
                        ref_pose_T=ref_T,
                        p_origin_world_m=[float(x) / 1000.0 for x in body["p_origin_mm"]],
                        p_axis1_world_m=[float(x) / 1000.0 for x in body["p_axis1_mm"]],
                        p_axis2_world_m=[float(x) / 1000.0 for x in body["p_axis2_mm"]],
                        convention=body.get("convention", "z_then_xz"),
                    )
                    self._send_json(res)
                elif path == "/api/solve/handeye_preserve":
                    self._send_json(
                        preserve_handeye_extrinsic(
                            old_link6_to_e=body["old_link6_to_e"],
                            old_e_to_cam=body["old_e_to_cam"],
                            new_link6_to_tcp=body["new_link6_to_tcp"],
                            camera_frame=body.get("camera_frame", "camera_color_optical_frame"),
                            new_tcp_frame=body.get("new_tcp_frame", "link_e"),
                        )
                    )
                elif path == "/api/solve/task_frame":
                    p_diag = body.get("p_diag_mm")
                    if p_diag is not None and len(p_diag) != 3:
                        p_diag = None
                    self._send_json(
                        solve_task_frame(
                            p_origin_mm=body["p_origin_mm"],
                            p_x_mm=body["p_x_mm"],
                            p_y_mm=body["p_y_mm"],
                            p_diag_mm=p_diag,
                            expected_x_mm=float(body.get("expected_x_mm", 100.0)),
                            expected_y_mm=float(body.get("expected_y_mm", 140.0)),
                            board_thickness_mm=float(body.get("board_thickness_mm", 0.0)),
                        )
                    )
                elif path == "/api/solve/compare_points":
                    self._send_json(
                        compare_robot_and_vision_points(
                            pairs=body.get("pairs", []),
                            threshold_mm=float(body.get("threshold_mm", 5.0)),
                        )
                    )
                elif path == "/api/session/save":
                    self._send_json(app.save_session(body.get("name", "")))
                elif path == "/api/session/load":
                    self._send_json({"ok": True, "state": app.load_session(body["filename"])})
                elif path == "/api/handeye/capture":
                    self._send_json({"ok": True, "state": app.handeye_capture(label=body.get("label", ""))})
                elif path == "/api/handeye/update":
                    self._send_json({"ok": True, "state": app.handeye_update(int(body["id"]), bool(body["enabled"]))})
                elif path == "/api/handeye/delete":
                    self._send_json({"ok": True, "state": app.handeye_delete(int(body["id"]))})
                elif path == "/api/handeye/clear":
                    self._send_json({"ok": True, "state": app.handeye_clear()})
                elif path == "/api/handeye/solve":
                    self._send_json({"ok": True, "state": app.handeye_solve(method=body.get("method", "PARK"))})
                elif path == "/api/handeye/save":
                    self._send_json(app.handeye_save(name=body.get("name", "")))
                else:
                    self._send_json({"ok": False, "error": f"Unknown API: {path}"}, 404)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, 400)

    return Handler


def main() -> None:
    parser = argparse.ArgumentParser(description="ESTUN Live TCP & Task-Frame Calibration Workbench")
    parser.add_argument("--host", default="127.0.0.1", help="Bind host (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8775, help="Bind port (default: 8775)")
    args = parser.parse_args()

    model = RobotModel()
    app = CalibrationAppState(model, bind_host=args.host, bind_port=args.port)
    server = ThreadingHTTPServer((args.host, args.port), make_handler(app))
    print(f"TCP Calibration Workbench running at http://{args.host}:{args.port} (live robot 11002 + live camera)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        app.camera.stop()
        app.robot.stop()
        server.server_close()


if __name__ == "__main__":
    main()
