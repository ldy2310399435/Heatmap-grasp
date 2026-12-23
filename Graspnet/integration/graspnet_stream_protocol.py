#!/usr/bin/env python3
"""Versioned binary protocol for WSL GraspNet -> Windows visualization.

This module is transport-only and has no ROS or robot-control dependencies.
"""

from __future__ import annotations

from dataclasses import dataclass
import socket
import struct
import time
import zlib

import numpy as np


MAGIC = b"GNET"
VERSION = 1
FLAG_HAS_GRASPS = 1 << 0
HEADER = struct.Struct("!4sHHIQIHHII")
MAX_POINTS = 250_000
MAX_GRASPS = 256
MAX_PAYLOAD_BYTES = 16 * 1024 * 1024


class ProtocolError(RuntimeError):
    pass


@dataclass(frozen=True)
class GraspFrame:
    sequence: int
    timestamp_ns: int
    xyz: np.ndarray
    rgb: np.ndarray
    grasps: np.ndarray


def _normalise_arrays(xyz, rgb, grasps):
    xyz = np.asarray(xyz, dtype="<f4")
    rgb_array = np.asarray(rgb)
    if np.issubdtype(rgb_array.dtype, np.floating):
        rgb_array = np.clip(rgb_array, 0.0, 1.0) * 255.0
    rgb = np.asarray(np.rint(rgb_array), dtype=np.uint8)
    grasps = np.asarray(grasps, dtype="<f4")
    if xyz.ndim != 2 or xyz.shape[1] != 3:
        raise ValueError(f"xyz must have shape Nx3, got {xyz.shape}")
    if rgb.shape != xyz.shape:
        raise ValueError(f"rgb must match xyz shape {xyz.shape}, got {rgb.shape}")
    if grasps.ndim != 2 or grasps.shape[1] != 17:
        raise ValueError(f"grasps must have shape Mx17, got {grasps.shape}")
    if len(xyz) > MAX_POINTS:
        raise ValueError(f"point count {len(xyz)} exceeds {MAX_POINTS}")
    if len(grasps) > MAX_GRASPS:
        raise ValueError(f"grasp count {len(grasps)} exceeds {MAX_GRASPS}")
    if not np.isfinite(xyz).all() or not np.isfinite(grasps).all():
        raise ValueError("xyz and grasps must contain only finite values")
    return (
        np.ascontiguousarray(xyz),
        np.ascontiguousarray(rgb),
        np.ascontiguousarray(grasps),
    )


def pack_frame(
    sequence: int,
    xyz,
    rgb,
    grasps,
    timestamp_ns: int | None = None,
) -> bytes:
    xyz, rgb, grasps = _normalise_arrays(xyz, rgb, grasps)
    if timestamp_ns is None:
        timestamp_ns = time.time_ns()
    payload = xyz.tobytes() + rgb.tobytes() + grasps.tobytes()
    if len(payload) > MAX_PAYLOAD_BYTES:
        raise ValueError(f"payload is too large: {len(payload)} bytes")
    flags = FLAG_HAS_GRASPS if len(grasps) else 0
    checksum = zlib.crc32(payload) & 0xFFFFFFFF
    header = HEADER.pack(
        MAGIC,
        VERSION,
        flags,
        sequence & 0xFFFFFFFF,
        int(timestamp_ns),
        len(xyz),
        len(grasps),
        0,
        len(payload),
        checksum,
    )
    return header + payload


def recv_exact(sock: socket.socket, size: int) -> bytes:
    if size < 0 or size > MAX_PAYLOAD_BYTES:
        raise ProtocolError(f"invalid receive size: {size}")
    data = bytearray(size)
    view = memoryview(data)
    received = 0
    while received < size:
        count = sock.recv_into(view[received:])
        if count == 0:
            raise ConnectionError("peer closed the TCP stream")
        received += count
    return bytes(data)


def receive_frame(sock: socket.socket) -> GraspFrame:
    header_bytes = recv_exact(sock, HEADER.size)
    (
        magic,
        version,
        _flags,
        sequence,
        timestamp_ns,
        point_count,
        grasp_count,
        _reserved,
        payload_bytes,
        expected_crc,
    ) = HEADER.unpack(header_bytes)
    if magic != MAGIC:
        raise ProtocolError(f"invalid magic: {magic!r}")
    if version != VERSION:
        raise ProtocolError(f"unsupported protocol version: {version}")
    if point_count > MAX_POINTS or grasp_count > MAX_GRASPS:
        raise ProtocolError(
            f"count limit exceeded: points={point_count}, grasps={grasp_count}"
        )
    expected_bytes = point_count * 3 * 4 + point_count * 3 + grasp_count * 17 * 4
    if payload_bytes != expected_bytes or payload_bytes > MAX_PAYLOAD_BYTES:
        raise ProtocolError(
            f"payload length mismatch: header={payload_bytes}, expected={expected_bytes}"
        )
    payload = recv_exact(sock, payload_bytes)
    actual_crc = zlib.crc32(payload) & 0xFFFFFFFF
    if actual_crc != expected_crc:
        raise ProtocolError(
            f"CRC mismatch: expected={expected_crc:#x}, actual={actual_crc:#x}"
        )

    xyz_bytes = point_count * 3 * 4
    rgb_bytes = point_count * 3
    xyz = np.frombuffer(payload, dtype="<f4", count=point_count * 3, offset=0)
    xyz = xyz.reshape(point_count, 3).copy()
    rgb = np.frombuffer(payload, dtype=np.uint8, count=point_count * 3, offset=xyz_bytes)
    rgb = rgb.reshape(point_count, 3).copy()
    grasps = np.frombuffer(
        payload,
        dtype="<f4",
        count=grasp_count * 17,
        offset=xyz_bytes + rgb_bytes,
    )
    grasps = grasps.reshape(grasp_count, 17).copy()
    return GraspFrame(sequence, timestamp_ns, xyz, rgb, grasps)


def send_frame(sock: socket.socket, sequence: int, xyz, rgb, grasps) -> int:
    packet = pack_frame(sequence, xyz, rgb, grasps)
    sock.sendall(packet)
    return len(packet)

