#!/usr/bin/env python3
"""Windows-native Open3D viewer for WSL GraspNet exports.

The viewer only reads point-cloud and grasp-result files. It has no ROS, robot,
gripper, suction, servo, or MoveIt execution interfaces.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
import open3d as o3d
import open3d.visualization.gui as gui


GRASP_ARRAY_LENGTH = 17


def parse_args() -> argparse.Namespace:
    default_results = Path(__file__).resolve().parent.parent / "results"
    parser = argparse.ArgumentParser()
    parser.add_argument("--result-dir", type=Path, default=default_results)
    parser.add_argument("--top-k", type=int, default=30)
    parser.add_argument("--point-size", type=float, default=2.0)
    parser.add_argument(
        "--modern",
        action="store_true",
        help="Use the Filament O3DVisualizer instead of the compatibility viewer",
    )
    return parser.parse_args()


def create_mesh_box(width: float, height: float, depth: float) -> o3d.geometry.TriangleMesh:
    """Match graspnetAPI.utils.create_mesh_box."""
    vertices = np.array(
        [
            [0, 0, 0],
            [width, 0, 0],
            [0, 0, depth],
            [width, 0, depth],
            [0, height, 0],
            [width, height, 0],
            [0, height, depth],
            [width, height, depth],
        ],
        dtype=np.float64,
    )
    triangles = np.array(
        [
            [4, 7, 5], [4, 6, 7], [0, 2, 4], [2, 6, 4],
            [0, 1, 2], [1, 3, 2], [1, 5, 7], [1, 7, 3],
            [2, 3, 7], [2, 7, 6], [0, 4, 1], [1, 4, 5],
        ],
        dtype=np.int32,
    )
    mesh = o3d.geometry.TriangleMesh()
    mesh.vertices = o3d.utility.Vector3dVector(vertices)
    mesh.triangles = o3d.utility.Vector3iVector(triangles)
    return mesh


def score_color(rank: int, count: int) -> np.ndarray:
    if rank == 0:
        return np.array([1.0, 0.08, 0.02])
    t = rank / max(1, count - 1)
    return np.array([0.1 + 0.75 * (1.0 - t), 0.85, 0.25 + 0.7 * t])


def official_gripper_mesh(grasp: np.ndarray, rank: int, count: int) -> o3d.geometry.TriangleMesh:
    """Reproduce graspnetAPI.plot_gripper_pro_max without installing graspnetAPI."""
    score, width, _height, depth = grasp[:4]
    rotation = grasp[4:13].reshape(3, 3)
    center = grasp[13:16]
    width = float(np.clip(width, 0.0, 0.12))
    depth = float(max(depth, 0.0))
    finger_height = 0.004
    finger_width = 0.004
    tail_length = 0.04
    depth_base = 0.02

    left = create_mesh_box(depth + depth_base + finger_width, finger_width, finger_height)
    right = create_mesh_box(depth + depth_base + finger_width, finger_width, finger_height)
    bottom = create_mesh_box(finger_width, width, finger_height)
    tail = create_mesh_box(tail_length, finger_width, finger_height)

    parts = []
    offsets = (
        np.array([-(depth_base + finger_width), -(width / 2 + finger_width), -finger_height / 2]),
        np.array([-(depth_base + finger_width), width / 2, -finger_height / 2]),
        np.array([-(finger_width + depth_base), -width / 2, -finger_height / 2]),
        np.array([-(tail_length + finger_width + depth_base), -finger_width / 2, -finger_height / 2]),
    )
    for mesh, offset in zip((left, right, bottom, tail), offsets):
        vertices = np.asarray(mesh.vertices).copy()
        vertices = (rotation @ (vertices + offset).T).T + center
        mesh.vertices = o3d.utility.Vector3dVector(vertices)
        parts.append(mesh)

    gripper = parts[0]
    for part in parts[1:]:
        gripper += part
    gripper.compute_vertex_normals()
    gripper.paint_uniform_color(score_color(rank, count))
    return gripper


def load_results(result_dir: Path, top_k: int):
    cloud_path = result_dir / "scene.ply"
    grasps_path = result_dir / "grasps.npy"
    if not cloud_path.is_file():
        raise FileNotFoundError(f"Point cloud not found: {cloud_path}")
    if not grasps_path.is_file():
        raise FileNotFoundError(f"Grasp array not found: {grasps_path}")
    cloud = o3d.io.read_point_cloud(str(cloud_path))
    if cloud.is_empty():
        raise RuntimeError(f"Point cloud is empty: {cloud_path}")
    grasps = np.load(grasps_path)
    if grasps.ndim != 2 or grasps.shape[1] != GRASP_ARRAY_LENGTH:
        raise ValueError(f"Expected grasp array Nx17, got {grasps.shape}")
    grasps = grasps[: max(1, min(top_k, len(grasps)))]
    return cloud, grasps


def main() -> None:
    args = parse_args()
    result_dir = args.result_dir.expanduser().resolve()
    cloud, grasps = load_results(result_dir, args.top_k)
    print(f"Point cloud: {len(cloud.points):,} points")
    print(f"Grasps: {len(grasps)} candidates")
    print(f"Best score: {grasps[0, 0]:.6f}")
    print("This is a Windows-native viewer; no robot command interfaces are loaded.")

    axis = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.08)
    gripper_meshes = []
    for index, grasp in enumerate(grasps):
        mesh = official_gripper_mesh(grasp, index, len(grasps))
        gripper_meshes.append(mesh)

    if not args.modern:
        # The classic GLFW visualizer is much more compatible with Windows GPU
        # drivers than Open3D's Filament O3DVisualizer. Downsampling only affects
        # display speed; inference results remain unchanged.
        if len(cloud.points) > 220_000:
            stride = int(np.ceil(len(cloud.points) / 220_000))
            cloud = cloud.uniform_down_sample(stride)
            print(f"Display cloud downsampled to {len(cloud.points):,} points")
        print("Opening compatibility viewer (legacy GLFW)...")
        o3d.visualization.draw_geometries(
            [cloud, axis, *gripper_meshes],
            window_name=f"GraspNet Windows Viewer - Top {len(grasps)}",
            width=1500,
            height=900,
            left=80,
            top=60,
            point_show_normal=False,
            mesh_show_back_face=True,
        )
        return

    app = gui.Application.instance
    app.initialize()
    viewer = o3d.visualization.O3DVisualizer(
        f"GraspNet Windows Viewer - Top {len(grasps)}", 1500, 900
    )
    viewer.show_settings = True
    viewer.show_skybox(False)
    cloud_material = o3d.visualization.rendering.MaterialRecord()
    cloud_material.shader = "defaultUnlit"
    cloud_material.point_size = float(args.point_size)
    viewer.add_geometry("Scene point cloud", cloud, cloud_material)
    viewer.add_geometry("Camera coordinate frame", axis)
    for index, (grasp, mesh) in enumerate(zip(grasps, gripper_meshes)):
        viewer.add_geometry(
            f"Grasp {index + 1:02d} | score {grasp[0]:.4f}", mesh
        )
        if index < 5:
            viewer.add_3d_label(
                grasp[13:16], f"#{index + 1}  {grasp[0]:.3f}"
            )

    viewer.reset_camera_to_default()
    app.add_window(viewer)
    app.run()


if __name__ == "__main__":
    main()
