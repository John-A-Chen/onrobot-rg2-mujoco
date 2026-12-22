#!/usr/bin/env python3
"""Convert official UR Collada visual meshes into OBJ files for MuJoCo."""

from __future__ import annotations

from pathlib import Path

import trimesh


ROOT = Path(__file__).resolve().parents[1]
UR_VISUAL_SOURCE = (
    ROOT
    / "external"
    / "Universal_Robots_ROS2_Description"
    / "meshes"
    / "ur3e"
    / "visual"
)
UR_VISUAL_OUTPUT = ROOT / "meshes" / "ur3e" / "visual"
MESH_NAMES = ("base", "shoulder", "upperarm", "forearm", "wrist1", "wrist2", "wrist3")


# the colours used in the official UR meshes
COLOURS = {"urblue": (125, 173, 204), "linkgrey": (209, 209, 209), "jointgrey": (71, 71, 71), "black": (8, 8, 8)}


def _colour_name(mesh: trimesh.Trimesh) -> str:
    rgb = mesh.visual.material.main_color[:3]
    return min(COLOURS, key=lambda n: sum((int(a) - b) ** 2 for a, b in zip(rgb, COLOURS[n])))


def convert_meshes() -> None:
    """One OBJ per part and colour, because MuJoCo gives each mesh a single colour."""
    UR_VISUAL_OUTPUT.mkdir(parents=True, exist_ok=True)
    for name in MESH_NAMES:
        scene = trimesh.load(UR_VISUAL_SOURCE / f"{name}.dae", force="scene")
        groups: dict[str, list[trimesh.Trimesh]] = {}
        for node_name in scene.graph.nodes_geometry:
            transform, geometry_name = scene.graph[node_name]
            mesh = scene.geometry[geometry_name].copy()
            mesh.apply_transform(transform)
            groups.setdefault(_colour_name(mesh), []).append(mesh)
        for colour, meshes in groups.items():
            merged = trimesh.util.concatenate(meshes)
            merged.visual = trimesh.visual.ColorVisuals(merged)
            output = UR_VISUAL_OUTPUT / f"{name}_{colour}.obj"
            merged.export(output, include_color=False, include_texture=False)
            print(output.relative_to(ROOT))


if __name__ == "__main__":
    convert_meshes()
