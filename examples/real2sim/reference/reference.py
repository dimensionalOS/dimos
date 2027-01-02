# Copyright 2026 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Build the independent instrumented fixture in Blender. Keep truth away from the author."""

import json
from math import cos, pi, sin
import os
from pathlib import Path
from typing import Any

import bpy  # type: ignore[import-not-found]  # Supplied by Blender.
from mathutils import Vector  # type: ignore[import-not-found]
from mathutils.bvhtree import BVHTree  # type: ignore[import-not-found]
import numpy as np

Vec = tuple[float, float, float]
folder = Path.cwd() / "reference"
frames = folder / "frames"
frames.mkdir(exist_ok=True)
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.render.engine = "CYCLES"
scene.cycles.samples = 12
scene.cycles.use_denoising = True
scene.cycles.seed = 231
scene.cycles.max_bounces = 4
scene.render.resolution_percentage = 100
scene.render.resolution_x = 1280
scene.render.resolution_y = 800
scene.render.image_settings.file_format = "PNG"
scene.render.image_settings.color_mode = "RGB"
scene.view_settings.view_transform = "AgX"
scene.world = bpy.data.worlds.new("Studio")
scene.world.use_nodes = True
scene.world.node_tree.nodes["Background"].inputs["Color"].default_value = (0.65, 0.79, 0.94, 1)
scene.world.node_tree.nodes["Background"].inputs["Strength"].default_value = 0.42


def finish(
    label: str, rgb: Vec, rough: float = 0.5, metallic: float = 0, texture: str | None = None
) -> Any:
    m = bpy.data.materials.new(label)
    m.use_nodes = True
    nodes = m.node_tree.nodes
    surface = nodes.get("Principled BSDF")
    surface.inputs["Base Color"].default_value = (*rgb, 1.0)
    surface.inputs["Metallic"].default_value = metallic
    surface.inputs["Roughness"].default_value = rough
    if texture:
        im = nodes.new("ShaderNodeTexImage")
        im.image = bpy.data.images.load(str(folder / texture))
        m.node_tree.links.new(im.outputs["Color"], surface.inputs["Base Color"])
    return m


def block(
    name: str, center: Vec, size: Vec, material: Any, bevel: float = 0, yaw: float = 0
) -> Any:
    bpy.ops.mesh.primitive_cube_add(size=1, location=center, rotation=(0, 0, yaw))
    obj = bpy.context.object
    obj.name = name
    obj.dimensions = size
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    obj.data.materials.append(material)
    if bevel:
        be = obj.modifiers.new("Edge radius", "BEVEL")
        be.width = bevel
        be.segments = 4
        obj.modifiers.new("Face normals", "WEIGHTED_NORMAL")
    return obj


def panel(
    name: str, center: Vec, size: tuple[float, float], material: Any, wall: bool = False
) -> None:
    bpy.ops.mesh.primitive_plane_add(
        size=1, location=center, rotation=(pi / 2 if wall else 0, 0, 0)
    )
    ob = bpy.context.object
    ob.name = name
    ob.scale = (size[0], size[1], 1)
    ob.data.materials.append(material)


def cylinder(
    name: str,
    x: float,
    y: float,
    bottom: float,
    top: float,
    r: float,
    material: Any,
    bevel: float = 0,
) -> Any:
    bpy.ops.mesh.primitive_cylinder_add(
        vertices=72, radius=r, depth=top - bottom, location=(x, y, (top + bottom) / 2)
    )
    obj = bpy.context.object
    obj.name = name
    obj.data.materials.append(material)
    if bevel:
        be = obj.modifiers.new("Edge radius", "BEVEL")
        be.width = bevel
        be.segments = 4
        obj.modifiers.new("Face normals", "WEIGHTED_NORMAL")
    return obj


bone = finish("Bone", (0.78, 0.765, 0.63))
teal = finish("Satin marine", (0.022, 0.175, 0.193), 0.34)
blue = finish("Ink", (0.014, 0.07, 0.095), 0.4)
oak = finish("Solid maple", (0.56, 0.33, 0.17))
frame = finish("Graphite", (0.052, 0.084, 0.085), 0.48, 0.28)
brass = finish("Brushed stainless", (0.52, 0.6, 0.61), 0.28, 0.79)
red = finish("Warm red", (0.82, 0.121, 0.028), 0.33)
yellow = finish("Saffron", (0.96, 0.45, 0.044), 0.46)
table = finish("Worktop", (0, 0, 0), 0.39, texture="ash.jpg")
paint = finish("Paint", (0, 0, 0), texture="paint.jpg")
floor = finish("Cement", (0, 0, 0), texture="floor.jpg")
panel("floor", (0, 0, 0), (4.4, 3.2), floor)
panel("wall", (0, 1.19, 1.45), (4.4, 2.9), paint, True)
for side in [-1, 1]:
    block("return_wall", (side * 2.205, -0.205, 1.45), (0.01, 2.79, 2.9), bone)
    block("side_trim", (side * 2.18, -0.205, 0.041), (0.035, 2.79, 0.082), frame, 0.002)
block("base_trim", (0, 1.169, 0.041), (4.4, 0.035, 0.082), frame, 0.002)
block("board_frame", (-0.41, 1.166, 1.155), (1.12, 0.037, 0.604), oak, 0.009)
panel(
    "print",
    (-0.41, 1.146, 1.155),
    (1.084, 0.568),
    finish("Print", (0, 0, 0), texture="panel.png"),
    True,
)
for i in range(10):
    block("rail", (0.366 + 0.079 * i, 1.157, 1.02), (0.043, 0.053, 2.04), oak, 0.003)
# A second capture uses a taller station and different loose-object poses.
# Drawing from a seed lets the evaluator change the layout after authoring.
layout = os.environ.get("LAYOUT_SEED")
h = 0.764
tx, ty, rot = -0.247, 0.026, -0.143
W, D, H, T = 0.444, 0.321, 0.134, 0.012
bx, by = 0.200, 0.028
cx, cy = 0.095, -0.205
if layout:
    draw = np.random.default_rng(int(layout)).uniform
    h = draw(0.795, 0.852)
    tx, ty, rot = draw(0.167, 0.25), draw(0.018, 0.094), draw(0.19, 0.49)
    W, D, H, T = draw(0.37, 0.42), draw(0.24, 0.29), draw(0.13, 0.17), draw(0.014, 0.019)
    bx, by = draw(-0.385, -0.238), draw(-0.042, 0.15)
    cx, cy = draw(-0.167, -0.074), draw(-0.25, -0.163)
block("Maple top", (0, 0, h - 0.021), (1.31, 0.828, 0.042), oak, 0.0045)
panel("Veneer", (0, 0, h + 0.0002), (1.302, 0.820), table)
for sign in (-1, 1):
    x = 0.57 * sign
    for side in (-1, 1):
        y = 0.331 * side
        block("Post", (x, y, (h - 0.038) / 2), (0.050, 0.050, h - 0.044), frame, 0.004)
    block("Rail", (x, 0, 0.135), (0.044, 0.657, 0.044), frame, 0.003)
    block("Apron", (0, 0.33 * sign, h - 0.077), (1.15, 0.04, 0.065), frame, 0.003)
for label, x in [(4, -0.488), (9, 0.488)]:
    panel(
        f"Ref{label}",
        (x, -0.262, h + 0.0005),
        (0.124, 0.124),
        finish("Paper", (0, 0, 0), texture=f"tag{label}.png"),
    )


def bin_part(
    name: str,
    x: float,
    y: float,
    z: float,
    a: float,
    b: float,
    c: float,
    mat: Any = teal,
    bev: float = 0.002,
) -> None:
    block(
        name,
        (tx + x * cos(rot) - y * sin(rot), ty + x * sin(rot) + y * cos(rot), h + z),
        (a, b, c),
        mat,
        bev,
        rot,
    )


bin_part("base", 0, 0, T / 2, W, D, T)
for s in [-1, 1]:
    bin_part("long", 0, s * (D - T) / 2, (H + T) / 2, W, T, H - T)
    bin_part("short", s * (W - T) / 2, 0, (H + T) / 2, T, D - 2 * T, H - T)
    bin_part("lip", 0, s * D / 2, H - 0.005, W + 0.024, 0.024, 0.01, blue)
    bin_part("end", s * W / 2, 0, H - 0.005, 0.024, D - 0.024, 0.01, blue)
    bin_part("handle", s * (W / 2 + 0.014), 0, H - 0.012, 0.019, 0.116, 0.022, brass, 0.004)
bin_part("badge", 0, -D / 2 - 0.0006, 0.066, 0.084, 0.002, 0.026, bone, 0.0006)
for bottom, top, r, mat, bevel in [
    (0, 0.015, 0.054, frame, 0.003),
    (0.014, 0.2, 0.055, red, 0.007),
    (0.191, 0.213, 0.053, red, 0.007),
    (0.207, 0.225, 0.047, red, 0.006),
    (0.22, 0.234, 0.038, brass, 0.003),
    (0.234, 0.273, 0.040, blue, 0.004),
    (0.272, 0.275, 0.034, brass, 0.001),
]:
    cylinder("Flask", bx, by, h + bottom, h + top, r, mat, bevel)
for i in [0, 1]:
    cylinder("Ring", bx, by, h + 0.043 + i * 0.007, h + 0.046 + i * 0.007, 0.0554, bone, 0.0005)
for j in range(32):
    phi = 2 * pi * j / 32
    cylinder(
        "Knurl", bx + 0.04 * cos(phi), by + 0.04 * sin(phi), h + 0.242, h + 0.266, 0.00085, frame
    )
cylinder("Spool", cx, cy, h, h + 0.047, 0.05, yellow, 0.005)
cylinder("Seal", cx, cy, h + 0.045, h + 0.05, 0.038, frame, 0.001)
cylinder("Hub", cx, cy, h + 0.050, h + 0.054, 0.028, brass, 0.001)


def lamp(name: str, eye: Vec, target: Vec, power: float, size: float, color: Vec) -> None:
    bpy.ops.object.light_add(type="AREA", location=eye)
    light = bpy.context.object
    light.name = name
    light.rotation_euler = (Vector(target) - Vector(eye)).to_track_quat("-Z", "Y").to_euler()
    light.data.energy = power
    light.data.color = color
    light.data.shape = "DISK"
    light.data.size = size


lamp("Window", (-1.7, -1.2, 2.75), (-0.05, 0, 0.4), 108, 1.45, (1.0, 0.91, 0.79))
lamp("Ribbon", (1.50, 0.6, 2.2), (0.08, 0, 0.68), 54, 1.0, (0.83, 0.94, 1.0))
bpy.ops.object.camera_add()
camera = bpy.context.object
scene.camera = camera
camera.data.lens = 29
camera.data.sensor_width = 36
camera.data.clip_start = 0.01

if "SCAN" in os.environ:
    depsgraph = bpy.context.evaluated_depsgraph_get()
    vertices: list[Any] = []
    faces = []
    for ob in scene.objects:
        if ob.type != "MESH":
            continue
        evaluated = ob.evaluated_get(depsgraph)
        mesh = evaluated.to_mesh()
        offset = len(vertices)
        vertices.extend([ob.matrix_world @ v.co for v in mesh.vertices])
        for poly in mesh.polygons:
            faces.append([offset + v for v in poly.vertices])
        evaluated.to_mesh_clear()
    tree = BVHTree.FromPolygons(vertices, faces)
    rng = np.random.default_rng(5017)
    clouds = []
    for i in range(12):
        angle = i * 2 * pi / 12
        scan_eye = np.array([1.34 * cos(angle), 1.01 * sin(angle), 1.11 + 0.45 * cos(2 * angle)])
        forward = np.array([0, 0, 0.68]) - scan_eye
        forward /= np.linalg.norm(forward)
        right = np.cross(forward, [0, 0, 1])
        right /= np.linalg.norm(right)
        up = np.cross(right, forward)
        rays = (
            forward
            + rng.uniform(-1.24, 1.24, (48000, 1)) * right
            + rng.uniform(-0.97, 0.97, (48000, 1)) * up
        )
        cloud = []
        for ray in rays:
            hit = tree.ray_cast(Vector(scan_eye), Vector(ray))
            if hit[0] is not None:
                cloud.append(tuple(hit[0]))
        clouds.append(np.array(cloud))
    scan = np.vstack(clouds)
    np.save(folder / "lidar.npy", (scan + rng.normal(0, 0.00055, scan.shape)).astype("f"))
    print("survey points", len(scan), flush=True)

poses = []
for i, t in enumerate(np.r_[np.linspace(-1, 1, 18), np.linspace(0.94, -0.94, 12)]):
    if i < 18:
        eye = (0.89 * t, -1.26 + 0.31 * t * t, 1.515 + 0.17 * cos(3.9 * t))
    else:
        eye = (0.78 * t, -1.15 + 0.23 * t * t, 1.655 + 0.16 * cos(5 * t + 0.4))
    if layout:
        eye = (eye[0] + 0.09, eye[1] - 0.09, eye[2] + 0.096)
    camera.location = eye
    camera.rotation_euler = (
        (Vector((0, 0.01, 0.85)) - Vector(eye)).to_track_quat("-Z", "Y").to_euler()
    )
    bpy.context.view_layer.update()
    poses.append((eye, [list(row) for row in camera.matrix_world]))
    if not int(os.environ.get("FIRST", "0")) <= i <= int(os.environ.get("LAST", "29")):
        continue
    scene.render.filepath = str(frames / f"{i:02}.png")
    bpy.ops.render.render(write_still=True)
# Supply optional calibration independently of the object answer key.
(folder / "marker.json").write_text(json.dumps([-0.488, -0.262, h + 0.0005]))
(folder / "truth.json").write_text(
    json.dumps(
        dict(
            poses=poses,
            bench_height=h,
            bench_size=[1.31, 0.828, 0.042],
            tray_size=[W, D, H],
            base_thickness=T,
            opening=[W - 2 * T, D - 2 * T],
            bin_center=[tx, ty],
            yaw=rot,
            flask=[bx, by],
            diameter=0.11,
            flask_height=0.275,
            puck_diameter=0.1,
            puck_height=0.054,
            puck=[cx, cy],
        )
    )
)
