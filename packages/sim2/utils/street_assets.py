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

"""Street objects no free library had, modelled from boxes and cylinders at their real sizes (meters, Z up, footprint centred on the origin, lowest point at z=0, front along +x): one GLB each, for dim-world-builder's cooker/cook.py to make an asset of; a vehicle's body is PAINT, which a placed copy recolors to the car the camera saw."""

import math
from pathlib import Path
import sys

import numpy as np
import trimesh
from trimesh.creation import box, cylinder
from trimesh.transformations import rotation_matrix

# a vehicle's paint: the one color a placed copy changes
PAINT = (0.8, 0.1, 0.1)
GLASS = (0.25, 0.32, 0.38)
TYRE = (0.07, 0.07, 0.08)
METAL = (0.55, 0.56, 0.58)
DARK = (0.2, 0.2, 0.22)
LIGHT = (0.95, 0.93, 0.8)
RED_LIGHT = (0.7, 0.05, 0.05)


class Model:
    def __init__(self) -> None:
        self.parts: list[trimesh.Trimesh] = []

    def add(self, mesh: trimesh.Trimesh, color: tuple[float, float, float]) -> None:
        mesh.visual = trimesh.visual.TextureVisuals(
            material=trimesh.visual.material.PBRMaterial(
                baseColorFactor=[*color, 1.0], metallicFactor=0.0, roughnessFactor=0.7
            )
        )
        self.parts.append(mesh)

    def box(self, size, centre, color, turn: float = 0.0, axis=(0, 0, 1)) -> None:
        mesh = box(extents=size)
        if turn:
            mesh.apply_transform(rotation_matrix(turn, axis))
        mesh.apply_translation(centre)
        self.add(mesh, color)

    def rod(self, a, b, radius, color, sections: int = 16) -> None:
        a, b = np.asarray(a, float), np.asarray(b, float)
        length = float(np.linalg.norm(b - a))
        mesh = cylinder(radius=radius, height=length, sections=sections)
        mesh.apply_transform(trimesh.geometry.align_vectors([0, 0, 1], (b - a) / length))
        mesh.apply_translation((a + b) / 2)
        self.add(mesh, color)

    def wheel(self, x, y, radius, width) -> None:
        self.rod((x, y - width / 2, radius), (x, y + width / 2, radius), radius, TYRE, 20)

    def save(self, path: Path) -> None:
        scene = trimesh.Scene(self.parts)
        low = scene.bounds[0]
        centre = (scene.bounds[0] + scene.bounds[1]) / 2
        scene.apply_translation([-centre[0], -centre[1], -low[2]])
        scene.export(path)


def car(m: Model, length=4.5, width=1.8, height=1.45) -> None:
    r = 0.33
    m.box((length, width, 0.62), (0, 0, r + 0.12), PAINT)
    # the cabin: glass all round under a painted roof, set back from the bonnet
    cabin = length * 0.5
    m.box(
        (cabin, width * 0.9, height - 0.86 - 0.06),
        (-length * 0.05, 0, 0.86 + (height - 0.92) / 2),
        GLASS,
    )
    m.box((cabin * 0.92, width * 0.88, 0.06), (-length * 0.05, 0, height - 0.03), PAINT)
    for x in (length * 0.32, -length * 0.32):
        for y in (width / 2 - 0.12, -width / 2 + 0.12):
            m.wheel(x, y, r, 0.22)
    for y in (width / 2 - 0.25, -width / 2 + 0.25):
        m.box((0.04, 0.3, 0.12), (length / 2, y, 0.62), LIGHT)
        m.box((0.04, 0.3, 0.12), (-length / 2, y, 0.62), RED_LIGHT)


def van(m: Model, length=5.0, width=2.0, height=2.1) -> None:
    r = 0.36
    m.box((length, width, height - 0.5), (0, 0, 0.5 + (height - 0.5) / 2), PAINT)
    m.box(
        (0.05, width * 0.86, 0.55),
        (length / 2 - 0.4, 0, height - 0.55),
        GLASS,
        turn=-0.5,
        axis=(0, 1, 0),
    )
    for y in (width / 2, -width / 2):
        m.box((0.9, 0.03, 0.5), (length / 2 - 0.9, y, height - 0.55), GLASS)
    for x in (length * 0.33, -length * 0.33):
        for y in (width / 2 - 0.14, -width / 2 + 0.14):
            m.wheel(x, y, r, 0.24)


def truck(m: Model, length=7.0, width=2.4, height=3.3) -> None:
    r = 0.48
    cab = 2.0
    m.box((cab, width, 2.3), (length / 2 - cab / 2, 0, 0.6 + 1.15), PAINT)
    m.box((0.05, width * 0.86, 0.7), (length / 2, 0, 2.3), GLASS)
    m.box(
        (length - cab - 0.15, width, height - 0.7),
        (-cab / 2 - 0.07, 0, 0.7 + (height - 0.7) / 2),
        (0.9, 0.9, 0.88),
    )
    for x in (length / 2 - 1.0, -length / 2 + 1.2, -length / 2 + 2.3):
        for y in (width / 2 - 0.2, -width / 2 + 0.2):
            m.wheel(x, y, r, 0.3)


def bus(m: Model, length=12.0, width=2.55, height=3.1) -> None:
    r = 0.5
    floor = 0.35
    # the body, its window band (pillars between panes), windscreen, doors, bumpers and lights
    m.box((length, width, 1.25), (0, 0, floor + 0.625), PAINT)
    m.box((length, width, 0.35), (0, 0, height - 0.175), PAINT)
    band = height - 0.35 - (floor + 1.25)
    m.box((length - 0.4, width - 0.06, band), (-0.2, 0, floor + 1.25 + band / 2), GLASS)
    panes = 9
    for k in range(panes + 1):
        x = -length / 2 + 0.3 + k * (length - 1.3) / panes
        for y in (width / 2 - 0.02, -width / 2 + 0.02):
            m.box((0.12, 0.05, band), (x, y, floor + 1.25 + band / 2), PAINT)
    m.box((0.06, width - 0.2, band + 0.6), (length / 2, 0, floor + 1.0 + band / 2), GLASS)
    m.box((0.08, width - 0.4, 0.25), (length / 2 + 0.01, 0, height - 0.2), (0.1, 0.1, 0.1))
    m.box((0.06, width - 0.7, 0.14), (length / 2 + 0.03, 0, height - 0.2), (1.0, 0.6, 0.1))
    for x in (length / 2 - 1.3, -0.4):
        m.box((1.2, 0.06, 2.3), (x, -width / 2 - 0.005, floor + 1.15), GLASS)
        m.box((0.05, 0.07, 2.3), (x, -width / 2 - 0.01, floor + 1.15), DARK)
    for x in (length / 2 + 0.05, -length / 2 - 0.05):
        m.box((0.12, width, 0.3), (x, 0, floor + 0.15), DARK)
    for y in (width / 2 - 0.35, -width / 2 + 0.35):
        m.box((0.05, 0.35, 0.18), (length / 2 + 0.02, y, floor + 0.55), LIGHT)
        m.box((0.05, 0.3, 0.35), (-length / 2 - 0.02, y, floor + 0.7), RED_LIGHT)
    m.box((2.5, 1.6, 0.3), (-1.0, 0, height + 0.15), (0.85, 0.85, 0.85))
    for y in (width / 2 + 0.25, -width / 2 - 0.25):
        m.rod(
            (length / 2 - 0.1, y * 0.9, height - 0.5),
            (length / 2 + 0.2, y, height - 0.5),
            0.02,
            DARK,
            8,
        )
        m.box((0.05, 0.12, 0.3), (length / 2 + 0.2, y, height - 0.7), DARK)
    for x in (length / 2 - 2.6, -length / 2 + 3.0):
        for y in (width / 2 - 0.25, -width / 2 + 0.25):
            m.box(
                (1.2, 0.04, 0.7), (x, y + (0.04 if y > 0 else -0.04), r + 0.1), (0.08, 0.08, 0.09)
            )
            m.wheel(x, y, r, 0.32)
            m.rod(
                (x, y + (0.17 if y > 0 else -0.17) - 0.01, r),
                (x, y + (0.17 if y > 0 else -0.17), r),
                0.28,
                METAL,
                20,
            )


def bicycle(m: Model) -> None:
    r = 0.34
    for x in (0.52, -0.52):
        ring = trimesh.creation.annulus(r_min=r - 0.03, r_max=r, height=0.04, sections=32)
        ring.apply_transform(rotation_matrix(math.pi / 2, (1, 0, 0)))
        ring.apply_translation((x, 0, r))
        m.add(ring, TYRE)
    for a, b in (
        ((-0.52, 0, r), (0.0, 0, 0.42)),
        ((0.0, 0, 0.42), (0.45, 0, 0.75)),
        ((-0.52, 0, r), (-0.15, 0, 0.78)),
        ((-0.15, 0, 0.78), (0.45, 0, 0.75)),
        ((0.52, 0, r), (0.45, 0, 0.75)),
    ):
        m.rod(a, b, 0.018, (0.15, 0.3, 0.6), 8)
    m.box((0.22, 0.1, 0.05), (-0.17, 0, 0.82), DARK)
    m.rod((0.45, -0.25, 0.9), (0.45, 0.25, 0.9), 0.015, DARK, 8)
    m.rod((0.45, 0, 0.75), (0.45, 0, 0.9), 0.018, DARK, 8)


def traffic_sign(m: Model) -> None:
    m.rod((0, 0, 0), (0, 0, 2.6), 0.035, METAL)
    m.box((0.08, 0.6, 0.6), (0.06, 0, 2.3), (0.95, 0.95, 0.95))
    m.box((0.01, 0.5, 0.5), (0.105, 0, 2.3), (0.1, 0.35, 0.7))


def stop_sign(m: Model) -> None:
    m.rod((0, 0, 0), (0, 0, 2.4), 0.035, METAL)
    plate = cylinder(radius=0.38, height=0.08, sections=8)
    plate.apply_transform(rotation_matrix(math.pi / 8, (0, 0, 1)))
    plate.apply_transform(rotation_matrix(math.pi / 2, (0, 1, 0)))
    plate.apply_translation((0.05, 0, 2.1))
    m.add(plate, (0.75, 0.05, 0.05))


def parking_meter(m: Model) -> None:
    m.rod((0, 0, 0), (0, 0, 1.0), 0.04, DARK)
    m.box((0.2, 0.18, 0.35), (0, 0, 1.17), (0.25, 0.27, 0.3))
    m.box((0.02, 0.12, 0.1), (0.1, 0, 1.25), GLASS)


def bollard(m: Model) -> None:
    m.rod((0, 0, 0), (0, 0, 0.9), 0.1, (0.18, 0.18, 0.2))
    m.rod((0, 0, 0.75), (0, 0, 0.8), 0.102, (0.9, 0.75, 0.1))


def mailbox(m: Model) -> None:
    m.box((0.45, 0.5, 1.0), (0, 0, 0.5 + 0.1), (0.1, 0.22, 0.55))
    top = cylinder(radius=0.25, height=0.45, sections=24)
    top.apply_transform(rotation_matrix(math.pi / 2, (0, 1, 0)))
    top.apply_translation((0, 0, 1.1))
    m.add(top, (0.1, 0.22, 0.55))
    for y in (0.18, -0.18):
        m.box((0.4, 0.06, 0.1), (0, y, 0.05), DARK)


def door(m: Model) -> None:
    """a house door in its frame: four raised panels and a knob on each face, hinges, a threshold"""
    wood, trim, brass = (0.42, 0.26, 0.16), (0.9, 0.89, 0.86), (0.8, 0.66, 0.32)
    m.box((0.12, 0.08, 2.2), (0, 0.5, 1.1), trim)
    m.box((0.12, 0.08, 2.2), (0, -0.5, 1.1), trim)
    m.box((0.12, 1.08, 0.1), (0, 0, 2.15), trim)
    m.box((0.2, 1.08, 0.03), (0.02, 0, 0.015), (0.55, 0.55, 0.55))
    m.box((0.045, 0.92, 2.06), (0, 0, 1.06), wood)
    for side in (1, -1):
        face = side * 0.03
        for z, h in ((0.55, 0.75), (1.5, 0.7)):
            for y in (0.21, -0.21):
                m.box((0.02, 0.32, h), (face, y, z), (0.36, 0.21, 0.12))
        m.box((0.01, 0.07, 0.16), (side * 0.028, 0.38, 1.0), brass)
        knob = trimesh.creation.icosphere(subdivisions=2, radius=0.03)
        knob.apply_translation((side * 0.09, 0.38, 1.0))
        m.add(knob, brass)
        m.rod((side * 0.03, 0.38, 1.0), (side * 0.07, 0.38, 1.0), 0.01, brass, 8)
    for z in (0.3, 1.05, 1.8):
        m.box((0.06, 0.03, 0.1), (0, -0.47, z), (0.3, 0.3, 0.3))


def shop_door(m: Model) -> None:
    """a glass shop door in an aluminium frame: a push bar on one face, a pull handle on the other"""
    alu, steel = (0.7, 0.72, 0.74), (0.85, 0.86, 0.88)
    m.box((0.08, 0.06, 2.2), (0, 0.5, 1.1), alu)
    m.box((0.08, 0.06, 2.2), (0, -0.5, 1.1), alu)
    m.box((0.08, 1.06, 0.1), (0, 0, 2.15), alu)
    m.box((0.08, 1.06, 0.25), (0, 0, 0.125), alu)
    m.box((0.02, 0.94, 1.85), (0, 0, 1.175), GLASS)
    m.rod((0.08, -0.4, 1.0), (0.08, 0.4, 1.0), 0.02, steel, 12)
    for y in (-0.4, 0.4):
        m.rod((0.02, y, 1.0), (0.08, y, 1.0), 0.015, steel, 8)
    m.rod((-0.08, 0.38, 0.7), (-0.08, 0.38, 1.3), 0.018, steel, 12)
    for z in (0.75, 1.25):
        m.rod((-0.02, 0.38, z), (-0.08, 0.38, z), 0.012, steel, 8)


def garage_door(m: Model, width=2.6, height=2.3) -> None:
    """a sectional garage door: four panels with grooves between them, in its frame, with a handle"""
    white, trim = (0.88, 0.88, 0.86), (0.8, 0.8, 0.78)
    m.box((0.15, 0.12, height + 0.1), (0, width / 2 + 0.06, (height + 0.1) / 2), trim)
    m.box((0.15, 0.12, height + 0.1), (0, -width / 2 - 0.06, (height + 0.1) / 2), trim)
    m.box((0.15, width + 0.24, 0.12), (0, 0, height + 0.11), trim)
    section = height / 4
    for k in range(4):
        z = k * section + section / 2
        m.box((0.05, width, section - 0.025), (0, 0, z), white)
        m.box((0.03, width, 0.02), (-0.005, 0, k * section), (0.6, 0.6, 0.6))
        for j in range(4):
            y = -width / 2 + (j + 0.5) * width / 4
            m.box((0.01, width / 4 - 0.12, section - 0.16), (0.03, y, z), (0.82, 0.82, 0.8))
    m.box((0.04, 0.25, 0.04), (0.04, 0, 0.45), (0.25, 0.25, 0.27))


# Surfaces: one repeatable piece each, laid end to end along the map's walls and ground (2 m along x unless said).


def brick_wall(m: Model, length=2.0, height=3.0, thickness=0.25) -> None:
    """bricks in stretcher bond on a mortar backing"""
    m.box((length, thickness - 0.02, height), (0, 0, height / 2), (0.72, 0.7, 0.66))
    brick_l, brick_h, mortar = 0.215, 0.065, 0.01
    rng = np.random.default_rng(1)
    rows = int(height / (brick_h + mortar))
    for row in range(rows):
        z = row * (brick_h + mortar) + brick_h / 2 + mortar
        shift = (brick_l + mortar) / 2 if row % 2 else 0.0
        x = -length / 2 - shift
        while x < length / 2:
            a, b = max(x, -length / 2), min(x + brick_l, length / 2)
            if b - a > 0.02:
                tone = rng.uniform(-0.06, 0.06)
                for y in (thickness / 2 - 0.005, -thickness / 2 + 0.005):
                    m.box(
                        (b - a, 0.02, brick_h),
                        ((a + b) / 2, y, z),
                        (0.62 + tone, 0.27 + tone / 2, 0.2 + tone / 3),
                    )
            x += brick_l + mortar


def concrete_wall(m: Model, length=2.0, height=3.0, thickness=0.25) -> None:
    """cast concrete with a joint at each end and a horizontal reveal"""
    m.box((length - 0.02, thickness, height), (0, 0, height / 2), (0.66, 0.66, 0.64))
    for y in (thickness / 2 + 0.002, -thickness / 2 - 0.002):
        m.box((length - 0.02, 0.004, 0.02), (0, y, height * 0.4), (0.5, 0.5, 0.49))
        for x in (length / 2 - 0.01, -length / 2 + 0.01):
            m.box((0.02, 0.004, height), (x, y, height / 2), (0.48, 0.48, 0.47))


def storefront(m: Model, length=2.0, height=3.0) -> None:
    """a shop front bay: kick plate, glass in an aluminium frame, a sign band above"""
    alu, sign = (0.7, 0.72, 0.74), (0.18, 0.2, 0.24)
    m.box((length, 0.2, 0.45), (0, 0, 0.225), (0.3, 0.3, 0.32))
    m.box((length - 0.1, 0.03, 2.0), (0, 0, 0.45 + 1.0), GLASS)
    for x in (length / 2 - 0.04, -length / 2 + 0.04):
        m.box((0.08, 0.12, 2.1), (x, 0, 0.45 + 1.05), alu)
    m.box((length, 0.12, 0.08), (0, 0, 0.45), alu)
    m.box((length, 0.12, 0.08), (0, 0, 2.47), alu)
    m.box((length, 0.25, height - 2.51), (0, 0, 2.51 + (height - 2.51) / 2), sign)


def hedge(m: Model, length=2.0, height=1.3, depth=0.8) -> None:
    """a clipped hedge: a dark core under dense overlapping clumps of leaves, flattened on top and sides as if trimmed"""
    m.box((length - 0.1, depth * 0.6, height * 0.8), (0, 0, height * 0.4), (0.12, 0.26, 0.1))
    rng = np.random.default_rng(2)
    for _ in range(140):
        r = rng.uniform(0.14, 0.24)
        lump = trimesh.creation.icosphere(subdivisions=2, radius=r)
        x = rng.uniform(-length / 2 + r * 0.6, length / 2 - r * 0.6)
        y = (
            rng.choice([-1, 1]) * rng.uniform(depth / 2 - r * 1.2, depth / 2 - r * 0.8)
            if rng.random() < 0.7
            else rng.uniform(-depth / 4, depth / 4)
        )
        z = rng.uniform(r * 0.8, height - r * 0.7)
        lump.apply_translation((x, y, z))
        # trimmed: nothing pokes past the hedge's box
        lump.vertices = np.clip(
            lump.vertices, [-length / 2, -depth / 2, 0], [length / 2, depth / 2, height]
        )
        tone = rng.uniform(-0.04, 0.04)
        m.add(lump, (0.17 + tone, 0.37 + tone * 1.5, 0.13))


def sidewalk(m: Model, length=2.0, width=2.0) -> None:
    """a concrete slab, its joints scored every metre"""
    m.box((length, width, 0.12), (0, 0, 0.06), (0.74, 0.73, 0.7))
    for x in np.arange(-length / 2 + 1.0, length / 2, 1.0):
        m.box((0.015, width, 0.004), (x, 0, 0.121), (0.55, 0.55, 0.53))
    for y in np.arange(-width / 2 + 1.0, width / 2, 1.0):
        m.box((length, 0.015, 0.004), (0, y, 0.121), (0.55, 0.55, 0.53))


def road(m: Model, length=2.0, width=3.5) -> None:
    """asphalt one lane wide, a dashed centre line along one edge"""
    m.box((length, width, 0.1), (0, 0, 0.05), (0.18, 0.18, 0.19))
    m.box((1.0, 0.12, 0.004), (-0.5, width / 2 - 0.06, 0.101), (0.92, 0.85, 0.3))


def curb(m: Model, length=2.0) -> None:
    """a granite curb with its gutter"""
    m.box((length, 0.15, 0.15), (0, 0, 0.075), (0.62, 0.62, 0.6))
    m.box((length, 0.3, 0.03), (0, -0.22, 0.015), (0.5, 0.5, 0.48))


def grass(m: Model, length=2.0, width=2.0) -> None:
    """a lawn tile: soil under clumps of thin blades leaning every way"""
    m.box((length, width, 0.04), (0, 0, 0.02), (0.28, 0.42, 0.17))
    rng = np.random.default_rng(3)
    for _ in range(90):
        cx, cy = (
            rng.uniform(-length / 2 + 0.05, length / 2 - 0.05),
            rng.uniform(-width / 2 + 0.05, width / 2 - 0.05),
        )
        for _ in range(7):
            blade = trimesh.creation.cone(radius=0.008, height=rng.uniform(0.06, 0.13), sections=3)
            blade.apply_transform(
                rotation_matrix(rng.uniform(-0.5, 0.5), (rng.uniform(-1, 1), rng.uniform(-1, 1), 0))
            )
            blade.apply_translation(
                (cx + rng.uniform(-0.03, 0.03), cy + rng.uniform(-0.03, 0.03), 0.04)
            )
            tone = rng.uniform(-0.05, 0.05)
            m.add(blade, (0.22 + tone, 0.5 + tone * 1.4, 0.15))


ASSETS = {
    "car": car,
    "van": van,
    "truck": truck,
    "bus": bus,
    "bicycle": bicycle,
    "traffic_sign": traffic_sign,
    "stop_sign": stop_sign,
    "parking_meter": parking_meter,
    "bollard": bollard,
    "mailbox": mailbox,
    "door": door,
    "shop_door": shop_door,
    "garage_door": garage_door,
    "brick_wall": brick_wall,
    "concrete_wall": concrete_wall,
    "storefront": storefront,
    "hedge": hedge,
    "sidewalk": sidewalk,
    "road": road,
    "curb": curb,
    "grass": grass,
}


def main() -> None:
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    for name, build in ASSETS.items():
        model = Model()
        build(model)
        model.save(out / f"{name}.glb")
        print(f"{name}: {out / f'{name}.glb'}")


if __name__ == "__main__":
    main()
