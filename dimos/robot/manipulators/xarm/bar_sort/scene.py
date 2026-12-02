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

"""Fixed obstacles of the 11-25 xArm6 bench, measured from depth: wall, table, wall rods."""

from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3

BOXES = {  # name: (centre xyz, size xyz, touch_links)
    "wall_left": ((0.25, 0.265, 0.55), (1.5, 0.10, 1.3), []),
    "table": ((0.25, -0.0625, -0.028), (1.10, 0.655, 0.05), ["link_base"]),
    "rod_near": ((0.625, 0.15, 0.53), (0.16, 0.23, 0.13), []),
    "rod_far": ((1.145, 0.15, 0.49), (0.16, 0.23, 0.23), []),
}

# Wire baskets (rims measured from depth, 2026-11-25), as walls 3 cm thick reaching in
# from the rim, 8.5 cm tall: the wires flare out, so the lower wire sits further in.
# 12-01 15:00: both baskets moved 4.2 cm toward the base after a reset (rim lines in the
# camera image, checked by drawing these boxes on a photo); y unchanged
CLUTTER = (0.163, 0.463, -0.38, -0.11)  # x0, x1, y0, y1 at the rim
SORT_NEAR = (0.163, 0.463, -0.11, 0.20)
# 12-01 20:00 re-mapped (fitted camera projection, model lines drawn on two photos): the
# lower sort basket, and the top one (only its near half is used: one row). Bars to pick lie
# in a red-tape box on the counter.
SORT_NEAR = (0.150, 0.435, -0.088, 0.195)
SORT_FAR = (0.465, 0.750, -0.088, 0.195)  # far rim not seen: assumed the same size
# 12-01 16:40: the clutter basket is gone, the bars lie on the counter. CLUTTER is now the
# pick area (the counter edge drops off past y -0.37); no walls there.
CLUTTER_WALLS = False
if not CLUTTER_WALLS:
    CLUTTER = (0.19, 0.53, -0.372, -0.102)  # the tape lines
    # 12-02: the tape is only a guide (user): 5 cm past it, and up to 1 cm from the sort
    # basket's rim (y -0.088); sorted bars lie inside the basket
    CLUTTER = (0.14, 0.58, -0.38, -0.080)
WALL_T, WALL_H = (
    0.03,
    0.085,
)  # 12-01: the near rail reaches ~8 cm (depth); at 7.2 the knuckles passed over it in the model and hit it for real


def _walls(tag, box):
    """Each wall as two boxes: the lower half 2 cm in from the rim (the wires slope in
    toward the floor), the upper half 1.5 cm in (round the gripper's body)."""
    x0, x1, y0, y1 = box
    out = {}
    # 12-01: measured by the far wall, the wires sit 0.2-0.5 cm inside the rim at every height
    # (no inward slope); 2 cm boxes refused a finger in a real 1.9 cm gap beside a bar
    for part, (z0, z1, t) in {"lo": (0.0, 0.04, 0.012), "hi": (0.04, WALL_H, 0.010)}.items():
        h, zc = z1 - z0, (z0 + z1) / 2
        out[f"{tag}_x0_{part}"] = ((x0 + t / 2 - 0.005, (y0 + y1) / 2, zc), (t, y1 - y0, h), [])
        out[f"{tag}_x1_{part}"] = ((x1 - t / 2 + 0.005, (y0 + y1) / 2, zc), (t, y1 - y0, h), [])
        out[f"{tag}_y0_{part}"] = (((x0 + x1) / 2, y0 + t / 2 - 0.005, zc), (x1 - x0, t, h), [])
        out[f"{tag}_y1_{part}"] = (((x0 + x1) / 2, y1 - t / 2 + 0.005, zc), (x1 - x0, t, h), [])
    return out


if CLUTTER_WALLS:
    BOXES.update(_walls("clutter", CLUTTER))
BOXES.update(_walls("sort_near", SORT_NEAR))
BOXES.update(_walls("sort_far", SORT_FAR))


def add_scene(mm):
    have = set(mm.get_obstacles())
    for name, (c, s, touch) in BOXES.items():
        if name in have:
            continue
        mm.add_obstacle(
            name,
            Pose(position=Vector3(*c), orientation=Quaternion(0, 0, 0, 1)),
            "box",
            list(s),
            None,
            touch,
        )
    return sorted(mm.get_obstacles())


if __name__ == "__main__":
    from dimos.porcelain.dimos import Dimos

    print(add_scene(Dimos.connect().ManipulationModule))


def wire_cuts():
    """Map cuts for the baskets' own wires, which the wall boxes above already stand for:
    a slab along each wall line and the floor grid. (name, centre, size) in world."""
    out = []
    for tag, (x0, x1, y0, y1) in (
        ("clutter", CLUTTER),
        ("sort_near", SORT_NEAR),
        ("sort_far", SORT_FAR),
    ):
        if tag == "clutter" and not CLUTTER_WALLS:
            continue
        for n, (cx, cy, sx, sy) in {
            # +-4 cm: depth smears the rim wires up to 4 cm inward (seen 11-30 at x0 + 3 cm, z 6-9 cm)
            "x0": (x0, (y0 + y1) / 2, 0.08, y1 - y0 + 0.04),
            "x1": (x1, (y0 + y1) / 2, 0.08, y1 - y0 + 0.04),
            "y0": ((x0 + x1) / 2, y0, x1 - x0 + 0.04, 0.08),
            "y1": ((x0 + x1) / 2, y1, x1 - x0 + 0.04, 0.08),
        }.items():
            out.append((f"wire_{tag}_{n}", (cx, cy, 0.045), (sx, sy, 0.11)))
        out.append(
            (f"wire_{tag}_floor", ((x0 + x1) / 2, (y0 + y1) / 2, -0.001), (x1 - x0, y1 - y0, 0.02))
        )
    return out
