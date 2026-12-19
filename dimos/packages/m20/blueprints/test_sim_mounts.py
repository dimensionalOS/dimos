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
"""Each M20 sensor twin's frames, mounted in a world composed from the USDs the twins provide."""

from collections.abc import Iterator
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import pytest

pytest.importorskip("pxr")
pytest.importorskip("mujoco._usd")

from dimos.packages.m20.blueprints.m20 import m20
from dimos.packages.sim2.modules.view_sensor.world import compile_world
from dimos.packages.sim2.protocols.names import resolved
from dimos.packages.sim2.protocols.scene import layer_file
from dimos.packages.sim2.protocols.sim import SimSensor, compose_usds
from dimos.utils.usd_utils.frames import usd_with_frame_names
from dimos.utils.usd_utils.layers import usd_under_namespace

# The M20 itself (its meshes are a data archive) stood in for by one body holding each mount the twins sit on.
_M20 = """#usda 1.0
(defaultPrim = "m20")
def Xform "m20" {
    def Xform "base_link" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
        def Cube "shell" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
            double size = 0.5
        }
%s
    }
}
"""
# The room it stands in, holding its spawn point, named on tf as the robot's namespace, as office_555 names its own.
_ROOM = """#usda 1.0
(defaultPrim = "room")
def Xform "room" {
    def Xform "spawns" {
        def Xform "main" {}
    }
}
"""


@pytest.fixture(scope="module")
def twins() -> Iterator[list[Any]]:
    atoms = m20.solidify(choices={"M20Mode": "sim"}).active_blueprints
    mounted = [a for a in atoms if issubclass(a.module, SimSensor) and a.kwargs.get("attached_to")]
    sensors = [atom.module(**atom.kwargs) for atom in mounted]
    yield sensors
    for sensor in sensors:
        sensor.stop()


@pytest.fixture(scope="module")
def world(twins: list[Any]) -> Path:
    mounts = sorted({twin.config.attached_to for twin in twins})
    # Each mount named on tf under the robot's namespace, as the M20's own USD names them.
    frames = {f"m20/base_link/{mount}": f"main/{mount}" for mount in mounts}
    body = _M20 % "\n".join(f'        def Xform "{mount}" {{}}' for mount in mounts)
    robot = usd_under_namespace(usd_with_frame_names(body, "main", frames), "main")
    room = usd_with_frame_names(_ROOM, "", {"room/spawns/main": "main"})
    provided = [
        (twin._hardware_files.announcement().data.decode(), twin.attached_to()) for twin in twins
    ]
    layers = [(room, None), (robot, "main"), *provided]
    return layer_file(compose_usds(layers).usd, called="m20-twins")


def _frame_positions(world: Path, frames: list[str]) -> dict[str, np.ndarray]:
    """Where the compiled world puts each frame, a site or a body as a native sensor finds it by name; a frame it has not is missing."""
    model = compile_world(world, ids=["main"]).compile()
    data = mujoco.MjData(model)
    mujoco.mj_kinematics(model, data)
    sites = [model.site(site).name for site in range(model.nsite)]
    bodies = [model.body(body).name for body in range(model.nbody)]
    found = {}
    for frame in frames:
        site, body = resolved(sites, frame), resolved(bodies, frame)
        if site is not None:
            found[frame] = data.site(site).xpos.copy()
        elif body is not None:
            found[frame] = data.body(body).xpos.copy()
    return found


def test_every_frame_a_twin_names_carries_a_sensor_in_the_world(
    twins: list[Any], world: Path
) -> None:
    # A camera's optical frame is named on tf by role, not by its prim's name; a twin mounts on that name.
    frames = sorted(twin.tf_frames[role] for twin in twins for role in twin.config.tf_frames_local)
    assert {"main/front_camera/camera_optical", "main/rear_camera/camera_optical"} <= set(frames)
    assert sorted(_frame_positions(world, frames)) == frames


def test_a_camera_sits_where_its_optical_prim_is(world: Path) -> None:
    # The front camera's optical prim is at the camera's center, which sits on its mount, here at the robot's origin.
    frame = "main/front_camera/camera_optical"
    assert np.allclose(_frame_positions(world, [frame])[frame], [0.0, 0.0, 0.0], atol=1e-4)
