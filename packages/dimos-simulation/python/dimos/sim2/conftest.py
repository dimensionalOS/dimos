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

"""Private primitive worlds for physics contracts; no runnable robot or blueprint.

SI metres/kg/radians; X forward, Y left, Z up. Two orthogonal +X/+Y sliders,
grounded base, tool zero (-.4, 0, .08). Solid-box inertias and identical visual/
collision boxes. Passive +Z hinge, .4 kg panel, COM (.225,0,.15), +/-1.5 rad stops.
The self-contained USD fixture carries all joints, actuators and sensors.
"""

from pathlib import Path

import pytest

from dimos.msgs.raw.control_msgs.JointCommand import JointCommand
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import scene_revision
from dimos.sim2.physics.interface import capture as capture_state
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.utils.usd_utils.pxr import load_pxr

# The physics step the backend fixture steps at (the simulator's default), which numbers its samples.
STEP_NS: int = 2_000_000


@pytest.fixture
def world() -> UsdModel:
    return UsdModel.from_file(Path(__file__).parent / "fixtures" / "pushers.usda")


@pytest.fixture(scope="session")
def mujoco_usd() -> None:
    """Only native scene compilation needs this optional MuJoCo extension, loaded through load_pxr (after Drake)."""
    pytest.importorskip("pxr")
    load_pxr()
    pytest.importorskip("mujoco._usd", exc_type=ModuleNotFoundError)


@pytest.fixture
def backend(mujoco_usd, world):
    backend = MujocoBackend()
    backend.load(world, STEP_NS)
    try:
        yield backend
    finally:
        backend.close()


@pytest.fixture
def poses(backend, world):
    """Samples at ``time_ns`` of simulation, numbered as the simulator numbers them (one per step)."""

    def capture(time_ns=0):
        return capture_state(backend, time_ns, time_ns // STEP_NS, scene_revision(world))

    return capture


@pytest.fixture
def motor_commands():
    def make(
        names=("world/world/left_mount/cartesian_pusher/joints/slide_x",),
        positions=(0.2,),
        velocity=0.0,
        kp=200.0,
        kd=20.0,
        effort=0.0,
    ):
        return [
            JointCommand(
                joint_names_length=len(names),
                joint_names=list(names),
                interface_name=interface,
                values_length=len(values),
                values=list(values),
            )
            for interface, values in (
                ("position", positions),
                ("velocity", [velocity] * len(names)),
                ("kp", [kp] * len(names)),
                ("kd", [kd] * len(names)),
                ("effort", [effort] * len(names)),
            )
        ]

    return make
