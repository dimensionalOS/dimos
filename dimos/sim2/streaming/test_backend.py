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

"""Small physical worlds to exercise the stream through Sim2's normal control API."""

from collections.abc import Iterator
from contextlib import closing
from itertools import product
import math

import numpy as np
import pytest

from dimos.msgs.raw.control_msgs.JointCommand import JointCommand
from dimos.robot.assets.model import UsdModel
from dimos.sim2.physics.drives import usd_with_mjc_servos
from dimos.sim2.projection import JointTargets
from dimos.sim2.streaming.backend import StreamConfig, StreamingMujocoBackend
from dimos.sim2.streaming.geometry import Vertices
from dimos.sim2.streaming.transfer import transfer

pytestmark = [pytest.mark.self_hosted, pytest.mark.usefixtures("mujoco_usd")]

# A rolling ball containing a motorized flywheel and a second unattended ball.
_SCENE = """#usda 1.0
(
    defaultPrim = "world"
    metersPerUnit = 1
    upAxis = "Z"
)
def Xform "world" {
    def Xform "ball" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
        double3 xformOp:translate = (0, 0, 0.1)
        uniform token[] xformOpOrder = ["xformOp:translate"]
        def Sphere "shell" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
            double radius = 0.1
        }
        def Xform "rotor" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {
            float physics:mass = 0.25
            float3 physics:diagonalInertia = (0.001, 0.001, 0.001)
        }
    }
    def PhysicsRevoluteJoint "drive" (prepend apiSchemas = ["PhysicsDriveAPI:angular"]) {
        rel physics:body0 = </world/ball>
        rel physics:body1 = </world/ball/rotor>
        uniform token physics:axis = "Y"
        float drive:angular:physics:stiffness = 0
        float drive:angular:physics:damping = 1
    }
    def Xform "parked" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
        double3 xformOp:translate = (0, 0.5, 0.1)
        uniform token[] xformOpOrder = ["xformOp:translate"]
        def Sphere "shell" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
            double radius = 0.1
        }
    }
}
"""


@pytest.fixture
def balls() -> UsdModel:
    return UsdModel.from_layer(usd_with_mjc_servos(_SCENE))


class Slabs:
    """Unit floor segments centered at integer x, covering both balls."""

    def __init__(self, floor: float = 0.0) -> None:
        self.floor = floor

    def query(
        self, xmin: float, ymin: float, xmax: float, ymax: float
    ) -> Iterator[tuple[str, Vertices]]:
        for x in range(math.ceil(xmin - 0.5), math.floor(xmax + 0.5) + 1):
            yield (
                str(x),
                np.array(list(product((x - 0.5, x + 0.5), (-1.0, 1.0), (-0.15, self.floor)))),
            )


def _command(backend: StreamingMujocoBackend, speed: float) -> None:
    targets = {"position": 0.0, "velocity": speed, "kp": 0.0, "kd": 0.2, "effort": 0.0}
    backend.apply_action(
        [
            JointCommand(
                joint_names_length=1,
                values_length=1,
                joint_names=["world/drive"],
                interface_name=name,
                values=[value],
            )
            for name, value in targets.items()
        ],
        [],
    )


_CONFIG = StreamConfig(half_extent=1.5, stride=0.75, guard=0.35)


def test_swapping_under_load_matches_one_fixed_model(balls: UsdModel) -> None:
    with (
        closing(StreamingMujocoBackend(Slabs(), _CONFIG)) as stream,
        closing(
            StreamingMujocoBackend(Slabs(), StreamConfig(half_extent=24.0, stride=16.0))
        ) as fixed,
    ):
        for engine in (stream, fixed):
            engine.load(balls, 2_000_000)
            engine.data.qvel[0] = 1.0
            engine.data.qvel[4] = 10.0
            _command(engine, 3.0)
        steps = 2500
        for i in range(steps):
            if i == 1150:
                for engine in (stream, fixed):
                    _command(engine, -2.0)
            previous = stream.model
            stream.step()
            fixed.step()
            if stream.model is not previous or i == steps - 1:
                assert stream.data.time == fixed.data.time
                for field in ("qpos", "qvel", "qacc_warmstart", "ctrl"):
                    np.testing.assert_array_equal(
                        getattr(stream.data, field), getattr(fixed.data, field)
                    )
                np.testing.assert_array_equal(
                    stream.model.actuator_gainprm, fixed.model.actuator_gainprm
                )
                np.testing.assert_array_equal(
                    stream.model.actuator_biasprm, fixed.model.actuator_biasprm
                )

        assert fixed.swaps == 0
        assert stream.swaps > 3
        assert stream.min_margin > _CONFIG.guard
        assert stream.data.qpos[0] > 4
        assert all(s.contacts >= 2 for s in list(stream.history)[1:])
        assert all(s.acceleration_change == 0 for s in stream.history)
        assert stream.window is not None
        assert len(stream.window.centers) == 2
        assert "0" in stream.window.pieces


def test_placing_and_resetting_restores_cached_model_with_live_controls(balls: UsdModel) -> None:
    with closing(StreamingMujocoBackend(Slabs(), _CONFIG)) as stream:
        stream.load(balls, 2_000_000)
        initial = stream.model
        stream.step()
        stream.place("world/ball", (5.0, 0, 0.1, 0, 0, 0, 1))
        assert not stream.history[-1].cached
        assert stream.model is not initial
        assert stream.data.qpos[0] == 5
        _command(stream, 3.0)
        stream.place("world/ball", (0.0, 0, 0.1, 0, 0, 0, 1))
        assert stream.history[-1].cached
        assert stream.model is initial
        assert stream.data.time == pytest.approx(0.002)
        assert stream.data.ctrl[0] == pytest.approx(0.6)
        assert stream.model.actuator_biasprm[0, 2] == pytest.approx(-0.2)
        stream.place("world/ball", (5.0, 0, 0.1, 0, 0, 0, 1))
        stream.reset()
        assert stream.model is initial
        assert stream.data.time == 0
        np.testing.assert_array_equal(stream.data.qpos, initial.qpos0)
        assert stream.data.ctrl[0] == 0
        assert stream.model.actuator_biasprm[0, 2] == -1


@pytest.mark.parametrize("height", [-0.05, 0.0001])
def test_changed_support_rejects_candidate_without_altering_live_state(
    balls: UsdModel, height: float
) -> None:
    # First remove contact, then change the loaded face while keeping both IDs.
    with (
        closing(StreamingMujocoBackend(Slabs(), _CONFIG)) as live,
        closing(StreamingMujocoBackend(Slabs(height), _CONFIG)) as other,
    ):
        for engine in (live, other):
            engine.load(balls, 2_000_000)
        _command(live, 3)
        for _ in range(50):
            live.step()
        assert live.window is not None and other.window is not None
        assert live.data.ncon == 2
        before_time = live.data.time
        fields = ("qpos", "qvel", "qacc_warmstart", "ctrl")
        before = {field: getattr(live.data, field).copy() for field in fields}
        assert transfer(live.model, live.data, live.window, other.window) is None
        assert live.data.time == before_time
        for field in fields:
            np.testing.assert_array_equal(getattr(live.data, field), before[field])


class MissingTile(Slabs):
    def query(
        self, xmin: float, ymin: float, xmax: float, ymax: float
    ) -> Iterator[tuple[str, Vertices]]:
        if xmax > _CONFIG.half_extent:
            raise FileNotFoundError("missing floor")
        yield from super().query(xmin, ymin, xmax, ymax)


def test_failed_build_stops_before_losing_coverage(balls: UsdModel) -> None:
    with closing(StreamingMujocoBackend(MissingTile(), _CONFIG)) as stream:
        stream.load(balls, 2_000_000)
        initial = stream.model
        stream.data.qvel[0] = 1
        stream.data.qvel[4] = 10
        with pytest.raises(FileNotFoundError, match="missing floor"):
            for _ in range(1000):
                stream.step()
        assert stream.model is initial
        assert stream.swaps == 0
        assert stream.min_margin > _CONFIG.guard
        assert stream.data.qpos[0] < _CONFIG.half_extent - _CONFIG.guard
        stream.reset()
        stream.step()
        assert stream.data.time == pytest.approx(0.002)
        previous = stream.data.qpos.copy()
        with pytest.raises(ValueError, match="missing floor"):
            stream.place("world/ball", (5.0, 0.0, 0.1, 0.0, 0.0, 0.0, 1.0))
        np.testing.assert_array_equal(stream.data.qpos, previous)
        stream.step()
        assert stream.model is initial


@pytest.mark.parametrize("invalid", [np.full((3, 3), np.nan), np.zeros((3, 3))])
def test_malformed_surface_cannot_start_a_world(balls: UsdModel, invalid: Vertices) -> None:
    class InvalidSource:
        def query(
            self, xmin: float, ymin: float, xmax: float, ymax: float
        ) -> Iterator[tuple[str, Vertices]]:
            yield "broken", invalid

    with closing(StreamingMujocoBackend(InvalidSource(), _CONFIG)) as stream:
        with pytest.raises(ValueError, match="Invalid collision piece|Degenerate"):
            stream.load(balls, 2_000_000)
        assert stream.window is None


def test_offline_advance_uses_the_same_stream(balls: UsdModel) -> None:
    with closing(StreamingMujocoBackend(Slabs(), _CONFIG, scene=balls)) as backend:
        backend.data.qvel[0] = 1.0
        backend.data.qvel[4] = 10.0
        motor = JointTargets(
            "world",
            ("drive",),
            position=(0.0,),
            kp=(0.0,),
            velocity=(3.0,),
            kd=(0.2,),
            effort=(0.0,),
        )
        assert backend.advance(1200, [motor]) == pytest.approx(2.4)
        assert backend.frame().header.time_ns == 2_400_000_000
        assert backend.swaps > 1
        assert backend.data.qpos[0] > 2.0
