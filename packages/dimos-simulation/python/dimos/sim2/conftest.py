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

from contextlib import ExitStack
from pathlib import Path
import uuid

import pytest
import reactivex as rx
from reactivex.testing import TestScheduler

from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.msgs.raw.world_msgs.JointCommand import JointCommand
from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.SimActions import SimActions
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import scene_revision
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.physics.interface import capture
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.state import entity_id, source_id


@pytest.fixture
def publication_clock(mocker):
    clock = TestScheduler()
    mocker.patch("dimos.sim2.publication.monotonic", side_effect=lambda: clock.clock)
    mocker.patch(
        "dimos.sim2.publication.interval",
        side_effect=lambda period: rx.interval(period, scheduler=clock),
    )
    return clock


@pytest.fixture
def world() -> UsdModel:
    return UsdModel.from_file(Path(__file__).parent / "fixtures" / "pushers.usda")


@pytest.fixture(scope="session")
def mujoco_usd() -> None:
    """Only native scene compilation needs this optional MuJoCo extension."""
    pytest.importorskip("mujoco._usd", exc_type=ModuleNotFoundError)


@pytest.fixture
def backend(mujoco_usd, world):
    backend = MujocoBackend()
    backend.load(world, 2_000_000)
    try:
        yield backend
    finally:
        backend.close()


@pytest.fixture
def poses(backend, world):
    revision = scene_revision(world)

    def sample(time_ns=0, sequence=0):
        header = SampleHeader(
            time_ns=time_ns, source_id=source_id("sim/observations"), sequence=sequence
        )
        return capture(backend, header, revision, acquired_at_wall_ns=time_ns)

    return sample


@pytest.fixture
def numbered_poses(poses):
    """The same wire samples from a producer that numbers entities in scene order."""

    def sample(time_ns=0, sequence=0):
        state = poses(time_ns, sequence)
        # Detach the producer's cached path observations before renumbering.
        state = WorldState.lcm_decode(state.lcm_encode())
        rows = [*state.bodies, *state.joints]
        ids = {row.entity_id: i for i, row in enumerate(rows, start=1)}
        for row in rows:
            row.entity_id = ids[row.entity_id]
        for prop in state.cbor_observations:
            if prop.entity_id != 0:
                prop.entity_id = ids[prop.entity_id]
        return state

    return sample


@pytest.fixture
def make_sim(mujoco_usd, world, tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(tmp_path / "run"))
    with ExitStack() as cleanup:

        def deploy(
            *,
            on_observations=None,
            on_changes=None,
            backend_type=MujocoBackend,
            with_actions=False,
            **settings,
        ):
            blueprint = SimModule.blueprint(
                scene=world, backend=backend_type, **settings
            ).global_config(
                viewer="none",
                transport="zenoh",
                n_workers=1,
                zenoh_domain="sim2-owner-test-" + uuid.uuid4().hex,
            )
            coordinator = ModuleCoordinator.build(blueprint)
            cleanup.callback(coordinator.stop)
            for port, callback in (("observations", on_observations), ("changes", on_changes)):
                if callback is not None:
                    transport = coordinator.transports[(port, WorldState)]
                    cleanup.callback(transport.stop)
                    cleanup.callback(transport.subscribe(callback))
            sim = coordinator.get_instance(SimModule)
            if with_actions:
                actions = coordinator.transports[("actions", SimActions)]
                cleanup.callback(actions.stop)
                return sim, actions
            return sim

        yield deploy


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
                joint_id=entity_id(name),
                position=position,
                velocity=velocity,
                kp=kp,
                kd=kd,
                effort=effort,
            )
            for name, position in zip(names, positions, strict=True)
        ]

    return make


@pytest.fixture
def command(motor_commands):
    def make(
        header,
        names=("world/world/left_mount/cartesian_pusher/joints/slide_x",),
        positions=(0.2,),
        ttl=2.0,
        velocity=0.0,
        kp=200.0,
        kd=20.0,
        effort=0.0,
    ):
        return SimActions(
            header=SampleHeader(
                time_ns=header.time_ns,
                source_id=source_id("test"),
                sequence=header.sequence,
            ),
            apply_at_ns=header.time_ns,
            duration_ns=round(ttl * 1e9),
            joint_commands_length=len(names),
            joint_commands=motor_commands(
                names, positions, velocity=velocity, kp=kp, kd=kd, effort=effort
            ),
        )

    return make
