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
import sys
import uuid

import pytest
import reactivex as rx
from reactivex.testing import TestScheduler

from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.control_msgs.ActionCommand import ActionCommand
from dimos.msgs.raw.control_msgs.JointCommand import JointCommand
from dimos.msgs.raw.std_msgs.Header import Header
from dimos.msgs.raw.std_msgs.Time import Time
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import scene_revision
from dimos.sim2.module import SimModule
from dimos.sim2.physics.mujoco import MujocoBackend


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
    def capture(time_ns=0, epoch=0):
        bodies = backend.read_bodies()
        header = SampleHeader(
            clock_id="test",
            epoch=epoch,
            time_ns=time_ns,
            source_id="sim/observations",
            frame_id="world",
        )
        joints = backend.read_joints(backend.joint_ids)
        sec, nsec = divmod(time_ns, 1_000_000_000)
        joints.header = Header(stamp=Time(sec=sec, nsec=nsec))
        return WorldState(
            header=header,
            model_revision=scene_revision(world),
            body_ids_length=len(bodies),
            body_ids=list(backend.body_ids),
            body_values_length=bodies.size,
            body_values=bodies.ravel().tolist(),
            joint_truth=joints,
        )

    return capture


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
                actions = coordinator.transports[("actions", ActionCommand)]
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


@pytest.fixture
def command(motor_commands):
    def make(
        header,
        names=("world/world/left_mount/cartesian_pusher/joints/slide_x",),
        positions=(0.2,),
        ttl=2.0,
        kp=200.0,
        kd=20.0,
        effort=0.0,
    ):
        return ActionCommand(
            header=SampleHeader(
                clock_id=header.clock_id,
                epoch=header.epoch,
                time_ns=header.time_ns,
                source_id="test",
                sequence=header.sequence,
            ),
            based_on_time_ns=header.time_ns,
            apply_at_ns=header.time_ns,
            valid_until_ns=header.time_ns + round(ttl * 1e9),
            joint_commands_length=5,
            joint_commands=motor_commands(names, positions, kp=kp, kd=kd, effort=effort),
        )

    return make


@pytest.fixture(scope="session")
def renders() -> None:
    """Skip a test that renders where no GL backend renders, as GitHub-hosted runners and a headless Mac."""
    mujoco = pytest.importorskip("mujoco")
    gl_errors: tuple[type[Exception], ...] = (mujoco.FatalError,)
    if sys.platform == "darwin":
        from mujoco.cgl.cgl import CGLError

        gl_errors = (*gl_errors, CGLError)
    try:
        mujoco.Renderer(mujoco.MjModel.from_xml_string("<mujoco/>"), 8, 8).close()
    except gl_errors as error:
        pytest.skip(f"no GL backend renders here: {error}")
