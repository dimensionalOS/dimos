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
import time
from types import SimpleNamespace
import uuid

import pytest
from reactivex.testing import TestScheduler

from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.msgs.raw.control_msgs.JointCommand import JointCommand
from dimos.msgs.raw.world_msgs.JointCommand import JointCommand as WorldJointCommand
from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.SimActions import SimActions
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2._sim2_test_helpers import entity_ids
from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.description import scene_revision
from dimos.sim2.modules.sim import SimConfig, SimModule
from dimos.sim2.physics.interface import capture as capture_state
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.state import hashed_id, naming
from dimos.utils.usd_utils.pxr import load_pxr

# The physics step the backend fixture steps at (the simulator's default), which numbers its samples.
STEP_NS: int = SimConfig.model_fields["dt_ns"].default


@pytest.fixture
def publication_clock(mocker):
    clock = TestScheduler()
    mocker.patch("dimos.sim2.publication.monotonic", side_effect=lambda: clock.clock)
    return clock


@pytest.fixture
def wall_follows_steps(mocker):
    """Puts SimModule's wall clock exactly ``module``'s sim time past a fixed date, as on a sim that keeps up, so hand-stepped tests are deterministic."""

    def follow(module: SimModule) -> None:
        mocker.patch(
            "dimos.sim2.modules.sim.time",
            SimpleNamespace(
                time_ns=lambda: 1_700_000_000_000_000_000 + module._sim_ns,
                monotonic=time.monotonic,
                monotonic_ns=time.monotonic_ns,
            ),
        )

    return follow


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
        header = SampleHeader(
            time_ns=time_ns, source_id=hashed_id("sim/observations"), sequence=time_ns // STEP_NS
        )
        return capture_state(backend, header, scene_revision(world))

    return capture


@pytest.fixture
def command_horizon_ns() -> int:
    """A command horizon no test outlives: commands expire on the wall clock, which keeps running while a loaded machine stalls."""
    return 24 * 60 * 60 * NS_PER_SECOND


@pytest.fixture
def make_sim(mujoco_usd, world, tmp_path, monkeypatch, command_horizon_ns):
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
            settings.setdefault("max_command_horizon_ns", command_horizon_ns)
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
def command(world, command_horizon_ns):
    """A SimActions stamped as a sample (or its header), addressing joints by path; a bare header resolves them on the pushers world unmounted."""
    unmounted: dict[str, int] = {}

    def joint_ids(names, state):
        if state is not None:
            ids = entity_ids(state)
        else:
            if not unmounted:
                backend = MujocoBackend()
                backend.load(world, 2_000_000)
                unmounted.update(naming((*backend.body_ids, *backend.joint_ids))[0])
                backend.close()
            ids = unmounted
        return [ids[name] for name in names]

    def make(
        sample,
        names=("world/world/left_mount/cartesian_pusher/joints/slide_x",),
        positions=(0.2,),
        # The longest validity the test sims accept, so no stall a test can see outlasts it.
        ttl=command_horizon_ns / NS_PER_SECOND,
        kp=200.0,
        kd=20.0,
        effort=0.0,
    ):
        state = sample if isinstance(sample, WorldState) else None
        header = sample.header if state is not None else sample
        ids = joint_ids(names, state)
        rows = [
            WorldJointCommand(
                joint_id=joint, position=position, velocity=0.0, effort=effort, kp=kp, kd=kd
            )
            for joint, position in zip(ids, positions, strict=True)
        ]
        return SimActions(
            header=SampleHeader(
                time_ns=header.time_ns,
                source_id=hashed_id("test"),
                sequence=header.sequence,
            ),
            apply_at_ns=header.time_ns,
            duration_ns=round(ttl * NS_PER_SECOND),
            joint_commands_length=len(rows),
            joint_commands=rows,
        )

    return make
