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

import asyncio
import contextlib
import gc
from pathlib import Path
import threading
import time
from typing import Any, cast
import uuid

import mujoco
import numpy as np
from numpy.typing import NDArray
import pytest

# Every scene here is a USD layer, which MuJoCo reads only with mujoco-usd (none on Python 3.10 or linux-aarch64).
pytest.importorskip("pxr")
pytest.importorskip("mujoco._usd")

from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.core import rpc
from dimos.hardware.hardware_module import HardwareModule, HardwareModuleConfig, Mounts
from dimos.robot.assets.model import UsdModel
from dimos.sim2 import sim as sim_protocol
from dimos.sim2.contacts import CONTACT_STATE, ContactSnapshot
from dimos.sim2.mujoco import sim as mujoco_sim
from dimos.sim2.mujoco.backend import MujocoBackend
from dimos.sim2.mujoco.sim import MujocoSim, _LatestPublisher
from dimos.sim2.mujoco.world import compile_world
from dimos.sim2.scene import LOGISTICS, TOY, layer_file, scene_usd, usd_layer
from dimos.sim2.sim import (
    ODOM_FRAME,
    ROBOT,
    CborKeyValueCommand,
    Entity,
    JointCommand,
    SimulatedRobot,
    WorldMirror,
    WorldWriter,
    compose_usds,
    read_actions,
    sim,
    world_action,
)
from dimos.utils.usd_utils.frames import usd_frame_names, usd_with_frame_names
from dimos.utils.usd_utils.layers import usd_under_namespace

SCENE = Path(__file__).parent / "assets" / "scene.usda"
# The toy's base sits here in its own USD, so a spot for it is offset by this much.
TOY_BASE = (9.0, 9.0, 9.0)


def _spot(x: float, y: float, z: float) -> tuple[float, float, float]:
    """The scene frame that puts the toy's base at (x, y, z)."""
    return (x - TOY_BASE[0], y - TOY_BASE[1], z - TOY_BASE[2])


def _scene(**spots: tuple[float, float, float]) -> UsdModel:
    """The test room with a plain prim at each spot a robot is mounted on, plus an overhead one."""
    spots = {"overhead": (0.0, 0.0, 3.0), **spots}
    prims = "".join(
        f'def Xform "{name}" {{\ndouble3 xformOp:translate = {xyz}\n'
        f'uniform token[] xformOpOrder = ["xformOp:translate"]\n}}\n'
        for name, xyz in spots.items()
    )
    return UsdModel.from_layer(
        SCENE.read_text().replace('def Scope "Geometry"', prims + 'def Scope "Geometry"', 1), SCENE
    )


def _composed(scene: UsdModel, robots: dict[str, UsdModel]) -> UsdModel:
    """Each robot mounted on the scene's frame of its own name, its prims under that frame, as compose_world composes them."""
    mounted = [
        (usd_under_namespace(robot.usd, f"scene/{robot_id}"), f"scene/{robot_id}")
        for robot_id, robot in robots.items()
    ]
    return compose_usds([(scene.usd, None), *mounted])


@pytest.fixture
def robot_model() -> UsdModel:
    return UsdModel.from_file(TOY)


@pytest.fixture
def world(robot_model: UsdModel) -> UsdModel:
    return _composed(_scene(dog=_spot(0.0, 0.0, 1.0)), {"dog": robot_model})


def test_offline_advance_applies_actions_and_refreshes_exact_physics_steps(
    world: UsdModel, robot_model: UsdModel, mocker: Any
) -> None:
    with contextlib.closing(MujocoBackend(world, [SimulatedRobot("dog", robot_model)])) as backend:
        # An offline advance must not consult the host clock or drop sim time.
        clock = mocker.patch("dimos.sim2.mujoco.backend.time.monotonic")
        command = JointCommand("dog", ("neck",), effort=(0.5,))
        assert backend.advance(10, [command]) == pytest.approx(10 * backend.model.opt.timestep)
        clock.assert_not_called()
        assert backend.data.ctrl[backend.model.actuator("dog/neck").id] == 0.5
        assert backend.data.qvel[backend.model.joint("dog/neck").dofadr[0]] > 0
        measured = backend.data.xpos.copy()
        mujoco.mj_forward(backend.model, backend.data)
        np.testing.assert_array_equal(measured, backend.data.xpos)
        with pytest.raises(ValueError, match="non-negative"):
            backend.advance(-1)
        assert backend.data.time == pytest.approx(10 * backend.model.opt.timestep)


def test_offline_substeps_observe_each_solve_without_altering_motion(
    world: UsdModel, robot_model: UsdModel
) -> None:
    with (
        contextlib.closing(MujocoBackend(world, [SimulatedRobot("dog", robot_model)])) as raw,
        contextlib.closing(MujocoBackend(world, [SimulatedRobot("dog", robot_model)])) as measured,
    ):
        interval_starts: list[float] = []
        effort: list[float] = []
        neck = measured.model.joint("dog/neck").dofadr[0]

        def record(start: float, data: mujoco.MjData) -> None:
            interval_starts.append(start)
            effort.append(float(data.qfrc_actuator[neck]))

        for force in (0.5, -0.5):
            command = JointCommand("dog", ("neck",), effort=(force,))
            raw.advance(10, [command])
            measured.advance(10, [command], on_substep=record)
        measured.advance(0, on_substep=record)
        np.testing.assert_allclose(interval_starts, np.arange(20) * raw.model.opt.timestep)
        np.testing.assert_allclose(effort, [0.5] * 10 + [-0.5] * 10)
        np.testing.assert_array_equal(raw.data.qpos, measured.data.qpos)
        np.testing.assert_array_equal(raw.data.qvel, measured.data.qvel)
        np.testing.assert_array_equal(raw.data.qacc_warmstart, measured.data.qacc_warmstart)


def test_robots_mounted_in_a_scene_compile_into_one_world_free_or_held_by_their_mount(
    robot_model: UsdModel,
) -> None:
    composed = _composed(
        _scene(free=_spot(-1.0, 0.0, 1.0), mounted=_spot(1.0, 0.0, 1.0)),
        {"free": robot_model, "mounted": robot_model},
    )
    robots = [
        SimulatedRobot("free", robot_model),
        SimulatedRobot("mounted", robot_model, free=False),
    ]
    model = compile_world(usd_layer(composed), robots).compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    assert data.body("free/base").xpos.tolist() == pytest.approx([-1, 0, 1.0])
    assert data.body("mounted/base").xpos.tolist() == pytest.approx([1, 0, 1.0])
    assert model.joint("mounted/neck") is not None
    assert model.ncam == 0, "the physics world has no cameras; a camera renders its own copy"
    for _ in range(300):
        mujoco.mj_step(model, data)
    assert data.body("free/base").xpos[2] < 0.5, "the free robot is welded to the room"
    assert data.body("mounted/base").xpos[2] > 0.5, "the mounted robot fell off its mount"

    with pytest.raises(ValueError, match=f"no body '{robot_model.root_link}' in the world"):
        compile_world(usd_layer(_scene()), [SimulatedRobot("dog", robot_model)])
    # A prim the world names as a frame is a site on the body it rides (here the world).
    named = usd_with_frame_names(_scene().usd, "", {"scene/overhead": "overhead"})
    world = compile_world(layer_file(named, "named"), ids=()).compile()
    assert world.site("overhead").pos.tolist() == pytest.approx([0, 0, 3])
    # A spawn point's volume neither collides nor renders.
    room = compile_world(layer_file(scene_usd(LOGISTICS).usd, "logistics"), ids=()).compile()
    names = [room.geom(geom).name for geom in range(room.ngeom)]
    assert names and not [name for name in names if "spawns" in name]


def test_a_backend_runs_the_usd_it_was_given_and_reports_a_robot_at_its_base(
    robot_model: UsdModel,
) -> None:
    mount = 2.0
    composed = _composed(_scene(dog=(0.0, 0.0, mount)), {"dog": robot_model})
    with pytest.raises(ValueError, match="duplicate simulated robot ids"):
        MujocoBackend(composed, [SimulatedRobot("dog", robot_model)] * 2)
    backend = MujocoBackend(composed, [SimulatedRobot("dog", robot_model)])
    assert backend.usd == composed.usd
    # Its mount is a plain prim, so its base is the body the world frees, where the mount puts it.
    base = backend.model.body("dog/base")
    assert int(backend.model.body_rootid[base.id]) == base.id
    mirror = WorldMirror()
    mirror.apply(backend.frame())
    dog = mirror.entity("dog")
    assert dog is not None and dog.pose is not None
    assert dog.pose[:3] == pytest.approx(backend.data.xpos[base.id], abs=1e-6)
    assert dog.pose[:3] == pytest.approx([TOY_BASE[0], TOY_BASE[1], mount + TOY_BASE[2]], abs=1e-6)


class _RoomConfig(HardwareModuleConfig):
    usd: UsdModel = _scene(dog=_spot(0.0, 0.0, 1.0))


class _Room(HardwareModule):
    config: _RoomConfig
    mounts = Mounts("scene/dog")


class _DogConfig(HardwareModuleConfig):
    usd: UsdModel = UsdModel.from_file(TOY)


class _Dog(HardwareModule):
    config: _DogConfig

    @rpc
    def simulated_robot(self) -> SimulatedRobot:
        return SimulatedRobot(self.namespace, self.config.usd)


def test_the_sim_builds_its_world_from_the_blueprints_hardware() -> None:
    blueprint = autoconnect(
        sim({"mujoco": MujocoSim.blueprint()}, default="mujoco"),
        _Room.blueprint(),
        _Dog.attach(_Room.mounts.dog),
    ).solidify()
    # Its own zenoh domain, so no other sim running on this machine answers its RPCs.
    overrides = {"g": {"viewer": "none", "zenoh_domain": f"sim2-test-{uuid.uuid4().hex[:8]}"}}
    parsed = BlueprintConfigParser(blueprint).parse(environ={}, overrides=overrides)
    coordinator = ModuleCoordinator.build(blueprint, parsed)
    try:
        sim_module = coordinator.get_instance(MujocoSim)
        frames = usd_frame_names(sim_module.get_world_usd())
        assert {
            "scene/dog",
            "scene/dog/toy/Geometry/base",
            "scene/dog/toy/Geometry/base/head",
        } <= frames
        mirror = WorldMirror()
        mirror._load(sim_module.snapshot()["entities"], 0)
        # A robot's id is its namespace, the tf frame of the mount it sits on (its name).
        assert mirror.entity("dog") is not None
    finally:
        coordinator.stop()


def test_the_world_usd_is_served_while_physics_is_still_compiling(
    world: UsdModel, monkeypatch: pytest.MonkeyPatch
) -> None:
    compiling, compiled = threading.Event(), threading.Event()

    class _StillCompiling:
        def __init__(self, *_args: Any, **_kwargs: Any) -> None:
            compiling.set()
            compiled.wait()

        def frame(self) -> None:
            return None

        def close(self) -> None:
            pass

    monkeypatch.setattr(sim_protocol, "compose_world", lambda _hardware: world)
    monkeypatch.setattr(mujoco_sim, "MujocoBackend", _StillCompiling)
    sim_module = MujocoSim()
    building = threading.Thread(target=sim_module.on_system_modules, args=([],))
    building.start()
    try:
        compiling.wait()
        assert sim_module.get_world_usd() == world.usd
    finally:
        compiled.set()
        building.join()
        sim_module.stop()


def _seen(world: WorldMirror, path: str) -> Entity:
    """The entity at ``path``, which the world must have announced."""
    entity = world.entity(path)
    assert entity is not None, f"the world announced no {path!r}"
    return entity


def _pose(world: WorldMirror, path: str) -> NDArray[np.float64]:
    """The pose the world last sent for ``path``."""
    pose = _seen(world, path).pose
    assert pose is not None, f"the world sent no pose for {path!r}"
    return pose


class _Collect:
    def __init__(self) -> None:
        self.world = WorldMirror()

    def offer(self, frame: Any) -> None:
        self.world.apply(frame)

    def close(self) -> None:
        pass


@contextlib.asynccontextmanager
async def _looping(backend: MujocoBackend, published: _Collect) -> Any:
    """MujocoSim's stepping loop, on a backend built here instead of from a blueprint."""
    sim_module = MujocoSim()
    sim_module._backend, sim_module._publisher = backend, cast("Any", published)
    sim_module._first_frame = backend.frame()
    sim_module._built.set()
    running = asyncio.create_task(sim_module._run())
    try:
        yield sim_module
    finally:
        running.cancel()
        with contextlib.suppress(asyncio.CancelledError):
            await running
        sim_module.stop()


async def _ran_for(backend: MujocoBackend, published: _Collect, seconds: float) -> None:
    """Until the published world has run ``seconds`` of sim time, however long that takes on the wall."""
    while not published.world.frame or backend.data.time < seconds:
        await asyncio.sleep(backend.timestep)


@pytest.mark.parametrize(("threshold", "stepping"), [(700, 7000), (9999, 9999)])
def test_world_only_adjusts_default_nursery_while_stepping(
    world: UsdModel, robot_model: UsdModel, threshold: int, stepping: int
) -> None:
    backend = MujocoBackend(world, [SimulatedRobot("dog", robot_model)])
    published = _Collect()
    previous = gc.get_threshold()
    enabled = gc.isenabled()

    async def run() -> None:
        async with _looping(backend, published):
            await asyncio.wait_for(_ran_for(backend, published, 0.0), timeout=5.0)
            assert gc.get_threshold() == (stepping, *previous[1:])
            assert gc.isenabled() == enabled

    try:
        gc.set_threshold(threshold)
        asyncio.run(run())
        assert gc.get_threshold() == (threshold, *previous[1:])
        assert gc.isenabled() == enabled
    finally:
        gc.set_threshold(*previous)


def test_a_held_robot_stands_still_on_a_running_clock_until_commanded_then_moves(
    world: UsdModel, robot_model: UsdModel
) -> None:
    """A policy commands on fresh readings, which tick on wall time, so a held world keeps its clock running."""
    backend = MujocoBackend(world, [SimulatedRobot("dog", robot_model, held_until_commanded=True)])
    published = _Collect()

    async def hold_then_drive() -> tuple[float, float, float]:
        async with _looping(backend, published) as sim_module:
            sim_module._held = {"dog"}
            await _ran_for(backend, published, 0.0)
            standing = _pose(published.world, "dog")[2]
            await _ran_for(backend, published, 0.3)
            still = _pose(published.world, "dog")[2]
            # The head is light: a bigger torque spins it up until the solver diverges.
            command = JointCommand("dog", ("neck",), effort=(0.01,))
            sim_module._on_actions(world_action(published.world, command))
            await _ran_for(backend, published, 0.85)
            return standing, still, _pose(published.world, "dog")[2]

    standing, still, fallen = asyncio.run(hold_then_drive())
    assert still == pytest.approx(standing)
    assert fallen < 0.3
    names, joints = published.world.joints("dog")
    assert names == ["neck"]
    assert joints[0, 1] > 1.0
    assert _seen(published.world, "dog").velocity is not None


@pytest.mark.parametrize("wall_jump", [0.210954309, -0.210954309])
def test_wall_clock_corrections_keep_sensor_stamps_fresh_without_advancing_physics(
    world: UsdModel, wall_jump: float, mocker
) -> None:
    backend = MujocoBackend(world)
    monotonic = mocker.patch("time.monotonic", return_value=10.0)
    mocker.patch("time.monotonic_ns", side_effect=lambda: round(monotonic.return_value * 1e9))
    wall = mocker.patch("time.time_ns", return_value=1_000_000_000_000)
    try:
        before, _ = backend.step(hold=True)
        monotonic.return_value += 0.006
        wall.return_value += round((0.006 + wall_jump) * 1e9)
        after, frame = backend.step(hold=True)
        # A time-service correction changes epoch stamps, never the number of physics steps.
        assert 0 < after - before <= 0.006 + backend.timestep
        assert abs(frame.ts - wall.return_value) <= round(backend.timestep * 1e9)
        assert backend.snapshot()["ts"] == frame.ts
    finally:
        backend.close()


def test_slow_physics_keeps_its_real_age_in_sensor_stamps(world: UsdModel, mocker) -> None:
    backend = MujocoBackend(world)
    monotonic = mocker.patch("time.monotonic", return_value=10.0)
    mocker.patch("time.monotonic_ns", side_effect=lambda: round(monotonic.return_value * 1e9))
    wall = mocker.patch("time.time_ns", return_value=1_000_000_000_000)
    step = mujoco.mj_step

    def slow_step(model: Any, data: Any) -> None:
        step(model, data)
        monotonic.return_value += 0.02
        wall.return_value += 20_000_000

    mocker.patch.object(mujoco, "mj_step", side_effect=slow_step)
    try:
        backend.step()
        monotonic.return_value += 0.006
        wall.return_value += 6_000_000
        _, frame = backend.step()
        # Epoch correction must not disguise time actually spent computing physics.
        assert wall.return_value - frame.ts >= 40_000_000
    finally:
        backend.close()


def test_frames_announce_robots_and_moving_objects_and_actions_cross_the_wire_to_drive_them(
    world: UsdModel, robot_model: UsdModel
) -> None:
    backend = MujocoBackend(world, [SimulatedRobot("dog", robot_model, odom_frame="world")])
    seen = _Collect()
    seen.offer(backend.frame())
    dog = _seen(seen.world, "dog")
    assert dog.cbor[ROBOT] is True
    assert dog.cbor[ODOM_FRAME] == "world"
    assert seen.world.joints("dog")[0] == ["neck"]
    assert _pose(seen.world, "crate")[:3] == pytest.approx([0, 2, 0.5])
    assert seen.world.time == pytest.approx(time.time(), abs=5.0)

    # Velocity and acceleration come from MuJoCo, linear then angular in world axes, without gravity.
    model, data = backend.model, backend.data
    lifted = model.jnt_qposadr[model.body_jntadr[backend._roots["crate"]]] + 2
    data.qpos[lifted] += 1.0
    mujoco.mj_forward(model, data)
    falling_from = data.time
    for _ in range(10):
        mujoco.mj_step(model, data)
    seen.offer(backend.frame())
    crate = _seen(seen.world, "crate")
    assert crate.velocity is not None and crate.acceleration is not None
    # A frame reads the state its last step started from: the velocity a step before data.time.
    fallen_for = data.time - falling_from - model.opt.timestep
    assert crate.velocity[:3] == pytest.approx(model.opt.gravity * fallen_for)
    assert crate.acceleration[:3] == pytest.approx(model.opt.gravity, abs=1e-6)
    assert crate.velocity[3:] == pytest.approx([0, 0, 0])
    assert crate.acceleration[3:] == pytest.approx([0, 0, 0])

    while data.time < falling_from + 2.0:
        mujoco.mj_step(model, data)
    seen.offer(backend.frame())
    crate = _seen(seen.world, "crate")
    assert crate.velocity == pytest.approx(np.zeros(6), abs=1e-3)
    assert crate.acceleration == pytest.approx(np.zeros(6), abs=1e-2)

    actions: list[JointCommand | CborKeyValueCommand] = [
        JointCommand("dog", ("neck",), effort=(0.5,)),
        CborKeyValueCommand("dog", "note", {"a": 1}),
    ]
    servo = JointCommand("dog", ("neck",), position=(0.2,), kp=(10.0,), kd=(1.0,))
    on_the_wire = world_action(seen.world, servo, *actions)
    assert read_actions(on_the_wire, backend.world) == [servo, *actions]
    backend.apply(actions)
    backend._apply_pending()
    seen.offer(backend.frame())
    assert _seen(seen.world, "dog").cbor["note"] == {"a": 1}
    assert backend.data.ctrl[backend.model.actuator("dog/neck").id] == 0.5


def _with_a_driven_neck(usd: str, kp: float, kd: float, target: float) -> str:
    """The toy's neck as a driven joint, in standard USD alone (the toy ships as a torque motor)."""
    from pxr import Sdf, Usd, UsdPhysics

    layer = Sdf.Layer.CreateAnonymous(".usda")
    assert layer.ImportFromString(usd)
    stage = Usd.Stage.Open(layer)
    joint = next(p for p in stage.Traverse() if p.IsA(UsdPhysics.Joint) and p.GetName() == "neck")
    drive = UsdPhysics.DriveAPI.Apply(joint, "angular")
    drive.CreateStiffnessAttr(kp)
    drive.CreateDampingAttr(kd)
    drive.CreateTargetPositionAttr(target)
    return str(layer.ExportToString())


def test_a_motor_command_drives_a_servo_with_its_own_gains(robot_model: UsdModel) -> None:
    driven = UsdModel.from_layer(_with_a_driven_neck(robot_model.usd, 0.01, 0.001, 0.2))
    composed = _composed(_scene(dog=_spot(0.0, 0.0, 1.0)), {"dog": driven})
    backend = MujocoBackend(composed, [SimulatedRobot("dog", driven)])
    assert backend.data.qpos[backend.model.joint("dog/neck").qposadr[0]] == pytest.approx(0.2)
    published = _Collect()

    async def run_briefly() -> None:
        async with _looping(backend, published):
            await _ran_for(backend, published, 0.05)
            backend.apply(
                [JointCommand("dog", ("neck",), position=(0.5,), kp=(0.05,), kd=(0.005,))]
            )
            await _ran_for(backend, published, 1.05)

    asyncio.run(run_briefly())
    actuator = backend.model.actuator("dog/neck").id
    assert backend.model.actuator_gainprm[actuator, 0] == 0.05
    assert tuple(backend.model.actuator_biasprm[actuator, 1:3]) == (-0.05, -0.005)
    assert published.world.joints("dog")[1][0, 0] == pytest.approx(0.5, abs=0.02)


def test_closing_the_publisher_while_a_frame_is_in_flight_does_not_wedge_it() -> None:
    started, release = threading.Event(), threading.Event()

    def publish(_frame: Any) -> None:
        started.set()
        release.wait(5)

    publisher = _LatestPublisher(publish)
    publisher.offer(cast("Any", object()))
    assert started.wait(5), "the publisher thread never picked the frame up"
    closer = threading.Thread(target=publisher.close)
    closer.start()
    release.set()
    closer.join(5)
    assert not closer.is_alive(), "close() never returned: the publishing thread is wedged"


def test_frames_offered_while_one_is_in_flight_are_merged_not_lost() -> None:
    writer = WorldWriter()
    writer.add("crate")
    published: list[Any] = []
    in_flight, release, followed = threading.Event(), threading.Event(), threading.Event()

    def publish(frame: Any) -> None:
        published.append(frame)
        if len(published) == 1:
            in_flight.set()
            release.wait(5)
        else:
            followed.set()

    publisher = _LatestPublisher(publish)
    publisher.offer(writer.end_frame(0.0))
    assert in_flight.wait(5), "the publisher thread never picked the frame up"
    writer.set("crate", "note", {"a": 1})
    publisher.offer(writer.end_frame(0.1))
    writer.body_state("crate", [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0], [0.0] * 6, [0.0] * 6)
    publisher.offer(writer.end_frame(0.2))
    release.set()
    assert followed.wait(5), "the frames offered mid-publish were dropped"
    publisher.close()

    mirror = WorldMirror()
    for frame in published:
        mirror.apply(frame)
    crate = mirror.entity("crate")
    assert len(published) == 2
    assert crate is not None and crate.cbor["note"] == {"a": 1}
    assert crate.pose is not None and crate.pose[:3] == pytest.approx([1.0, 0.0, 0.0])


def test_contact_sampling_preserves_trajectory_and_measures_current_capture(world, robot_model):
    with (
        contextlib.closing(MujocoBackend(world, [SimulatedRobot("dog", robot_model)])) as baseline,
        contextlib.closing(
            MujocoBackend(world, [SimulatedRobot("dog", robot_model, contact_rate_hz=50)])
        ) as observed,
    ):
        baseline.world.start_ns = observed.world.start_ns = 1_000_000_000
        mirror = WorldMirror()
        stamps = set()
        contact_samples = []
        for _ in range(500):
            # Exercise the actual mj_step -> frame order, without advance()'s
            # extra forward pass hiding changes to the integration state.
            mujoco.mj_step(baseline.model, baseline.data)
            mujoco.mj_step(observed.model, observed.data)
            baseline.frame()
            mirror.apply(observed.frame())
            np.testing.assert_array_equal(observed.data.qpos, baseline.data.qpos)
            np.testing.assert_array_equal(observed.data.qvel, baseline.data.qvel)
            np.testing.assert_array_equal(
                observed.data.qacc_warmstart, baseline.data.qacc_warmstart
            )
            sample = ContactSnapshot.model_validate(mirror.entity("dog").cbor[CONTACT_STATE])
            if sample.ts in stamps:
                continue
            stamps.add(sample.ts)
            assert sample.ts == pytest.approx(mirror.time, abs=1e-9)
            assert sample.pose[:3] == pytest.approx(observed.data.qpos[:3], abs=1e-9)
            contact_samples.extend(sample.contacts)
        assert len(stamps) == 50
        assert contact_samples
        ground = [c for c in contact_samples if c.body_a == "world"]
        assert ground
        assert all(c.normal_on_b == pytest.approx((0, 0, 1)) for c in ground)
        assert max(c.normal_force_n for c in ground) > 10
        plain = baseline.world.snapshot()["entities"][baseline.world.ids["dog"]]
        assert CONTACT_STATE not in plain
        # A new sample must explicitly clear contacts after lifting the robot.
        observed.data.qpos[2] += 10
        observed.advance(10)
        mirror.apply(observed.frame())
        airborne = ContactSnapshot.model_validate(mirror.entity("dog").cbor[CONTACT_STATE])
        assert airborne.contacts == ()
        assert airborne.ts > sample.ts


@pytest.mark.parametrize("selector", ["crate", "cr*", "*"])
def test_scene_object_contacts_measure_support_independent_of_robot(
    world: UsdModel, robot_model: UsdModel, selector: str
) -> None:
    robots = [SimulatedRobot("dog", robot_model, contact_rate_hz=50)]
    with (
        contextlib.closing(MujocoBackend(world, robots)) as plain,
        contextlib.closing(
            MujocoBackend(world, robots, object_contact_rates={selector: 25})
        ) as watched,
    ):
        mirror = WorldMirror()
        samples: dict[str, set[float]] = {"dog": set(), "crate": set()}
        for _ in range(500):
            plain.advance(1)
            watched.advance(1)
            plain.frame()
            mirror.apply(watched.frame())
            np.testing.assert_array_equal(watched.data.qpos, plain.data.qpos)
            np.testing.assert_array_equal(watched.data.qvel, plain.data.qvel)
            for name in samples:
                entity = mirror.entity(name)
                assert entity is not None
                snapshot = ContactSnapshot.model_validate(entity.cbor[CONTACT_STATE])
                assert snapshot.entity == name
                samples[name].add(snapshot.ts)
        assert [len(stamps) for stamps in samples.values()] == [50, 25]
        assert CONTACT_STATE not in plain.world.snapshot()["entities"][plain.world.ids["crate"]]
        # The 20 cm crate drops from its initial 50 cm centre height onto the floor.
        assert snapshot.pose[2] == pytest.approx(0.1, abs=0.005)
        assert (
            sum(c.normal_force_n for c in snapshot.contacts if "world" in (c.body_a, c.body_b)) > 1
        )
        assert all("dog" not in c.body_a + c.body_b for c in snapshot.contacts)
        z = watched.model.jnt_qposadr[watched.model.body_jntadr[watched._roots["crate"]]] + 2
        watched.data.qpos[z] += 1
        watched.advance(20)
        mirror.apply(watched.frame())
        crate = mirror.entity("crate")
        assert crate is not None
        lifted = ContactSnapshot.model_validate(crate.cbor[CONTACT_STATE])
        assert lifted.ts > snapshot.ts and lifted.contacts == ()


@pytest.mark.parametrize(
    "name,rate",
    [
        ("missing", 20),
        ("dog", 20),
        ("d*", 20),
        ("crate", 0),
        ("crate", 501),
        ("crate", float("nan")),
    ],
)
def test_scene_contacts_reject_unknown_entity_or_unsupported_rate(
    world: UsdModel, robot_model: UsdModel, name: str, rate: float
) -> None:
    with pytest.raises(ValueError, match="contact"):
        MujocoBackend(
            world, [SimulatedRobot("dog", robot_model)], object_contact_rates={name: rate}
        )


def test_contact_groups_cannot_assign_the_same_object_twice(
    world: UsdModel, robot_model: UsdModel
) -> None:
    with pytest.raises(ValueError, match="Overlapping contact rate selectors for 'crate'"):
        MujocoBackend(
            world,
            [SimulatedRobot("dog", robot_model)],
            object_contact_rates={"crate": 10, "cr*": 20},
        )
