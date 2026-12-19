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
from pathlib import Path
import threading
import time
from types import SimpleNamespace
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
from dimos.hardware.hardware_module import HardwareModuleConfig
from dimos.packages.sim2.modules.view_sensor.world import compile_world
from dimos.packages.sim2.protocols import sim as sim_protocol
from dimos.packages.sim2.protocols.environments import LOGISTICS
from dimos.packages.sim2.protocols.scene import Environment, layer_file, usd_layer
from dimos.packages.sim2.protocols.sim import (
    ODOM_FRAME,
    ROBOT,
    CborKeyValueCommand,
    Entity,
    JointCommand,
    LatestPublisher,
    SimHardware,
    SimulatedRobot,
    WorldMirror,
    WorldWriter,
    compose_usds,
    read_actions,
    world_action,
)
from dimos.packages.sim2.tests.toy import TOY
from dimos.packages.sim2_mujoco.modules.mujoco import module as mujoco_sim
from dimos.packages.sim2_mujoco.modules.mujoco.backend import MujocoBackend
from dimos.packages.sim2_mujoco.modules.mujoco.module import MujocoSim, MujocoSimConfig
from dimos.robot.assets.model import UsdModel
from dimos.utils.usd_utils.frames import usd_frame_names, usd_with_frame_names
from dimos.utils.usd_utils.layers import usd_under_namespace

SCENE = Path(__file__).parents[3] / "sim2" / "modules" / "view_sensor" / "assets" / "scene.usda"
# The toy's base sits here in its own USD, so a spot for it is offset by this much.
TOY_BASE = (9.0, 9.0, 9.0)
# The module's defaults, as a backend is built with them.
PACING = {
    name: MujocoSimConfig.model_fields[name].default
    for name in ("speed", "max_burst_seconds", "resend_tolerance")
}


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
    room = compile_world(layer_file(LOGISTICS.usd().usd, "logistics"), ids=()).compile()
    names = [room.geom(geom).name for geom in range(room.ngeom)]
    assert names and not [name for name in names if "spawns" in name]


def test_a_backend_runs_the_usd_it_was_given_and_reports_a_robot_at_its_base(
    robot_model: UsdModel,
) -> None:
    mount = 2.0
    composed = _composed(_scene(dog=(0.0, 0.0, mount)), {"dog": robot_model})
    with pytest.raises(ValueError, match="duplicate simulated robot ids"):
        MujocoBackend(composed, [SimulatedRobot("dog", robot_model)] * 2, **PACING)
    backend = MujocoBackend(composed, [SimulatedRobot("dog", robot_model)], **PACING)
    # Its mount is a plain prim, so its base is the body the world frees, where the mount puts it.
    base = backend.model.body("dog/base")
    assert int(backend.model.body_rootid[base.id]) == base.id
    mirror = WorldMirror()
    mirror.apply(backend.frame())
    dog = mirror.entity("dog")
    assert dog is not None and dog.pose is not None
    assert dog.pose[:3] == pytest.approx(backend.data.xpos[base.id], abs=1e-6)
    assert dog.pose[:3] == pytest.approx([TOY_BASE[0], TOY_BASE[1], mount + TOY_BASE[2]], abs=1e-6)


class _DogConfig(HardwareModuleConfig):
    usd: UsdModel = UsdModel.from_file(TOY)


class _Dog(SimHardware):
    config: _DogConfig

    @rpc
    def simulated_robot(self) -> SimulatedRobot:
        return SimulatedRobot(self.namespace, self.config.usd)


def test_the_sim_builds_its_world_from_the_blueprints_hardware(tmp_path: Path) -> None:
    # The logistics room with a plain prim the dog mounts on: the toy is too big for its spawn point.
    room = tmp_path / "logistics.usda"
    room.write_text(
        LOGISTICS.path.read_text().replace(
            'def Scope "spawns"', 'def Xform "dog" {\n}\ndef Scope "spawns"', 1
        )
    )
    env = Environment(room, dog="logistics/dog")
    blueprint = autoconnect(
        MujocoSim.blueprint(env=env),
        _Dog.attach(env.mounts.dog),
    ).solidify()
    # Its own zenoh domain, so no other sim running on this machine answers its RPCs.
    overrides = {"g": {"viewer": "none", "zenoh_domain": f"sim2-test-{uuid.uuid4().hex[:8]}"}}
    parsed = BlueprintConfigParser(blueprint).parse(environ={}, overrides=overrides)
    coordinator = ModuleCoordinator.build(blueprint, parsed)
    try:
        sim_module = coordinator.get_instance(MujocoSim)
        frames = usd_frame_names(sim_module.get_world_usd())
        assert {
            "logistics/dog",
            "logistics/dog/toy/Geometry/base",
            "logistics/dog/toy/Geometry/base/head",
        } <= frames
        mirror = WorldMirror()
        mirror._load(sim_module.snapshot()["entities"])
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
    sim_module = MujocoSim(env=LOGISTICS)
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
    # It runs on the test's own thread, which stays under normal scheduling.
    sim_module = MujocoSim(env=LOGISTICS, realtime_thread=False)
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


def test_a_stalled_loop_is_caught_up_not_dropped(
    world: UsdModel, robot_model: UsdModel, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A loop held up for a few steps (an oversleep on a busy machine) costs no sim time; only a stall past the burst is dropped."""
    from dimos.packages.sim2_mujoco.modules.mujoco import backend as backend_module

    backend = MujocoBackend(world, [SimulatedRobot("dog", robot_model)], **PACING)
    wall = [100.0]
    monkeypatch.setattr(backend_module.time, "monotonic", lambda: wall[0])
    backend.step()
    started = backend.data.time
    # macOS oversleeps a 2.5 ms sleep by this much on a busy machine.
    stall = 0.05
    wall[0] += stall
    backend.step()
    assert backend.data.time - started == pytest.approx(stall, abs=backend.model.opt.timestep)
    wall[0] += 10 * PACING["max_burst_seconds"]
    backend.step()
    assert backend.data.time - started == pytest.approx(
        stall + PACING["max_burst_seconds"], abs=backend.model.opt.timestep
    )


def test_a_held_robot_stands_still_on_a_running_clock_until_commanded_then_moves(
    world: UsdModel, robot_model: UsdModel
) -> None:
    """A policy commands on fresh readings, which tick on wall time, so a held world keeps its clock running."""
    backend = MujocoBackend(
        world,
        [SimulatedRobot("dog", robot_model, held_until_commanded=True)],
        **PACING,
    )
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


def test_frames_announce_robots_and_moving_objects_and_actions_cross_the_wire_to_drive_them(
    world: UsdModel, robot_model: UsdModel, monkeypatch: pytest.MonkeyPatch
) -> None:
    # Wall time held still, so the first frame is stamped exactly with it.
    held_ns = 1_700_000_000_000_000_000
    held = SimpleNamespace(
        **{name: getattr(time, name) for name in dir(time) if not name.startswith("_")}
    )
    held.time_ns = lambda: held_ns
    monkeypatch.setattr(sim_protocol, "time", held)
    backend = MujocoBackend(
        world,
        [SimulatedRobot("dog", robot_model, odom_frame="world")],
        **PACING,
    )
    seen = _Collect()
    seen.offer(backend.frame())
    dog = _seen(seen.world, "dog")
    assert dog.cbor[ROBOT] is True
    assert dog.cbor[ODOM_FRAME] == "world"
    assert seen.world.joints("dog")[0] == ["neck"]
    assert _pose(seen.world, "crate")[:3] == pytest.approx([0, 2, 0.5])
    assert seen.world.time == held_ns / 1e9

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
    backend = MujocoBackend(composed, [SimulatedRobot("dog", driven)], **PACING)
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
        release.wait()

    publisher = LatestPublisher(publish)
    publisher.offer(cast("Any", object()))
    started.wait()
    closer = threading.Thread(target=publisher.close)
    closer.start()
    release.set()
    closer.join()


def test_frames_offered_while_one_is_in_flight_are_merged_not_lost() -> None:
    writer = WorldWriter()
    writer.add("crate")
    published: list[Any] = []
    in_flight, release, followed = threading.Event(), threading.Event(), threading.Event()

    def publish(frame: Any) -> None:
        published.append(frame)
        if len(published) == 1:
            in_flight.set()
            release.wait()
        else:
            followed.set()

    publisher = LatestPublisher(publish)
    publisher.offer(writer.end_frame(0.0))
    in_flight.wait()
    writer.set("crate", "note", {"a": 1})
    publisher.offer(writer.end_frame(0.1))
    writer.body_state("crate", [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0], [0.0] * 6, [0.0] * 6)
    publisher.offer(writer.end_frame(0.2))
    release.set()
    followed.wait()
    publisher.close()

    mirror = WorldMirror()
    for frame in published:
        mirror.apply(frame)
    crate = mirror.entity("crate")
    assert len(published) == 2
    assert crate is not None and crate.cbor["note"] == {"a": 1}
    assert crate.pose is not None and crate.pose[:3] == pytest.approx([1.0, 0.0, 0.0])


def _dog_in_scene() -> Path:
    """The toy dog on the scene's frame "dog", 1 m up, its IMU and head sites named as frames, as the root.usda it provides names its mounts."""
    dog, head = "scene/dog", "toy/Geometry/base/head"
    robot = usd_with_frame_names(
        UsdModel.from_file(TOY).usd,
        dog,
        {"toy/Geometry/base/imu": f"{dog}/toy/Geometry/base/imu"}
        | {f"{head}/{site}": f"{dog}/{head}/{site}" for site in ("eye", "lidar")},
    )
    scene = SCENE.read_text().replace(
        'def Scope "Geometry"',
        'def Xform "dog" {\ndouble3 xformOp:translate = (0, 0, 1)\n'
        'uniform token[] xformOpOrder = ["xformOp:translate"]\n}\ndef Scope "Geometry"',
        1,
    )
    layers = [(scene, None), (usd_under_namespace(robot, dog), dog)]
    return layer_file(compose_usds(layers).usd, called="sensor-world")


def test_a_frame_sits_on_the_body_holding_it_and_a_link_it_rides_is_then_reported() -> None:
    toy = UsdModel.from_file(TOY)
    backend = MujocoBackend(
        UsdModel.from_file(_dog_in_scene()),
        [SimulatedRobot("dog", toy)],
        **PACING,
        cache_world=False,
    )
    try:
        # The IMU rides the base, which the world reports as the dog.
        entity, on_body = backend.frame_on_body("dog/imu")
        assert entity == "dog"
        assert on_body == pytest.approx([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])
        # The lidar rides the head, which the neck moves: the head becomes an entity, its state sent from the next frame.
        entity, on_body = backend.frame_on_body("dog/lidar")
        assert entity != "dog"
        frame = backend.frame()
        named = {item.entity_id for item in frame.cbor_key_values}
        head = backend.world.ids[entity]
        assert head in named
        assert head in {state.entity_id for state in frame.body_states}
        with pytest.raises(KeyError):
            backend.frame_on_body("dog/nowhere")
        assert sim_protocol.GRAVITY in backend.world.snapshot()["entities"][0]
    finally:
        backend.close()
