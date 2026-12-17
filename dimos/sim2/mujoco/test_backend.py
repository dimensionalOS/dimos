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

import contextlib
from pathlib import Path
import threading
import time
from typing import Any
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
from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.control_msgs.ActionCommand import ActionCommand
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2 import module as sim_protocol
from dimos.sim2.clock import SensorClock
from dimos.sim2.contacts import CONTACT_STATE, ContactForce, ContactSnapshot
from dimos.sim2.description import compose_usds
from dimos.sim2.devices import SimulatedRobot, sim
from dimos.sim2.module import SimModule
from dimos.sim2.mujoco.world import compile_world
from dimos.sim2.physics.interface import capture
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.projection import ODOM_FRAME, ROBOT, DeviceState, Entity, JointTargets
from dimos.sim2.scene import LOGISTICS, TOY, layer_file, scene_usd, usd_layer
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
        clock = mocker.patch("dimos.sim2.physics.mujoco.time.monotonic")
        command = JointTargets("dog", ("neck",), effort=(0.5,))
        assert backend.advance(10, [command]) == pytest.approx(10 * backend.model.opt.timestep)
        clock.assert_not_called()
        assert backend.data.ctrl[backend.model.actuator("dog/neck").id] == 0.5
        assert backend.data.qvel[backend.model.joint("dog/neck").dofadr[0]] > 0
        measured = backend.data.xpos.copy()
        mujoco.mj_forward(backend.model, backend.data)
        np.testing.assert_array_equal(measured, backend.data.xpos)
        with pytest.raises(ValueError, match="nonnegative"):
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
            command = JointTargets("dog", ("neck",), effort=(force,))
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
    assert model.opt.integrator == mujoco.mjtIntegrator.mjINT_IMPLICITFAST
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
    mirror = DeviceState()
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


def test_camera_only_scene_mirrors_objects_without_contact_subscriptions() -> None:
    with contextlib.closing(MujocoBackend()) as plant:
        plant.load(_scene(), 2_000_000)
        plant.wall_origin_ns = 1_000_000_000
        plant.step()
        sample = capture(
            plant, SampleHeader(clock_id="test", source_id="sim", time_ns=2_000_000), "room"
        )
        mirror = DeviceState()
        mirror.apply(sample)
        assert mirror.ts == 1_002_000_000
        crate = mirror.entity("crate")
        assert crate is not None and crate.pose is not None
        (body_id,) = plant.root_ids
        np.testing.assert_array_equal(
            crate.pose[:3], plant.data.xpos[plant.body_ids.index(body_id) + 1]
        )
        assert CONTACT_STATE not in crate.cbor


def test_the_sim_builds_its_world_from_the_blueprints_hardware() -> None:
    blueprint = autoconnect(
        sim({"mujoco": SimModule.blueprint(backend=MujocoBackend)}, default="mujoco"),
        _Room.blueprint(),
        _Dog.attach(_Room.mounts.dog),
    ).solidify()
    # Its own zenoh domain, so no other sim running on this machine answers its RPCs.
    overrides = {"g": {"viewer": "none", "zenoh_domain": f"sim2-test-{uuid.uuid4().hex[:8]}"}}
    parsed = BlueprintConfigParser(blueprint).parse(environ={}, overrides=overrides)
    coordinator = ModuleCoordinator.build(blueprint, parsed)
    try:
        sim_module = coordinator.get_instance(SimModule)
        frames = usd_frame_names(sim_module.get_world_usd())
        assert {
            "scene/dog",
            "scene/dog/toy/Geometry/base",
            "scene/dog/toy/Geometry/base/head",
        } <= frames
        mirror = DeviceState()
        mirror.apply(sim_module.snapshot())
        # A robot's id is its namespace, the tf frame of the mount it sits on (its name).
        assert mirror.entity("dog") is not None
    finally:
        coordinator.stop()


def test_the_world_usd_is_served_while_physics_is_still_compiling(
    world: UsdModel, monkeypatch: pytest.MonkeyPatch
) -> None:
    compiling, compiled = threading.Event(), threading.Event()

    class _StillCompiling(MujocoBackend):
        def load(
            self,
            scene: UsdModel,
            dt_ns: int,
            gravity_world: tuple[float, float, float] = (0.0, 0.0, -9.81),
        ) -> None:
            compiling.set()
            assert compiled.wait(timeout=10)
            super().load(scene, dt_ns, gravity_world)

    monkeypatch.setattr(sim_protocol, "compose_scene", lambda _hardware: world)
    sim_module = SimModule(backend=_StillCompiling)
    building = threading.Thread(target=sim_module.on_system_modules, args=([],))
    building.start()
    try:
        assert compiling.wait(timeout=10)
        assert sim_module.get_world_usd() == world.usd
    finally:
        compiled.set()
        building.join()
        sim_module.stop()


def _seen(world: DeviceState, path: str) -> Entity:
    """The entity at ``path``, which the world must have announced."""
    entity = world.entity(path)
    assert entity is not None, f"the world announced no {path!r}"
    return entity


def _pose(world: DeviceState, path: str) -> NDArray[np.float64]:
    """The pose the world last sent for ``path``."""
    pose = _seen(world, path).pose
    assert pose is not None, f"the world sent no pose for {path!r}"
    return pose


def test_held_free_base_needs_an_accepted_action_before_stepping(
    world: UsdModel, robot_model: UsdModel
) -> None:
    module = SimModule(backend=MujocoBackend, scene=world)
    backend = module._backend
    assert isinstance(backend, MujocoBackend)
    backend.configure_mounts([SimulatedRobot("dog", robot_model, held_until_commanded=True)], {})
    module._scene = world
    try:
        module._load()
        reader = DeviceState()
        initial = backend.data.qpos.copy()
        for _ in range(10):
            module._step()
        np.testing.assert_array_equal(initial, backend.data.qpos)
        sample = module._inspect()
        assert sample.header.time_ns == 10 * module.config.dt_ns
        reader.apply(sample)
        ambiguous = JointTargets("dog", ("neck",), velocity=(0.2,), effort=(0.5,))
        with pytest.raises(ValueError, match="one interface"):
            backend.apply_action(reader.action(ambiguous).joint_commands, [])
        assert backend.data.ctrl[backend.model.actuator("dog/neck").id] == 0.0
        target = JointTargets("dog", ("neck",), effort=(0.5,))
        packet = reader.action(target)
        packet.valid_until_ns = packet.apply_at_ns
        module.submit(packet)
        module._apply_commands()
        module._step()
        np.testing.assert_array_equal(initial, backend.data.qpos)
        module.submit(reader.action(target, valid_for_ns=5 * module.config.dt_ns))
        for _ in range(8):
            module._apply_commands()
            module._step()
        assert module.status()["accepted_commands"] == 1
        assert module.status()["expired_targets"] == 1
        assert backend.data.ctrl[backend.model.actuator("dog/neck").id] == 0.0
        assert not np.array_equal(initial, backend.data.qpos)
    finally:
        module.stop()


@pytest.mark.parametrize("adjustment_ns", [83_232_045, -256_000_000])
def test_live_world_preserves_sensor_intervals_during_calendar_correction(
    world: UsdModel, robot_model: UsdModel, mocker: Any, adjustment_ns: int
) -> None:
    # The host clock stepped forward 83 ms during a 2 ms acquisition.
    source = mocker.patch("dimos.sim2.clock.time")
    source.time_ns.return_value = 10_000_000_000
    source.monotonic_ns.return_value = 4_000_000_000
    module = SimModule(backend=MujocoBackend, scene=world)
    try:
        backend = module._backend
        assert isinstance(backend, MujocoBackend)
        backend.configure_mounts([SimulatedRobot("dog", robot_model)], {})
        module._scene = world
        module._load()
        reader = DeviceState()
        reader.apply(module._inspect())
        first = reader.ts
        source.time_ns.return_value += adjustment_ns + module.config.dt_ns
        source.monotonic_ns.return_value += module.config.dt_ns
        module._step()
        packet = module._inspect()
        reader.apply(packet)
        # Another worker joining after the correction gets the original clock.
        other = SensorClock.from_world(module)
        assert reader.ts == first + module.config.dt_ns == other.now_ns()
        assert packet.header.time_ns == module.config.dt_ns
        source.monotonic_ns.return_value += 95_000_000
        reader.apply(packet)
        assert other.now_ns() - reader.ts == 95_000_000
    finally:
        module.stop()


def test_wall_corrections_never_shift_action_time_or_renew_old_sensor_packets(
    world: UsdModel, robot_model: UsdModel, mocker: Any
) -> None:
    with contextlib.closing(MujocoBackend(world, [SimulatedRobot("dog", robot_model)])) as backend:
        clock = mocker.patch("dimos.sim2.physics.mujoco.time.time_ns", return_value=10_000_000_000)
        reader = DeviceState()
        before = backend.frame()
        reader.apply(before)
        assert reader.time == 10.0
        clock.return_value -= 256_000_000
        backend.advance(1)
        after = backend.frame()
        reader.apply(after)
        assert reader.ts == clock.return_value
        assert after.header.time_ns - before.header.time_ns == round(backend.timestep * 1e9)
        assert (
            reader.action(JointTargets("dog", ("neck",), effort=(0.5,))).apply_at_ns
            == after.header.time_ns
        )
        clock.return_value += 1_000_000_000
        reader.apply(before)
        assert clock.return_value - reader.ts == 1_000_000_000


def test_frames_announce_robots_and_moving_objects_and_actions_cross_the_wire_to_drive_them(
    world: UsdModel, robot_model: UsdModel
) -> None:
    backend = MujocoBackend(world, [SimulatedRobot("dog", robot_model, odom_frame="world")])
    seen = DeviceState()
    seen.apply(WorldState.lcm_decode(backend.frame().lcm_encode()))
    dog = _seen(seen, "dog")
    assert dog.cbor[ROBOT] is True
    assert dog.cbor[ODOM_FRAME] == "world"
    assert seen.joints("dog")[0] == ["neck"]
    assert _pose(seen, "crate")[:3] == pytest.approx([0, 2, 0.5])
    assert seen.time == pytest.approx(time.time(), abs=5.0)

    # Velocity and acceleration come from MuJoCo, linear then angular in world axes, without gravity.
    model, data = backend.model, backend.data
    lifted = model.jnt_qposadr[model.body_jntadr[model.body("/scene/Geometry/crate").id]] + 2
    data.qpos[lifted] += 1.0
    mujoco.mj_forward(model, data)
    falling_from = data.time
    backend.advance(10)
    seen.apply(WorldState.lcm_decode(backend.frame().lcm_encode()))
    crate = _seen(seen, "crate")
    assert crate.velocity is not None and crate.acceleration is not None
    # Body and joint readings refer to the same post-step boundary.
    fallen_for = data.time - falling_from
    assert crate.velocity[:3] == pytest.approx(model.opt.gravity * fallen_for)
    assert crate.acceleration[:3] == pytest.approx(model.opt.gravity, abs=1e-6)
    assert crate.velocity[3:] == pytest.approx([0, 0, 0])
    assert crate.acceleration[3:] == pytest.approx([0, 0, 0])

    backend.advance(round(2.0 / model.opt.timestep))
    seen.apply(WorldState.lcm_decode(backend.frame().lcm_encode()))
    crate = _seen(seen, "crate")
    assert crate.velocity == pytest.approx(np.zeros(6), abs=1e-3)
    assert crate.acceleration == pytest.approx(np.zeros(6), abs=1e-2)

    target = JointTargets("dog", ("neck",), effort=(0.5,))
    packet = ActionCommand.lcm_decode(seen.action(target).lcm_encode())
    assert packet.based_on_time_ns == round(data.time * 1e9)
    assert list(packet.joint_commands[0].joint_names) == ["dog/neck"]
    backend.apply_action(packet.joint_commands, packet.cbor_commands)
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
    drive.CreateTargetPositionAttr(float(np.degrees(target)))
    return str(layer.ExportToString())


def test_a_motor_command_drives_a_servo_with_its_own_gains(robot_model: UsdModel) -> None:
    driven = UsdModel.from_layer(_with_a_driven_neck(robot_model.usd, 0.01, 0.001, 0.2))
    composed = _composed(_scene(dog=_spot(0.0, 0.0, 1.0)), {"dog": driven})
    backend = MujocoBackend(composed, [SimulatedRobot("dog", driven)])
    assert backend.data.qpos[backend.model.joint("dog/neck").qposadr[0]] == pytest.approx(0.2)
    published = DeviceState()
    backend.advance(round(0.05 / backend.timestep))
    backend.advance(
        round(1.0 / backend.timestep),
        [JointTargets("dog", ("neck",), position=(0.5,), kp=(0.05,), kd=(0.005,))],
    )
    published.apply(backend.frame())
    actuator = backend.model.actuator("dog/neck").id
    assert backend.model.actuator_gainprm[actuator, 0] == 0.05
    assert tuple(backend.model.actuator_biasprm[actuator, 1:3]) == (-0.05, -0.005)
    assert published.joints("dog")[1][0, 0] == pytest.approx(0.5, abs=0.02)


def test_contact_sampling_preserves_trajectory_and_measures_current_capture(
    world: UsdModel, robot_model: UsdModel
) -> None:
    with (
        contextlib.closing(MujocoBackend(world, [SimulatedRobot("dog", robot_model)])) as baseline,
        contextlib.closing(
            MujocoBackend(world, [SimulatedRobot("dog", robot_model, contact_rate_hz=50)])
        ) as observed,
    ):
        baseline.wall_origin_ns = observed.wall_origin_ns = 1_000_000_000
        mirror = DeviceState()
        stamps = set()
        contact_samples: list[ContactForce] = []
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
            sample = ContactSnapshot.model_validate(_seen(mirror, "dog").cbor[CONTACT_STATE])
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
        assert all(prop.key != CONTACT_STATE for prop in baseline.snapshot().cbor_observations)
        # A new sample must explicitly clear contacts after lifting the robot.
        observed.data.qpos[2] += 10
        observed.advance(10)
        mirror.apply(observed.frame())
        airborne = ContactSnapshot.model_validate(_seen(mirror, "dog").cbor[CONTACT_STATE])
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
        mirror = DeviceState()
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
        contacts = [
            prop.entity_id
            for prop in plain.snapshot().cbor_observations
            if prop.key == CONTACT_STATE
        ]
        assert contacts == ["scene/dog/toy/Geometry/base"]
        # The 20 cm crate drops from its initial 50 cm centre height onto the floor.
        assert snapshot.pose[2] == pytest.approx(0.1, abs=0.005)
        assert (
            sum(c.normal_force_n for c in snapshot.contacts if "world" in (c.body_a, c.body_b)) > 1
        )
        assert all("dog" not in c.body_a + c.body_b for c in snapshot.contacts)
        z = (
            watched.model.jnt_qposadr[
                watched.model.body_jntadr[watched.model.body("/scene/Geometry/crate").id]
            ]
            + 2
        )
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
