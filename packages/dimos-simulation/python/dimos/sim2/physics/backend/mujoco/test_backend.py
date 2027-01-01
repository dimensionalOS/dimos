# Copyright 2026-2027 Dimensional Inc.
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

# Every scene here requires the optional native USD importer.
pytest.importorskip("pxr")
pytest.importorskip("mujoco._usd", exc_type=ModuleNotFoundError)

from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.hardware.hardware_module import HardwareModule, HardwareModuleConfig, Mounts
from dimos.msgs.raw.world_msgs.SimActions import SimActions
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.contacts import CONTACT_STATE, ContactSnapshot
from dimos.sim2.description import compose_usds
from dimos.sim2.modules import sim as sim_protocol
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.physics.backend.mujoco.backend import MujocoBackend
from dimos.sim2.physics.backend.mujoco.world import compile_world
from dimos.sim2.projection import ODOM_FRAME, ROBOT, DeviceState, Entity, JointTargets
from dimos.sim2.scene import layer_file, scene_usd, usd_layer
from dimos.sim2.state import LINEAR_ACCELERATION, body_rows, entity_id, wall_time_ns
from dimos.sim2.utils.devices import SimulatedRobot, sim
from dimos.utils.usd_utils.frames import usd_frame_names, usd_with_frame_names
from dimos.utils.usd_utils.layers import usd_under_namespace
from dimos.utils.usd_utils.pxr import load_pxr

LOGISTICS = Path(__file__).parents[3] / "fixtures" / "logistics.usda"
TOY = Path(__file__).parents[3] / "fixtures" / "toy.usda"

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


@pytest.mark.parametrize(("kp", "kd"), [(2.0, 0.0), (0.0, 0.3)])
def test_standalone_torque_motor_rejects_pd_gains(robot_model, motor_commands, kp, kd):
    backend = MujocoBackend()
    backend.load(robot_model, 2_000_000)
    motor = (backend.joint_ids[0],)
    with pytest.raises(ValueError, match="no position servo"):
        backend.apply_action(motor_commands(motor, kp=kp, kd=kd), [])
    assert not backend.data.ctrl.any()
    backend.apply_action(motor_commands(motor, kp=0, kd=0, effort=0.05), [])
    assert backend.data.ctrl[0] == pytest.approx(0.05)


def test_unmounted_offline_preserves_live_joint_paths_and_authored_options() -> None:
    scene = UsdModel.from_layer(
        TOY.read_text().replace(
            "timeStepsPerSecond = 500",
            'timeStepsPerSecond = 250\n    uniform token mjc:option:integrator = "implicit"',
        ),
        TOY,
    )
    with (
        contextlib.closing(MujocoBackend()) as live,
        contextlib.closing(MujocoBackend(scene)) as stepped,
    ):
        live.load(scene, 2_000_000)
        assert live.timestep == pytest.approx(0.002)
        assert stepped.timestep == pytest.approx(0.004)
        assert (
            live.model.opt.integrator
            == stepped.model.opt.integrator
            == mujoco.mjtIntegrator.mjINT_IMPLICIT
        )
        assert stepped.joint_ids == live.joint_ids
        assert stepped.driven_joint_ids == live.driven_joint_ids
        expected = [entity_id(name) for name in live.joint_ids]
        assert [j.entity_id for j in stepped.frame().joints] == expected


def test_sliding_crate_follows_the_same_trajectory_with_contacts_and_offline() -> None:
    scene = UsdModel.from_layer(
        SCENE.read_text().replace(
            "float physics:dynamicFriction = 1", "float physics:dynamicFriction = 0.31"
        )
    )
    with (
        contextlib.closing(MujocoBackend()) as live,
        contextlib.closing(MujocoBackend()) as observed,
        contextlib.closing(MujocoBackend(scene)) as offline,
    ):
        observed.configure_mounts([], {"crate": 25})
        live.load(scene, 2_000_000)
        observed.load(scene, 2_000_000)
        for engine in (live, observed, offline):
            assert engine.model.geom_friction[:, 0] == pytest.approx(0.31)
            engine.data.qvel[0] = 1.5

        for tick in range(500):
            observed.read_cbor_observations(tick * 2_000_000)
            observed.step()
            live.step()
        offline.advance(500)
        np.testing.assert_array_equal(live.data.qpos, observed.data.qpos)
        np.testing.assert_allclose(live.data.qpos, offline.data.qpos)


@pytest.mark.parametrize("instanceable", [False, True])
def test_composed_and_instanced_physics_friction_matches_ramp_slide(
    tmp_path: Path, instanceable: bool
) -> None:
    ramp = tmp_path / "ramp.usda"
    ramp.write_text("""#usda 1.0
(defaultPrim = "ramp"; metersPerUnit = 1; upAxis = "Z")
def Xform "ramp" (prepend apiSchemas = ["MaterialBindingAPI"])
{
    def Material "surface" (prepend apiSchemas = ["PhysicsMaterialAPI"]) {
        float physics:dynamicFriction = 1.0
    }
    prepend rel material:binding:physics = </ramp/surface>
    def Cube "deck" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
        double size = 1.0
        double3 xformOp:scale = (2.0, 1.0, 0.1)
        float3 xformOp:rotateXYZ = (0, 10, 0)
        uniform token[] xformOpOrder = ["xformOp:rotateXYZ", "xformOp:scale"]
    }
}
""")
    override = tmp_path / "override.usda"
    override.write_text("""#usda 1.0
(defaultPrim = "ramp"; subLayers = [@ramp.usda@])
over "ramp" {
    over "surface" {
        float physics:dynamicFriction = 0.125
    }
}
""")
    root = tmp_path / "scene.usda"
    inst = "instanceable = true; " if instanceable else ""
    root.write_text(f"""#usda 1.0
(defaultPrim = "world"; metersPerUnit = 1; upAxis = "Z")
def Xform "world"
{{
    def Material "block_mat" (prepend apiSchemas = ["PhysicsMaterialAPI"]) {{
        float physics:dynamicFriction = 0.125
    }}
    def Xform "incline" ({inst}prepend references = @override.usda@) {{}}
    def Xform "block" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI", "MaterialBindingAPI"]) {{
        float physics:mass = 1.0
        double3 xformOp:translate = (0.0, 0.0, 0.12)
        float3 xformOp:rotateXYZ = (0, 10, 0)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ"]
        prepend rel material:binding:physics = </world/block_mat>
        def Cube "box" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {{
            double size = 0.1
        }}
    }}
}}
""")
    scene = UsdModel.from_file(str(root))
    with (
        contextlib.closing(MujocoBackend()) as live,
        contextlib.closing(MujocoBackend(scene)) as offline,
    ):
        live.load(scene, 2_000_000)
        for engine in (live, offline):
            assert engine.model.geom("/world/incline/deck").friction[0] == pytest.approx(0.125)
            assert engine.model.geom("/world/block/box").friction[0] == pytest.approx(0.125)
        start_x = float(offline.data.body("world/block").xpos[0])
        for _ in range(500):
            live.step()
        offline.advance(500)
        np.testing.assert_allclose(live.data.qpos, offline.data.qpos)
        travel = float(offline.data.body("world/block").xpos[0]) - start_x
        assert travel > 0.15


def test_offline_hold_advances_only_time_until_the_first_command(
    world: UsdModel, robot_model: UsdModel
) -> None:
    dog = SimulatedRobot("dog", robot_model, held_until_commanded=True)
    with contextlib.closing(MujocoBackend(world, [dog])) as backend:
        initial = backend.data.qpos.copy()
        assert backend.advance(50) == pytest.approx(0.1)
        np.testing.assert_array_equal(backend.data.qpos, initial)
        backend.advance(25, [JointTargets("dog", ("neck",), effort=(0.5,))])
        assert backend.data.body("dog/base").xpos[2] < 1.0


def test_offline_advance_applies_actions_and_refreshes_exact_physics_steps(
    world: UsdModel, robot_model: UsdModel, mocker: Any
) -> None:
    with contextlib.closing(MujocoBackend(world, [SimulatedRobot("dog", robot_model)])) as backend:
        # An offline advance must not consult the host clock or drop sim time.
        clock = mocker.patch("time.monotonic")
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
    finally:
        coordinator.stop()


def test_invalid_deferred_scene_reports_a_module_crash(mocker):
    module = SimModule(backend=MujocoBackend)
    publish = mocker.patch.object(module._events, "publish")
    invalid = ValueError("invalid scene")
    mocker.patch.object(sim_protocol, "compose_scene", side_effect=invalid)
    try:
        with pytest.raises(ValueError, match="invalid scene"):
            module._begin_scene([])
        publish.assert_called_once_with("module_crashed", error=invalid)
        assert module.status()["status"] == "fault"
        with pytest.raises(ValueError, match="invalid scene"):
            module.snapshot()
    finally:
        module.stop()


def test_the_world_usd_is_served_while_physics_is_still_compiling(
    world: UsdModel, monkeypatch: pytest.MonkeyPatch
) -> None:
    compiling, compiled = threading.Event(), threading.Event()

    class _StillCompiling(MujocoBackend):
        def load(self, scene, dt_ns, gravity_world=(0.0, 0.0, -9.81)):
            compiling.set()
            assert compiled.wait(timeout=10)
            super().load(scene, dt_ns, gravity_world)

    monkeypatch.setattr(sim_protocol, "compose_scene", lambda _hardware: world)
    sim_module = SimModule(backend=_StillCompiling)
    building = threading.Thread(target=sim_module._begin_scene, args=([],))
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


def test_held_free_base_needs_an_accepted_action_before_stepping(world, robot_model):
    module = SimModule(backend=MujocoBackend, scene=world)
    backend = module._backend
    assert isinstance(backend, MujocoBackend)
    backend.configure_mounts([SimulatedRobot("dog", robot_model, held_until_commanded=True)], {})
    module._scene = world
    try:
        module._load()
        start = module._time_ns
        reader = DeviceState()
        initial = backend.data.qpos.copy()
        for _ in range(10):
            module._step()
        np.testing.assert_array_equal(initial, backend.data.qpos)
        sample = module._inspect()
        assert wall_time_ns(sample) - start == 10 * module.config.dt_ns
        # A suspended robot is at rest before the first command, not in free fall.
        np.testing.assert_allclose(body_rows(sample)[:, LINEAR_ACCELERATION], 0, atol=1e-9)
        reader.apply(sample)
        ambiguous = JointTargets("dog", ("neck",), velocity=(0.2,), effort=(0.5,))
        with pytest.raises(ValueError, match="one interface"):
            backend.apply_action(reader.action(ambiguous).joint_commands, [])
        assert backend.data.ctrl[backend.model.actuator("dog/neck").id] == 0.0
        target = JointTargets("dog", ("neck",), effort=(0.5,))
        packet = reader.action(target)
        packet.duration_ns = 0
        module.submit(packet)
        module._apply_commands()
        module._step()
        np.testing.assert_array_equal(initial, backend.data.qpos)
        module.submit(reader.action(target, duration_ns=5 * module.config.dt_ns))
        for _ in range(8):
            module._apply_commands()
            module._step()
        assert module.status()["accepted_commands"] == 1
        assert module.status()["expired_targets"] == 1
        assert backend.data.ctrl[backend.model.actuator("dog/neck").id] == 0.0
        assert not np.array_equal(initial, backend.data.qpos)
    finally:
        module.stop()


def test_wall_corrections_shift_action_time_but_never_renew_old_sensor_packets(
    world, robot_model, mocker
):
    with contextlib.closing(MujocoBackend(world, [SimulatedRobot("dog", robot_model)])) as backend:
        clock = mocker.patch(
            "dimos.sim2.physics.interface.time.time_ns", return_value=10_000_000_000
        )
        reader = DeviceState()
        before = backend.frame()
        reader.apply(before)
        assert reader.time == 10.0
        clock.return_value -= 256_000_000
        backend.advance(1)
        after = backend.frame()
        reader.apply(after)
        assert reader.ts == wall_time_ns(after) == clock.return_value
        assert reader.action(
            JointTargets("dog", ("neck",), effort=(0.5,))
        ).apply_at_ns == wall_time_ns(after)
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

    # Kinematic acceleration is zero at rest and g in free fall.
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
    packet = SimActions.lcm_decode(seen.action(target).lcm_encode())
    assert packet.apply_at_ns == seen.ts
    assert [row.joint_id for row in packet.joint_commands] == [entity_id("dog/neck")]
    backend.apply_action(packet.joint_commands, packet.cbor_commands)
    assert backend.data.ctrl[backend.model.actuator("dog/neck").id] == 0.5


def _with_a_driven_neck(usd: str, kp: float, kd: float, target: float) -> str:
    """The toy's neck as a driven joint, in standard USD alone (the toy ships as a torque motor)."""
    pxr = load_pxr()

    layer = pxr.Sdf.Layer.CreateAnonymous(".usda")
    assert layer.ImportFromString(usd)
    stage = pxr.Usd.Stage.Open(layer)
    joint = next(
        p for p in stage.Traverse() if p.IsA(pxr.UsdPhysics.Joint) and p.GetName() == "neck"
    )
    drive = pxr.UsdPhysics.DriveAPI.Apply(joint, "angular")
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


def test_contact_sampling_preserves_trajectory_and_measures_current_capture(world, robot_model):
    with (
        contextlib.closing(MujocoBackend(world, [SimulatedRobot("dog", robot_model)])) as baseline,
        contextlib.closing(
            MujocoBackend(world, [SimulatedRobot("dog", robot_model, contact_rate_hz=50)])
        ) as observed,
    ):
        baseline.wall_origin_ns = observed.wall_origin_ns = 1_000_000_000
        mirror = DeviceState()
        stamps = set()
        contact_samples = []
        for _ in range(500):
            # Exercise the actual mj_step -> frame order, without advance()'s
            # extra forward pass hiding changes to the integration state.
            mujoco.mj_step(baseline.model, baseline.data)
            mujoco.mj_step(observed.model, observed.data)
            baseline.frame()
            state = observed.frame()
            assert wall_time_ns(state) == 1_000_000_000 + round(observed.data.time * 1e9)
            mirror.apply(state)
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
        assert all(prop.key != CONTACT_STATE for prop in baseline.snapshot().cbor_observations)
        # A new sample must explicitly clear contacts after lifting the robot.
        observed.data.qpos[2] += 10
        observed.advance(10)
        mirror.apply(observed.frame())
        airborne = ContactSnapshot.model_validate(mirror.entity("dog").cbor[CONTACT_STATE])
        assert airborne.contacts == ()
        assert airborne.ts > sample.ts


def test_place_refreshes_cached_contacts_without_advancing_the_clock() -> None:
    with contextlib.closing(MujocoBackend(_scene(), object_contact_rates={"crate": 25})) as plant:
        plant.wall_origin_ns = 0
        before = plant.snapshot()
        plant.place("scene/Geometry/crate", (1, 0, 2, 0, 0, 0, 1))
        after = plant.snapshot()
        assert wall_time_ns(after) == wall_time_ns(before)
        mirror = DeviceState()
        mirror.apply(after)
        crate = mirror.entity("crate")
        assert crate is not None
        assert ContactSnapshot.model_validate(crate.cbor[CONTACT_STATE]).pose[:3] == (1, 0, 2)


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
        assert contacts == [entity_id("scene/dog/toy/Geometry/base")]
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
