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

"""G1 apartment and surveyed-room compositions owned by the isolated eval lifecycle."""

from collections.abc import Mapping
from contextlib import ExitStack
from dataclasses import dataclass
import hashlib
from pathlib import Path
from typing import Any, Literal

import mujoco
import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict, Field
from scipy.spatial.transform import Rotation

from dimos.control.calibration.dynamics import DynamicsCalibration
from dimos.control.contract.keys import Interface
from dimos.control.contract.limits import limits as command_limits
from dimos.core.coordination.blueprints import BlueprintAtom
from dimos.hardware.end_effectors.unitree.dex1.base import Dex1Config
from dimos.hardware.hardware_module import HardwareModule
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.assets.model import RobotModel, UsdModel
from dimos.robot.unitree.g1.blueprints.basic.unitree_g1_sonic_wbc import (
    _robot,
    unitree_g1_sonic_wbc,
)
from dimos.robot.unitree.g1.body_sim import G1BodySim
from dimos.robot.unitree.g1.config import G1_JOINT_MODEL, G1_JOINT_NAMES
from dimos.robot.unitree.g1.motion_reference import JOINT_NAMES, KEYPOINT_NAMES
from dimos.robot.unitree.g1.plant import model15_usd
from dimos.robot.unitree.g1.whole_body_coordinator import G1MotorCoordinator
from dimos.robot.unitree.g1.workspace import WorkspaceMounts
from dimos.robot.unitree.sim_assets import g1_usd
from dimos.sim2.description import compose_usds
from dimos.sim2.devices import SimulatedRobotSpec, meeting
from dimos.sim2.module import SimModule
from dimos.sim2.mujoco.names import resolve
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.projection import JointTargets
from dimos.sim2.scene import SimSceneConfig
from dimos.simulation.scene_assets.fiducial import PrintedTag
from dimos.simulation.scenes.kitchen_living.room import (
    KitchenLiving,
    ToteScale,
)
from dimos.simulation.scenes.procedural import Box
from dimos.simulation.scenes.surveyed_room import SurveyedRoom

DEX1_PADS = tuple(
    f"main/{side}_hand/finger_{finger}" for side in ("left", "right") for finger in (1, 2)
)


def arm_contacts(model: mujoco.MjModel, data: mujoco.MjData) -> list[dict[str, Any]]:
    """Current solved contacts involving an arm, including torso and fixtures."""
    result = []
    for index, contact in enumerate(data.contact):
        bodies = [model.body(int(body)).name for body in model.geom_bodyid[contact.geom]]
        if not any(
            name.startswith("main/")
            and any(part in name for part in ("shoulder", "elbow", "wrist", "hand/"))
            for name in bodies
        ):
            continue
        wrench = np.zeros(6)
        mujoco.mj_contactForce(model, data, index, wrench)
        result.append(
            {
                "bodies": bodies,
                "distance": float(contact.dist),
                "normal_force_n": float(wrench[0]),
                "position": contact.pos.tolist(),
            }
        )
    return result


def _robot_body_ids(model: mujoco.MjModel) -> set[int]:
    """Use ancestry: attached sensors need not share the robot's name prefix."""
    root = model.body("main/pelvis").id
    bodies = {root}
    for body in range(root + 1, model.nbody):
        if int(model.body_parentid[body]) in bodies:
            bodies.add(body)
    return bodies


def _arm_environment_pairs(model: mujoco.MjModel) -> list[tuple[int, int]]:
    robot = _robot_body_ids(model)
    arms: set[int] = set()
    for body in sorted(robot):
        if int(model.body_parentid[body]) in arms or any(
            part in model.body(body).name for part in ("shoulder", "elbow", "wrist", "hand/")
        ):
            arms.add(body)
    arm_geoms = [g for g in range(model.ngeom) if int(model.geom_bodyid[g]) in arms]
    world_geoms = [g for g in range(model.ngeom) if int(model.geom_bodyid[g]) not in robot]
    excluded = {(int(s) >> 16, int(s) & 65535) for s in model.exclude_signature}
    explicit = {
        tuple(sorted((int(a), int(b))))
        for a, b in zip(model.pair_geom1, model.pair_geom2, strict=True)
    }
    pairs = []
    for arm in arm_geoms:
        for world in world_geoms:
            bodies = tuple(sorted((int(model.geom_bodyid[arm]), int(model.geom_bodyid[world]))))
            compatible = (model.geom_contype[arm] & model.geom_conaffinity[world]) or (
                model.geom_contype[world] & model.geom_conaffinity[arm]
            )
            if tuple(sorted((arm, world))) in explicit or (compatible and bodies not in excluded):
                pairs.append((arm, world))
    if not pairs:
        raise ValueError("No declared arm/environment collision pairs in this G1 plant")
    return pairs


def swept_arm_clearance(
    model: mujoco.MjModel,
    qpos: NDArray[np.float64],
    shift: NDArray[np.float64],
    *,
    clearance: float,
    spacing: float = 0.002,
) -> dict[str, Any]:
    """Screen rigid transport of a stowed upper body against the environment.

    All robot joints stay fixed while its free root translates in world metres.
    Subtract half the sample spacing from minimum signed geom separation to bound
    the unsampled intervals. Endpoints alone cannot certify a clear path. This
    does not validate self-collision, gait, balance or policy tracking errors.
    Callers choose a clearance reserve and must still enforce physical contacts.
    The model and input configuration are not modified.
    """
    if (
        qpos.shape != (model.nq,)
        or shift.shape != (3,)
        or not np.isfinite(qpos).all()
        or not np.isfinite(shift).all()
        or not np.isfinite([clearance, spacing]).all()
        or min(clearance, spacing) <= 0
    ):
        raise ValueError("Sweep requires finite configuration/translation and positive distances")
    root = model.body("main/pelvis").id
    joint = model.body_jntadr[root]
    if joint < 0 or model.jnt_type[joint] != mujoco.mjtJoint.mjJNT_FREE:
        raise ValueError("Arm sweep requires a free G1 pelvis root")
    address = model.jnt_qposadr[joint]
    pairs = _arm_environment_pairs(model)
    distance = float(np.linalg.norm(shift))
    intervals = max(1, int(np.ceil(distance / spacing)))
    actual_spacing = distance / intervals
    detection = max(0.1, clearance + actual_spacing)
    data = mujoco.MjData(model)
    samples: list[dict[str, Any]] = []
    for fraction in np.linspace(0, 1, intervals + 1):
        data.qpos[:] = qpos
        data.qpos[address : address + 3] += fraction * shift
        mujoco.mj_kinematics(model, data)
        separation, arm, world = min(
            # Available at runtime, but absent from the installed MuJoCo stubs.
            (float(mujoco.mj_geomDistance(model, data, a, b, detection, None)), a, b)  # type: ignore[attr-defined]
            for a, b in pairs
        )
        samples.append(
            {
                "distance_along_path_m": float(fraction * distance),
                "clearance_m": separation,
                "pair": [model.body(int(model.geom_bodyid[g])).name for g in (arm, world)],
            }
        )
    minimum = min(samples, key=lambda row: row["clearance_m"])
    lower_bound = minimum["clearance_m"] - actual_spacing / 2
    return {
        "scope": "rigid upper-body translation only; not self-collision, gait or tracking acceptance",
        "translation_m": shift.tolist(),
        "sample_spacing_m": actual_spacing,
        "conservative_continuous_clearance_m": lower_bound,
        "required_clearance_m": clearance,
        "passed": lower_bound >= clearance,
        "minimum": minimum,
        "first_clearance_violation": next(
            (row for row in samples if row["clearance_m"] < clearance), None
        ),
        "first_penetration": next((row for row in samples if row["clearance_m"] < 0), None),
        "rows": samples,
    }


def sweep_drift_bound(
    model: mujoco.MjModel,
    before: NDArray[np.float64],
    after: NDArray[np.float64],
    old_shift: NDArray[np.float64],
    new_shift: NDArray[np.float64],
) -> float:
    """Bound the loss of sweep clearance while an asynchronous check runs.

    Account for both robot and environment motion, rotation of every collision
    geom about its bounding radius, and a changed planned translation. Subtract
    this bound from the earlier clearance before accepting the current state.
    """
    if (
        before.shape != (model.nq,)
        or after.shape != (model.nq,)
        or old_shift.shape != (3,)
        or new_shift.shape != (3,)
        or not all(np.isfinite(a).all() for a in (before, after, old_shift, new_shift))
    ):
        raise ValueError("Sweep drift requires finite matching configurations and translations")
    first, last = mujoco.MjData(model), mujoco.MjData(model)
    first.qpos[:] = before
    last.qpos[:] = after
    mujoco.mj_kinematics(model, first)
    mujoco.mj_kinematics(model, last)
    cosine = np.clip((np.sum(first.geom_xmat * last.geom_xmat, axis=1) - 1) / 2, -1, 1)
    displacement = np.linalg.norm(first.geom_xpos - last.geom_xpos, axis=1) + (
        2 * model.geom_rbound * np.sqrt((1 - cosine) / 2)
    )
    pairs = _arm_environment_pairs(model)
    arm = max(displacement[a] for a, _ in pairs)
    world = max(displacement[b] for _, b in pairs)
    return float(arm + world + np.linalg.norm(new_shift - old_shift))


def hold_grippers(
    model: mujoco.MjModel, data: mujoco.MjData, opening: float
) -> tuple[JointTargets, ...]:
    """Constant-opening physics fixture using declared Dex calibration/gains.

    Initializes the fingers at the held target. This does not test the driver's
    open/close motion or operator buttons; those need separate acceptance.
    """
    if not np.isfinite(opening) or not 0 <= opening <= 1:
        raise ValueError("Gripper fixture opening must be finite and in [0, 1]")
    commands = []
    for side in ("left", "right"):
        config = Dex1Config(side=side)
        calibration = config.calibration
        position = calibration.finger_position(calibration.opening_position(opening))
        namespace = f"main/{side}_hand"
        joints = ("finger_1_joint", "finger_2_joint")
        for joint in joints:
            data.qpos[model.jnt_qposadr[model.joint(f"{namespace}/{joint}").id]] = position
        scale = 2 * calibration.meters_per_radian**2
        commands.append(
            JointTargets(
                namespace,
                joints,
                position=(position,) * 2,
                velocity=(0.0, 0.0),
                effort=(0.0, 0.0),
                kp=(config.kp / scale,) * 2,
                kd=(config.kd / scale,) * 2,
            )
        )
    return tuple(commands)


class FeedbackNoise(BaseModel):
    """Reproducible deviations on virtual hardware feedback, before either consumer sees it."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    seed: int = Field(ge=0)
    position_rad: float = Field(ge=0, le=0.1)
    velocity_rad_s: float = Field(ge=0, le=1)
    orientation_rad: float = Field(ge=0, le=0.05)
    gyro_rad_s: float = Field(ge=0, le=1)
    gyro_bias_rad_s: tuple[float, float, float] = (0, 0, 0)
    heading_offset_rad: float = 0.0
    effort_nm: float = Field(default=0.0, ge=0, le=1)

    def instrument(self, joints: JointState, sample: int) -> JointState:
        """Independent high-rate encoder and torque noise for timing identification."""
        rng = np.random.default_rng([self.seed, sample, 1])
        n = len(joints.name)
        return JointState(
            name=list(joints.name),
            ts=joints.ts,
            frame_id=joints.frame_id,
            position=(np.asarray(joints.position) + rng.normal(0, self.position_rad, n)).tolist(),
            velocity=(np.asarray(joints.velocity) + rng.normal(0, self.velocity_rad_s, n)).tolist(),
            effort=(np.asarray(joints.effort) + rng.normal(0, self.effort_nm, n)).tolist(),
        )

    def apply(self, joints: JointState, imu: Imu, tick: int) -> tuple[JointState, Imu]:
        rng = np.random.default_rng([self.seed, tick])
        orientation = (
            Rotation.from_euler("z", self.heading_offset_rad)
            * Rotation.from_quat(tuple(imu.orientation))
            * Rotation.from_rotvec(rng.normal(0, self.orientation_rad, 3))
        )
        return (
            JointState(
                name=list(joints.name),
                ts=joints.ts,
                frame_id=joints.frame_id,
                position=(
                    np.array(joints.position) + rng.normal(0, self.position_rad, len(joints.name))
                ).tolist(),
                velocity=(
                    np.array(joints.velocity) + rng.normal(0, self.velocity_rad_s, len(joints.name))
                ).tolist(),
                effort=list(joints.effort),
            ),
            Imu(
                ts=imu.ts,
                frame_id=imu.frame_id,
                orientation=Quaternion(*orientation.as_quat()),
                angular_velocity=Vector3(
                    *(
                        np.asarray(tuple(imu.angular_velocity))
                        + self.gyro_bias_rad_s
                        + rng.normal(0, self.gyro_rad_s, 3)
                    )
                ),
                linear_acceleration=imu.linear_acceleration,
            ),
        )


@dataclass(frozen=True)
class G1Plant:
    backend: MujocoBackend
    joint_q: NDArray[np.int32]
    joint_v: NDArray[np.int32]
    body_ids: tuple[int, ...]
    scene_sha256: str
    velocity_bounds: NDArray[np.float64]
    body: G1BodySim
    scene: KitchenLiving
    control: BlueprintAtom


def apartment_plant(
    resources: ExitStack,
    *,
    contact_rate_hz: float = 0.0,
    policy: Literal["holosoma_local", "holosoma_global_mocap", "humanoid_gpt"] = "holosoma_local",
    tote_scale: ToteScale | None = None,
    table_fixture: Path | None = None,
    static_boxes: tuple[Box, ...] = (),
    workspace: bool = False,
    mounts: WorkspaceMounts | None = None,
    locomotion: Literal["procedural", "sonic"] = "procedural",
    main_spawn: Literal["tin_approach", "tote_approach"] = "tin_approach",
) -> G1Plant:
    """Compose declared hardware, including Dex/camera masses, without workers.

    Register each resource immediately, so the environment can also close a
    partial construction. This is physics-only; it does not render cameras or
    provide operator, transport, or real-time acceptance.
    """
    choices = {"backend": "mujoco", "policy": policy, "scene": "kitchen_living"}
    if policy == "holosoma_global_mocap":
        choices["localization"] = "workspace" if workspace else "truth"
        choices["locomotion"] = locomotion
    blueprint = unitree_g1_sonic_wbc.solidify(choices=choices)
    parts = []
    for atom in blueprint.blueprints:
        if issubclass(atom.module, HardwareModule):
            overrides: dict[str, Any] = (
                {"contact_rate_hz": contact_rate_hz} if issubclass(atom.module, G1BodySim) else {}
            )
            if issubclass(atom.module, KitchenLiving):
                if tote_scale is not None:
                    overrides["tote_scale"] = tote_scale
                if mounts:
                    overrides["load_markers"] = tuple(
                        PrintedTag(**tag.model_dump(), size_m=mounts.tag_size_m)
                        for tag in mounts.load
                    )
                if table_fixture is not None:
                    overrides.update(
                        main_spawn="tote_approach",
                        table_fixture=table_fixture,
                        static_boxes=static_boxes,
                    )
                elif policy == "holosoma_global_mocap":
                    overrides["main_spawn"] = main_spawn
            if mounts and issubclass(atom.module, G1BodySim):
                overrides["torso_marker"] = PrintedTag(
                    **mounts.torso.model_dump(), size_m=mounts.tag_size_m
                )
            part = atom.module(**{**atom.kwargs, **overrides})
            resources.callback(part.stop)
            parts.append(part)
    world = compose_usds([(part.local_usd(), part.attached_to()) for part in parts])
    simulated = [part.simulated_robot() for part in meeting(SimulatedRobotSpec, parts)]
    simulation = next(atom for atom in blueprint.blueprints if issubclass(atom.module, SimModule))
    # The independent grader retains the simulator taps even when the
    # production blueprint has no scene contact or object pose publishers.
    rates = {"t*": 50.0} if workspace else simulation.kwargs.get("object_contact_rates")
    backend = (
        MujocoBackend(world, simulated, object_contact_rates=rates)
        if rates
        else MujocoBackend(world, simulated)
    )
    resources.callback(backend.close)
    model = backend.model
    body_names = [model.body(i).name for i in range(model.nbody)]
    body_ids = tuple(model.body(resolve(body_names, f"main/{name}")).id for name in KEYPOINT_NAMES)
    joints = [model.joint(f"main/{name}").id for name in JOINT_NAMES]
    coordinator = next(
        atom for atom in blueprint.blueprints if issubclass(atom.module, G1MotorCoordinator)
    )
    velocity_bounds = velocity_command_bounds(coordinator)
    return G1Plant(
        backend,
        model.jnt_qposadr[joints],
        model.jnt_dofadr[joints],
        body_ids,
        hashlib.sha256(world.usd.encode()).hexdigest(),
        velocity_bounds,
        body=next(part for part in parts if isinstance(part, G1BodySim)),
        scene=next(part for part in parts if isinstance(part, KitchenLiving)),
        control=coordinator,
    )


def velocity_command_bounds(coordinator: BlueprintAtom) -> NDArray[np.float64]:
    """Read the actual coordinator's G1 velocity contract in motor order."""
    declaration = next(
        config for config in coordinator.kwargs["connections"] if config.source == "g1"
    )
    contract = command_limits(declaration)
    velocities = [contract[f"{name}/{Interface.VELOCITY}"] for name in G1_JOINT_NAMES]
    if any(bound.lo is None or bound.hi is None for bound in velocities):
        raise ValueError("G1 evaluation requires declared velocity command limits")
    return np.array([[bound.lo, bound.hi] for bound in velocities], dtype=np.float64)


@dataclass(frozen=True)
class SurveyedPlant:
    world: UsdModel
    parts: tuple[HardwareModule, ...]
    backend: MujocoBackend
    control: BlueprintAtom


def simulated_joint_model(plant: Literal["standard", "model15"] = "standard") -> RobotModel:
    """Declare the travel shared by the low-level URDF and the simulated G1.

    The wrist limits in the USD were rounded before conversion to degrees.
    Use the installed asset in fresh runs and raw-sensor replay alike. PD
    conversion then carries excess position demand as feedforward effort.
    """
    body_model = g1_usd()
    if plant == "model15":
        body_model = model15_usd(body_model)
    usd = {joint.name: joint for joint in body_model.joints}
    urdf = {joint.name: joint for joint in G1_JOINT_MODEL.load().joints}
    model = G1_JOINT_MODEL
    for name, joint in zip(G1_JOINT_NAMES, JOINT_NAMES, strict=True):
        motor, body = urdf[name], usd[joint]
        assert motor.lower is not None and motor.upper is not None
        assert body.lower is not None and body.upper is not None
        model = model.with_joint_position_limits(
            name, lower=max(motor.lower, body.lower), upper=min(motor.upper, body.upper)
        )
    return model


def surveyed_assembly(
    *, plant: Literal["standard", "model15"] = "standard"
) -> tuple[tuple[BlueprintAtom, ...], BlueprintAtom]:
    """Resolve the installed G1 model and controller, without starting either."""
    blueprint = _robot(simulation=True, policy="sonic", scene=SurveyedRoom).solidify()
    coordinator = next(
        atom for atom in blueprint.blueprints if issubclass(atom.module, G1MotorCoordinator)
    )
    declaration = next(c for c in coordinator.kwargs["connections"] if c.source == "g1")
    declaration.model = simulated_joint_model(plant)
    return tuple(blueprint.blueprints), coordinator


def surveyed_plant(
    resources: ExitStack,
    config: SimSceneConfig,
    *,
    plant: Literal["standard", "model15"] = "standard",
    calibration: Mapping[str, DynamicsCalibration] | None = None,
) -> SurveyedPlant:
    """Compose the reviewed room and all attachments, without starting any controller."""
    atoms, coordinator = surveyed_assembly(plant=plant)
    parts: list[HardwareModule] = []
    for atom in atoms:
        if issubclass(atom.module, HardwareModule):
            options: dict[str, Any] = {}
            if atom.module is SurveyedRoom:
                options["usd"] = config.usd
            if issubclass(atom.module, G1BodySim):
                options["plant"] = plant
            part = atom.module(**{**atom.kwargs, **options})
            resources.callback(part.stop)
            parts.append(part)
    world = compose_usds([(part.local_usd(), part.attached_to()) for part in parts])
    robots = [part.simulated_robot() for part in meeting(SimulatedRobotSpec, parts)]
    backend = MujocoBackend(world, robots, calibration=calibration)
    resources.callback(backend.close)
    return SurveyedPlant(world, tuple(parts), backend, coordinator)


def check_surveyed_spawn(
    config: SimSceneConfig, start_xy_m: tuple[float, float], envelope_m: tuple[float, float, float]
) -> dict[str, Any]:
    """Compile the G1 and all attachments at the reviewed start, without starting a controller."""
    with ExitStack() as resources:
        plant = surveyed_plant(resources, config)
        backend, parts = plant.backend, plant.parts
        model, data = backend.model, backend.data
        mujoco.mj_forward(model, data)
        pelvis = data.xpos[model.body("main/pelvis").id]
        if not np.allclose(pelvis[:2], start_xy_m, rtol=0, atol=1e-5):
            raise ValueError("G1 pelvis is off the reviewed spawn")
        # Sim2 checks the body on its direct mount. Include nested tools and sensors too.
        bodies = _robot_body_ids(model)
        ids = np.flatnonzero(np.isin(model.geom_bodyid, list(bodies)))
        rotation = data.geom_xmat[ids].reshape(-1, 3, 3)
        delta = np.einsum("ijk,ik->ij", rotation, model.geom_aabb[ids, :3])
        reach = np.einsum("ijk,ik->ij", np.abs(rotation), model.geom_aabb[ids, 3:])
        centres = data.geom_xpos[ids] + delta - np.array([*start_xy_m, 0.0])
        low, high = (centres - reach).min(axis=0), (centres + reach).max(axis=0)
        bounds = np.array(envelope_m) / [2, 2, 1]
        if not (np.all(low >= [-bounds[0], -bounds[1], 0]) and np.all(high <= bounds)):
            raise ValueError(f"G1 with attachments exceeds the reviewed envelope: {low} to {high}")
        return {
            "parts": [type(p).__name__ for p in parts],
            "pelvis_m": pelvis.tolist(),
            "min_m": low.tolist(),
            "max_m": high.tolist(),
            "geometries": len(ids),
        }
