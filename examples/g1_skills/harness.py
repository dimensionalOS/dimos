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

"""Honest stepped Sim2 harness for modular 10 Hz continuous G1 skills.

Runs ``SkillPolicy`` -> ``SkillChunkExecutor`` -> ``BodyTarget`` -> ``SonicDex1Task``
with zero legacy packing overrides, clean nominal MuJoCo restoration across randomized
resets, exact solved contact auditing, and genuine FIFO sensor/actuator latency queues.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable, Iterator, Sequence
from contextlib import ExitStack, contextmanager
from dataclasses import dataclass, field, replace
import json
import os
from pathlib import Path
from typing import Any
from unittest.mock import patch

import mujoco
import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.control.tasks.g1_sonic_wbc_task.dex1 import SonicDex1Task
from dimos.evals.agents.lib.g1_coordinator import BodyFeedback, SteppedG1, body_command
from dimos.evals.environments.g1_packing import PackingConfig, _stage
from dimos.evals.environments.lib.g1_plant import DEX1_PADS, SurveyedPlant, surveyed_plant
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.robot.unitree.g1.body_reference import BodyState, BodyTarget
from dimos.robot.unitree.g1.body_sim import G1BodySim
from dimos.robot.unitree.g1.keypoint_kinematics import KeypointKinematics
from dimos.robot.unitree.g1.motion_reference import CONTROL_RATE, JOINT_NAMES, FloatArray
from dimos.robot.unitree.g1.skill_control import (
    ExecutorLimits,
    SkillAction,
    SkillChunkExecutor,
    SkillGoal,
    SkillPolicy,
    SkillProprioception,
    SkillSensorPacket,
    observe_proprioception,
)
from dimos.robot.unitree.g1.whole_body_coordinator import G1Dex1MotorCoordinator
from dimos.sim2.camera import SimCamera
from dimos.sim2.projection import wall_stamp
from dimos.sim2.scene import SimSceneConfig
from dimos.sim2.sensors.camera.module import SimCameraModule
from dimos.sim2.sensors.camera.renderers.mujoco import MujocoRenderer
from dimos.simulation.scenes.surveyed_room import reviewed_usd

PerturbationFn = Callable[[int, mujoco.MjModel, mujoco.MjData], None]


@dataclass(frozen=True)
class NominalPhysicsSnapshot:
    """Snapshot of mutable MuJoCo physics arrays taken once right after scene compile."""

    body_mass: NDArray[np.float64]
    body_inertia: NDArray[np.float64]
    actuator_forcerange: NDArray[np.float64]
    geom_friction: NDArray[np.float64]
    geom_priority: NDArray[np.int32]
    integrator: int
    cone: int
    impratio: float
    iterations: int

    @classmethod
    def capture(cls, model: mujoco.MjModel) -> NominalPhysicsSnapshot:
        return cls(
            body_mass=model.body_mass.copy(),
            body_inertia=model.body_inertia.copy(),
            actuator_forcerange=model.actuator_forcerange.copy(),
            geom_friction=model.geom_friction.copy(),
            geom_priority=model.geom_priority.copy(),
            integrator=int(model.opt.integrator),
            cone=int(model.opt.cone),
            impratio=float(model.opt.impratio),
            iterations=int(model.opt.iterations),
        )

    def restore(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        model.body_mass[:] = self.body_mass
        model.body_inertia[:] = self.body_inertia
        model.actuator_forcerange[:] = self.actuator_forcerange
        model.geom_friction[:] = self.geom_friction
        model.geom_priority[:] = self.geom_priority
        model.opt.integrator = self.integrator
        model.opt.cone = self.cone
        model.opt.impratio = self.impratio
        model.opt.iterations = self.iterations
        mujoco.mj_setConst(model, data)  # type: ignore[attr-defined]


@dataclass(frozen=True)
class BodyPoseSnapshot:
    """Rigid-body pose and velocity in both world and pelvis frames."""

    pos_world: FloatArray
    quat_wxyz_world: FloatArray
    pos_pelvis: FloatArray
    quat_wxyz_pelvis: FloatArray
    lin_vel_world: FloatArray
    tilt_deg: float


@dataclass(frozen=True)
class ContactSummary:
    """Peak solved normal contact forces (Newtons) over one 50 Hz control tick."""

    # Per bottle: ((left_f1, left_f2), (right_f1, right_f2))
    bottle_pad_forces: dict[str, tuple[tuple[float, float], tuple[float, float]]]
    bottle_source_force: dict[str, float]
    bottle_tote_floor_force: dict[str, float]
    bottle_other_robot_force: dict[str, float]
    tote_pad_forces: tuple[tuple[float, float], tuple[float, float]]
    tote_source_force: float
    tote_dest_force: float
    tote_other_robot_force: float
    robot_fixture_force: float
    left_foot_force: float
    right_foot_force: float


@dataclass(frozen=True)
class PrivilegedSnapshot:
    """Simulator ground-truth state available only to privileged teachers and graders."""

    tick: int
    sim_time: float
    pelvis_pos_world: FloatArray
    pelvis_quat_wxyz: FloatArray
    source_height_m: float
    dest_height_m: float
    tote: BodyPoseSnapshot
    bottles: dict[str, BodyPoseSnapshot]
    contacts: ContactSummary


@dataclass(frozen=True)
class SetDownStagingSpec:
    """Physics-settled Desk-11 standoff staging parameters for isolated ``SetDownTote`` trials."""

    standoff_xy_world: tuple[float, float]
    standoff_yaw_rad: float
    sixth_slot_local_xy: tuple[float, float]
    carry_x_m: float = 0.345
    carry_z_m: float = 0.225
    tote_yaw_jitter_rad: float = 0.0
    tote_z_offset_m: float = 0.096
    raise_start_tick: int = 35
    pin_start_tick: int = 100
    pin_engage_ticks: int = 24
    pin_release_tick: int = 136


@dataclass(frozen=True)
class ExtraDriftSpec:
    """Optional extra post-staging base & tote drift for live-parity GraspTote training/DAgger."""

    robot_dx_m: float = 0.0
    robot_dy_m: float = 0.0
    robot_dyaw_rad: float = 0.0
    tote_dx_m: float = 0.0
    tote_dy_m: float = 0.0
    tote_dyaw_rad: float = 0.0


def sample_live_drift(seed: int) -> ExtraDriftSpec:
    """Deterministically sample live-Spatial-Desktop-scale stance yaw/XY & tote nudge drift."""
    rng = np.random.default_rng([int(seed), 91_417])
    return ExtraDriftSpec(
        robot_dx_m=float(rng.uniform(-0.045, 0.035)),
        robot_dy_m=float(rng.uniform(-0.045, 0.045)),
        robot_dyaw_rad=float(rng.uniform(-0.11, 0.11)),
        tote_dx_m=float(rng.uniform(-0.045, 0.025)),
        tote_dy_m=float(rng.uniform(-0.040, 0.040)),
        tote_dyaw_rad=float(rng.uniform(-0.10, 0.10)),
    )


def _apply_extra_drift(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    config: PackingConfig,
    drift: ExtraDriftSpec,
) -> None:
    """Apply extra base & rigid tote+bottles XY/yaw perturbations safely inside Desk 10 bounds."""
    pel_bid = model.body("main/pelvis").id
    pel_j = int(model.body_jntadr[pel_bid])
    pel_adr = int(model.jnt_qposadr[pel_j])
    pel_pos = data.qpos[pel_adr : pel_adr + 3].copy()
    pel_rot = Rotation.from_quat(data.qpos[pel_adr + 3 : pel_adr + 7], scalar_first=True)
    new_pel_x = max(float(config.site.source.x[1]) + 0.245, float(pel_pos[0]) + drift.robot_dx_m)
    new_pel_y = float(np.clip(float(pel_pos[1]) + drift.robot_dy_m, 0.42, 0.62))
    new_pel_q = (Rotation.from_euler("z", drift.robot_dyaw_rad) * pel_rot).as_quat(
        scalar_first=True
    )
    data.qpos[pel_adr : pel_adr + 7] = [
        new_pel_x,
        new_pel_y,
        float(pel_pos[2]),
        float(new_pel_q[0]),
        float(new_pel_q[1]),
        float(new_pel_q[2]),
        float(new_pel_q[3]),
    ]

    tote_bid = model.body(config.bodies.tote).id
    tote_j = int(model.body_jntadr[tote_bid])
    tote_adr = int(model.jnt_qposadr[tote_j])
    t0_pos = data.qpos[tote_adr : tote_adr + 3].copy()
    t0_rot = Rotation.from_quat(data.qpos[tote_adr + 3 : tote_adr + 7], scalar_first=True)
    drot = Rotation.from_euler("z", drift.tote_dyaw_rad)
    t1_pos = np.array(
        [
            float(np.clip(float(t0_pos[0]) + drift.tote_dx_m, -0.75, -0.56)),
            float(np.clip(float(t0_pos[1]) + drift.tote_dy_m, 0.42, 0.62)),
            float(t0_pos[2]),
        ],
        dtype=np.float64,
    )
    t1_q = (drot * t0_rot).as_quat(scalar_first=True)
    data.qpos[tote_adr : tote_adr + 7] = [
        float(t1_pos[0]),
        float(t1_pos[1]),
        float(t1_pos[2]),
        float(t1_q[0]),
        float(t1_q[1]),
        float(t1_q[2]),
        float(t1_q[3]),
    ]
    for bname in (config.bodies.loose, *config.bodies.packed):
        bbid = model.body(bname).id
        bj = int(model.body_jntadr[bbid])
        badr = int(model.jnt_qposadr[bj])
        b0_pos = data.qpos[badr : badr + 3].copy()
        b0_rot = Rotation.from_quat(data.qpos[badr + 3 : badr + 7], scalar_first=True)
        b1_pos = t1_pos + drot.apply(b0_pos - t0_pos)
        b1_q = (drot * b0_rot).as_quat(scalar_first=True)
        data.qpos[badr : badr + 7] = [
            float(b1_pos[0]),
            float(b1_pos[1]),
            float(b1_pos[2]),
            float(b1_q[0]),
            float(b1_q[1]),
            float(b1_q[2]),
            float(b1_q[3]),
        ]
    data.qvel[:] = 0
    mujoco.mj_forward(model, data)


@dataclass(frozen=True)
class TickRecord:
    """One 50 Hz step of an episode for grading, diagnostics, and dataset export."""

    tick: int
    sim_time: float
    proprio: SkillProprioception
    privileged: PrivilegedSnapshot
    target: BodyTarget | None
    policy_active: bool


@dataclass(frozen=True)
class DecisionRecord:
    """One 10 Hz policy decision tuple with exact aligned delayed observations."""

    decision_idx: int
    tick: int
    sim_time: float
    proprio: SkillProprioception
    sensors: SkillSensorPacket
    action: SkillAction
    privileged: PrivilegedSnapshot | None = None
    render_frame: tuple[WorldState, float, int] | None = None


@dataclass(frozen=True)
class EpisodeResult:
    """Complete single-pass episode outcome and recorded trajectory."""

    goal: SkillGoal
    config: PackingConfig
    completed_by_policy: bool
    fault: str | None
    ticks: tuple[TickRecord, ...]
    decision_count: int
    elapsed_sim_s: float
    metadata: dict[str, Any] = field(default_factory=dict)
    decisions: tuple[DecisionRecord, ...] = ()


@dataclass(frozen=True)
class StageSpec:
    """One dynamically scheduled stage inside a continuous multi-skill episode."""

    goal: SkillGoal
    policy: SkillPolicy
    max_seconds: float
    hide_privileged: bool = False
    render_cameras: bool = True
    label: str = ""


StageProvider = Callable[
    [int, EpisodeResult | None, SkillProprioception],
    StageSpec | None,
]


def _policy_needs_render(
    policy: SkillPolicy, *, record_decisions: bool, deferred_render: bool
) -> bool:
    """Return True if cameras must be rendered live on this 10 Hz query tick."""
    if deferred_render:
        return False
    if record_decisions:
        return True
    will_infer_fn = getattr(policy, "will_infer", None)
    if callable(will_infer_fn):
        return bool(will_infer_fn())
    return True


class _DecisionRecorder:
    """Transparent SkillPolicy wrapper that records exact 10 Hz decision tuples."""

    def __init__(self, inner: SkillPolicy, *, keep_privileged: bool = False) -> None:
        self._inner = inner
        self._keep_privileged = keep_privileged
        self.records: list[DecisionRecord] = []
        self._rel_tick: int = 0
        self._rel_sim_time: float = 0.0
        self._live_priv: PrivilegedSnapshot | None = None
        self._render_frame: tuple[WorldState, float, int] | None = None

    def set_context(
        self,
        rel_tick: int,
        rel_sim_time: float,
        priv: PrivilegedSnapshot | None,
        *,
        render_frame: tuple[WorldState, float, int] | None = None,
    ) -> None:
        self._rel_tick = rel_tick
        self._rel_sim_time = rel_sim_time
        self._live_priv = priv
        self._render_frame = render_frame

    def reset(self, goal: SkillGoal, proprio: SkillProprioception) -> None:
        self.records.clear()
        self._inner.reset(goal, proprio)

    def will_infer(self) -> bool:
        fn = getattr(self._inner, "will_infer", None)
        return bool(fn()) if callable(fn) else True

    def act(
        self,
        proprio: SkillProprioception,
        *,
        sensors: SkillSensorPacket | None = None,
        privileged: Any = None,
    ) -> SkillAction | Sequence[SkillAction]:
        out = self._inner.act(proprio, sensors=sensors, privileged=privileged)
        action = out if isinstance(out, SkillAction) else out[0]
        self.records.append(
            DecisionRecord(
                decision_idx=len(self.records),
                tick=self._rel_tick,
                sim_time=self._rel_sim_time,
                proprio=proprio,
                sensors=sensors if sensors is not None else SkillSensorPacket(),
                action=action,
                privileged=self._live_priv if self._keep_privileged else None,
                render_frame=self._render_frame,
            )
        )
        return out


def _tilt_deg_from_wxyz(quat_wxyz: FloatArray) -> float:
    cos_tilt = 1.0 - 2.0 * (float(quat_wxyz[1]) ** 2 + float(quat_wxyz[2]) ** 2)
    return float(np.rad2deg(np.arccos(np.clip(cos_tilt, -1.0, 1.0))))


class _ContactAccumulator:
    """Fast O(ncon) per-substep contact force tracker across all bottles, tote, and pads."""

    def __init__(self, model: mujoco.MjModel, config: PackingConfig) -> None:
        self._model = model
        self._bottles = (config.bodies.loose, *config.bodies.packed)
        self._bottle_id_to_name = {model.body(name).id: name for name in self._bottles}
        self._tote_id = model.body(config.bodies.tote).id
        self._tote_bottom_geom = model.geom(config.bodies.bottom).id
        self._source_geom = model.geom(config.bodies.source).id
        self._dest_geom = model.geom(config.bodies.destination).id
        self._floor_geom = model.geom(config.bodies.floor).id

        pelvis_id = model.body("main/pelvis").id
        self._robot_bodies = set(
            int(b) for b in range(model.nbody) if int(model.body_rootid[b]) == pelvis_id
        )
        self._pad_body_to_idx = {model.body(name).id: idx for idx, name in enumerate(DEX1_PADS)}
        self._left_foot_id = model.body("main/left_ankle_roll_link").id
        self._right_foot_id = model.body("main/right_ankle_roll_link").id
        self._world_bodies = set(
            int(b) for b in range(model.nbody) if int(model.body_weldid[b]) == 0
        )
        self._wrench = np.zeros(6, dtype=np.float64)
        self.reset()

    def reset(self) -> None:
        self._bottle_pads: dict[str, list[float]] = {
            name: [0.0, 0.0, 0.0, 0.0] for name in self._bottles
        }
        self._bottle_source: dict[str, float] = {name: 0.0 for name in self._bottles}
        self._bottle_tote_floor: dict[str, float] = {name: 0.0 for name in self._bottles}
        self._bottle_other_robot: dict[str, float] = {name: 0.0 for name in self._bottles}
        self._tote_pads = [0.0, 0.0, 0.0, 0.0]
        self._tote_source = 0.0
        self._tote_dest = 0.0
        self._tote_other_robot = 0.0
        self._robot_fixture = 0.0
        self._left_foot = 0.0
        self._right_foot = 0.0

    def observe(self, _sim_time: float, data: mujoco.MjData) -> None:
        model = self._model
        # Accumulate peak per-substep normal force within one 50 Hz control tick.
        sub_bottle_pads: dict[str, list[float]] = {
            name: [0.0, 0.0, 0.0, 0.0] for name in self._bottles
        }
        sub_bottle_source: dict[str, float] = {name: 0.0 for name in self._bottles}
        sub_bottle_tote_floor: dict[str, float] = {name: 0.0 for name in self._bottles}
        sub_bottle_other_robot: dict[str, float] = {name: 0.0 for name in self._bottles}
        sub_tote_pads = [0.0, 0.0, 0.0, 0.0]
        sub_tote_source = 0.0
        sub_tote_dest = 0.0
        sub_tote_other_robot = 0.0
        sub_robot_fixture = 0.0
        sub_left_foot = 0.0
        sub_right_foot = 0.0

        geom_body = model.geom_bodyid
        wrench = self._wrench
        for idx in range(data.ncon):
            contact = data.contact[idx]
            g1, g2 = int(contact.geom[0]), int(contact.geom[1])
            b1, b2 = int(geom_body[g1]), int(geom_body[g2])
            mujoco.mj_contactForce(model, data, idx, wrench)
            fn = float(max(0.0, wrench[0]))
            if fn <= 0.0:
                continue

            # Feet / fixture contacts.
            if (b1 == self._left_foot_id and g2 == self._floor_geom) or (
                b2 == self._left_foot_id and g1 == self._floor_geom
            ):
                sub_left_foot += fn
                continue
            if (b1 == self._right_foot_id and g2 == self._floor_geom) or (
                b2 == self._right_foot_id and g1 == self._floor_geom
            ):
                sub_right_foot += fn
                continue
            if (b1 in self._robot_bodies and b2 in self._world_bodies) or (
                b2 in self._robot_bodies and b1 in self._world_bodies
            ):
                sub_robot_fixture += fn
                continue

            # Check bottle contacts.
            bottle_name = self._bottle_id_to_name.get(b1)
            other_body, other_geom = b2, g2
            if bottle_name is None:
                bottle_name = self._bottle_id_to_name.get(b2)
                other_body, other_geom = b1, g1
            if bottle_name is not None:
                if other_geom == self._source_geom:
                    sub_bottle_source[bottle_name] += fn
                elif other_geom == self._tote_bottom_geom:
                    sub_bottle_tote_floor[bottle_name] += fn
                elif other_body in self._pad_body_to_idx:
                    sub_bottle_pads[bottle_name][self._pad_body_to_idx[other_body]] += fn
                elif other_body in self._robot_bodies:
                    sub_bottle_other_robot[bottle_name] += fn
                continue

            # Check tote contacts.
            if b1 == self._tote_id or b2 == self._tote_id:
                other_b, other_g = (b2, g2) if b1 == self._tote_id else (b1, g1)
                if other_g == self._source_geom:
                    sub_tote_source += fn
                elif other_g == self._dest_geom:
                    sub_tote_dest += fn
                elif other_b in self._pad_body_to_idx:
                    sub_tote_pads[self._pad_body_to_idx[other_b]] += fn
                elif other_b in self._robot_bodies:
                    sub_tote_other_robot += fn

        for name in self._bottles:
            for k in range(4):
                if sub_bottle_pads[name][k] > self._bottle_pads[name][k]:
                    self._bottle_pads[name][k] = sub_bottle_pads[name][k]
            self._bottle_source[name] = max(self._bottle_source[name], sub_bottle_source[name])
            self._bottle_tote_floor[name] = max(
                self._bottle_tote_floor[name], sub_bottle_tote_floor[name]
            )
            self._bottle_other_robot[name] = max(
                self._bottle_other_robot[name], sub_bottle_other_robot[name]
            )
        for k in range(4):
            self._tote_pads[k] = max(self._tote_pads[k], sub_tote_pads[k])
        self._tote_source = max(self._tote_source, sub_tote_source)
        self._tote_dest = max(self._tote_dest, sub_tote_dest)
        self._tote_other_robot = max(self._tote_other_robot, sub_tote_other_robot)
        self._robot_fixture = max(self._robot_fixture, sub_robot_fixture)
        self._left_foot = max(self._left_foot, sub_left_foot)
        self._right_foot = max(self._right_foot, sub_right_foot)

    def snapshot(self) -> ContactSummary:
        return ContactSummary(
            bottle_pad_forces={
                name: ((vals[0], vals[1]), (vals[2], vals[3]))
                for name, vals in self._bottle_pads.items()
            },
            bottle_source_force=dict(self._bottle_source),
            bottle_tote_floor_force=dict(self._bottle_tote_floor),
            bottle_other_robot_force=dict(self._bottle_other_robot),
            tote_pad_forces=(
                (self._tote_pads[0], self._tote_pads[1]),
                (self._tote_pads[2], self._tote_pads[3]),
            ),
            tote_source_force=self._tote_source,
            tote_dest_force=self._tote_dest,
            tote_other_robot_force=self._tote_other_robot,
            robot_fixture_force=self._robot_fixture,
            left_foot_force=self._left_foot,
            right_foot_force=self._right_foot,
        )


def _resolve_portable_asset(raw_path: Any, reset_json: Path, env_var: str) -> str:
    """Resolve scene/survey paths cleanly across hosts (macOS laptop -> Linux GPU)."""
    override = os.environ.get(env_var)
    if override:
        return str(Path(override).expanduser())
    candidate = Path(str(raw_path))
    if candidate.exists():
        return str(candidate)
    # Fall back to sibling file (or sibling scene/ directory) next to reset_json.
    for fallback in (
        reset_json.parent / candidate.name,
        reset_json.parent / "scene" / candidate.name,
        reset_json.parent.parent / "scene" / candidate.name,
    ):
        if fallback.exists():
            return str(fallback)
    return str(candidate)


def load_reference_config(reset_json: Path) -> PackingConfig:
    """Load a ``PackingConfig`` from either a manifest JSON (with ``config``) or raw config JSON."""
    raw = json.loads(reset_json.read_text())
    payload = dict(raw["config"] if isinstance(raw, dict) and "config" in raw else raw)
    if "scene" in payload:
        payload["scene"] = _resolve_portable_asset(payload["scene"], reset_json, "G1_SCENE_USD")
    if "survey" in payload:
        payload["survey"] = _resolve_portable_asset(payload["survey"], reset_json, "G1_SURVEY_NPY")
    return PackingConfig.model_validate(payload)


class G1SkillHarness:
    """Reusable stepped Sim2 environment compiling the surveyed G1 scene once per worker."""

    def __init__(
        self,
        base_config: PackingConfig,
        *,
        render_cameras: bool = False,
    ) -> None:
        self._base_config = base_config
        self._render_cameras = render_cameras
        self._stack = ExitStack()
        self._kinematics = KeypointKinematics()

        room = reviewed_usd(base_config.scene, base_config.site.scene_sha256)
        self.plant: SurveyedPlant = surveyed_plant(
            self._stack,
            SimSceneConfig(usd=room),
            plant=base_config.plant,
            calibration=base_config.calibration,
        )
        self._nominal = NominalPhysicsSnapshot.capture(self.plant.backend.model)
        body = next(part for part in self.plant.parts if isinstance(part, G1BodySim))
        self._body_feedback = BodyFeedback(self._stack, body, self.plant.backend)

        self._renderer: MujocoRenderer | None = None
        self._head_camera_id: str | None = None
        self._head_intrinsics: tuple[float, float, float, float] | None = None
        self._wrist_camera_ids: dict[str, str] = {}
        self._sonic_session_cache: dict[tuple[str, str, bool, bool], Any] = {}
        if render_cameras:
            self._setup_cameras()

    def _setup_cameras(self) -> None:
        head = next(
            part
            for part in self.plant.parts
            if isinstance(part, SimCameraModule) and part.config.sensor.depth
        )
        head_cfg = head.camera_config(head.config.renderer_name)
        self._head_camera_id = head_cfg.frame_id
        self._head_intrinsics = (
            float(head_cfg.fx),
            float(head_cfg.fy),
            float(head_cfg.cx),
            float(head_cfg.cy),
        )
        wrist_cfgs = []
        for side in ("left", "right"):
            device = next(
                (
                    part
                    for part in self.plant.parts
                    if isinstance(part, SimCamera)
                    and part.config.attached_to == f"{side}_wrist_camera"
                ),
                None,
            )
            if device is not None:
                cfg = device.camera_config("g1_skills")
                wrist_cfgs.append(cfg)
                self._wrist_camera_ids[side] = cfg.frame_id
        self._renderer = MujocoRenderer()
        self._stack.callback(self._renderer.close)
        self._renderer.load(self.plant.world, (head_cfg, *wrist_cfgs))

    @contextmanager
    def _cached_sonic_sessions(self) -> Iterator[None]:
        """Reuse immutable frozen SONIC ONNX InferenceSessions across episodes in this worker."""
        from dimos.control.sonic import sonic_pipeline as _sonic_pipeline
        from dimos.control.sonic.sonic_onnx_runtime import create_sonic_session as _orig_create

        cache = self._sonic_session_cache

        force_cpu_sonic = os.environ.get("G1_SKILLS_SONIC_CPU", "").strip() == "1"

        def _cached_create(
            model_name: str,
            model_path: str | Path,
            *,
            allow_cpu_shape_ops: bool,
            session_options: Any | None = None,
            cpu_simulation: bool = False,
        ) -> Any:
            if force_cpu_sonic:
                cpu_simulation = True
            if session_options is not None:
                return _orig_create(
                    model_name,
                    model_path,
                    allow_cpu_shape_ops=allow_cpu_shape_ops,
                    session_options=session_options,
                    cpu_simulation=cpu_simulation,
                )
            key = (model_name, str(model_path), bool(allow_cpu_shape_ops), bool(cpu_simulation))
            sess = cache.get(key)
            if sess is None:
                sess = _orig_create(
                    model_name,
                    model_path,
                    allow_cpu_shape_ops=allow_cpu_shape_ops,
                    cpu_simulation=cpu_simulation,
                )
                cache[key] = sess
            return sess

        with patch.object(_sonic_pipeline, "create_sonic_session", _cached_create):
            yield

    def render_decisions(
        self, decisions: Sequence[DecisionRecord], config: PackingConfig
    ) -> tuple[DecisionRecord, ...]:
        """Render deferred ``WorldState`` frames into ``SkillSensorPacket``s for passing episodes."""
        if not self._render_cameras:
            return tuple(decisions)
        out: list[DecisionRecord] = []
        for rec in decisions:
            if rec.render_frame is not None:
                frame, stamp, img_tick = rec.render_frame
                sensors = self._render_sensors(frame, stamp, config, img_tick)
                out.append(replace(rec, sensors=sensors, render_frame=None))
            else:
                out.append(rec)
        return tuple(out)

    def close(self) -> None:
        self._sonic_session_cache.clear()
        self._stack.close()

    def __enter__(self) -> G1SkillHarness:
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def _capture_privileged(
        self,
        tick: int,
        config: PackingConfig,
        contacts: ContactSummary,
    ) -> PrivilegedSnapshot:
        model, data = self.plant.backend.model, self.plant.backend.data
        pelvis_id = model.body("main/pelvis").id
        pelvis_pos = data.xpos[pelvis_id].copy()
        pelvis_quat = data.xquat[pelvis_id].copy()
        pelvis_rot = Rotation.from_quat(pelvis_quat, scalar_first=True)
        pelvis_rot_inv = pelvis_rot.inv()

        def body_snap(name: str) -> BodyPoseSnapshot:
            bid = model.body(name).id
            pos_w = data.xpos[bid].copy()
            quat_w = data.xquat[bid].copy()
            pos_p = np.asarray(pelvis_rot_inv.apply(pos_w - pelvis_pos), dtype=np.float64)
            rot_p = pelvis_rot_inv * Rotation.from_quat(quat_w, scalar_first=True)
            quat_p = np.asarray(rot_p.as_quat(scalar_first=True), dtype=np.float64)
            j = int(model.body_jntadr[bid])
            if j >= 0 and model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE:
                dof = int(model.jnt_dofadr[j])
                lin_vel = data.qvel[dof : dof + 3].copy()
            else:
                lin_vel = np.zeros(3, dtype=np.float64)
            return BodyPoseSnapshot(
                pos_world=pos_w,
                quat_wxyz_world=quat_w,
                pos_pelvis=pos_p,
                quat_wxyz_pelvis=quat_p,
                lin_vel_world=lin_vel,
                tilt_deg=_tilt_deg_from_wxyz(quat_w),
            )

        bottles = {name: body_snap(name) for name in (config.bodies.loose, *config.bodies.packed)}
        return PrivilegedSnapshot(
            tick=tick,
            sim_time=float(data.time),
            pelvis_pos_world=pelvis_pos,
            pelvis_quat_wxyz=pelvis_quat,
            source_height_m=float(config.site.source.height),
            dest_height_m=float(config.site.destination.height),
            tote=body_snap(config.bodies.tote),
            bottles=bottles,
            contacts=contacts,
        )

    def _render_sensors(
        self,
        frame: WorldState,
        stamp: float,
        config: PackingConfig | None = None,
        tick: int = 0,
    ) -> SkillSensorPacket:
        if self._renderer is None or self._head_camera_id is None:
            return SkillSensorPacket()
        camera_ids = tuple(
            cid
            for cid in (
                self._head_camera_id,
                self._wrist_camera_ids.get("left"),
                self._wrist_camera_ids.get("right"),
            )
            if cid is not None
        )
        rendered = self._renderer.render(frame, camera_ids)
        head_rgb, head_depth = rendered[self._head_camera_id]
        head_depth_arr = np.asarray(head_depth, dtype=np.float32)
        if config is not None and (
            config.depth_sigma_m or config.lost_depth or config.depth_bias_m
        ):
            rng = np.random.default_rng([int(config.seed), int(tick), 7919])
            if config.depth_sigma_m or config.depth_bias_m:
                valid = head_depth_arr > 0.0
                noise = rng.normal(
                    config.depth_bias_m, config.depth_sigma_m, head_depth_arr.shape
                )
                head_depth_arr = np.where(
                    valid, np.maximum(0.0, head_depth_arr + noise), 0.0
                ).astype(np.float32)
            if config.lost_depth:
                head_depth_arr = np.where(
                    rng.random(head_depth_arr.shape) < config.lost_depth, 0.0, head_depth_arr
                ).astype(np.float32)
        left_id = self._wrist_camera_ids.get("left")
        right_id = self._wrist_camera_ids.get("right")
        left_rgb = rendered[left_id][0] if left_id is not None else None
        right_rgb = rendered[right_id][0] if right_id is not None else None
        return SkillSensorPacket(
            head_rgb=np.asarray(head_rgb, dtype=np.uint8),
            head_depth=head_depth_arr,
            head_ts=stamp,
            head_intrinsics=self._head_intrinsics,
            left_wrist_rgb=None if left_rgb is None else np.asarray(left_rgb, dtype=np.uint8),
            left_wrist_ts=stamp if left_rgb is not None else None,
            right_wrist_rgb=None if right_rgb is None else np.asarray(right_rgb, dtype=np.uint8),
            right_wrist_ts=stamp if right_rgb is not None else None,
        )

    def _step_set_down_staging(
        self,
        *,
        tick: int,
        stage_set_down: SetDownStagingSpec,
        config: PackingConfig,
        controller: G1Dex1MotorCoordinator,
        body_state_stage: BodyState,
        motors: dict[str, JointState],
        pelvis_pos: FloatArray,
        pelvis_quat: FloatArray,
        stage_executor: SkillChunkExecutor,
        stage_started: bool,
        staged_bottle_locals: list[tuple[str, NDArray[np.float64], NDArray[np.float64]]],
    ) -> bool:
        """Execute one 50 Hz tick of physics-settled Desk-11 standoff staging."""
        model, data = self.plant.backend.model, self.plant.backend.data
        stage_proprio = observe_proprioception(
            self._kinematics, body_state_stage, (motors.get("left"), motors.get("right"))
        )
        if not stage_started:
            stage_executor.start(
                f"stage-setdown-{config.seed}", body_state_stage, stage_proprio
            )
            stage_started = True
        raise_s = stage_set_down.raise_start_tick
        pin_s = stage_set_down.pin_start_tick
        pin_e = stage_set_down.pin_release_tick
        raise_frac = float(np.clip((tick - raise_s) / max(1, pin_s - raise_s - 12), 0.0, 1.0))
        close_frac = float(np.clip((tick - pin_s - 4) / max(1, pin_e - pin_s - 10), 0.0, 1.0))
        hs = 0.146 + close_frac * (0.135 - 0.146)
        op = 0.62 * (1.0 - close_frac)
        pel_rot_s = Rotation.from_quat(pelvis_quat, scalar_first=True)
        fwd_s = pel_rot_s.apply(np.array([1.0, 0.0, 0.0], dtype=np.float64))
        pel_yaw_s = float(np.arctan2(float(fwd_s[1]), float(fwd_s[0])))
        tilt_comp_s = pel_rot_s.inv() * Rotation.from_euler("z", pel_yaw_s)
        ready_grips = np.array(
            [[0.205, +0.238, -0.132], [0.205, -0.238, -0.132]], dtype=np.float64
        )
        ready_quats = np.array(
            [[0.9168, 0.0897, 0.3864, 0.0463], [0.9168, -0.0897, 0.3864, -0.0463]],
            dtype=np.float64,
        )
        carry_lvl = np.array(
            [
                [stage_set_down.carry_x_m, +hs, stage_set_down.carry_z_m],
                [stage_set_down.carry_x_m, -hs, stage_set_down.carry_z_m],
            ],
            dtype=np.float64,
        )
        carry_p = np.asarray(tilt_comp_s.apply(carry_lvl), dtype=np.float64)
        # Extend X forward together with Z so the wrist never crowds the chest and jams
        # against the +1.614 rad wrist_pitch stop; rotate to oblique 66 deg rim pitch once clear.
        grips_p = ready_grips + raise_frac * (carry_p - ready_grips)
        quat_frac = float(np.clip((raise_frac - 0.45) / 0.55, 0.0, 1.0))
        quats_p = np.zeros((2, 4), dtype=np.float64)
        lvl_rot = Rotation.from_euler("y", -3.0, degrees=True)
        for idx_s, sgn in enumerate((-1.0, 1.0)):
            base_r = Rotation.from_euler(
                "ZYX", [-sgn * 12.0, 66.0, sgn * 18.0], degrees=True
            )
            tgt_r = tilt_comp_s * lvl_rot * base_r
            src_r = Rotation.from_quat(ready_quats[idx_s], scalar_first=True)
            delta_rv = (tgt_r * src_r.inv()).as_rotvec()
            quats_p[idx_s] = (Rotation.from_rotvec(quat_frac * delta_rv) * src_r).as_quat(
                scalar_first=True
            )
        stage_act = SkillAction.from_grips(
            grips=grips_p,
            wrist_quat=quats_p,
            openings=(op, op),
            pitch=0.06,
            yaw=0.0,
            gravity=(tick >= pin_e),
            done=False,
        )

        class _StageHoldPolicy:
            def reset(self, _g: SkillGoal, _p: SkillProprioception) -> None:
                pass

            def act(
                self,
                _p: SkillProprioception,
                *,
                sensors: SkillSensorPacket | None = None,
                privileged: Any = None,
            ) -> SkillAction:
                _ = (sensors, privileged)
                return stage_act

        stg_target = stage_executor.step(body_state_stage, stage_proprio, _StageHoldPolicy())
        if stg_target is not None:
            controller.body_target.transport.publish(stg_target)

        if pin_s <= tick < pin_e:
            grip_mid_p = 0.5 * (stage_proprio.grips[0] + stage_proprio.grips[1])
            grip_mid_w = pelvis_pos + pel_rot_s.apply(grip_mid_p)
            t_rot_w = Rotation.from_euler(
                "z", pel_yaw_s - 0.5 * np.pi + stage_set_down.tote_yaw_jitter_rad
            )
            t_pos_w = grip_mid_w - np.array(
                [0.0, 0.0, stage_set_down.tote_z_offset_m], dtype=np.float64
            )
            t_q_w = t_rot_w.as_quat(scalar_first=True)
            t_bid = model.body(config.bodies.tote).id
            t_j = int(model.body_jntadr[t_bid])
            t_qadr = int(model.jnt_qposadr[t_j])
            t_vadr = int(model.jnt_dofadr[t_j])
            data.qpos[t_qadr : t_qadr + 7] = [*t_pos_w, *t_q_w]
            data.qvel[t_vadr : t_vadr + 6] = 0.0
            for bname, loc_p, loc_q in staged_bottle_locals:
                b_bid = model.body(bname).id
                b_j = int(model.body_jntadr[b_bid])
                b_qadr = int(model.jnt_qposadr[b_j])
                b_vadr = int(model.jnt_dofadr[b_j])
                b_pos_w = t_pos_w + t_rot_w.apply(loc_p)
                b_q_w = (t_rot_w * Rotation.from_quat(loc_q, scalar_first=True)).as_quat(
                    scalar_first=True
                )
                data.qpos[b_qadr : b_qadr + 7] = [*b_pos_w, *b_q_w]
                data.qvel[b_vadr : b_vadr + 6] = 0.0
            mujoco.mj_forward(model, data)
        return stage_started

    def run_episode(
        self,
        config: PackingConfig,
        goal: SkillGoal,
        policy: SkillPolicy,
        *,
        max_seconds: float = 12.0,
        settle_ticks: int = 75,
        post_done_hold_ticks: int = 15,
        executor_limits: ExecutorLimits | None = None,
        perturbation_fn: PerturbationFn | None = None,
        load_loose_into_tote_slot: tuple[float, float] | None = None,
        stage_set_down: SetDownStagingSpec | None = None,
        extra_drift: ExtraDriftSpec | None = None,
        record_decisions: bool = False,
        record_privileged: bool = False,
        hide_privileged: bool = False,
        deferred_render: bool = False,
    ) -> EpisodeResult:
        """Run one clean single-pass episode under ``config`` without test-time rewinding."""
        backend = self.plant.backend
        model, data = backend.model, backend.data

        # Always restore nominal MuJoCo parameters before _stage so randomization never compounds.
        self._nominal.restore(model, data)
        _stage(self.plant, config)
        effective_slot = (
            stage_set_down.sixth_slot_local_xy
            if stage_set_down is not None
            else load_loose_into_tote_slot
        )
        if effective_slot is not None:
            # Stage the 6th (loose) bottle cleanly into the empty 6th tote slot so Carry /
            # GraspTote / SetDownTote benchmarks start with a physically settled 6-bottle tote.
            tote_bid = model.body(config.bodies.tote).id
            tote_pos = data.xpos[tote_bid].copy()
            tote_rot = Rotation.from_quat(data.xquat[tote_bid], scalar_first=True)
            sx, sy = effective_slot
            base_geom = model.geom(config.bodies.bottom)
            floor_z = float(base_geom.pos[2] + base_geom.size[2])
            slot_world = tote_pos + tote_rot.apply(np.array([sx, sy, 0.0], dtype=np.float64))
            loose_bid = model.body(config.bodies.loose).id
            j = int(model.body_jntadr[loose_bid])
            adr = int(model.jnt_qposadr[j])
            q = Rotation.from_euler("z", config.bottle_yaw_rad).as_quat(scalar_first=True)
            data.qpos[adr : adr + 7] = [
                float(slot_world[0]),
                float(slot_world[1]),
                config.site.source.height + 0.001 + floor_z,
                float(q[0]),
                float(q[1]),
                float(q[2]),
                float(q[3]),
            ]
            data.qvel[:] = 0
            mujoco.mj_forward(model, data)

        if extra_drift is not None and stage_set_down is None:
            _apply_extra_drift(model, data, config, extra_drift)

        staged_bottle_locals: list[tuple[str, NDArray[np.float64], NDArray[np.float64]]] = []
        if stage_set_down is not None:
            tote_bid = model.body(config.bodies.tote).id
            t_pos0 = data.xpos[tote_bid].copy()
            t_rot0 = Rotation.from_quat(data.xquat[tote_bid], scalar_first=True)
            t_rot0_inv = t_rot0.inv()
            for bname in (config.bodies.loose, *config.bodies.packed):
                bbid = model.body(bname).id
                loc_p = np.asarray(t_rot0_inv.apply(data.xpos[bbid] - t_pos0), dtype=np.float64)
                loc_q = np.asarray(
                    (t_rot0_inv * Rotation.from_quat(data.xquat[bbid], scalar_first=True)).as_quat(
                        scalar_first=True
                    ),
                    dtype=np.float64,
                )
                staged_bottle_locals.append((bname, loc_p, loc_q))
            pel_bid = model.body("main/pelvis").id
            pel_j = int(model.body_jntadr[pel_bid])
            pel_adr = int(model.jnt_qposadr[pel_j])
            pel_q = Rotation.from_euler("z", stage_set_down.standoff_yaw_rad).as_quat(
                scalar_first=True
            )
            data.qpos[pel_adr : pel_adr + 7] = [
                float(stage_set_down.standoff_xy_world[0]),
                float(stage_set_down.standoff_xy_world[1]),
                0.793,
                float(pel_q[0]),
                float(pel_q[1]),
                float(pel_q[2]),
                float(pel_q[3]),
            ]
            data.qvel[:] = 0
            mujoco.mj_forward(model, data)
            settle_ticks = max(settle_ticks, 178)

        params = dict(self.plant.control.kwargs, feedback_clock=None, feedback_decimation=1)
        with ExitStack() as ep_stack:
            ep_stack.enter_context(self._cached_sonic_sessions())
            controller = G1Dex1MotorCoordinator(**params)
            io = SteppedG1(ep_stack, backend, controller)
            ep_stack.enter_context(patch("time.time", io.seconds))
            backend.wall_origin_ns = round(io.stamp * 1e9)

            task = controller.get_task(params["tasks"][0].name)
            if not isinstance(task, SonicDex1Task):
                raise TypeError("G1SkillHarness requires SonicDex1Task")

            # Place G1 into SONIC standing posture before settling.
            joints = [model.joint(f"main/{name}").id for name in JOINT_NAMES]
            data.qpos[model.jnt_qposadr[joints]] = task.default_q
            data.qvel[:] = 0
            mujoco.mj_forward(model, data)

            latest_body_state: list[BodyState] = []
            ep_stack.callback(controller.body_state.subscribe(latest_body_state.append))
            task.arm()

            contacts = _ContactAccumulator(model, config)
            executor = SkillChunkExecutor(limits=executor_limits or ExecutorLimits())
            stage_executor: SkillChunkExecutor | None = (
                SkillChunkExecutor(limits=executor_limits or ExecutorLimits())
                if stage_set_down is not None
                else None
            )
            stage_started_exec = False
            max_policy_ticks = round(max_seconds * CONTROL_RATE)
            total_ticks = settle_ticks + max_policy_ticks

            # Honest FIFO latency queues (delay measured in 50 Hz ticks).
            # ``image_queue`` stores lightweight ``WorldState`` snapshots so cameras are
            # rendered lazily only on 10 Hz policy query ticks with 100% bit-identical delay.
            pose_delay = int(config.pose_delay_ticks)
            jaw_delay = int(config.jaw_delay_ticks)
            image_delay = max(int(config.image_delay_ticks), pose_delay)
            pose_queue: deque[tuple[BodyState, PrivilegedSnapshot]] = deque()
            jaw_queue: deque[tuple[JointState | None, JointState | None]] = deque()
            image_queue: deque[tuple[WorldState, float, int]] = deque()

            recorder = (
                _DecisionRecorder(policy, keep_privileged=record_privileged)
                if record_decisions
                else None
            )
            active_policy: SkillPolicy = recorder if recorder is not None else policy

            records: list[TickRecord] = []
            started = False
            completed_by_policy = False
            post_done_remaining: int | None = None
            fault: str | None = None
            sim_start_t = 0.0

            for tick in range(total_ticks):
                frame = backend.frame()
                stamp = wall_stamp(frame)
                if stamp is None:
                    fault = "missing sensor timestamp"
                    break
                io.stamp = stamp

                if perturbation_fn is not None and started:
                    perturbation_fn(tick - settle_ticks, model, data)

                # Publish live sensors to SONIC coordinator.
                low_joints, low_imu = self._body_feedback.read(frame, stamp)
                pelvis_id = model.body("main/pelvis").id
                pelvis_pos = data.xpos[pelvis_id].copy()
                pelvis_quat = data.xquat[pelvis_id].copy()
                odom = Odometry(
                    ts=stamp,
                    frame_id="workspace",
                    child_frame_id="main/base_link",
                    pose=Pose(
                        position=Vector3(
                            float(pelvis_pos[0]), float(pelvis_pos[1]), float(pelvis_pos[2])
                        ),
                        orientation=Quaternion(
                            float(pelvis_quat[1]),
                            float(pelvis_quat[2]),
                            float(pelvis_quat[3]),
                            float(pelvis_quat[0]),
                        ),
                    ),
                )
                io.publish_sensors(low_joints, low_imu, odom)
                motors = io.hands(frame, measured=True)

                if stage_set_down is None and tick < settle_ticks // 2:
                    for port in (
                        io.coordinator.left_gripper_command,
                        io.coordinator.right_gripper_command,
                    ):
                        port.transport.publish(Float32(data=1.0))

                if stage_set_down is not None and stage_set_down.raise_start_tick <= tick < settle_ticks:
                    body_state_stage = latest_body_state[-1] if latest_body_state else None
                    if (
                        body_state_stage is not None
                        and body_state_stage.blocking_reason is None
                        and stage_executor is not None
                    ):
                        stage_started_exec = self._step_set_down_staging(
                            tick=tick,
                            stage_set_down=stage_set_down,
                            config=config,
                            controller=controller,
                            body_state_stage=body_state_stage,
                            motors=motors,
                            pelvis_pos=pelvis_pos,
                            pelvis_quat=pelvis_quat,
                            stage_executor=stage_executor,
                            stage_started=stage_started_exec,
                            staged_bottle_locals=staged_bottle_locals,
                        )

                live_priv = self._capture_privileged(tick, config, contacts.snapshot())
                live_hands = (motors.get("left"), motors.get("right"))

                # Query policy on settled body_state and queue BodyTarget before io.tick().
                issued_target: BodyTarget | None = None
                body_state_now = latest_body_state[-1] if latest_body_state else None
                if body_state_now is not None:
                    pose_queue.append((body_state_now, live_priv))
                    jaw_queue.append(live_hands)
                    image_queue.append((frame, stamp, tick))

                    delayed_state, delayed_priv = (
                        pose_queue.popleft() if len(pose_queue) > pose_delay else pose_queue[0]
                    )
                    delayed_hands = (
                        jaw_queue.popleft() if len(jaw_queue) > jaw_delay else jaw_queue[0]
                    )
                    delayed_frame, delayed_img_stamp, delayed_img_tick = (
                        image_queue.popleft() if len(image_queue) > image_delay else image_queue[0]
                    )
                    delayed_proprio = observe_proprioception(
                        self._kinematics, delayed_state, delayed_hands
                    )

                    if not started and tick >= settle_ticks and body_state_now.blocking_reason is None:
                        active_policy.reset(goal, delayed_proprio)
                        executor.start(f"skill-{goal.verb}-{config.seed}", body_state_now, delayed_proprio)
                        started = True
                        sim_start_t = float(data.time)

                    if started and executor.active:
                        will_query = executor.needs_policy_query(body_state_now)
                        use_deferred = bool(deferred_render and record_decisions)
                        need_render = (
                            self._render_cameras
                            and will_query
                            and _policy_needs_render(
                                policy,
                                record_decisions=record_decisions,
                                deferred_render=use_deferred,
                            )
                        )
                        delayed_sensors = (
                            self._render_sensors(
                                delayed_frame, delayed_img_stamp, config, delayed_img_tick
                            )
                            if need_render
                            else SkillSensorPacket()
                        )
                        if recorder is not None and will_query:
                            recorder.set_context(
                                tick - settle_ticks,
                                float(data.time) - sim_start_t,
                                delayed_priv,
                                render_frame=(
                                    (delayed_frame, delayed_img_stamp, delayed_img_tick)
                                    if (self._render_cameras and use_deferred)
                                    else None
                                ),
                            )
                        issued_target = executor.step(
                            body_state_now,
                            delayed_proprio,
                            active_policy,
                            sensors=delayed_sensors,
                            privileged=None if hide_privileged else delayed_priv,
                        )
                        if issued_target is not None:
                            controller.body_target.transport.publish(issued_target)
                        if executor.done and not completed_by_policy:
                            completed_by_policy = True
                            post_done_remaining = post_done_hold_ticks

                    if started:
                        live_proprio = observe_proprioception(
                            self._kinematics, body_state_now, live_hands
                        )
                        records.append(
                            TickRecord(
                                tick=tick - settle_ticks,
                                sim_time=float(data.time) - sim_start_t,
                                proprio=live_proprio,
                                privileged=live_priv,
                                target=issued_target,
                                policy_active=executor.active,
                            )
                        )

                task._policy.wait_for_planner()
                latest_body_state.clear()
                command = io.tick()
                if task.fault_reason or command is None:
                    fault = task.fault_reason or "No motor command"
                    break

                contacts.reset()
                delay = int(config.delay_steps) if tick else 0
                if delay:
                    backend.advance(delay, on_substep=contacts.observe)
                io.write_hands(
                    required=any(task.can_command_gripper(g.name) for g in task.grippers)
                )
                backend.advance(
                    10 - delay, [body_command(command)], on_substep=contacts.observe
                )

                if post_done_remaining is not None:
                    if post_done_remaining <= 0:
                        break
                    post_done_remaining -= 1

            elapsed_sim_s = float(data.time) - sim_start_t if started else 0.0
            return EpisodeResult(
                goal=goal,
                config=config,
                completed_by_policy=completed_by_policy,
                fault=fault,
                ticks=tuple(records),
                decision_count=executor.decision_count,
                elapsed_sim_s=elapsed_sim_s,
                metadata={
                    "pose_delay_ticks": pose_delay,
                    "jaw_delay_ticks": jaw_delay,
                    "image_delay_ticks": image_delay,
                    "delay_steps": int(config.delay_steps),
                },
                decisions=tuple(recorder.records) if recorder is not None else (),
            )

    def run_chained_episode(
        self,
        config: PackingConfig,
        stages: list[tuple[SkillGoal, SkillPolicy, float]],
        *,
        settle_ticks: int = 75,
        post_done_hold_ticks: int = 25,
        executor_limits: ExecutorLimits | None = None,
        record_decisions: bool = False,
        record_privileged: bool = False,
        hide_privileged: bool | Sequence[bool] = False,
        render_stages: Sequence[bool] | None = None,
        deferred_render: bool | Sequence[bool] = False,
        load_loose_into_tote_slot: tuple[float, float] | None = None,
        extra_drift: ExtraDriftSpec | None = None,
    ) -> list[EpisodeResult]:
        """Run consecutive skill stages seamlessly on one continuous Sim2 + SONIC rollout.

        No state teleportation or physics reset occurs between stages (e.g. Pick -> Place).
        Returns one ``EpisodeResult`` per executed stage.
        """
        if not stages:
            raise ValueError("stages must be non-empty")
        backend = self.plant.backend
        model, data = backend.model, backend.data

        self._nominal.restore(model, data)
        _stage(self.plant, config)
        if load_loose_into_tote_slot is not None:
            tote_bid = model.body(config.bodies.tote).id
            tote_pos = data.xpos[tote_bid].copy()
            tote_rot = Rotation.from_quat(data.xquat[tote_bid], scalar_first=True)
            sx, sy = load_loose_into_tote_slot
            base_geom = model.geom(config.bodies.bottom)
            floor_z = float(base_geom.pos[2] + base_geom.size[2])
            slot_world = tote_pos + tote_rot.apply(np.array([sx, sy, 0.0], dtype=np.float64))
            loose_bid = model.body(config.bodies.loose).id
            j = int(model.body_jntadr[loose_bid])
            adr = int(model.jnt_qposadr[j])
            q = Rotation.from_euler("z", config.bottle_yaw_rad).as_quat(scalar_first=True)
            data.qpos[adr : adr + 7] = [
                float(slot_world[0]),
                float(slot_world[1]),
                config.site.source.height + 0.001 + floor_z,
                float(q[0]),
                float(q[1]),
                float(q[2]),
                float(q[3]),
            ]
            data.qvel[:] = 0
            mujoco.mj_forward(model, data)
        if extra_drift is not None:
            _apply_extra_drift(model, data, config, extra_drift)

        params = dict(self.plant.control.kwargs, feedback_clock=None, feedback_decimation=1)
        with ExitStack() as ep_stack:
            ep_stack.enter_context(self._cached_sonic_sessions())
            controller = G1Dex1MotorCoordinator(**params)
            io = SteppedG1(ep_stack, backend, controller)
            ep_stack.enter_context(patch("time.time", io.seconds))
            backend.wall_origin_ns = round(io.stamp * 1e9)

            task = controller.get_task(params["tasks"][0].name)
            if not isinstance(task, SonicDex1Task):
                raise TypeError("G1SkillHarness requires SonicDex1Task")

            joints = [model.joint(f"main/{name}").id for name in JOINT_NAMES]
            data.qpos[model.jnt_qposadr[joints]] = task.default_q
            data.qvel[:] = 0
            mujoco.mj_forward(model, data)

            latest_body_state: list[BodyState] = []
            ep_stack.callback(controller.body_state.subscribe(latest_body_state.append))
            task.arm()

            contacts = _ContactAccumulator(model, config)
            limits = executor_limits or ExecutorLimits()
            executor = SkillChunkExecutor(limits=limits)

            pose_delay = int(config.pose_delay_ticks)
            jaw_delay = int(config.jaw_delay_ticks)
            image_delay = max(int(config.image_delay_ticks), pose_delay)
            pose_queue: deque[tuple[BodyState, PrivilegedSnapshot]] = deque()
            jaw_queue: deque[tuple[JointState | None, JointState | None]] = deque()
            image_queue: deque[tuple[WorldState, float, int]] = deque()

            hide_flags = (
                [bool(hide_privileged)] * len(stages)
                if isinstance(hide_privileged, bool)
                else [bool(flag) for flag in hide_privileged]
            )
            if len(hide_flags) != len(stages):
                raise ValueError("hide_privileged length must match stages")
            render_flags = (
                [self._render_cameras] * len(stages)
                if render_stages is None
                else [self._render_cameras and bool(flag) for flag in render_stages]
            )
            if len(render_flags) != len(stages):
                raise ValueError("render_stages length must match stages")
            defer_flags = (
                [bool(deferred_render)] * len(stages)
                if isinstance(deferred_render, bool)
                else [bool(flag) for flag in deferred_render]
            )
            if len(defer_flags) != len(stages):
                raise ValueError("deferred_render length must match stages")

            stage_idx = 0
            stage_started = False
            stage_start_tick = 0
            stage_start_time = 0.0
            stage_records: list[TickRecord] = []
            stage_recorder: _DecisionRecorder | None = None
            results: list[EpisodeResult] = []
            post_done_remaining: int | None = None
            fault: str | None = None

            total_budget_ticks = settle_ticks + sum(
                round(sec * CONTROL_RATE) for _, _, sec in stages
            ) + post_done_hold_ticks + 50

            for tick in range(total_budget_ticks):
                frame = backend.frame()
                stamp = wall_stamp(frame)
                if stamp is None:
                    fault = "missing sensor timestamp"
                    break
                io.stamp = stamp

                low_joints, low_imu = self._body_feedback.read(frame, stamp)
                pelvis_id = model.body("main/pelvis").id
                pelvis_pos = data.xpos[pelvis_id].copy()
                pelvis_quat = data.xquat[pelvis_id].copy()
                odom = Odometry(
                    ts=stamp,
                    frame_id="workspace",
                    child_frame_id="main/base_link",
                    pose=Pose(
                        position=Vector3(
                            float(pelvis_pos[0]), float(pelvis_pos[1]), float(pelvis_pos[2])
                        ),
                        orientation=Quaternion(
                            float(pelvis_quat[1]),
                            float(pelvis_quat[2]),
                            float(pelvis_quat[3]),
                            float(pelvis_quat[0]),
                        ),
                    ),
                )
                io.publish_sensors(low_joints, low_imu, odom)
                motors = io.hands(frame, measured=True)

                if tick < settle_ticks // 2:
                    for port in (
                        io.coordinator.left_gripper_command,
                        io.coordinator.right_gripper_command,
                    ):
                        port.transport.publish(Float32(data=1.0))

                live_priv = self._capture_privileged(tick, config, contacts.snapshot())
                live_hands = (motors.get("left"), motors.get("right"))

                issued_target: BodyTarget | None = None
                body_state_now = latest_body_state[-1] if latest_body_state else None
                if body_state_now is not None:
                    pose_queue.append((body_state_now, live_priv))
                    jaw_queue.append(live_hands)
                    image_queue.append((frame, stamp, tick))

                    delayed_state, delayed_priv = (
                        pose_queue.popleft() if len(pose_queue) > pose_delay else pose_queue[0]
                    )
                    delayed_hands = (
                        jaw_queue.popleft() if len(jaw_queue) > jaw_delay else jaw_queue[0]
                    )
                    delayed_frame, delayed_img_stamp, delayed_img_tick = (
                        image_queue.popleft() if len(image_queue) > image_delay else image_queue[0]
                    )
                    delayed_proprio = observe_proprioception(
                        self._kinematics, delayed_state, delayed_hands
                    )

                    goal, policy, max_sec = stages[stage_idx]
                    stage_max_ticks = round(max_sec * CONTROL_RATE)

                    if (
                        not stage_started
                        and tick >= settle_ticks
                        and body_state_now.blocking_reason is None
                    ):
                        stage_recorder = (
                            _DecisionRecorder(policy, keep_privileged=record_privileged)
                            if record_decisions
                            else None
                        )
                        stage_policy: SkillPolicy = (
                            stage_recorder if stage_recorder is not None else policy
                        )
                        stage_policy.reset(goal, delayed_proprio)
                        executor = SkillChunkExecutor(limits=limits)
                        executor.start(
                            f"skill-{goal.verb}-{stage_idx}-{config.seed}",
                            body_state_now,
                            delayed_proprio,
                        )
                        stage_started = True
                        stage_start_tick = tick
                        stage_start_time = float(data.time)
                        stage_records = []

                    if stage_started and executor.active:
                        will_query = executor.needs_policy_query(body_state_now)
                        use_deferred = bool(defer_flags[stage_idx] and record_decisions)
                        need_render = (
                            render_flags[stage_idx]
                            and will_query
                            and _policy_needs_render(
                                policy,
                                record_decisions=record_decisions,
                                deferred_render=use_deferred,
                            )
                        )
                        delayed_sensors = (
                            self._render_sensors(
                                delayed_frame, delayed_img_stamp, config, delayed_img_tick
                            )
                            if need_render
                            else SkillSensorPacket()
                        )
                        active_stage_policy: SkillPolicy = (
                            stage_recorder if stage_recorder is not None else policy
                        )
                        if stage_recorder is not None and will_query:
                            stage_recorder.set_context(
                                tick - stage_start_tick,
                                float(data.time) - stage_start_time,
                                delayed_priv,
                                render_frame=(
                                    (delayed_frame, delayed_img_stamp, delayed_img_tick)
                                    if (render_flags[stage_idx] and use_deferred)
                                    else None
                                ),
                            )
                        issued_target = executor.step(
                            body_state_now,
                            delayed_proprio,
                            active_stage_policy,
                            sensors=delayed_sensors,
                            privileged=None if hide_flags[stage_idx] else delayed_priv,
                        )
                        if issued_target is not None:
                            controller.body_target.transport.publish(issued_target)

                    if stage_started:
                        live_proprio = observe_proprioception(
                            self._kinematics, body_state_now, live_hands
                        )
                        stage_records.append(
                            TickRecord(
                                tick=tick - stage_start_tick,
                                sim_time=float(data.time) - stage_start_time,
                                proprio=live_proprio,
                                privileged=live_priv,
                                target=issued_target,
                                policy_active=executor.active,
                            )
                        )

                        stage_timed_out = (tick - stage_start_tick + 1) >= stage_max_ticks
                        is_last_stage = stage_idx == len(stages) - 1
                        if executor.done and not is_last_stage:
                            results.append(
                                EpisodeResult(
                                    goal=goal,
                                    config=config,
                                    completed_by_policy=True,
                                    fault=None,
                                    ticks=tuple(stage_records),
                                    decision_count=executor.decision_count,
                                    elapsed_sim_s=float(data.time) - stage_start_time,
                                    metadata={
                                        "stage_idx": stage_idx,
                                        "pose_delay_ticks": pose_delay,
                                        "jaw_delay_ticks": jaw_delay,
                                        "image_delay_ticks": image_delay,
                                        "delay_steps": int(config.delay_steps),
                                    },
                                    decisions=(
                                        tuple(stage_recorder.records)
                                        if stage_recorder is not None
                                        else ()
                                    ),
                                )
                            )
                            stage_idx += 1
                            stage_started = False
                            stage_records = []
                            stage_recorder = None
                        elif executor.done and is_last_stage and post_done_remaining is None:
                            post_done_remaining = post_done_hold_ticks
                        elif stage_timed_out and post_done_remaining is None:
                            results.append(
                                EpisodeResult(
                                    goal=goal,
                                    config=config,
                                    completed_by_policy=False,
                                    fault=None,
                                    ticks=tuple(stage_records),
                                    decision_count=executor.decision_count,
                                    elapsed_sim_s=float(data.time) - stage_start_time,
                                    metadata={
                                        "stage_idx": stage_idx,
                                        "timed_out": True,
                                        "pose_delay_ticks": pose_delay,
                                        "jaw_delay_ticks": jaw_delay,
                                        "image_delay_ticks": image_delay,
                                        "delay_steps": int(config.delay_steps),
                                    },
                                    decisions=(
                                        tuple(stage_recorder.records)
                                        if stage_recorder is not None
                                        else ()
                                    ),
                                )
                            )
                            break

                task._policy.wait_for_planner()
                latest_body_state.clear()
                command = io.tick()
                if task.fault_reason or command is None:
                    fault = task.fault_reason or "No motor command"
                    break

                contacts.reset()
                delay = int(config.delay_steps) if tick else 0
                if delay:
                    backend.advance(delay, on_substep=contacts.observe)
                io.write_hands(
                    required=any(task.can_command_gripper(g.name) for g in task.grippers)
                )
                backend.advance(
                    10 - delay, [body_command(command)], on_substep=contacts.observe
                )

                if post_done_remaining is not None:
                    if post_done_remaining <= 0:
                        goal, _, _ = stages[stage_idx]
                        results.append(
                            EpisodeResult(
                                goal=goal,
                                config=config,
                                completed_by_policy=True,
                                fault=None,
                                ticks=tuple(stage_records),
                                decision_count=executor.decision_count,
                                elapsed_sim_s=float(data.time) - stage_start_time,
                                metadata={
                                    "stage_idx": stage_idx,
                                    "pose_delay_ticks": pose_delay,
                                    "jaw_delay_ticks": jaw_delay,
                                    "image_delay_ticks": image_delay,
                                    "delay_steps": int(config.delay_steps),
                                },
                                decisions=(
                                    tuple(stage_recorder.records)
                                    if stage_recorder is not None
                                    else ()
                                ),
                            )
                        )
                        break
                    post_done_remaining -= 1

            if fault is not None and len(results) < len(stages):
                goal, _, _ = stages[stage_idx]
                results.append(
                    EpisodeResult(
                        goal=goal,
                        config=config,
                        completed_by_policy=False,
                        fault=fault,
                        ticks=tuple(stage_records),
                        decision_count=executor.decision_count,
                        elapsed_sim_s=float(data.time) - stage_start_time if stage_started else 0.0,
                        metadata={"stage_idx": stage_idx},
                        decisions=(
                            tuple(stage_recorder.records) if stage_recorder is not None else ()
                        ),
                    )
                )
            return results

    def run_sequenced_episode(
        self,
        config: PackingConfig,
        stage_provider: StageProvider,
        *,
        max_total_seconds: float = 200.0,
        settle_ticks: int = 75,
        post_done_hold_ticks: int = 25,
        executor_limits: ExecutorLimits | None = None,
        record_decisions: bool = False,
        record_privileged: bool = False,
    ) -> list[EpisodeResult]:
        """Run a closed-loop dynamically sequenced multi-skill episode on one continuous rollout.

        ``stage_provider(next_idx, last_result, delayed_proprio)`` returns the next
        ``StageSpec`` strictly from onboard delayed proprioception and prior stage completion
        status (zero privileged leakage), or ``None`` when the composed routine is complete.
        No physics reset or state teleportation ever occurs between stages.
        """
        backend = self.plant.backend
        model, data = backend.model, backend.data

        self._nominal.restore(model, data)
        _stage(self.plant, config)

        params = dict(self.plant.control.kwargs, feedback_clock=None, feedback_decimation=1)
        with ExitStack() as ep_stack:
            ep_stack.enter_context(self._cached_sonic_sessions())
            controller = G1Dex1MotorCoordinator(**params)
            io = SteppedG1(ep_stack, backend, controller)
            ep_stack.enter_context(patch("time.time", io.seconds))
            backend.wall_origin_ns = round(io.stamp * 1e9)

            task = controller.get_task(params["tasks"][0].name)
            if not isinstance(task, SonicDex1Task):
                raise TypeError("G1SkillHarness requires SonicDex1Task")

            joints = [model.joint(f"main/{name}").id for name in JOINT_NAMES]
            data.qpos[model.jnt_qposadr[joints]] = task.default_q
            data.qvel[:] = 0
            mujoco.mj_forward(model, data)

            latest_body_state: list[BodyState] = []
            ep_stack.callback(controller.body_state.subscribe(latest_body_state.append))
            task.arm()

            contacts = _ContactAccumulator(model, config)
            limits = executor_limits or ExecutorLimits()
            executor = SkillChunkExecutor(limits=limits)

            pose_delay = int(config.pose_delay_ticks)
            jaw_delay = int(config.jaw_delay_ticks)
            image_delay = max(int(config.image_delay_ticks), pose_delay)
            pose_queue: deque[tuple[BodyState, PrivilegedSnapshot]] = deque()
            jaw_queue: deque[tuple[JointState | None, JointState | None]] = deque()
            image_queue: deque[tuple[WorldState, float, int]] = deque()

            stage_idx = 0
            current_spec: StageSpec | None = None
            stage_started = False
            stage_start_tick = 0
            stage_start_time = 0.0
            stage_records: list[TickRecord] = []
            stage_recorder: _DecisionRecorder | None = None
            results: list[EpisodeResult] = []
            post_done_remaining: int | None = None
            final_completed_by_policy = False
            final_timed_out = False
            fault: str | None = None

            total_budget_ticks = (
                settle_ticks + round(max_total_seconds * CONTROL_RATE) + post_done_hold_ticks + 50
            )

            for tick in range(total_budget_ticks):
                frame = backend.frame()
                stamp = wall_stamp(frame)
                if stamp is None:
                    fault = "missing sensor timestamp"
                    break
                io.stamp = stamp

                low_joints, low_imu = self._body_feedback.read(frame, stamp)
                pelvis_id = model.body("main/pelvis").id
                pelvis_pos = data.xpos[pelvis_id].copy()
                pelvis_quat = data.xquat[pelvis_id].copy()
                odom = Odometry(
                    ts=stamp,
                    frame_id="workspace",
                    child_frame_id="main/base_link",
                    pose=Pose(
                        position=Vector3(
                            float(pelvis_pos[0]), float(pelvis_pos[1]), float(pelvis_pos[2])
                        ),
                        orientation=Quaternion(
                            float(pelvis_quat[1]),
                            float(pelvis_quat[2]),
                            float(pelvis_quat[3]),
                            float(pelvis_quat[0]),
                        ),
                    ),
                )
                io.publish_sensors(low_joints, low_imu, odom)
                motors = io.hands(frame, measured=True)

                if tick < settle_ticks // 2:
                    for port in (
                        io.coordinator.left_gripper_command,
                        io.coordinator.right_gripper_command,
                    ):
                        port.transport.publish(Float32(data=1.0))

                live_priv = self._capture_privileged(tick, config, contacts.snapshot())
                live_hands = (motors.get("left"), motors.get("right"))

                issued_target: BodyTarget | None = None
                body_state_now = latest_body_state[-1] if latest_body_state else None
                if body_state_now is not None:
                    pose_queue.append((body_state_now, live_priv))
                    jaw_queue.append(live_hands)
                    image_queue.append((frame, stamp, tick))

                    delayed_state, delayed_priv = (
                        pose_queue.popleft() if len(pose_queue) > pose_delay else pose_queue[0]
                    )
                    delayed_hands = (
                        jaw_queue.popleft() if len(jaw_queue) > jaw_delay else jaw_queue[0]
                    )
                    delayed_frame, delayed_img_stamp, delayed_img_tick = (
                        image_queue.popleft() if len(image_queue) > image_delay else image_queue[0]
                    )
                    delayed_proprio = observe_proprioception(
                        self._kinematics, delayed_state, delayed_hands
                    )

                    if (
                        post_done_remaining is None
                        and not stage_started
                        and tick >= settle_ticks
                        and body_state_now.blocking_reason is None
                    ):
                        if current_spec is None:
                            current_spec = stage_provider(0, None, delayed_proprio)
                            if current_spec is None:
                                break
                        stage_recorder = (
                            _DecisionRecorder(
                                current_spec.policy, keep_privileged=record_privileged
                            )
                            if record_decisions
                            else None
                        )
                        stage_policy: SkillPolicy = (
                            stage_recorder if stage_recorder is not None else current_spec.policy
                        )
                        stage_policy.reset(current_spec.goal, delayed_proprio)
                        executor = SkillChunkExecutor(limits=limits)
                        executor.start(
                            f"seq-{current_spec.goal.verb}-{stage_idx}-{config.seed}",
                            body_state_now,
                            delayed_proprio,
                        )
                        stage_started = True
                        stage_start_tick = tick
                        stage_start_time = float(data.time)
                        stage_records = []

                    if stage_started and current_spec is not None and executor.active:
                        will_query = executor.needs_policy_query(body_state_now)
                        need_render = (
                            self._render_cameras
                            and current_spec.render_cameras
                            and will_query
                            and _policy_needs_render(
                                current_spec.policy,
                                record_decisions=record_decisions,
                                deferred_render=False,
                            )
                        )
                        delayed_sensors = (
                            self._render_sensors(
                                delayed_frame, delayed_img_stamp, config, delayed_img_tick
                            )
                            if need_render
                            else SkillSensorPacket()
                        )
                        active_stage_policy: SkillPolicy = (
                            stage_recorder if stage_recorder is not None else current_spec.policy
                        )
                        if stage_recorder is not None and will_query:
                            stage_recorder.set_context(
                                tick - stage_start_tick,
                                float(data.time) - stage_start_time,
                                delayed_priv,
                            )
                        issued_target = executor.step(
                            body_state_now,
                            delayed_proprio,
                            active_stage_policy,
                            sensors=delayed_sensors,
                            privileged=None if current_spec.hide_privileged else delayed_priv,
                        )
                        if issued_target is not None:
                            controller.body_target.transport.publish(issued_target)

                    if stage_started and current_spec is not None:
                        live_proprio = observe_proprioception(
                            self._kinematics, body_state_now, live_hands
                        )
                        stage_records.append(
                            TickRecord(
                                tick=tick - stage_start_tick,
                                sim_time=float(data.time) - stage_start_time,
                                proprio=live_proprio,
                                privileged=live_priv,
                                target=issued_target,
                                policy_active=executor.active,
                            )
                        )

                        stage_max_ticks = max(1, round(current_spec.max_seconds * CONTROL_RATE))
                        stage_timed_out = (tick - stage_start_tick + 1) >= stage_max_ticks
                        if post_done_remaining is None and (executor.done or stage_timed_out):
                            completed = bool(executor.done)
                            provisional = EpisodeResult(
                                goal=current_spec.goal,
                                config=config,
                                completed_by_policy=completed,
                                fault=None,
                                ticks=tuple(stage_records),
                                decision_count=executor.decision_count,
                                elapsed_sim_s=float(data.time) - stage_start_time,
                                metadata={
                                    "stage_idx": stage_idx,
                                    "label": current_spec.label or current_spec.goal.verb,
                                    "timed_out": not completed,
                                    "pose_delay_ticks": pose_delay,
                                    "jaw_delay_ticks": jaw_delay,
                                    "image_delay_ticks": image_delay,
                                    "delay_steps": int(config.delay_steps),
                                },
                                decisions=(
                                    tuple(stage_recorder.records)
                                    if stage_recorder is not None
                                    else ()
                                ),
                            )
                            next_spec = stage_provider(stage_idx + 1, provisional, delayed_proprio)
                            if next_spec is not None:
                                results.append(provisional)
                                current_spec = next_spec
                                stage_idx += 1
                                stage_started = False
                                stage_records = []
                                stage_recorder = None
                            else:
                                final_completed_by_policy = completed
                                final_timed_out = not completed
                                post_done_remaining = post_done_hold_ticks

                task._policy.wait_for_planner()
                latest_body_state.clear()
                command = io.tick()
                if task.fault_reason or command is None:
                    fault = task.fault_reason or "No motor command"
                    break

                contacts.reset()
                delay = int(config.delay_steps) if tick else 0
                if delay:
                    backend.advance(delay, on_substep=contacts.observe)
                io.write_hands(
                    required=any(task.can_command_gripper(g.name) for g in task.grippers)
                )
                backend.advance(
                    10 - delay, [body_command(command)], on_substep=contacts.observe
                )

                if post_done_remaining is not None:
                    if post_done_remaining <= 0 and current_spec is not None:
                        results.append(
                            EpisodeResult(
                                goal=current_spec.goal,
                                config=config,
                                completed_by_policy=final_completed_by_policy,
                                fault=None,
                                ticks=tuple(stage_records),
                                decision_count=executor.decision_count,
                                elapsed_sim_s=float(data.time) - stage_start_time,
                                metadata={
                                    "stage_idx": stage_idx,
                                    "label": current_spec.label or current_spec.goal.verb,
                                    "timed_out": final_timed_out,
                                    "pose_delay_ticks": pose_delay,
                                    "jaw_delay_ticks": jaw_delay,
                                    "image_delay_ticks": image_delay,
                                    "delay_steps": int(config.delay_steps),
                                },
                                decisions=(
                                    tuple(stage_recorder.records)
                                    if stage_recorder is not None
                                    else ()
                                ),
                            )
                        )
                        break
                    post_done_remaining -= 1

            if fault is not None and current_spec is not None and stage_started:
                results.append(
                    EpisodeResult(
                        goal=current_spec.goal,
                        config=config,
                        completed_by_policy=False,
                        fault=fault,
                        ticks=tuple(stage_records),
                        decision_count=executor.decision_count,
                        elapsed_sim_s=float(data.time) - stage_start_time,
                        metadata={
                            "stage_idx": stage_idx,
                            "label": current_spec.label or current_spec.goal.verb,
                        },
                        decisions=(
                            tuple(stage_recorder.records) if stage_recorder is not None else ()
                        ),
                    )
                )
            return results
