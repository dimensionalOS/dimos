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

"""Whole-body policies as EvalSubjects, evaluated on matched dense references."""

from collections.abc import Callable
from contextlib import ExitStack
from copy import deepcopy
from dataclasses import asdict, dataclass, replace
import json
from pathlib import Path
import time
from typing import Any, Literal, cast

from holosoma_inference.tracking.reference import ReferenceMotion
import mujoco
import numpy as np
from numpy.typing import NDArray
from pydantic import Field
from scipy.spatial.transform import Rotation

from dimos.control.holosoma import models as holosoma_models
from dimos.control.holosoma.policy import (
    JOINT_NAMES,
    KEYPOINT_NAMES,
    MotorTargets,
    RootState,
    SparseReference,
    Tracker as Holosoma,
)
from dimos.control.humanoid_gpt import models as hgpt_models
from dimos.control.humanoid_gpt.constants import WALK_KD, WALK_KP, BASE_KDs, BASE_KPs
from dimos.control.humanoid_gpt.policy import Reference, Tracker as HumanoidGPT, Walker
from dimos.control.humanoid_gpt.transition import WalkPostureTransition
from dimos.control.sonic import models as sonic_models
from dimos.control.sonic.sonic_pipeline import ONNX_TO_DDS, SONIC_KD, SONIC_KP, SonicPipeline
from dimos.control.sonic.streamed_motion import StreamedMotion
from dimos.evals.agents.base import EvalSubject, SubjectConfig
from dimos.evals.agents.lib.trajectory_builder import TrajectoryBuilder
from dimos.evals.environments.base import Environment
from dimos.evals.environments.g1_tracking import (
    DENSE_LIMITS,
    RootErrorConfig,
    TrackingEnvironment,
    TrackingRun,
    sha256,
)
from dimos.evals.environments.lib.arrival import ArrivalGate, ArrivalObserver
from dimos.evals.environments.lib.g1_plant import arm_contacts
from dimos.evals.types import RunningEnvironment, Trajectory
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.robot.unitree.g1.keypoint_kinematics import KeypointKinematics
from dimos.robot.unitree.g1.policy_commands import bounded_pd_command
from dimos.robot.unitree.g1.policy_handover import HANDOVER_LIMITS
from dimos.sim2.projection import JointTargets

PolicyName = Literal[
    "sonic", "humanoid_gpt", "holosoma_local", "holosoma_global_mocap", "holosoma_global_superodom"
]
SparseReferenceMode = Literal["three_point", "five_point"]
ReferenceMode = Literal["dense", "three_point", "five_point"]
RootLossResponse = Literal["continue_reference", "latched_joint_hold", "latched_sparse_hold"]


class TrackerSubjectConfig(SubjectConfig):
    policy: PolicyName = "holosoma_local"
    reference_mode: ReferenceMode = "dense"
    handover_to: PolicyName | None = None
    handover_frame: int = Field(default=150, gt=0)
    handover_history: Literal["cold", "executed"] = "cold"
    arm_contact_limit_n: float | None = Field(default=None, gt=0, allow_inf_nan=False)
    joint_target_limits: Literal["native", "plant", "preserve_pd"] = "native"
    walk_frame: int | None = Field(default=None, gt=0)
    walk_posture: Literal["bounded", "abrupt_counterfactual"] = "bounded"
    root_loss_response: RootLossResponse = "continue_reference"


def validate_reference_mode(policy: PolicyName, mode: ReferenceMode) -> None:
    if mode != "dense" and policy not in (
        "holosoma_global_mocap",
        "holosoma_global_superodom",
    ):
        raise ValueError("Matched sparse references require a Holosoma Global subject")


@dataclass(frozen=True)
class State:
    q: NDArray[np.float64]
    dq: NDArray[np.float64]
    quat: NDArray[np.float64]
    gyro: NDArray[np.float64]
    position: NDArray[np.float64]
    velocity: NDArray[np.float64]
    root_valid: bool = True

    def odometry(self, *, ts: float, frame_id: str, child_frame_id: str) -> Odometry:
        """Encode world pose and child-frame twist for coordinator feedback.

        Native trackers take world linear velocity, but Odometry carries both
        twist vectors in child_frame_id. The coordinator performs the inverse
        conversion before inference; passing self.velocity directly rotates it
        twice whenever the robot is not facing the world X axis.
        """
        rotation = Rotation.from_quat(self.quat, scalar_first=True)
        return Odometry(
            ts=ts,
            frame_id=frame_id,
            child_frame_id=child_frame_id,
            pose=Pose(position=self.position, orientation=rotation.as_quat()),
            twist=Twist(linear=rotation.inv().apply(self.velocity), angular=self.gyro),
        )


def perturb_root(history: list[State], frame: int, config: RootErrorConfig) -> tuple[State, str]:
    """Apply a declared measurement error without changing the physical state.

    During dropout the native validity input disables translation/velocity;
    sparse FK explicitly uses the last available position with current body
    orientation. That is a candidate belief, not a measured world position.
    No hidden truth translation is passed to the sparse encoder in that phase.
    """
    current = history[frame]
    if config.kind == "none" or frame < config.start_frame:
        return current, "baseline"
    offset = np.asarray(config.translation_m)
    phase = "perturbed"
    if config.kind == "dropout":
        if frame >= config.start_frame + config.duration_frames:
            return current, "restored"
        return replace(
            current,
            position=history[config.start_frame - 1].position.copy(),
            velocity=np.zeros(3),
            root_valid=False,
        ), "dropout"
    if config.kind == "drift":
        elapsed = frame - config.start_frame + 1
        fraction = min(1.0, elapsed / config.duration_frames)
        drift_velocity = (
            offset / (config.duration_frames * 0.02)
            if elapsed <= config.duration_frames
            else np.zeros(3)
        )
        return replace(
            current,
            position=current.position + fraction * offset,
            velocity=current.velocity + drift_velocity,
        ), "drifting" if fraction < 1 else "biased"
    if config.kind == "bias":
        return replace(current, position=current.position + offset), phase
    rotation = Rotation.from_euler("z", config.heading_rad)
    orientation = (rotation * Rotation.from_quat(current.quat, scalar_first=True)).as_quat(
        scalar_first=True
    )
    if config.kind == "heading":
        return replace(current, quat=orientation), phase
    origin = history[config.start_frame - 1].position
    return replace(
        current,
        position=origin + rotation.apply(current.position - origin) + offset,
        quat=orientation,
        velocity=rotation.apply(current.velocity),
    ), phase


def read_state(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    joint_q: NDArray[np.int32],
    joint_v: NDArray[np.int32],
    root_id: int,
) -> State:
    """Pelvis-origin world velocity and pelvis-frame gyro, as the live backend sends.

    MuJoCo BODY names the inertial/COM frame; XBODY names the link frame.
    Mixing BODY velocity with link position produces an omega-cross-offset error.
    """
    mujoco.mj_forward(model, data)
    local_v, world_v = np.zeros(6), np.zeros(6)
    mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_XBODY, root_id, local_v, 1)
    mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_XBODY, root_id, world_v, 0)
    return State(
        data.qpos[joint_q].copy(),
        data.qvel[joint_v].copy(),
        data.xquat[root_id].copy(),
        local_v[:3].copy(),
        data.xpos[root_id].copy(),
        world_v[3:].copy(),
    )


@dataclass(frozen=True)
class Policy:
    step: Callable[[int, State, State], MotorTargets]
    close: Callable[[], None]
    manifest: dict[str, Any]
    prime: Callable[[list[State], list[MotorTargets]], int] | None = None
    status: Callable[[], dict[str, Any]] | None = None


def command_transfer(
    previous: MotorTargets,
    incoming: MotorTargets,
    continuation: MotorTargets,
    state: State,
    model: mujoco.MjModel,
) -> dict[str, Any]:
    """Compare complete PD commands at one measured state, including gain changes.

    These are instantaneous requested torques and joint-force-limited estimates,
    before the plant's actuator dynamics. They are not measured impact forces.
    The outgoing policy's same-tick continuation is diagnostic only and never
    written to the plant. No actions or gains are blended.
    """
    joints = [model.joint(f"main/{name}").id for name in JOINT_NAMES]
    bounds = model.jnt_actfrcrange[joints]
    if not np.all(model.jnt_actfrclimited[joints]) or not np.all(
        (bounds[:, 0] < 0) & (bounds[:, 1] > 0) & np.isfinite(bounds).all(axis=1)
    ):
        raise ValueError("Handover comparison requires declared bidirectional joint effort limits")
    scale = np.minimum(-bounds[:, 0], bounds[:, 1])

    def motor(command: MotorTargets) -> dict[str, Any]:
        requested = (
            command.kp * (command.q - state.q) + command.kd * (command.dq - state.dq) + command.tau
        )
        return {
            "q": command.q.tolist(),
            "dq": command.dq.tolist(),
            "tau": command.tau.tolist(),
            "kp": command.kp.tolist(),
            "kd": command.kd.tolist(),
            "requested_torque": requested.tolist(),
            "limited_torque_estimate": np.clip(requested, *bounds.T).tolist(),
        }

    old, new, continued = motor(previous), motor(incoming), motor(continuation)
    requested_jump = np.asarray(new["requested_torque"]) - old["requested_torque"]
    limited_jump = np.asarray(new["limited_torque_estimate"]) - old["limited_torque_estimate"]
    return {
        "previous": old,
        "incoming": new,
        "source_continuation": continued,
        "joint_effort_bounds": bounds.tolist(),
        "target_jump_rad": float(np.max(np.abs(incoming.q - previous.q))),
        "requested_torque_jump_nm": float(np.max(np.abs(requested_jump))),
        "requested_torque_jump_fraction": float(np.max(np.abs(requested_jump) / scale)),
        "limited_torque_jump_fraction": float(np.max(np.abs(limited_jump) / scale)),
        "source_continuation_target_jump_rad": float(np.max(np.abs(continuation.q - previous.q))),
        "source_continuation_torque_jump_fraction": float(
            np.max(
                np.abs(np.asarray(continued["requested_torque"]) - old["requested_torque"]) / scale
            )
        ),
        "entry_joint_speed_rad_s": float(np.max(np.abs(state.dq))),
        "entry_root_speed_m_s": float(np.linalg.norm(state.velocity)),
        "entry_angular_speed_rad_s": float(np.linalg.norm(state.gyro)),
    }


def load_policy(
    name: PolicyName,
    env: TrackingRun,
    *,
    reference_mode: ReferenceMode = "dense",
    start_frame: int = 0,
    root_loss_response: RootLossResponse = "continue_reference",
) -> Policy:
    validate_reference_mode(name, reference_mode)
    if root_loss_response != "continue_reference" and name != "holosoma_global_superodom":
        raise ValueError("Root-loss hold requires the SuperOdom pose-validity input")
    if root_loss_response == "latched_sparse_hold" and reference_mode != "three_point":
        raise ValueError("Sparse root-loss hold requires an existing three-point encoder")
    motion = env.motion
    if not 0 <= start_frame < len(motion.joints):
        raise ValueError("Policy start must lie within the declared reference")
    zeros = np.zeros(29)
    if name.startswith("holosoma_"):
        variant = cast("holosoma_models.Variant", name.removeprefix("holosoma_"))
        holosoma_models.setup_models(variants=[variant], check=True)
        path = holosoma_models.model_path(variant)
        tracker = Holosoma(path, variant)
        original = tracker.load_reference(motion.path)
        anchor = motion.body_names.index(tracker.contract.anchor_body)
        reference = ReferenceMotion(
            joint_pos=motion.joints.copy(),
            joint_vel=np.stack([original.joint_vel(f) for f in range(len(motion.joints))]),
            anchor_quat_w=motion.orientations[:, anchor].copy(),
            fps=50.0,
            anchor_pos_w=motion.positions[:, anchor].copy() if variant != "local" else None,
        )
        kinematics = KeypointKinematics() if reference_mode != "dense" else None
        held_reference: ReferenceMotion | None = None
        held_sparse: SparseReference | None = None
        reference_status: dict[str, Any] = {
            "phase": "tracking",
            "root_loss_response": root_loss_response,
        }

        def holosoma_step(frame: int, state: State, root: State) -> MotorTargets:
            nonlocal held_reference, held_sparse
            if (
                root_loss_response != "continue_reference"
                and not root.root_valid
                and held_reference is None
            ):
                # Evaluator-only candidate: cancel reference progress, retain
                # checkpoint/action history, and hold measured joints. The
                # stored translation is only an unused gauge while validity=0.
                held_reference = ReferenceMotion(
                    joint_pos=state.q[None].copy(),
                    joint_vel=np.zeros((1, 29)),
                    anchor_quat_w=root.quat[None].copy(),
                    anchor_pos_w=root.position[None].copy(),
                    fps=50.0,
                )
                reference_status.update(phase="root_hold", entered_frame=frame)
                if root_loss_response == "latched_sparse_hold":
                    assert kinematics is not None
                    captured = kinematics.world(state.q, root.position, root.quat)
                    slots = len(tracker.native.lookahead_offsets)
                    held_sparse = SparseReference(
                        mode=motion.sparse(
                            frame,
                            tracker.native.lookahead_offsets,
                            cast("SparseReferenceMode", reference_mode),
                        ).mode,
                        positions=np.repeat(captured.positions[None], slots, axis=0),
                        orientations=np.repeat(captured.orientations[None], slots, axis=0),
                    )
            if held_reference is not None:
                reference_status.update(
                    root_pose_used=False, root_measurement_available=root.root_valid
                )
                tracker.set_reference(held_reference, 0, sparse=held_sparse)
                if held_sparse is not None:
                    assert kinematics is not None
                    return tracker.step(
                        state.q,
                        state.dq,
                        root.quat,
                        state.gyro,
                        elapsed_seconds=(frame - start_frame) * 0.02,
                        root=None,
                        keypoints=kinematics.world(
                            state.q, held_reference.anchor_pos_w(0), root.quat
                        ),
                    )
                return tracker.step(
                    state.q,
                    state.dq,
                    root.quat,
                    state.gyro,
                    elapsed_seconds=(frame - start_frame) * 0.02,
                    root=None,
                )
            sparse = (
                motion.sparse(
                    frame,
                    tracker.native.lookahead_offsets,
                    cast("SparseReferenceMode", reference_mode),
                )
                if kinematics is not None
                else None
            )
            tracker.set_reference(reference, frame, sparse=sparse)
            reference_status.update(
                root_pose_used=variant != "local" and root.root_valid,
                root_measurement_available=root.root_valid,
            )
            return tracker.step(
                state.q,
                state.dq,
                root.quat,
                state.gyro,
                elapsed_seconds=(frame - start_frame) * 0.02,
                root=RootState(root.position, root.velocity)
                if variant != "local" and root.root_valid
                else None,
                keypoints=kinematics.world(state.q, root.position, root.quat)
                if kinematics is not None
                else None,
            )

        return Policy(
            holosoma_step,
            lambda: None,
            {
                "policy": name,
                "models": {str(path): sha256(path)},
                "history": "repeat_first_valid_obs" if variant == "local" else "zero_pad",
                "reference_velocity": tracker.contract.reference_joint_velocity,
                "reference_mode": reference_mode,
                "root_loss_response": root_loss_response,
            },
            status=lambda: dict(reference_status),
        )
    if name == "humanoid_gpt":
        hgpt_models.setup_models(check=True)
        path = hgpt_models.MODEL_DIR / "storage/ckpts/pns_wo_priv216_trans.onnx"
        hgpt = HumanoidGPT(path)

        def hgpt_step(frame: int, state: State, root: State) -> MotorTargets:
            current = Reference.from_qpos(motion.qpos(frame), motion.qpos(frame - 1))
            next_ref = Reference.from_qpos(motion.qpos(frame + 1), motion.qpos(frame))
            q = hgpt.step(
                state.q.astype(np.float32),
                state.dq.astype(np.float32),
                state.quat,
                state.gyro.astype(np.float32),
                current,
                next_ref,
                state.position[:2],
            )
            return MotorTargets(
                q.astype(np.float64),
                zeros,
                zeros,
                BASE_KPs.astype(np.float64),
                BASE_KDs.astype(np.float64),
            )

        def prime_hgpt(states: list[State], issued: list[MotorTargets]) -> int:
            # states includes the current transfer tick; issued ends at the
            # preceding tick. Each historical observation sees its own prior
            # actually-issued command, not the output of a shadow controller.
            frame = len(issued)
            if len(states) != frame + 1 or frame <= hgpt.history_len:
                raise ValueError("Not enough executed state/command history to prime HGPT")
            observations = []
            for index in range(frame - hgpt.history_len, frame):
                sample = states[index]
                observations.append(
                    hgpt.observation(
                        sample.q.astype(np.float32),
                        sample.dq.astype(np.float32),
                        sample.quat,
                        sample.gyro.astype(np.float32),
                        Reference.from_qpos(motion.qpos(index), motion.qpos(index - 1)),
                        Reference.from_qpos(motion.qpos(index + 1), motion.qpos(index)),
                        sample.position[:2],
                        previous_target=issued[index - 1].q,
                    )
                )
            hgpt.prime_history(np.stack(observations), issued[-1].q)
            return hgpt.history_len

        return Policy(
            hgpt_step,
            lambda: None,
            {
                "policy": name,
                "models": {str(path): sha256(path)},
                "history": "repeat_first",
                "reference": "matched dense poses; no HGPT clip low-pass filtering",
            },
            prime_hgpt,
        )
    directory = sonic_models.sonic_model_directory()
    sonic_models.setup_models(directory, check=True, motions=False)
    sonic = SonicPipeline(
        directory / "sonic_v1_1/model_encoder.onnx",
        directory / "sonic_v1_1/model_decoder.onnx",
        directory / "planner_sonic.onnx",
        cpu_simulation=True,
    )
    pelvis = motion.body_names.index("pelvis")
    sonic.play_clip(
        StreamedMotion(
            joint_pos=motion.joints[start_frame:, ONNX_TO_DDS].astype(np.float32),
            joint_vel=motion.velocities[start_frame:, ONNX_TO_DDS].astype(np.float32),
            root_quat=motion.orientations[start_frame:, pelvis].astype(np.float32),
            smpl_joints=None,
            smpl_pose=None,
            encode_mode=0,
            timesteps=len(motion.joints) - start_frame,
        )
    )

    def sonic_step(frame: int, state: State, root: State) -> MotorTargets:
        q = sonic.step(
            state.q,
            state.dq,
            state.quat,
            state.gyro,
            -Rotation.from_quat(state.quat, scalar_first=True).as_matrix()[2],
        )
        return MotorTargets(
            q.astype(np.float64), zeros, zeros, np.asarray(SONIC_KP), np.asarray(SONIC_KD)
        )

    return Policy(
        sonic_step,
        sonic.close,
        {
            "policy": name,
            "models": {
                str(directory / path): sha256(directory / path) for path in sonic_models.MODEL_FILES
            },
            "history": "native SONIC reset",
            "reference": "joint-based streamed motion, encoder mode 0",
        },
    )


class TrackerSubject(EvalSubject):
    config: TrackerSubjectConfig

    def preflight(self, environment: Environment) -> None:
        validate_reference_mode(self.config.policy, self.config.reference_mode)
        if not isinstance(environment, TrackingEnvironment):
            raise TypeError("TrackerSubject requires the isolated tracking environment")
        root_error = environment.config.root_error
        if self.config.root_loss_response != "continue_reference" and (
            self.config.policy != "holosoma_global_superodom" or root_error.kind != "dropout"
        ):
            raise ValueError("Root-loss hold evaluation requires SuperOdom and a declared dropout")
        if root_error.kind != "none":
            if self.config.policy not in ("holosoma_global_mocap", "holosoma_global_superodom"):
                raise ValueError("Root error cases require a Global checkpoint")
            if self.config.handover_to is not None or self.config.walk_frame is not None:
                raise ValueError("Root error cases exclude policy and walking transitions")
            if root_error.kind == "dropout" and self.config.policy != "holosoma_global_superodom":
                raise ValueError("Only SuperOdom has the trained root pose validity input")
        declared_walk_frame = environment.config.motion_provenance.get("walk_frame")
        if declared_walk_frame is not None and self.config.walk_frame != declared_walk_frame:
            raise ValueError(f"This protocol requires walk_frame={declared_walk_frame}")
        if (
            environment.config.motion_provenance.get("joint_target_limits") == "plant"
            and self.config.joint_target_limits != "plant"
        ):
            raise ValueError(
                "This protocol requires joint_target_limits=plant, as in the HGPT task"
            )
        if self.config.walk_frame is not None:
            if self.config.policy != "humanoid_gpt" or self.config.handover_to is not None:
                raise ValueError("Walking transition requires HGPT without a policy handover")
            if environment.config.frames - self.config.walk_frame < 150:
                raise ValueError("Walking transition requires at least three seconds after entry")
            if environment.config.arrival is not None or environment.config.root_delay_frames:
                raise ValueError("Walking transition excludes endpoint and delayed-root cases")
        if self.config.handover_history == "executed" and self.config.handover_to != "humanoid_gpt":
            raise ValueError("Executed-history initialization is currently defined only for HGPT")
        if self.config.handover_to is not None:
            validate_reference_mode(self.config.handover_to, self.config.reference_mode)
            if self.config.handover_to == self.config.policy:
                raise ValueError("A handover requires different source and destination policies")
            if self.config.handover_frame >= environment.config.frames - 1:
                raise ValueError("A handover requires source and destination physics frames")
            if environment.config.root_delay_frames:
                raise ValueError("Qualify handover with fresh root feedback before adding delay")
        if environment.config.root_delay_frames and self.config.policy not in (
            "holosoma_global_mocap",
            "holosoma_global_superodom",
        ):
            raise ValueError("Root-delay cases apply to the Global inference path")

    def run(
        self, inputs: str, env: RunningEnvironment, run_dir: Path, *, timeout_s: float
    ) -> Trajectory:
        if not isinstance(env, TrackingRun):
            raise TypeError("Expected a TrackingRun")
        model, data = env.backend.model, env.backend.data
        bounds = None
        effort_bounds = None
        if self.config.joint_target_limits != "native":
            joints = [model.joint(f"main/{name}").id for name in JOINT_NAMES]
            bounds = model.jnt_range[joints]
            if not np.all(model.jnt_limited[joints]) or not np.isfinite(bounds).all():
                raise ValueError("Plant target limits require finite ranges for all 29 joints")
            if self.config.joint_target_limits == "preserve_pd":
                effort_bounds = model.jnt_actfrcrange[joints]
                if not np.all(model.jnt_actfrclimited[joints]):
                    raise ValueError("PD conversion requires declared joint effort limits")

        def encode(command: MotorTargets) -> MotorTargets:
            if bounds is None:
                return command
            if effort_bounds is None:
                return replace(command, q=np.clip(command.q, *bounds.T))
            target, velocity, effort = bounded_pd_command(
                command.q,
                command.dq,
                command.kp,
                command.kd,
                command.tau,
                bounds,
                env.velocity_bounds,
                effort_bounds,
            )
            return replace(command, q=target, dq=velocity, tau=effort)

        steps = round(0.02 / model.opt.timestep)
        if not np.isclose(steps * model.opt.timestep, 0.02):
            raise ValueError("Physics timestep must divide the policy interval")
        with ExitStack() as resources:
            policy = load_policy(
                self.config.policy,
                env,
                reference_mode=self.config.reference_mode,
                root_loss_response=self.config.root_loss_response,
            )
            resources.callback(policy.close)
            walker = None
            walk_manifest = None
            if self.config.walk_frame is not None:
                path = hgpt_models.MODEL_DIR / hgpt_models.WALK_MODEL
                walker = Walker(path)
                walk_manifest = {
                    "frame": self.config.walk_frame,
                    "posture": self.config.walk_posture,
                    "models": {str(path): sha256(path)},
                    "command": [0.25, 0.0, 0.0],
                    "scope": "native HGPT transition physics; not coordinator or operator input",
                    "history": "cold walker, as on first entry in the existing task",
                }
            candidate = None
            if self.config.handover_to is not None:
                candidate = load_policy(
                    self.config.handover_to,
                    env,
                    reference_mode=self.config.reference_mode,
                    start_frame=self.config.handover_frame,
                )
                resources.callback(candidate.close)
            manifest = json.loads(env.artifacts["manifest"].read_text())
            manifest.update(policy.manifest)
            manifest["reference_mode"] = (
                "dense_to_walk" if walker is not None else self.config.reference_mode
            )
            manifest["arm_contact_limit_n"] = self.config.arm_contact_limit_n
            manifest["joint_target_limits"] = self.config.joint_target_limits
            manifest["pd_encoding"] = (
                "bounded_position_velocity_effort_v2" if effort_bounds is not None else None
            )
            manifest["walk_transition"] = walk_manifest
            manifest["track"] = (
                f"matched robot-motion fidelity with {self.config.reference_mode} input; "
                "not live controls/cameras or tote success"
            )
            if self.config.root_loss_response != "continue_reference":
                manifest["track"] = (
                    "root-loss protective-response experiment; reference progress cancelled; "
                    "motion-fidelity scores do not establish tracking or runtime recovery"
                )
            if walker is not None:
                manifest["track"] = (
                    "HGPT tracking-to-walking physics; fidelity scored only before walking; "
                    "not coordinator, operator, contact/payload or real-time acceptance"
                )
            if candidate is not None:
                manifest["policy"] = f"{self.config.policy} -> {self.config.handover_to}"
                manifest["handover"] = {
                    "frame": self.config.handover_frame,
                    "destination": candidate.manifest,
                    "history": self.config.handover_history,
                    "reference": "continuous original frame index; destination native alignment",
                    "model_loading": "both policies loaded before any physics advances",
                    "scope": "offline native inference transfer, not coordinator or operator acceptance",
                    "limits": HANDOVER_LIMITS,
                }
            env.artifacts["manifest"].write_text(json.dumps(manifest, indent=2) + "\n")
            trace = env.store.stream("tracking", dict, codec="pickle")
            rows, history = [], []
            issued: list[MotorTargets] = []
            failure = None
            previous: MotorTargets | None = None
            handover = None
            walk_transition = None
            walk_posture = None
            walk_entry_position = None
            walk_forward = None
            deadline = time.perf_counter() + timeout_s
            reference_ids = [env.motion.body_names.index(n) for n in KEYPOINT_NAMES]
            endpoint = env.settings.arrival
            observer = (
                ArrivalObserver(
                    model,
                    bodies=[f"main/{name}" for name in endpoint.body_names],
                    positions=endpoint.positions,
                    quaternions=endpoint.orientations,
                )
                if endpoint is not None
                else None
            )
            gate = None
            arrival = None
            arrival_sample = None
            rejected_command: dict[str, Any] | None = None
            for frame in range(env.settings.frames):
                if time.perf_counter() >= deadline:
                    failure = "evaluation deadline"
                    break
                state = read_state(model, data, env.joint_q, env.joint_v, env.body_ids[0])
                history.append(state)
                sampled_root = history[max(0, frame - env.settings.root_delay_frames)]
                root_phase = "baseline"
                if env.settings.root_error.kind != "none":
                    sampled_root, root_phase = perturb_root(history, frame, env.settings.root_error)
                started = time.perf_counter()
                primed_frames = 0
                if (
                    candidate is not None
                    and frame == self.config.handover_frame
                    and self.config.handover_history == "executed"
                ):
                    if candidate.prime is None:
                        raise ValueError("Destination cannot consume executed history")
                    primed_frames = candidate.prime(history, issued)
                owner = policy
                if candidate is not None and frame >= self.config.handover_frame:
                    owner = candidate
                if walker is not None and frame >= cast("int", self.config.walk_frame):
                    if frame == self.config.walk_frame:
                        if previous is None:
                            raise RuntimeError("Walking transition has no previous command")
                        if self.config.walk_posture == "bounded":
                            walk_posture = WalkPostureTransition(previous.q)
                        walk_entry_position = state.position.copy()
                        matrix = Rotation.from_quat(state.quat, scalar_first=True).as_matrix()
                        yaw = np.arctan2(matrix[1, 0], matrix[0, 0])
                        walk_forward = np.array([np.cos(yaw), np.sin(yaw), 0.0])
                    target = walker.step(
                        state.q.astype(np.float32),
                        state.dq.astype(np.float32),
                        state.quat,
                        state.gyro.astype(np.float32),
                        np.array([0.25, 0.0, 0.0], dtype=np.float32),
                    )
                    kp, kd = WALK_KP, WALK_KD
                    if walk_posture is not None:
                        target, kp, kd = walk_posture.apply(target, float(data.time))
                    command = MotorTargets(
                        target.astype(np.float64),
                        np.zeros(29),
                        np.zeros(29),
                        kp.astype(np.float64),
                        kd.astype(np.float64),
                    )
                else:
                    command = owner.step(frame, state, sampled_root)
                raw_target = command.q.copy()
                raw_velocity, raw_effort = command.dq.copy(), command.tau.copy()
                try:
                    command = encode(command)
                except ValueError as error:
                    failure = f"PD command rejected: {error}"
                    rejected_command = {
                        "frame": frame,
                        "reason": str(error),
                        "q": state.q.tolist(),
                        "dq": state.dq.tolist(),
                        "raw_target": command.q.tolist(),
                        "kp": command.kp.tolist(),
                        "kd": command.kd.tolist(),
                        "velocity_target": command.dq.tolist(),
                        "velocity_command_bounds": env.velocity_bounds.tolist(),
                        "feedforward_effort": command.tau.tolist(),
                    }
                    if bounds is not None and effort_bounds is not None:
                        equivalent = command.tau + command.kp * (
                            command.q - np.clip(command.q, *bounds.T)
                        )
                        rejected_command["equivalent_feedforward_effort"] = equivalent.tolist()
                        rejected_command["violations"] = [
                            {
                                "joint": JOINT_NAMES[i],
                                "required_nm": float(equivalent[i]),
                                "limits_nm": effort_bounds[i].tolist(),
                            }
                            for i in np.flatnonzero(
                                (equivalent < effort_bounds[:, 0])
                                | (equivalent > effort_bounds[:, 1])
                            )
                        ]
                    break
                inference_ms = (time.perf_counter() - started) * 1000
                if walker is not None and frame == self.config.walk_frame:
                    assert previous is not None
                    continuation = encode(policy.step(frame, state, sampled_root))
                    walk_transition = command_transfer(
                        previous, command, continuation, state, model
                    )
                    walk_transition.update(walk_manifest or {})
                if candidate is not None and frame == self.config.handover_frame:
                    if previous is None:
                        raise RuntimeError("Handover has no outgoing motor command")
                    continuation = encode(policy.step(frame, state, sampled_root))
                    handover = command_transfer(previous, command, continuation, state, model)
                    handover["frame"] = frame
                    handover["source"] = self.config.policy
                    handover["destination"] = self.config.handover_to
                    handover["history"] = self.config.handover_history
                    handover["primed_frames"] = primed_frames
                actual = data.xpos[list(env.body_ids)].copy()
                desired = env.motion.positions[frame, reference_ids]
                actual_rotations = Rotation.from_quat(
                    data.xquat[list(env.body_ids)], scalar_first=True
                )
                desired_rotations = Rotation.from_quat(
                    env.motion.orientations[frame, reference_ids], scalar_first=True
                )
                angle_errors = (desired_rotations.inv() * actual_rotations).magnitude()
                relative_wrists = actual_rotations[0].inv().apply(actual[[4, 5]] - actual[0])
                desired_relative_wrists = (
                    desired_rotations[0].inv().apply(desired[[4, 5]] - desired[0])
                )
                contacts = arm_contacts(model, data)
                if endpoint is not None and observer is not None and frame >= endpoint.start_frame:
                    if gate is None:
                        gate = ArrivalGate(
                            start_time=float(data.time),
                            bodies=len(endpoint.body_names),
                            limits=endpoint.limits,
                        )
                    arrival_sample = observer.sample(data)
                    arrival = gate.update(
                        arrival_sample,
                        reference_finished=frame >= endpoint.reference_finished_frame,
                    )
                reference_control = owner.status() if owner.status is not None else {}
                row = {
                    "frame": frame,
                    "sim_time": float(data.time),
                    "q": state.q.tolist(),
                    "dq": state.dq.tolist(),
                    "pose": np.r_[state.position, state.quat].tolist(),
                    "qpos": data.qpos.tolist(),
                    "qvel": data.qvel.tolist(),
                    "actuator_effort": data.qfrc_actuator[env.joint_v].tolist(),
                    "reference_q": env.motion.joints[frame].tolist(),
                    "reference_orientations": env.motion.orientations[
                        frame, reference_ids
                    ].tolist(),
                    "root_input_frame": max(0, frame - env.settings.root_delay_frames)
                    if sampled_root.root_valid
                    else env.settings.root_error.start_frame - 1,
                    "root_orientation_frame": max(0, frame - env.settings.root_delay_frames),
                    "root_input_pose": np.r_[sampled_root.position, sampled_root.quat].tolist(),
                    "root_input_valid": sampled_root.root_valid,
                    "root_error_phase": root_phase,
                    "reference_control": reference_control,
                    "root_speed_m_s": float(np.linalg.norm(state.velocity)),
                    "angular_speed_rad_s": float(np.linalg.norm(state.gyro)),
                    "joint_speed_rad_s": float(np.max(np.abs(state.dq))),
                    "root_input_velocity": sampled_root.velocity.tolist(),
                    "root_input_position_error_m": float(
                        np.linalg.norm(sampled_root.position - state.position)
                    ),
                    "root_input_orientation_error_rad": float(
                        (
                            Rotation.from_quat(sampled_root.quat, scalar_first=True).inv()
                            * Rotation.from_quat(state.quat, scalar_first=True)
                        ).magnitude()
                    ),
                    "world_keypoints": actual.tolist(),
                    "world_orientations": data.xquat[list(env.body_ids)].tolist(),
                    "reference_keypoints": desired.tolist(),
                    "target": command.q.tolist(),
                    "raw_target": raw_target.tolist(),
                    "clipped_joints": np.flatnonzero(command.q != raw_target).tolist(),
                    "target_velocity": command.dq.tolist(),
                    "raw_target_velocity": raw_velocity.tolist(),
                    "raw_feedforward_effort": raw_effort.tolist(),
                    "feedforward_effort": command.tau.tolist(),
                    "active_policy": self.config.handover_to
                    if owner is candidate
                    else self.config.policy,
                    "reference_mode": reference_control["root_loss_response"]
                    if reference_control.get("phase") == "root_hold"
                    else "walk"
                    if walker is not None and frame >= cast("int", self.config.walk_frame)
                    else self.config.reference_mode,
                    "handover": handover if frame == self.config.handover_frame else None,
                    "contacts": contacts,
                    "arm_contact_force_n": max(
                        (item["normal_force_n"] for item in contacts), default=0.0
                    ),
                    "arrival_sample": asdict(arrival_sample)
                    if arrival_sample is not None
                    else None,
                    "arrival": asdict(arrival) if arrival is not None else None,
                    "kp": command.kp.tolist(),
                    "kd": command.kd.tolist(),
                    "inference_ms": inference_ms,
                    "action_jump_rad": float(np.max(np.abs(command.q - previous.q)))
                    if previous is not None
                    else 0.0,
                    "joint_error_sq": float(np.mean((state.q - env.motion.joints[frame]) ** 2)),
                    "root_error_sq": float(np.sum((actual[0] - desired[0]) ** 2)),
                    "root_orientation_error_sq": float(angle_errors[0] ** 2),
                    "wrist_orientation_error_sq": float(np.mean(angle_errors[[4, 5]] ** 2)),
                    "relative_wrist_error_sq": float(
                        np.mean(np.sum((relative_wrists - desired_relative_wrists) ** 2, axis=1))
                    ),
                    "wrist_error_sq": float(
                        np.mean(np.sum((actual[[4, 5]] - desired[[4, 5]]) ** 2, axis=1))
                    ),
                }
                trace.append(row, ts=frame * 0.02)
                rows.append(row)
                previous = deepcopy(command)
                issued.append(previous)
                if state.position[2] < DENSE_LIMITS["pelvis_height_min_m"]:
                    failure = "pelvis below minimum height"
                elif np.max(np.abs(state.dq)) > DENSE_LIMITS["joint_velocity_max_rad_s"]:
                    failure = "joint velocity cutoff"
                elif (
                    self.config.arm_contact_limit_n is not None
                    and row["arm_contact_force_n"] > self.config.arm_contact_limit_n
                ):
                    failure = "arm contact cutoff"
                elif arrival is not None and arrival.state == "failed":
                    failure = arrival.reason
                if failure:
                    break
                env.backend.advance(
                    steps,
                    [
                        JointTargets(
                            "main",
                            JOINT_NAMES,
                            position=tuple(command.q),
                            velocity=tuple(command.dq),
                            effort=tuple(command.tau),
                            kp=tuple(command.kp),
                            kd=tuple(command.kd),
                        ),
                        *env.gripper_commands,
                    ],
                )
            if not rows:
                raise RuntimeError(f"No evaluated frames: {failure}")
            if endpoint is not None and (arrival is None or arrival.state != "arrived"):
                failure = failure or "Physical endpoint arrival was not completed"
            if walk_transition is not None:
                assert walk_entry_position is not None and walk_forward is not None
                walk_transition["forward_distance_m"] = float(
                    (np.asarray(rows[-1]["pose"][:3]) - walk_entry_position) @ walk_forward
                )
                walk_transition["tracking_joint_rmse_rad"] = float(
                    np.sqrt(
                        np.mean([row["joint_error_sq"] for row in rows[: self.config.walk_frame]])
                    )
                )
            fidelity_rows = rows[: self.config.walk_frame] if walker is not None else rows
            metrics = {
                "policy": self.config.policy,
                "reference_mode": manifest["reference_mode"],
                "fidelity_frames": len(fidelity_rows),
                "arm_contact_limit_n": self.config.arm_contact_limit_n,
                "joint_target_limits": self.config.joint_target_limits,
                "clipped_frames": sum(bool(row["clipped_joints"]) for row in rows),
                "handover": handover,
                "walk_transition": walk_transition,
                "root_error": env.settings.root_error.model_dump(mode="json"),
                "root_error_phases": {
                    phase: {
                        "frames": len(samples),
                        "root_rmse_m": float(
                            np.sqrt(np.mean([r["root_error_sq"] for r in samples]))
                        ),
                        "wrist_rmse_m": float(
                            np.sqrt(np.mean([r["wrist_error_sq"] for r in samples]))
                        ),
                        "max_action_jump_rad": max(r["action_jump_rad"] for r in samples),
                        "max_input_position_error_m": max(
                            r["root_input_position_error_m"] for r in samples
                        ),
                    }
                    for phase in dict.fromkeys(r["root_error_phase"] for r in rows)
                    if (samples := [r for r in rows if r["root_error_phase"] == phase])
                },
                "failure": failure,
                "rejected_command": rejected_command,
                "arrival_required": endpoint is not None,
                "arrival": asdict(arrival) if arrival is not None else None,
                "final_arrival_sample": asdict(arrival_sample)
                if arrival_sample is not None
                else None,
                "frames": len(rows),
                "required_frames": env.settings.frames,
                "min_pelvis_height_m": min(r["pose"][2] for r in rows),
                "peak_joint_velocity_rad_s": max(max(map(abs, r["dq"])) for r in rows),
                "max_action_jump_rad": max(r["action_jump_rad"] for r in rows),
                "peak_arm_contact_force_n": max(r["arm_contact_force_n"] for r in rows),
                "inference_ms_p95": float(np.percentile([r["inference_ms"] for r in rows], 95)),
                "inference_ms_p99": float(np.percentile([r["inference_ms"] for r in rows], 99)),
                "joint_rmse_rad": float(
                    np.sqrt(np.mean([r["joint_error_sq"] for r in fidelity_rows]))
                ),
                "root_rmse_m": float(np.sqrt(np.mean([r["root_error_sq"] for r in fidelity_rows]))),
                "wrist_rmse_m": float(
                    np.sqrt(np.mean([r["wrist_error_sq"] for r in fidelity_rows]))
                ),
                "relative_wrist_rmse_m": float(
                    np.sqrt(np.mean([r["relative_wrist_error_sq"] for r in fidelity_rows]))
                ),
                "root_orientation_rmse_rad": float(
                    np.sqrt(np.mean([r["root_orientation_error_sq"] for r in fidelity_rows]))
                ),
                "wrist_orientation_rmse_rad": float(
                    np.sqrt(np.mean([r["wrist_orientation_error_sq"] for r in fidelity_rows]))
                ),
            }
            env.artifacts["metrics"].write_text(json.dumps(metrics, indent=2) + "\n")
            trajectory = TrajectoryBuilder(inputs, name="TrackerSubject")
            trajectory.event(json.dumps(metrics))
            return trajectory.build("answer")
