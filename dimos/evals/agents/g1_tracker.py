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
from dataclasses import dataclass
import json
from pathlib import Path
import time
from typing import Any, Literal, cast

from holosoma_inference.tracking.reference import ReferenceMotion
import mujoco
import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.control.holosoma import models as holosoma_models
from dimos.control.holosoma.kinematics import KeypointKinematics
from dimos.control.holosoma.policy import (
    JOINT_NAMES,
    KEYPOINT_NAMES,
    MotorTargets,
    RootState,
    Tracker as Holosoma,
)
from dimos.control.humanoid_gpt import models as hgpt_models
from dimos.control.humanoid_gpt.constants import BASE_KDs, BASE_KPs
from dimos.control.humanoid_gpt.policy import Reference, Tracker as HumanoidGPT
from dimos.control.sonic import models as sonic_models
from dimos.control.sonic.sonic_pipeline import ONNX_TO_DDS, SONIC_KD, SONIC_KP, SonicPipeline
from dimos.control.sonic.streamed_motion import StreamedMotion
from dimos.evals.agents.base import EvalSubject, SubjectConfig
from dimos.evals.agents.lib.trajectory_builder import TrajectoryBuilder
from dimos.evals.environments.base import Environment
from dimos.evals.environments.g1_tracking import (
    DENSE_LIMITS,
    TrackingEnvironment,
    TrackingRun,
    sha256,
)
from dimos.evals.environments.lib.g1_plant import arm_contacts
from dimos.evals.types import RunningEnvironment, Trajectory
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.sim2.sim import JointCommand

PolicyName = Literal[
    "sonic", "humanoid_gpt", "holosoma_local", "holosoma_global_mocap", "holosoma_global_superodom"
]
ReferenceMode = Literal["dense", "three_point"]


class TrackerSubjectConfig(SubjectConfig):
    policy: PolicyName = "holosoma_local"
    reference_mode: ReferenceMode = "dense"


def validate_reference_mode(policy: PolicyName, mode: ReferenceMode) -> None:
    if mode == "three_point" and policy not in (
        "holosoma_global_mocap",
        "holosoma_global_superodom",
    ):
        raise ValueError("Matched three-point references require a Holosoma Global subject")


@dataclass(frozen=True)
class State:
    q: NDArray[np.float64]
    dq: NDArray[np.float64]
    quat: NDArray[np.float64]
    gyro: NDArray[np.float64]
    position: NDArray[np.float64]
    velocity: NDArray[np.float64]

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


def load_policy(
    name: PolicyName, env: TrackingRun, *, reference_mode: ReferenceMode = "dense"
) -> Policy:
    validate_reference_mode(name, reference_mode)
    motion = env.motion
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
        kinematics = KeypointKinematics() if reference_mode == "three_point" else None

        def holosoma_step(frame: int, state: State, root: State) -> MotorTargets:
            sparse = (
                motion.three_point(frame, tracker.native.lookahead_offsets)
                if kinematics is not None
                else None
            )
            tracker.set_reference(reference, frame, sparse=sparse)
            return tracker.step(
                state.q,
                state.dq,
                root.quat,
                state.gyro,
                elapsed_seconds=frame * 0.02,
                root=RootState(root.position, root.velocity) if variant != "local" else None,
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
            },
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

        return Policy(
            hgpt_step,
            lambda: None,
            {
                "policy": name,
                "models": {str(path): sha256(path)},
                "history": "repeat_first",
                "reference": "matched dense poses; no HGPT clip low-pass filtering",
            },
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
            joint_pos=motion.joints[:, ONNX_TO_DDS].astype(np.float32),
            joint_vel=motion.velocities[:, ONNX_TO_DDS].astype(np.float32),
            root_quat=motion.orientations[:, pelvis].astype(np.float32),
            smpl_joints=None,
            smpl_pose=None,
            encode_mode=0,
            timesteps=len(motion.joints),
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
        steps = round(0.02 / model.opt.timestep)
        if not np.isclose(steps * model.opt.timestep, 0.02):
            raise ValueError("Physics timestep must divide the policy interval")
        policy = load_policy(self.config.policy, env, reference_mode=self.config.reference_mode)
        try:
            manifest = json.loads(env.artifacts["manifest"].read_text())
            manifest.update(policy.manifest)
            manifest["reference_mode"] = self.config.reference_mode
            manifest["track"] = (
                f"matched robot-motion fidelity with {self.config.reference_mode} input; "
                "not live controls/cameras or tote success"
            )
            env.artifacts["manifest"].write_text(json.dumps(manifest, indent=2) + "\n")
            trace = env.store.stream("tracking", dict, codec="pickle")
            rows, history = [], []
            failure = None
            previous = None
            deadline = time.perf_counter() + timeout_s
            reference_ids = [env.motion.body_names.index(n) for n in KEYPOINT_NAMES]
            for frame in range(env.settings.frames):
                if time.perf_counter() >= deadline:
                    failure = "evaluation deadline"
                    break
                state = read_state(model, data, env.joint_q, env.joint_v, env.body_ids[0])
                history.append(state)
                sampled_root = history[max(0, frame - env.settings.root_delay_frames)]
                started = time.perf_counter()
                command = policy.step(frame, state, sampled_root)
                inference_ms = (time.perf_counter() - started) * 1000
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
                    "root_input_frame": max(0, frame - env.settings.root_delay_frames),
                    "root_input_pose": np.r_[sampled_root.position, sampled_root.quat].tolist(),
                    "world_keypoints": actual.tolist(),
                    "world_orientations": data.xquat[list(env.body_ids)].tolist(),
                    "reference_keypoints": desired.tolist(),
                    "target": command.q.tolist(),
                    "contacts": contacts,
                    "arm_contact_force_n": max(
                        (item["normal_force_n"] for item in contacts), default=0.0
                    ),
                    "kp": command.kp.tolist(),
                    "kd": command.kd.tolist(),
                    "inference_ms": inference_ms,
                    "action_jump_rad": float(np.max(np.abs(command.q - previous)))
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
                previous = command.q.copy()
                if state.position[2] < DENSE_LIMITS["pelvis_height_min_m"]:
                    failure = "pelvis below minimum height"
                elif np.max(np.abs(state.dq)) > DENSE_LIMITS["joint_velocity_max_rad_s"]:
                    failure = "joint velocity cutoff"
                if failure:
                    break
                env.backend.advance(
                    steps,
                    [
                        JointCommand(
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
                raise RuntimeError("No evaluated frames")
            metrics = {
                "policy": self.config.policy,
                "reference_mode": self.config.reference_mode,
                "failure": failure,
                "frames": len(rows),
                "required_frames": env.settings.frames,
                "min_pelvis_height_m": min(r["pose"][2] for r in rows),
                "peak_joint_velocity_rad_s": max(max(map(abs, r["dq"])) for r in rows),
                "max_action_jump_rad": max(r["action_jump_rad"] for r in rows),
                "peak_arm_contact_force_n": max(r["arm_contact_force_n"] for r in rows),
                "inference_ms_p95": float(np.percentile([r["inference_ms"] for r in rows], 95)),
                "inference_ms_p99": float(np.percentile([r["inference_ms"] for r in rows], 99)),
                "joint_rmse_rad": float(np.sqrt(np.mean([r["joint_error_sq"] for r in rows]))),
                "root_rmse_m": float(np.sqrt(np.mean([r["root_error_sq"] for r in rows]))),
                "wrist_rmse_m": float(np.sqrt(np.mean([r["wrist_error_sq"] for r in rows]))),
                "relative_wrist_rmse_m": float(
                    np.sqrt(np.mean([r["relative_wrist_error_sq"] for r in rows]))
                ),
                "root_orientation_rmse_rad": float(
                    np.sqrt(np.mean([r["root_orientation_error_sq"] for r in rows]))
                ),
                "wrist_orientation_rmse_rad": float(
                    np.sqrt(np.mean([r["wrist_orientation_error_sq"] for r in rows]))
                ),
            }
            env.artifacts["metrics"].write_text(json.dumps(metrics, indent=2) + "\n")
            trajectory = TrajectoryBuilder(inputs, name="TrackerSubject", model=self.config.policy)
            trajectory.step(
                message=json.dumps(metrics),
                request=env.artifacts["manifest"],
                response=env.artifacts["metrics"],
            )
            return trajectory.build("answer")
        finally:
            policy.close()
