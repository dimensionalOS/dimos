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

"""Native Global reach comparison, using the shipped finite world reference.

No coordinator, workers, network IO or clock patches. The separate operator
suite must establish RPC, lease, gripper-button and headset acceptance.

Optional ``refinement=bounded_position`` applies settled wrist-error feedback
to the native reference, with a fixed physical goal and cumulative offset cap.
It is a separately labelled reference strategy, not an automatic runtime fix.
"""

from dataclasses import asdict, replace
import json
from pathlib import Path
import time
from typing import Any, Literal

from holosoma_inference.tracking.reference import ReferenceMotion
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from dimos.control.holosoma import models
from dimos.control.holosoma.policy import (
    CONTROL_RATE,
    JOINT_NAMES,
    KeypointPoses,
    RootState,
    SparseReference,
    Tracker,
)
from dimos.evals.agents.base import EvalSubject, SubjectConfig
from dimos.evals.agents.g1_tracker import read_state
from dimos.evals.agents.lib.trajectory_builder import TrajectoryBuilder
from dimos.evals.environments.base import Environment
from dimos.evals.environments.g1_reach import (
    ARM_CONTACT_LIMIT_N,
    GRIPPER_OPENING,
    PREPARE_SECONDS,
    PROTOCOLS,
    REFINEMENT,
    ReachEnvironment,
    ReachRun,
    approach_targets,
    stage_limits,
)
from dimos.evals.environments.g1_tracking import DENSE_LIMITS, sha256
from dimos.evals.environments.lib.arrival import ArrivalGate, ArrivalObserver
from dimos.evals.environments.lib.g1_plant import arm_contacts, hold_grippers
from dimos.evals.types import RunningEnvironment, Trajectory
from dimos.robot.unitree.g1.keypoint_kinematics import KeypointKinematics
from dimos.robot.unitree.g1.motion_trajectory import WorldTrajectory, refine_wrist_positions
from dimos.robot.unitree.g1.policy_commands import bounded_pd_command
from dimos.sim2.projection import JointTargets


class ReachSubjectConfig(SubjectConfig):
    variant: Literal["global_mocap", "global_superodom"] = "global_superodom"
    refinement: Literal["none", "bounded_position"] = "none"
    reference_mode: Literal["three_point", "two_point"] = "three_point"


def hold_open_grippers(model: mujoco.MjModel, data: mujoco.MjData) -> list[JointTargets]:
    """Constant-opening physics fixture with the declared Dex transmission/gains.

    Set the initial fingers to their held target; no opening/closing movement is
    tested here. Dynamic gripper validation must use Dex1Sim.write separately.
    """
    return list(hold_grippers(model, data, GRIPPER_OPENING))


class ReachSubject(EvalSubject):
    config: ReachSubjectConfig

    def preflight(self, environment: Environment) -> None:
        if not isinstance(environment, ReachEnvironment) or self.config.modules:
            raise ValueError("ReachSubject requires isolated ReachEnvironment without modules")
        models.setup_models(variants=[self.config.variant], check=True)

    def run(
        self, inputs: str, env: RunningEnvironment, run_dir: Path, *, timeout_s: float
    ) -> Trajectory:
        if not isinstance(env, ReachRun):
            raise TypeError("ReachSubject requires ReachRun")
        deadline = time.monotonic() + timeout_s
        plant = env.plant
        backend = plant.backend
        model, data = backend.model, backend.data
        root = plant.body_ids[0]
        path = models.model_path(self.config.variant)
        tracker = Tracker(path, self.config.variant)
        kinematics = KeypointKinematics()
        order = [tracker.contract.dof_names.index(name) for name in JOINT_NAMES]
        default = np.asarray(tracker.contract.default_joint_pos)[order]
        data.qpos[plant.joint_q] = default + np.random.default_rng(env.settings.seed).normal(
            0, env.settings.initial_joint_noise_rad, 29
        )
        root_adr = model.jnt_qposadr[model.body_jntadr[root]]
        data.qpos[root_adr : root_adr + 7] = [
            0.20,
            0.08,
            0.79,
            *Rotation.from_euler("z", np.pi).as_quat(scalar_first=True),
        ]
        data.qvel[:] = 0
        fingers = hold_open_grippers(model, data)
        mujoco.mj_forward(model, data)
        initial = read_state(model, data, plant.joint_q, plant.joint_v, root)
        reference = ReferenceMotion(
            joint_pos=default[None].copy(),
            joint_vel=np.zeros((1, 29)),
            anchor_quat_w=initial.quat[None].copy(),
            anchor_pos_w=initial.position[None].copy(),
            fps=CONTROL_RATE,
        )
        joints = [model.joint(f"main/{name}").id for name in JOINT_NAMES]
        limits = model.jnt_range[joints]
        effort_limits = model.jnt_actfrcrange[joints]
        if not np.all(model.jnt_limited[joints]) or not np.all(model.jnt_actfrclimited[joints]):
            raise ValueError("Reach evaluation requires declared joint position and effort limits")
        refine = self.config.refinement == "bounded_position"
        protocol = PROTOCOLS[env.settings.scenario]
        arrival_limits = stage_limits(refine, env.settings.scenario)
        manifest = json.loads(env.artifacts["manifest"].read_text())
        manifest.update(
            policy=f"holosoma_{self.config.variant}",
            reference_mode=self.config.reference_mode,
            reference_strategy="finite_world_approach",
            model_sha256=sha256(path),
            model_path=str(path),
            history="zero_pad",
            initial_qpos=data.qpos.tolist(),
            initial_qvel=data.qvel.tolist(),
            joint_target_limits=limits.tolist(),
            joint_target_limit_source="composed plant joint ranges",
            joint_target_encoding="preserve_pd",
            pd_encoding="bounded_position_velocity_effort_v2",
            velocity_command_bounds=plant.velocity_bounds.tolist(),
            velocity_command_limit_source="composed G1 coordinator connection declaration",
            feedforward_effort_limits=effort_limits.tolist(),
            scenario=env.settings.scenario,
            refinement=self.config.refinement,
            refinement_limits=asdict(REFINEMENT) if refine else None,
            arrival_limits=[asdict(value) for value in arrival_limits],
        )
        env.artifacts["manifest"].write_text(json.dumps(manifest, indent=2) + "\n")
        steps = round(1 / CONTROL_RATE / model.opt.timestep)
        if not np.isclose(steps * model.opt.timestep, 1 / CONTROL_RATE):
            raise ValueError("Physics timestep must divide the policy timestep")
        tote = model.body("/apartment/tote_sand").id
        trace = env.store.stream("reach", dict, codec="pickle")
        rows: list[dict[str, Any]] = []
        completed: list[str] = []
        targets: tuple[KeypointPoses, ...] | None = None
        trajectory: WorldTrajectory | None = None
        observer: ArrivalObserver | None = None
        gate: ArrivalGate | None = None
        stage_start = 0.0
        reference_started = 0.0
        endpoint = np.zeros((3, 3))
        stage_corrections = 0
        corrections: list[dict[str, Any]] = []
        last_sparse: SparseReference | None = None
        next_stage = 0
        previous: np.ndarray | None = None
        failure: str | None = None
        maximum_frames = (
            round((PREPARE_SECONDS + sum(x.timeout for x in arrival_limits)) * CONTROL_RATE) + 1
        )
        for frame in range(maximum_frames):
            if time.monotonic() >= deadline:
                failure = "evaluation wall-clock deadline"
                break
            state = read_state(model, data, plant.joint_q, plant.joint_v, root)
            keypoints = kinematics.world(state.q, state.position, state.quat)
            if data.time + 1e-9 >= PREPARE_SECONDS and trajectory is None:
                if targets is None:
                    targets = approach_targets(
                        KeypointPoses(data.xpos[tote][None].copy(), data.xquat[tote][None].copy()),
                        keypoints,
                        env.settings.scenario,
                    )
                    manifest["targets"] = [asdict(target) for target in targets]
                    manifest["targets"] = [
                        {name: value.tolist() for name, value in target.items()}
                        for target in manifest["targets"]
                    ]
                    env.artifacts["manifest"].write_text(json.dumps(manifest, indent=2) + "\n")
                target = targets[next_stage]
                # Preserve the last executed reference across stages, including
                # any correction bias. Recapturing measured FK would drop it.
                start = (
                    KeypointPoses(last_sparse.positions[0], last_sparse.orientations[0])
                    if last_sparse is not None
                    else keypoints
                )
                trajectory = WorldTrajectory(
                    start, target.positions, target.orientations, protocol.durations[next_stage]
                )
                if trajectory.peak_linear_speed > 0.25 or trajectory.peak_angular_speed > 1.0:
                    failure = "prescribed reference exceeds runtime trajectory speed limits"
                    break
                stage_start = float(data.time)
                reference_started = stage_start
                endpoint = target.positions.copy()
                stage_corrections = 0
                gate = ArrivalGate(
                    start_time=stage_start,
                    bodies=len(protocol.observed_keypoints),
                    limits=arrival_limits[next_stage],
                )
                observer = ArrivalObserver(
                    model,
                    bodies=[
                        model.body(plant.body_ids[i]).name for i in protocol.observed_keypoints
                    ],
                    positions=target.positions[: len(protocol.observed_keypoints)].tolist(),
                    quaternions=target.orientations[: len(protocol.observed_keypoints)].tolist(),
                )
            elapsed = float(data.time) - reference_started
            sparse = (
                trajectory.window(elapsed, tracker.native.lookahead_offsets) if trajectory else None
            )
            if sparse is not None:
                # Only visibility changes. Keep the physical goals, six-body
                # window and arrival/contact gates identical across modes.
                sparse = replace(sparse, mode=self.config.reference_mode)
            tracker.set_reference(reference, 0, sparse=sparse)
            started = time.perf_counter()
            command = tracker.step(
                state.q,
                state.dq,
                state.quat,
                state.gyro,
                elapsed_seconds=frame / CONTROL_RATE,
                root=RootState(state.position, state.velocity),
                keypoints=keypoints if sparse else None,
            )
            inference_ms = (time.perf_counter() - started) * 1000
            target_q, target_dq, feedforward = bounded_pd_command(
                command.q,
                command.dq,
                command.kp,
                command.kd,
                command.tau,
                limits,
                plant.velocity_bounds,
                effort_limits,
            )
            contacts = arm_contacts(model, data)
            contact_force = max((x["normal_force_n"] for x in contacts), default=0.0)
            if state.position[2] < DENSE_LIMITS["pelvis_height_min_m"]:
                failure = "pelvis below minimum height"
            elif np.max(np.abs(state.dq)) > DENSE_LIMITS["joint_velocity_max_rad_s"]:
                failure = "joint velocity cutoff"
            elif contact_force > ARM_CONTACT_LIMIT_N:
                failure = "arm contact during free-space approach"
            sample = observer.sample(data) if observer is not None else None
            result = (
                gate.update(
                    sample,
                    reference_finished=trajectory is not None
                    and elapsed + 1e-9 >= trajectory.duration,
                )
                if gate is not None and sample is not None
                else None
            )
            if result is not None and result.state == "failed":
                failure = failure or f"{protocol.stages[next_stage]}: {result.reason}"
            row = {
                "frame": frame,
                "sim_time": float(data.time),
                "stage": protocol.stages[next_stage] if trajectory else "prepare",
                "failure": failure,
                "qpos": data.qpos.tolist(),
                "qvel": data.qvel.tolist(),
                "pose": np.r_[state.position, state.quat].tolist(),
                "world_keypoints": data.xpos[list(plant.body_ids)].tolist(),
                "world_orientations": data.xquat[list(plant.body_ids)].tolist(),
                "reference_keypoints": sparse.positions[0].tolist() if sparse else None,
                "reference_orientations": sparse.orientations[0].tolist() if sparse else None,
                "reference_mode": sparse.mode if sparse else "dense_prepare",
                "target": target_q.tolist(),
                "raw_target": command.q.tolist(),
                "velocity_target": target_dq.tolist(),
                "raw_velocity_target": command.dq.tolist(),
                "feedforward_effort": feedforward.tolist(),
                "raw_feedforward_effort": command.tau.tolist(),
                "kp": command.kp.tolist(),
                "kd": command.kd.tolist(),
                "applied_ctrl": data.ctrl.tolist(),
                "applied_gain": model.actuator_gainprm[:, 0].tolist(),
                "applied_bias": model.actuator_biasprm[:, :3].tolist(),
                "contacts": contacts,
                "arm_contact_force_n": contact_force,
                "tote_pose": np.r_[data.xpos[tote], data.xquat[tote]].tolist(),
                "arrival_sample": asdict(sample) if sample is not None else None,
                "arrival_result": asdict(result) if result is not None else None,
                "reference_started_at": reference_started if trajectory else None,
                "reference_duration": trajectory.duration if trajectory else None,
                "correction": None,
                "inference_ms": inference_ms,
                "action_jump_rad": float(np.max(np.abs(target_q - previous)))
                if previous is not None
                else 0.0,
                "clipped_joints": np.flatnonzero(command.q != target_q).tolist(),
            }
            if (
                refine
                and not failure
                and trajectory is not None
                and sparse is not None
                and sample is not None
                and result is not None
                and result.state == "waiting"
                and stage_corrections < REFINEMENT.max_corrections
                and elapsed + 1e-9 >= trajectory.duration + REFINEMENT.settle
                and max(sample.position_errors[:2]) > arrival_limits[next_stage].position
                and max(sample.linear_speeds) <= arrival_limits[next_stage].linear_speed
                and max(sample.angular_speeds) <= arrival_limits[next_stage].angular_speed
            ):
                assert targets is not None
                try:
                    if max(sample.orientation_errors[:2]) > arrival_limits[next_stage].angle:
                        raise ValueError(
                            "position-only refinement cannot correct wrist orientation error"
                        )
                    proposal = refine_wrist_positions(
                        targets[next_stage].positions,
                        endpoint,
                        data.xpos[[plant.body_ids[4], plant.body_ids[5]]],
                        gain=REFINEMENT.gain,
                        max_offset=REFINEMENT.max_offset,
                    )
                    revised = WorldTrajectory(
                        KeypointPoses(sparse.positions[0], sparse.orientations[0]),
                        proposal,
                        targets[next_stage].orientations,
                        REFINEMENT.duration,
                    )
                    if revised.peak_linear_speed > 0.25 or revised.peak_angular_speed > 1.0:
                        raise ValueError("correction exceeds runtime reference speed limits")
                except ValueError as error:
                    failure = f"bounded correction rejected: {error}"
                    row["failure"] = failure
                else:
                    stage_corrections += 1
                    correction = {
                        "positions": proposal.tolist(),
                        "number": stage_corrections,
                        "offset_m": np.linalg.norm(
                            proposal[:2] - targets[next_stage].positions[:2], axis=1
                        ).tolist(),
                        "goal_errors_m": list(sample.position_errors),
                    }
                    row["correction"] = correction
                    corrections.append(
                        {
                            "stage": protocol.stages[next_stage],
                            "time": float(data.time),
                            **correction,
                        }
                    )
                    trajectory, endpoint, reference_started = revised, proposal, float(data.time)
            last_sparse = sparse
            trace.append(row, ts=float(data.time))
            rows.append(row)
            previous = target_q.copy()
            if failure:
                break
            if result is not None and result.state == "arrived":
                completed.append(protocol.stages[next_stage])
                next_stage += 1
                if next_stage == len(protocol.stages):
                    break
                trajectory, observer, gate = None, None, None
            backend.advance(
                steps,
                [
                    JointTargets(
                        "main",
                        JOINT_NAMES,
                        position=tuple(target_q),
                        velocity=tuple(target_dq),
                        effort=tuple(feedforward),
                        kp=tuple(command.kp),
                        kd=tuple(command.kd),
                    ),
                    *fingers,
                ],
            )
        if completed != list(protocol.stages) and failure is None:
            failure = "incomplete approach"
        metrics = {
            "policy": f"holosoma_{self.config.variant}",
            "seed": env.settings.seed,
            "scenario": env.settings.scenario,
            "refinement": self.config.refinement,
            "reference_mode": self.config.reference_mode,
            "corrections": corrections,
            "failure": failure,
            "completed_stages": completed,
            "frames": len(rows),
            "last_arrival": rows[-1]["arrival_sample"] if rows else None,
            "peak_arm_contact_force_n": max((r["arm_contact_force_n"] for r in rows), default=0),
            "peak_action_jump_rad": max((r["action_jump_rad"] for r in rows), default=0),
            "clipped_frames": sum(bool(r["clipped_joints"]) for r in rows),
            "joint_target_encoding": "preserve_pd",
            "max_added_feedforward_nm": max(
                (
                    float(
                        np.max(
                            np.abs(
                                np.asarray(r["feedforward_effort"])
                                - np.asarray(r["raw_feedforward_effort"])
                            )
                        )
                    )
                    for r in rows
                ),
                default=0.0,
            ),
            "inference_ms_p95": float(np.percentile([r["inference_ms"] for r in rows], 95))
            if rows
            else None,
        }
        env.artifacts["metrics"].write_text(json.dumps(metrics, indent=2) + "\n")
        result_builder = TrajectoryBuilder(inputs, name="ReachSubject", model=self.config.variant)
        result_builder.step(
            message=json.dumps(metrics),
            request=env.artifacts["manifest"],
            response=env.artifacts["metrics"],
        )
        return result_builder.build(
            "timeout" if failure == "evaluation wall-clock deadline" else "answer"
        )
