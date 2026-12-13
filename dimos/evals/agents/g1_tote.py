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

"""Run a bounded tote candidate through existing coordinator and Dex driver APIs.

Only this isolated evaluation adapter patches the control clock and replaces
network transport with synchronous delivery. It is not a live runtime adapter:
worker scheduling, camera rendering, operator inputs and wall-time execution
remain separate acceptance requirements. No trained gains or physics change.
"""

from collections.abc import Callable, Mapping, Sequence
from contextlib import ExitStack
from dataclasses import asdict
from functools import partial
import json
from pathlib import Path
import time
from typing import Any
from unittest.mock import PropertyMock, patch

import mujoco
import numpy as np
from pydantic import BaseModel, ConfigDict, Field
from scipy.spatial.transform import Rotation

from dimos.control._control_test_helpers import LocalTransport
from dimos.control.contract.limits import PD_INTERFACES
from dimos.control.coordinator import TaskConfig
from dimos.control.holosoma import models
from dimos.control.holosoma.policy import JOINT_NAMES, KeypointPoses
from dimos.control.tasks.g1_holosoma_task.g1_holosoma_task import G1HolosomaTask
from dimos.control.tick_loop import TickLoop
from dimos.evals.agents.base import EvalSubject, SubjectConfig
from dimos.evals.agents.g1_tracker import read_state
from dimos.evals.agents.lib.trajectory_builder import TrajectoryBuilder
from dimos.evals.environments.base import Environment
from dimos.evals.environments.g1_tote import (
    DESTINATION_OFFSET,
    INITIAL_ROOT_POSITION,
    OBJECT_BODY,
    SOLVES_PER_TICK,
    ToteEnvironment,
    ToteRun,
    protocol,
    recorded_walk_diagnostics,
    table_fixture,
    tote_limits,
)
from dimos.evals.environments.g1_tracking import sha256
from dimos.evals.environments.lib.gait import GaitObserver, GaitSample, measure_gait
from dimos.evals.environments.lib.tote import (
    ToteObserver,
    ToteSample,
    ToteSubstep,
    grade_tote,
    measure_tote_dynamics,
)
from dimos.evals.types import RunningEnvironment, Trajectory
from dimos.hardware.end_effectors.unitree.dex1.base import Dex1Config
from dimos.hardware.end_effectors.unitree.dex1.model import FINGER_NAMES
from dimos.hardware.end_effectors.unitree.dex1.sim import Dex1Sim
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import G1WholeBodyConnectionConfig
from dimos.robot.unitree.g1.manipulation import ObjectObservation, PoseStage, ProgramExecution
from dimos.robot.unitree.g1.tote_artifact import open_tote_candidate
from dimos.robot.unitree.g1.tote_program import (
    ToteCandidate,
    ToteFeedback,
    ToteProgram,
    placement_from_carry,
    table_stages,
    tote_stages,
)
from dimos.robot.unitree.g1.whole_body_coordinator import G1Dex1MotorCoordinator
from dimos.sim2.sim import JointCommand, read_actions


class ToteReferenceSegment(BaseModel):
    """Explicit counterfactual from a measured carry state, not task acceptance."""

    model_config = ConfigDict(extra="forbid", frozen=True)

    recording_directory: Path
    start_time: float = Field(ge=0, allow_inf_nan=False)
    motion: Path
    hold_seconds: float = Field(default=1.0, ge=0, le=3, allow_inf_nan=False)
    finish_placement: bool = False


def recorded_segment_start(
    segment: ToteReferenceSegment, model_sha256: str
) -> tuple[dict[str, Any], dict[str, Any]]:
    """Require the identical physical model and an actually recorded start."""
    manifest = json.loads((segment.recording_directory / "manifest.json").read_text())
    if manifest["plant_sha256"] != model_sha256:
        raise ValueError("Recorded carry state belongs to a different physical plant")
    with SqliteStore(path=segment.recording_directory / "recording.db", read_only=True) as store:
        rows = [row.data for row in store.streams["tote"]]
    if not rows:
        raise ValueError("Recorded carry state is empty")
    calibration_rows = rows
    ancestry = {segment.recording_directory.resolve()}
    while manifest.get("reference_segment"):
        parent = Path(manifest["reference_segment"]["recording_directory"])
        if parent.resolve() in ancestry:
            raise ValueError("Recorded carry provenance contains a cycle")
        ancestry.add(parent.resolve())
        if (
            sha256(parent / "manifest.json") != manifest["source_manifest_sha256"]
            or sha256(parent / "recording.db") != manifest["source_recording_sha256"]
        ):
            raise ValueError("Recorded carry parent evidence changed")
        manifest = json.loads((parent / "manifest.json").read_text())
        if manifest["plant_sha256"] != model_sha256:
            raise ValueError("Recorded carry parent belongs to a different physical plant")
        with SqliteStore(path=parent / "recording.db", read_only=True) as store:
            calibration_rows = [row.data for row in store.streams["tote"]]
    if not calibration_rows:
        raise ValueError("Recorded carry support calibration is empty")
    initial = min(calibration_rows, key=lambda row: abs(row["sim_time"] - 1.0))
    state = min(rows, key=lambda row: abs(row["sim_time"] - segment.start_time))
    if abs(initial["sim_time"] - 1.0) > 0.010001:
        raise ValueError("Recorded carry is missing the settled support calibration")
    if abs(state["sim_time"] - segment.start_time) > 0.010001:
        raise ValueError("Requested carry start is outside the recorded samples")
    if (
        state["phase"] not in ("carry", "carry_reference")
        or state["opening"] > 0.1
        or state["failure"]
    ):
        raise ValueError("Reference segment requires a recorded closed-gripper carry state")
    return initial, state


class ToteSubjectConfig(SubjectConfig):
    candidate: Path
    reference_segment: ToteReferenceSegment | None = None


def _read_hand(hand: Dex1Sim, _: Any) -> None:
    hand._read_motor()


def _hand_state(hand: Dex1Sim, stamp: float) -> JointState:
    """Sample both finger joints at the same physics time as body feedback."""
    names, rows = hand._world.joints(hand.namespace)
    readings = dict(zip(names, rows, strict=True))
    fingers = [readings[f"{name}_joint"] for name in FINGER_NAMES]
    return JointState(
        ts=stamp,
        name=[f"{hand.config.source}/{name}" for name in FINGER_NAMES],
        position=[float(row[0]) for row in fingers],
        velocity=[float(row[1]) for row in fingers],
    )


def _lift_wait_ticks(settings: dict[str, Any]) -> int:
    """Replay the operator's deliberation at the verified pickup boundary."""
    seconds = settings.get("lift_choice_wait_s", 0)
    if (
        isinstance(seconds, bool)
        or not isinstance(seconds, (float, int))
        or not np.isfinite(seconds)
        or seconds < 0
        or (
            seconds
            and (
                "table_fixture" not in settings
                or seconds >= settings["maximum_simulated_seconds_per_trial"]
                or abs(round(seconds * 50) - seconds * 50) > 1e-8
            )
        )
    ):
        raise ValueError(
            "A lift choice wait needs a measured table and whole 20 ms ticks within the trial"
        )
    return round(float(seconds) * 50)


def _trial_stages(
    candidate: ToteCandidate,
    initial: KeypointPoses,
    source: KeypointPoses,
    settings: dict[str, Any],
) -> tuple[PoseStage, ...]:
    if table_fixture(settings, source=source.positions[0]) is not None:
        return table_stages(
            candidate, initial, source, np.asarray(settings["destination_position"])
        )
    return tote_stages(
        candidate,
        initial,
        source,
        np.asarray(settings["destination_position"]) - source.positions[0]
        if "destination_position" in settings
        else np.asarray(DESTINATION_OFFSET),
        destination_orientation=np.asarray(settings["destination_quaternion"])
        if "destination_quaternion" in settings
        else None,
    )


def _finger_targets(commands: Mapping[str, Sequence[JointState]]) -> dict[str, float]:
    """Check both position outputs before applying either on the physics clock."""
    targets: dict[str, float] = {}
    for side in ("left", "right"):
        issued = commands.get(side, ())
        if len(issued) != 1:
            raise ValueError(f"Expected one {side} gripper command, got {len(issued)}")
        msg = issued[0]
        name = f"{side}_dex1/finger_1"
        if list(msg.name) != [name] or len(msg.position) != 1 or not np.isfinite(msg.position[0]):
            raise ValueError(f"Malformed gripper command for {name}")
        targets[f"{name}/position"] = float(msg.position[0])
    return targets


class ToteSubject(EvalSubject):
    config: ToteSubjectConfig

    def preflight(self, environment: Environment) -> None:
        if not isinstance(environment, ToteEnvironment) or self.config.modules:
            raise ValueError("ToteSubject requires isolated ToteEnvironment without modules")
        with open_tote_candidate(self.config.candidate) as artifact:
            settings = protocol(environment.config.protocol_path)
            _lift_wait_ticks(settings)
            if table_fixture(settings) is not None:
                if self.config.reference_segment is not None:
                    raise ValueError("A measured table requires a fresh pickup")
                artifact.candidate.for_table()
            elif artifact.candidate.walk is not None:
                if (
                    self.config.reference_segment is not None
                    or environment.config.tote_scale != (0.75, 2 / 3, 0.75)
                    or "destination_position" not in settings
                    or "destination_quaternion" not in settings
                ):
                    raise ValueError(
                        "Walking requires fresh pickup of the smaller tote and a counter pose"
                    )
        if self.config.reference_segment is not None:
            segment = self.config.reference_segment
            if not segment.motion.is_file():
                raise ValueError(f"Reference segment motion is missing: {segment.motion}")
            if not (segment.recording_directory / "manifest.json").is_file():
                raise ValueError("Reference segment requires a recorded plant manifest")

    def run(
        self, inputs: str, env: RunningEnvironment, run_dir: Path, *, timeout_s: float
    ) -> Trajectory:
        if not isinstance(env, ToteRun):
            raise TypeError("ToteSubject requires ToteRun")
        wall_clock = time.monotonic
        deadline = wall_clock() + timeout_s
        with ExitStack() as resources:
            artifact = resources.enter_context(open_tote_candidate(self.config.candidate))
            metrics = self._trial(
                env, artifact.candidate, resources, wall_clock, deadline, artifact.model_directory
            )
        if artifact.candidate.walk is not None and "table_fixture" not in env.task:
            metrics["walking_motion"] = recorded_walk_diagnostics(env.store)
        env.artifacts["metrics"].write_text(json.dumps(metrics, indent=2) + "\n")
        result = TrajectoryBuilder(inputs, name="ToteSubject")
        result.event(json.dumps(metrics))
        return result.build(
            "timeout" if metrics["failure"] == "evaluation wall-clock deadline" else "answer"
        )

    def _trial(
        self,
        env: ToteRun,
        candidate: ToteCandidate,
        resources: ExitStack,
        wall_clock: Callable[[], float],
        deadline: float,
        model_directory: Path,
    ) -> dict[str, Any]:
        p = env.task
        fixture = table_fixture(p)
        choice_ticks = _lift_wait_ticks(p)
        if fixture is not None:
            candidate = candidate.for_table()
        plant = env.plant
        backend = plant.backend
        model, data = backend.model, backend.data
        segment = self.config.reference_segment
        recorded_start = (
            recorded_segment_start(segment, sha256(env.artifacts["model"]))
            if segment is not None
            else None
        )
        root = plant.body_ids[0]
        clock = resources.enter_context(patch("time.perf_counter", return_value=10.0))
        resources.enter_context(patch("time.monotonic", side_effect=lambda: clock.return_value))
        resources.enter_context(patch.object(TickLoop, "start"))
        resources.enter_context(
            patch.object(TickLoop, "is_running", new_callable=PropertyMock, return_value=True)
        )
        coordinator = G1Dex1MotorCoordinator(
            instance_name="ControlCoordinator",
            tick_rate=50,
            connections=[
                G1WholeBodyConnectionConfig(
                    joint_commands={name: PD_INTERFACES for name in G1_JOINT_NAMES}
                ),
                Dex1Config(side="left", source="left_dex1"),
                Dex1Config(side="right", source="right_dex1"),
            ],
            tasks=[
                TaskConfig(
                    name="global",
                    type="g1_holosoma",
                    joint_names=G1_JOINT_NAMES,
                    auto_start=True,
                    params={
                        "simulation": True,
                        "variant": candidate.variant,
                        "gripper_sources": ("left_dex1", "right_dex1"),
                        "model_directory": model_directory,
                        "auto_arm": True,
                        "auto_dry_run": False,
                        "default_ramp_seconds": 0.0,
                        "root_frame": "episode",
                        "pelvis_frame": "pelvis",
                        **({"motion_directory": segment.motion.parent} if segment else {}),
                    },
                )
            ],
        )
        resources.callback(coordinator.stop)
        for port in [*coordinator.inputs, *coordinator.outputs]:
            coordinator.set_transport(port, LocalTransport())
        commands: list[MotorCommandArray] = []
        resources.callback(coordinator.g1_motor_command.subscribe(commands.append))
        coordinator.start()
        task = coordinator.get_task("global")
        assert isinstance(task, G1HolosomaTask)
        assert coordinator._tick_loop is not None
        rng = np.random.default_rng(env.settings.seed)
        data.qpos[plant.joint_q] = task.default_q + rng.normal(0, p["initial_joint_noise_rad"], 29)
        root_address = model.jnt_qposadr[model.body_jntadr[root]]
        data.qpos[root_address : root_address + 7] = [
            *INITIAL_ROOT_POSITION,
            *Rotation.from_euler("z", np.pi).as_quat(scalar_first=True),
        ]
        tote = model.body(OBJECT_BODY).id
        address = model.jnt_qposadr[model.body_jntadr[tote]]
        data.qpos[address : address + 2] += rng.uniform(
            -p["object_xy_noise_m"], p["object_xy_noise_m"], 2
        )
        data.qpos[address + 3 : address + 7] = Rotation.from_euler(
            "z",
            (fixture.yaw_rad if fixture else 0.0)
            + rng.uniform(-p["object_yaw_noise_rad"], p["object_yaw_noise_rad"]),
        ).as_quat(scalar_first=True)
        data.qvel[:] = 0
        if recorded_start is not None:
            data.qpos[:] = recorded_start[1]["qpos"]
            data.qvel[:] = recorded_start[1]["qvel"]
        mujoco.mj_forward(model, data)
        hands = []
        hand_commands: dict[str, list[JointState]] = {"left": [], "right": []}
        for side, state_port, command_port in (
            ("left", coordinator.left_dex1_joint_state, coordinator.left_dex1_position_command),
            ("right", coordinator.right_dex1_joint_state, coordinator.right_dex1_position_command),
        ):
            hand = Dex1Sim(
                instance_name=f"main/{side}_hand/dex1sim",
                side=side,
                source=f"{side}_dex1",
                attached_to=f"{side}_hand",
            )
            resources.callback(hand.stop)
            for port in [*hand.inputs, *hand.outputs]:
                hand.set_transport(port, LocalTransport())
            hand._world.on_frame(partial(_read_hand, hand))
            hand._world.subscribe(hand.world_observations, backend.snapshot)
            resources.callback(
                hand.world_actions.subscribe(
                    lambda message: backend.apply(read_actions(message, backend.world))
                )
            )
            resources.callback(hand.joint_state.subscribe(state_port.transport.publish))
            resources.callback(command_port.subscribe(hand_commands[side].append))
            hands.append(hand)
        observer = ToteObserver(
            model,
            object_body=OBJECT_BODY,
            support_body="world",
            robot_roots=["main/pelvis"],
            finger_bodies=(
                ("main/left_hand/finger_1", "main/left_hand/finger_2"),
                ("main/right_hand/finger_1", "main/right_hand/finger_2"),
            ),
            pelvis_body="main/pelvis",
            joint_velocity_indices=np.asarray(plant.joint_v, dtype=np.int64),
        )
        if recorded_start is not None:
            # Clearance retains the source trial's settled support surface,
            # rather than treating the airborne checkpoint as a new tabletop.
            saved = data.qpos.copy()
            data.qpos[:] = recorded_start[0]["qpos"]
            mujoco.mj_forward(model, data)
            observer.set_initial_support(data)
            data.qpos[:] = saved
            mujoco.mj_forward(model, data)
        manifest_path = env.artifacts["manifest"]
        manifest = json.loads(manifest_path.read_text())
        manifest.update(
            candidate=candidate.model_dump(mode="json"),
            candidate_sha256=sha256(self.config.candidate),
            subject_sha256=sha256(Path(__file__)),
            controller=candidate.variant,
            model_sha256=sha256(models.model_path(candidate.variant, model_directory)),
            initial_qpos=data.qpos.tolist(),
            initial_qvel=data.qvel.tolist(),
            odometry="child-frame twist; valid native world velocity checked each tick",
            control_clock="manual physics clock; monotonic/perf_counter patched only in isolated evaluator",
            gripper_control="G1Dex1MotorCoordinator position commands to Dex1Sim.write through Sim2 world actions; synchronous measured finger feedback",
        )
        record_substeps = bool(p.get("record_substeps", False))
        torque_limits = model.jnt_actfrcrange[model.dof_jntid[plant.joint_v]]
        if record_substeps:
            if not np.all(model.jnt_actfrclimited[model.dof_jntid[plant.joint_v]]):
                raise ValueError("Physics diagnostics require limited G1 joint actuators")
            manifest.update(
                dynamics_stream="tote_substeps",
                dynamics_start="settled initial support",
                gait_substeps="gait_substeps during walk only, left then right, keyed by solver interval start",
                substep_seconds=float(model.opt.timestep),
                torque_joint_names=JOINT_NAMES,
                torque_limits_nm=torque_limits.tolist(),
            )
        if segment is not None:
            manifest.update(
                track="recorded loaded segment diagnostic; not complete task or live input acceptance",
                reference_segment=segment.model_dump(mode="json"),
                reference_sha256=sha256(segment.motion),
                source_recording_sha256=sha256(segment.recording_directory / "recording.db"),
                source_manifest_sha256=sha256(segment.recording_directory / "manifest.json"),
                checkpoint_controller_history="cold policy history; measured qpos/qvel restored; no contact solver warmstart",
                checkpoint_initialization="coordinator initialization tick is completed without advancing physics; first applied body command is the selected clip",
            )
        manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
        trace = env.store.stream("tote", dict, codec="pickle")
        physical_trace = env.store.stream("tote_physics", ToteSample, codec="pickle")
        samples: list[ToteSample] = []
        substeps: list[ToteSubstep] = []
        substep_trace = (
            env.store.stream("tote_substeps", tuple, codec="pickle") if record_substeps else None
        )

        foot_trace = (
            env.store.stream("gait_substeps", tuple, codec="pickle") if record_substeps else None
        )
        foot_samples: list[GaitSample] = []

        def observe_solve(start: float, state: mujoco.MjData) -> None:
            substep = observer.substep(start, state, opening=opening)
            substeps.append(substep)
            if program is not None and program.phase == "walk":
                loaded = (
                    min(substep.finger_forces) >= 1.0
                    and substep.clearance >= p["lift_clearance_m"]
                    and substep.support_force <= p["support_force_max_during_lift_n"]
                )
                foot_samples.append(gait_observer.sample(state, loaded=loaded, solve_start=start))

        gait_observer = GaitObserver(
            model, ("main/left_ankle_roll_link", "main/right_ankle_roll_link"), floor_z=0.0
        )
        gait_samples: list[GaitSample] = []
        gait_trace = env.store.stream("gait_physics", GaitSample, codec="pickle")
        program: ToteProgram | None = None
        execution: ProgramExecution | None = None
        failure: str | None = None
        initial_tote, initial_rotation = data.xpos[tote].copy(), data.xquat[tote].copy()
        if segment is not None:
            manifest.update(
                settled_initial_tote=initial_tote.tolist(),
                initial_object_rotation=initial_rotation.tolist(),
            )
            manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
        segment_completed = False
        lost_grasp_since: float | None = None
        segment_hold_started: float | None = None
        frames = 0
        for frame in range(round(p["maximum_simulated_seconds_per_trial"] * 50)):
            if wall_clock() >= deadline:
                failure = "evaluation wall-clock deadline"
                break
            now = frame * 0.02
            clock.return_value = stamp = 10 + now
            state = read_state(model, data, plant.joint_q, plant.joint_v, root)
            coordinator.g1_joint_state.transport.publish(
                JointState(
                    ts=stamp,
                    name=G1_JOINT_NAMES,
                    position=state.q.tolist(),
                    velocity=state.dq.tolist(),
                )
            )
            coordinator.g1_imu.transport.publish(
                Imu(
                    ts=stamp,
                    orientation=Quaternion(*state.quat[[1, 2, 3, 0]]),
                    angular_velocity=Vector3(*state.gyro),
                )
            )
            coordinator.g1_odom.transport.publish(
                state.odometry(ts=stamp, frame_id="episode", child_frame_id="pelvis")
            )
            wrists = KeypointPoses(
                data.xpos[list(plant.body_ids)[4:6]].copy(),
                data.xquat[list(plant.body_ids)[4:6]].copy(),
            )
            if (
                segment is not None
                and segment_completed
                and segment.finish_placement
                and program is None
            ):
                assert task.kinematics is not None
                stages = placement_from_carry(
                    task.kinematics.world(state.q, state.position, state.quat),
                    KeypointPoses(data.xpos[tote][None].copy(), data.xquat[tote][None].copy()),
                    KeypointPoses(
                        np.asarray(p["destination_position"])[None],
                        np.asarray(p["destination_quaternion"])[None],
                    ),
                )
                finishing = candidate.model_copy(
                    update={
                        "feedback": ToteFeedback(),
                        "feedback_gain": 0.0,
                        "persistent_feedback": False,
                    }
                )
                program = ToteProgram(finishing, stages, object_position=tuple(data.xpos[tote]))
                manifest["placement_handoff"] = {
                    "sim_time": float(data.time),
                    "qpos": data.qpos.tolist(),
                    "tote_pose": np.r_[data.xpos[tote], data.xquat[tote]].tolist(),
                    "candidate": finishing.model_dump(mode="json"),
                    "stages": [
                        {
                            "name": s.name,
                            "positions": s.target.positions.tolist(),
                            "orientations": s.target.orientations.tolist(),
                            "duration": s.duration,
                            "opening": s.opening,
                        }
                        for s in stages
                    ],
                }
                manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
            if (
                segment is not None
                and frame == 1
                and not coordinator.task_invoke(
                    "global", "play_motion_clip", {"name": segment.motion.stem}
                )
            ):
                failure = task.status()["reason"] or "dense carry reference rejected"
            if frame == 50 and segment is None:
                observer.set_initial_support(data)
                initial_tote, initial_rotation = data.xpos[tote].copy(), data.xquat[tote].copy()
                assert task.kinematics is not None
                stages = _trial_stages(
                    candidate,
                    task.kinematics.world(state.q, state.position, state.quat),
                    KeypointPoses(initial_tote[None], initial_rotation[None]),
                    p,
                )
                program = ToteProgram(candidate, stages, object_position=tuple(initial_tote))
                if choice_ticks:
                    program.stop_after = "lift"
                manifest.update(
                    settled_initial_tote=initial_tote.tolist(),
                    initial_object_rotation=initial_rotation.tolist(),
                    stages=[
                        {
                            "name": s.name,
                            "positions": s.target.positions.tolist(),
                            "orientations": s.target.orientations.tolist(),
                            "duration": s.duration,
                            "opening": s.opening,
                            "object_goal": s.object_goal.positions[0].tolist()
                            if s.object_goal is not None
                            else None,
                        }
                        for s in stages
                    ],
                )
                manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
            observation = backend.frame()
            for hand in hands:
                hand.world_observations.transport.publish(observation)
                hand.joint_state.publish(_hand_state(hand, stamp))
                hand_commands[hand.config.side].clear()
            if program is None:
                # The initial settling interval and recorded dense segment have
                # no running reference program. Hold the requested entry aperture.
                entry = 0.0 if segment is not None else 1.0
                coordinator.left_gripper_command.transport.publish(Float32(data=entry))
                coordinator.right_gripper_command.transport.publish(Float32(data=entry))
            else:
                if execution is None:
                    execution = task._begin_program(
                        program, "episode", manifest["candidate_sha256"]
                    )
                    manifest["execution_id"] = execution.execution_id
                    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
                if program.waiting:
                    # Control, measurement and physics continue during the
                    # pause. Resume on the requested tick, without a reset.
                    choice_ticks -= 1
                    if choice_ticks == 0:
                        program.resume()
                if program.candidate.feedback is not None:
                    sample = observer.sample(data, opening=program.opening)
                    execution.observation = ObjectObservation(
                        time=stamp,
                        object_position=tuple(data.xpos[tote]),
                        object_orientation=tuple(data.xquat[tote]),
                        finger_forces=(sample.left_finger_force, sample.right_finger_force),
                        support_force=sample.placement.support_force,
                        clearance=sample.clearance,
                    )
            before = len(commands)
            coordinator._tick_loop._tick()
            if execution is not None:
                if execution.state == "cancelled":
                    failure = execution.reason or "Tote program cancelled"
                if execution.state == "completed":
                    break
            opening = program.opening if program else 0.0 if segment is not None else 1.0
            finger_targets: dict[str, float] = {}
            try:
                finger_targets = _finger_targets(hand_commands)
            except ValueError as exc:
                failure = str(exc)
            else:
                for hand in hands:
                    key = f"{hand.config.source}/finger_1/position"
                    hand.write({key: finger_targets[key]})
            status = task.status()
            if segment is not None and frame == 0:
                # The ordinary activation tick targets the default standing
                # posture. Finish that lifecycle transition before starting a
                # recorded-state counterfactual, without applying it to the
                # already loaded robot. The next tick executes the clip via RPC.
                continue
            if (
                task.current_root is not None
                and not status["fault_reason"]
                and not np.allclose(task.current_root.velocity, state.velocity, atol=1e-10)
            ):
                failure = "native root velocity frame mismatch"
            if status["fault_reason"]:
                failure = status["fault_reason"]
            elif len(commands) == before:
                failure = "coordinator produced no actuator command"
            elif (
                state.position[2] < p["pelvis_height_min_m"]
                or max(abs(state.dq)) > p["joint_velocity_max_rad_s"]
            ):
                failure = "physical cutoff"
            if frame >= 50 or segment is not None:
                sample = observer.sample(data, opening=opening)
                samples.append(sample)
                physical_trace.append(sample, ts=float(data.time))
                gait = gait_observer.sample(
                    data,
                    loaded=(
                        min(sample.left_finger_force, sample.right_finger_force) >= 1.0
                        and sample.clearance >= p["lift_clearance_m"]
                        and sample.placement.support_force <= p["support_force_max_during_lift_n"]
                    ),
                )
                gait_samples.append(gait)
                gait_trace.append(gait, ts=float(data.time))
                if segment is not None and frame > 1 and program is None:
                    holding = min(sample.left_finger_force, sample.right_finger_force) >= 1.0
                    lost_grasp_since = (
                        None if holding else now if lost_grasp_since is None else lost_grasp_since
                    )
                    if lost_grasp_since is not None and now - lost_grasp_since >= 0.15:
                        failure = "loaded reference lost bilateral grasp"
                    if task.mode == "hold" and task.clip_name == segment.motion.stem:
                        segment_hold_started = (
                            now if segment_hold_started is None else segment_hold_started
                        )
                        segment_completed = now - segment_hold_started >= segment.hold_seconds
            command = commands[-1] if len(commands) > before else None
            reference = (
                task.world_trajectory.window(task.trajectory_elapsed, [0])
                if task.world_trajectory is not None
                else task.global_reference.window(np.zeros(3), [0])
                if task.global_reference is not None
                else None
            )
            trace.append(
                {
                    "frame": frame,
                    "sim_time": float(data.time),
                    "phase": program.phase
                    if program
                    else "carry_reference"
                    if segment is not None
                    else "prepare",
                    "failure": failure,
                    "awaiting_choice": bool(program and program.waiting),
                    "qpos": data.qpos.tolist(),
                    "qvel": data.qvel.tolist(),
                    "pose": np.r_[state.position, state.quat].tolist(),
                    "wrists": wrists.positions.tolist(),
                    "wrist_orientations": wrists.orientations.tolist(),
                    "physical_goal": program.goal.positions.tolist()
                    if program and program.goal
                    else None,
                    "reference_keypoints": reference.positions[0].tolist() if reference else None,
                    "reference_orientations": reference.orientations[0].tolist()
                    if reference
                    else None,
                    "reference_mode": reference.mode if reference else None,
                    "correction": bool(execution and execution.corrected),
                    "opening": opening,
                    "finger_targets_m": finger_targets,
                    "tote_pose": np.r_[data.xpos[tote], data.xquat[tote]].tolist(),
                    "status": status,
                    "command": {
                        k: np.asarray(getattr(command, k)).tolist()
                        for k in ("q", "dq", "tau", "kp", "kd")
                    }
                    if command
                    else None,
                },
                ts=float(data.time),
            )
            frames += 1
            if failure or (
                segment_completed and segment is not None and not segment.finish_placement
            ):
                break
            assert command is not None
            observe = substep_trace is not None and (frame >= 50 or segment is not None)
            offset = len(substeps)
            backend.advance(
                SOLVES_PER_TICK,
                [
                    JointCommand(
                        "main",
                        JOINT_NAMES,
                        position=tuple(command.q),
                        velocity=tuple(command.dq),
                        effort=tuple(command.tau),
                        kp=tuple(command.kp),
                        kd=tuple(command.kd),
                    )
                ],
                on_substep=observe_solve if observe else None,
            )
            if substep_trace is not None and observe:
                substep_trace.append(tuple(substeps[offset:]), ts=substeps[offset].time)
            if foot_trace is not None and foot_samples:
                foot_trace.append(tuple(foot_samples), ts=foot_samples[0].time)
                foot_samples.clear()
        completed = (
            segment_completed
            if segment is not None and not segment.finish_placement
            else bool(program and program.done)
        )
        if not completed and failure is None:
            failure = "simulated task time limit"
        limits = tote_limits(initial_tote, initial_rotation, settings=p)
        physical = grade_tote(samples, limits)
        dynamics = (
            measure_tote_dynamics(
                substeps,
                timestep=float(model.opt.timestep),
                torque_limits=torque_limits,
                limits=limits,
            )
            if substeps
            else None
        )
        return {
            "failure": failure,
            "program_completed": completed,
            "physical_result": asdict(physical),
            "dynamics": asdict(dynamics) if dynamics is not None else None,
            "gait": asdict(measure_gait(gait_samples)),
            "seed": env.settings.seed,
            "frames": frames,
            "simulated_seconds": float(data.time),
            "human_interventions": 0,
            "final_phase": program.phase
            if program
            else "carry_reference"
            if segment is not None
            else "prepare",
            "reference_segment_completed": segment_completed if segment is not None else None,
            "candidate_sha256": sha256(self.config.candidate),
            "artifacts": {k: str(v) for k, v in env.artifacts.items()},
        }
