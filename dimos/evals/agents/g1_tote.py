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

from collections.abc import Callable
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
    ToteEnvironment,
    ToteRun,
    protocol,
    tote_limits,
)
from dimos.evals.environments.g1_tracking import sha256
from dimos.evals.environments.lib.gait import GaitObserver, GaitSample, measure_gait
from dimos.evals.environments.lib.tote import ToteObserver, ToteSample, grade_tote
from dimos.evals.types import RunningEnvironment, Trajectory
from dimos.hardware.end_effectors.unitree.dex1.sim import Dex1Sim
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import G1WholeBodyConnectionConfig
from dimos.robot.unitree.g1.tote_artifact import open_tote_candidate
from dimos.robot.unitree.g1.tote_program import (
    ToteCandidate,
    ToteObservation,
    ToteProgram,
    tote_stages,
)
from dimos.robot.unitree.g1.whole_body_coordinator import G1MotorCoordinator
from dimos.sim2.sim import JointCommand, read_actions


class ToteSubjectConfig(SubjectConfig):
    candidate: Path


def _read_hand(hand: Dex1Sim, _: Any) -> None:
    hand._read_motor()


class ToteSubject(EvalSubject):
    config: ToteSubjectConfig

    def preflight(self, environment: Environment) -> None:
        if not isinstance(environment, ToteEnvironment) or self.config.modules:
            raise ValueError("ToteSubject requires isolated ToteEnvironment without modules")
        with open_tote_candidate(self.config.candidate):
            pass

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
        p = protocol(env.settings.protocol_path)
        plant = env.plant
        backend = plant.backend
        model, data = backend.model, backend.data
        root = plant.body_ids[0]
        clock = resources.enter_context(patch("time.perf_counter", return_value=10.0))
        resources.enter_context(patch("time.monotonic", side_effect=lambda: clock.return_value))
        resources.enter_context(patch.object(TickLoop, "start"))
        resources.enter_context(
            patch.object(TickLoop, "is_running", new_callable=PropertyMock, return_value=True)
        )
        coordinator = G1MotorCoordinator(
            instance_name="ControlCoordinator",
            tick_rate=50,
            connections=[
                G1WholeBodyConnectionConfig(
                    joint_commands={name: PD_INTERFACES for name in G1_JOINT_NAMES}
                )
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
                        "model_directory": model_directory,
                        "auto_arm": True,
                        "auto_dry_run": False,
                        "default_ramp_seconds": 0.0,
                        "root_frame": "episode",
                        "pelvis_frame": "pelvis",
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
        task = coordinator._tasks["global"]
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
            "z", rng.uniform(-p["object_yaw_noise_rad"], p["object_yaw_noise_rad"])
        ).as_quat(scalar_first=True)
        data.qvel[:] = 0
        mujoco.mj_forward(model, data)
        hands = []
        for side in ("left", "right"):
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
        )
        manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
        trace = env.store.stream("tote", dict, codec="pickle")
        physical_trace = env.store.stream("tote_physics", ToteSample, codec="pickle")
        samples: list[ToteSample] = []
        gait_observer = GaitObserver(
            model, ("main/left_ankle_roll_link", "main/right_ankle_roll_link"), floor_z=0.0
        )
        gait_samples: list[GaitSample] = []
        gait_trace = env.store.stream("gait_physics", GaitSample, codec="pickle")
        program: ToteProgram | None = None
        failure: str | None = None
        initial_tote, initial_rotation = data.xpos[tote].copy(), data.xquat[tote].copy()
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
            if frame == 50:
                observer.set_initial_support(data)
                initial_tote, initial_rotation = data.xpos[tote].copy(), data.xquat[tote].copy()
                assert task.kinematics is not None
                stages = tote_stages(
                    candidate,
                    task.kinematics.world(state.q, state.position, state.quat),
                    KeypointPoses(initial_tote[None], initial_rotation[None]),
                    np.asarray(p["destination_position"]) - initial_tote
                    if "destination_position" in p
                    else np.asarray(DESTINATION_OFFSET),
                )
                program = ToteProgram(candidate, stages, object_position=tuple(initial_tote))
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
                        }
                        for s in stages
                    ],
                )
                manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
            update = None
            if program is not None:
                velocities = []
                for body in plant.body_ids[4:6]:
                    velocity = np.zeros(6)
                    mujoco.mj_objectVelocity(
                        model, data, mujoco.mjtObj.mjOBJ_XBODY, body, velocity, 0
                    )
                    velocities.append(velocity)
                settled = all(
                    np.linalg.norm(v[3:]) < 0.03 and np.linalg.norm(v[:3]) < 0.1 for v in velocities
                )
                try:
                    physical_observation = observer.sample(data, opening=program.opening)
                    update = program.step(
                        now,
                        wrists,
                        settled=settled,
                        observation=ToteObservation(
                            time=now,
                            object_position=tuple(data.xpos[tote]),
                            finger_forces=(
                                physical_observation.left_finger_force,
                                physical_observation.right_finger_force,
                            ),
                            support_force=physical_observation.placement.support_force,
                            clearance=physical_observation.clearance,
                        ),
                    )
                except ValueError as exc:
                    failure = str(exc)
                if program.done:
                    break
                if update is not None:
                    targets = np.concatenate(
                        (update.target.positions, update.target.orientations), axis=1
                    )
                    accepted = coordinator.task_invoke(
                        "global",
                        "move_to_world_targets",
                        {
                            "left_wrist": targets[0].tolist(),
                            "right_wrist": targets[1].tolist(),
                            "torso": targets[2].tolist(),
                            "frame_id": "episode",
                            "duration": update.duration,
                        },
                    )
                    if not accepted:
                        failure = task.status()["reason"] or "world target rejected"
            opening = program.opening if program else 1.0
            observation = backend.frame()
            for hand in hands:
                hand.world_observations.transport.publish(observation)
                calibration = hand.config.calibration
                hand.write(
                    {
                        f"{hand.config.source}/finger_1/position": calibration.finger_position(
                            calibration.opening_position(opening)
                        )
                    }
                )
            before = len(commands)
            coordinator._tick_loop._tick()
            status = task.status()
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
            if frame >= 50:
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
            command = commands[-1] if len(commands) > before else None
            trace.append(
                {
                    "frame": frame,
                    "sim_time": float(data.time),
                    "phase": program.phase if program else "prepare",
                    "failure": failure,
                    "qpos": data.qpos.tolist(),
                    "qvel": data.qvel.tolist(),
                    "pose": np.r_[state.position, state.quat].tolist(),
                    "wrists": wrists.positions.tolist(),
                    "wrist_orientations": wrists.orientations.tolist(),
                    "physical_goal": program.goal.positions.tolist()
                    if program and program.goal
                    else None,
                    "reference_keypoints": task.global_reference.window(np.zeros(3), [0])
                    .positions[0]
                    .tolist()
                    if task.global_reference
                    else None,
                    "correction": bool(update and update.correction),
                    "opening": opening,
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
            if failure:
                break
            assert command is not None
            backend.advance(
                10,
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
            )
        completed = bool(program and program.done)
        if not completed and failure is None:
            failure = "simulated task time limit"
        physical = grade_tote(samples, tote_limits(initial_tote, initial_rotation, settings=p))
        return {
            "failure": failure,
            "program_completed": completed,
            "physical_result": asdict(physical),
            "gait": asdict(measure_gait(gait_samples)),
            "seed": env.settings.seed,
            "frames": frames,
            "simulated_seconds": float(data.time),
            "human_interventions": 0,
            "final_phase": program.phase if program else "prepare",
            "candidate_sha256": sha256(self.config.candidate),
            "artifacts": {k: str(v) for k, v in env.artifacts.items()},
        }
