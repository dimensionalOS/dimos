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

"""Real coordinator/physics with serialized synthetic XR input, not a headset.

Only transport and tick scheduling are substituted. The normal control task,
WebXR adapter, neural models, reference generation and actuator encoding execute.
No live robot, blueprint workers, browser or camera renderers are connected.
"""

from contextlib import ExitStack
from dataclasses import asdict, dataclass
import json
from pathlib import Path
import time
from typing import Any, Literal, cast
from unittest.mock import PropertyMock, patch

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.control._control_test_helpers import LocalTransport
from dimos.control.contract.limits import PD_INTERFACES
from dimos.control.coordinator import TaskConfig
from dimos.control.holosoma import models as holosoma_models
from dimos.control.holosoma.policy import JOINT_NAMES
from dimos.control.humanoid_gpt import models as hgpt_models
from dimos.control.sonic import models as sonic_models
from dimos.control.tick_loop import TickLoop
from dimos.evals.agents.base import EvalSubject, SubjectConfig
from dimos.evals.agents.g1_tracker import read_state
from dimos.evals.agents.lib.trajectory_builder import TrajectoryBuilder
from dimos.evals.environments.base import Environment
from dimos.evals.environments.g1_tracking import TrackingEnvironment, TrackingRun, sha256
from dimos.evals.types import Outcome, RunningEnvironment, Trajectory
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.Joy import Joy
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import G1WholeBodyConnectionConfig
from dimos.robot.unitree.g1.whole_body_coordinator import G1MotorCoordinator
from dimos.sim2.projection import JointTargets
from dimos.teleop.webxr.controller_types import Hand
from dimos.teleop.webxr.humanoid import HumanoidWebXRTeleopModule

Scenario = Literal["walk", "turn", "head_turn"]
Policy = Literal["holosoma_local", "humanoid_gpt"]
FRAMES = 240
# Declared before the new cohort. These are unloaded control screens, not tote
# grasp tolerances. The response gate prevents a stationary hand from passing.
LIMITS = {
    "pelvis_min_m": 0.45,
    "speed_max_rad_s": 35.0,
    "tick_p99_max_ms": 20.0,
    "travel_min_m": 0.1,
    "turn_min_rad": 0.1,
    "wrist_rmse_max_m": 0.05,
    "wrist_orientation_rmse_max_rad": 0.25,
    "left_lift_min_m": 0.02,
    "uncommanded_turn_max_rad": 0.05,
}


@dataclass(frozen=True)
class OperatorInput:
    send: bool
    l3: bool
    reach: float
    forward: float
    yaw: float
    head_yaw: float


def operator_input(frame: int, scenario: Scenario) -> OperatorInput:
    moving = 60 <= frame < 140
    return OperatorInput(
        send=not 142 <= frame < 158,
        l3=frame in (40, 158),
        reach=0.04 * float(np.clip((frame - 50) / 40, 0, 1)),
        forward=0.4 if moving and scenario != "head_turn" else 0.0,
        yaw=0.4 if moving and scenario == "turn" else 0.0,
        head_yaw=0.6 * float(np.clip((frame - 60) / 40, 0, 1)) if scenario == "head_turn" else 0.0,
    )


def send_input(module: HumanoidWebXRTeleopModule, value: OperatorInput, stamp: float) -> None:
    if not value.send:
        return
    for side, position in (
        ("left", [-0.25, 1.2 + value.reach, -0.3]),
        ("right", [0.25, 1.2, -0.3]),
        ("head", [0, 1.6, 0]),
    ):
        pose = PoseStamped(
            ts=stamp,
            frame_id=side,
            position=position,
            orientation=Rotation.from_euler(
                "y", value.head_yaw if side == "head" else 0.0
            ).as_quat(),
        )
        if not module._dispatch_binary_message(pose.lcm_encode()):
            raise RuntimeError(f"XR pose rejected: {side}")
    for side in ("left", "right"):
        joy = Joy(
            ts=stamp,
            frame_id=side,
            axes=[
                -value.yaw if side == "right" else 0,
                -value.forward if side == "left" else 0,
                0,
                0,
            ],
            buttons=[0, 0, 0, int(side == "left" and value.l3), 0, 0],
        )
        if not module._dispatch_binary_message(joy.lcm_encode()):
            raise RuntimeError(f"XR buttons rejected: {side}")
    module._publish_button_state(module._controllers[Hand.LEFT], module._controllers[Hand.RIGHT])


def operator_metrics(
    rows: list[dict[str, Any]], *, scenario: Scenario, activated: bool, estop: bool
) -> dict[str, Any]:
    failure = rows[-1]["failure"] if rows else "No frames recorded"
    full = len(rows) == FRAMES and failure is None
    metrics: dict[str, Any] = {
        "scope": "serialized synthetic XR through real coordinator and physics; not browser/AVP acceptance",
        "scenario": scenario,
        "frames": len(rows),
        "failure": failure,
        "activated": activated,
        "estop_stopped_output": estop,
        "limits": LIMITS,
    }
    if not full:
        metrics["passed"] = False
        return metrics
    interval = rows[90:140]
    wrist_error = np.asarray([r["wrist_error_m"] for r in interval])
    orientation_error = np.asarray([r["wrist_orientation_error_rad"] for r in interval])
    baseline = np.asarray(rows[40]["actual_wrist_local"])
    lift = float(np.mean([r["actual_wrist_local"][0][2] for r in rows[100:140]]) - baseline[0, 2])
    yaw = np.unwrap(
        [Rotation.from_quat(r["pose"][3:], scalar_first=True).as_euler("xyz")[2] for r in rows]
    )
    metrics.update(
        tick_p95_ms=float(np.percentile([r["tick_ms"] for r in rows], 95)),
        tick_p99_ms=float(np.percentile([r["tick_ms"] for r in rows], 99)),
        max_lag_ms=max(r["lag_ms"] for r in rows),
        travel_m=float(np.linalg.norm(np.asarray(rows[140]["pose"][:2]) - rows[60]["pose"][:2])),
        turn_rad=float(yaw[140] - yaw[60]),
        min_height_m=min(r["pose"][2] for r in rows),
        wrist_rmse_m=np.sqrt(np.mean(wrist_error**2, axis=0)).tolist(),
        wrist_orientation_rmse_rad=np.sqrt(np.mean(orientation_error**2, axis=0)).tolist(),
        left_lift_m=lift,
        paused_frames=[r["frame"] for r in rows if r["status"]["tracking_paused"]],
        final_status=rows[-1]["status"],
    )
    checks = {
        "activate": activated,
        "estop": estop,
        "tick_budget": metrics["tick_p99_ms"] < LIMITS["tick_p99_max_ms"],
        "wrist_position": max(metrics["wrist_rmse_m"]) < LIMITS["wrist_rmse_max_m"],
        "wrist_orientation": max(metrics["wrist_orientation_rmse_rad"])
        < LIMITS["wrist_orientation_rmse_max_rad"],
        "left_lift": lift >= LIMITS["left_lift_min_m"],
        "three_point_during_drive": all(
            r["status"]["reference_mode"] == "three_point" for r in rows[60:140]
        ),
        "expiry": rows[156]["status"]["tracking_paused"],
        "recovery": not rows[159]["status"]["tracking_paused"],
        "hold": rows[-1]["status"]["reference_mode"] == "hold",
    }
    if scenario != "head_turn":
        checks["travel"] = metrics["travel_m"] >= LIMITS["travel_min_m"]
    if scenario == "turn":
        checks["turn"] = metrics["turn_rad"] >= LIMITS["turn_min_rad"]
    if scenario == "head_turn":
        checks["head_independence"] = abs(metrics["turn_rad"]) <= LIMITS["uncommanded_turn_max_rad"]
    metrics.update(checks=checks, passed=all(checks.values()))
    return metrics


def grade_operator(outcome: Outcome) -> float:
    return float(json.loads(outcome.artifacts["metrics"].read_text())["passed"])


class OperatorSubjectConfig(SubjectConfig):
    policy: Policy = "holosoma_local"


class OperatorSubject(EvalSubject):
    config: OperatorSubjectConfig

    def preflight(self, environment: Environment) -> None:
        if not isinstance(environment, TrackingEnvironment):
            raise ValueError("Operator screens require TrackingEnvironment")
        if environment.config.plant_policy != self.config.policy:
            raise ValueError("Select the suite tag matching the policy and its deployment plant")
        if environment.config.frames != FRAMES:
            raise ValueError(f"Operator protocol requires {FRAMES} frames")
        scenario = environment.config.motion_provenance.get("operator_scenario")
        if scenario not in ("walk", "turn", "head_turn"):
            raise ValueError("Missing operator_scenario in case provenance")
        sonic_models.setup_models(
            sonic_models.sonic_model_directory(), check=True, planner_only=True
        )
        if self.config.policy == "humanoid_gpt":
            hgpt_models.setup_models(check=True)

    def run(
        self, inputs: str, env: RunningEnvironment, run_dir: Path, *, timeout_s: float
    ) -> Trajectory:
        if not isinstance(env, TrackingRun):
            raise TypeError("Operator screens require isolated G1 physics")
        scenario = cast("Scenario", env.settings.motion_provenance["operator_scenario"])
        policy = self.config.policy
        params: dict[str, Any] = dict(
            simulation=True,
            learned_reference=True,
            auto_arm=False,
            auto_dry_run=True,
            default_ramp_seconds=0.0,
        )
        if policy == "holosoma_local":
            params.update(variant="local", root_frame="episode", pelvis_frame="pelvis")
        coordinator = G1MotorCoordinator(
            tick_rate=50,
            connections=[
                G1WholeBodyConnectionConfig(
                    joint_commands={name: PD_INTERFACES for name in G1_JOINT_NAMES}
                )
            ],
            tasks=[
                TaskConfig(
                    name="control",
                    type="g1_holosoma" if policy == "holosoma_local" else "g1_humanoid_gpt",
                    joint_names=G1_JOINT_NAMES,
                    auto_start=True,
                    params=params,
                )
            ],
        )
        webxr = HumanoidWebXRTeleopModule(policy=policy)
        for module in (coordinator, webxr):
            for port in [*module.inputs, *module.outputs]:
                module.set_transport(port, LocalTransport())
        for source, target in (
            ("tele_cmd_vel", "twist_command"),
            ("teleop_buttons", "teleop_buttons"),
            ("left_controller_output", "left_cartesian_command"),
            ("right_controller_output", "right_cartesian_command"),
            ("head_pose", "head_pose"),
        ):
            webxr.set_transport(source, getattr(coordinator, target).transport)
        sent: list[MotorCommandArray] = []
        rows: list[dict[str, Any]] = []
        stream = env.store.stream("operator", dict, codec="pickle")
        model, data = env.backend.model, env.backend.data
        manifest = json.loads(env.artifacts["manifest"].read_text())
        assets = [sonic_models.sonic_model_directory() / "planner_sonic.onnx"]
        if policy == "holosoma_local":
            assets.append(holosoma_models.model_path("local"))
        else:
            assets.extend(
                hgpt_models.MODEL_DIR / name
                for name in (hgpt_models.TRACK_MODELS["transformer"], hgpt_models.WALK_MODEL)
            )
        manifest.update(
            track="real models/coordinator/physics, serialized synthetic XR; no browser, AVP, live workers or cameras",
            policy=policy,
            reference_mode="three_point",
            recording_stream="operator",
            limits=LIMITS,
            scheduler="manual wall-clock 50 Hz; no clock patches",
            task_config=asdict(coordinator.config.tasks[0]),
            model_assets={str(path): sha256(path) for path in assets},
            subject_sha256=sha256(Path(__file__)),
            phases={
                "activate": 1,
                "L3": 40,
                "reach_ramp": [50, 90],
                "drive": [60, 140],
                "XR_gap": [142, 158],
                "L3_recovery": 158,
                "hold": 210,
            },
        )
        env.artifacts["manifest"].write_text(json.dumps(manifest, indent=2, default=str) + "\n")
        wrist_ids = list(env.body_ids[4:6])
        target_positions, target_orientations = None, None
        activated, failure = False, None
        with ExitStack() as resources:
            resources.callback(coordinator.stop)
            resources.callback(webxr.stop)
            resources.callback(coordinator.g1_motor_command.subscribe(sent.append))
            # Evaluation owns manual physics/ticks; retain real clock for input
            # leases and the asynchronous planner. No learned component is mocked.
            with (
                patch.object(TickLoop, "start"),
                patch.object(TickLoop, "is_running", new_callable=PropertyMock, return_value=True),
            ):
                coordinator.start()
            assert coordinator._tick_loop is not None
            origin = time.perf_counter()
            for frame in range(FRAMES):
                deadline = origin + frame * 0.02
                delay = deadline - time.perf_counter()
                if delay > 0:
                    time.sleep(delay)
                lag_ms = (time.perf_counter() - deadline) * 1000
                if time.perf_counter() - origin > timeout_s:
                    failure = "Evaluation deadline"
                    break
                state = read_state(model, data, env.joint_q, env.joint_v, env.body_ids[0])
                stamp = time.time()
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
                        frame_id="pelvis",
                        orientation=Quaternion(state.quat[[1, 2, 3, 0]]),
                        angular_velocity=Vector3(*state.gyro),
                    )
                )
                coordinator.g1_odom.transport.publish(
                    state.odometry(ts=stamp, frame_id="episode", child_frame_id="pelvis")
                )
                if frame == 1:
                    activated = bool(
                        coordinator.task_invoke("control", "activate", {"ramp_seconds": 0.0})
                    )
                value = operator_input(frame, scenario)
                root = Rotation.from_quat(state.quat, scalar_first=True)
                local_positions = root.inv().apply(data.xpos[wrist_ids] - state.position)
                local_orientations = root.inv() * Rotation.from_quat(
                    data.xquat[wrist_ids], scalar_first=True
                )
                if frame in (40, 158):
                    target_positions, target_orientations = (
                        local_positions.copy(),
                        local_orientations,
                    )
                    target_positions[0, 2] -= value.reach
                targets = (
                    local_positions.copy() if target_positions is None else target_positions.copy()
                )
                if target_positions is not None:
                    targets[0, 2] += value.reach
                wrist_errors = np.linalg.norm(local_positions - targets, axis=1)
                orientation_errors = (
                    (target_orientations.inv() * local_orientations).magnitude()
                    if target_orientations is not None
                    else np.zeros(2)
                )
                references = data.xpos[list(env.body_ids)].copy()
                references[4:6] = root.apply(targets) + state.position
                send_input(webxr, value, stamp)
                if frame == 210:
                    coordinator.task_invoke("control", "stop_motion")
                if state.position[2] < LIMITS["pelvis_min_m"]:
                    failure = "Pelvis below minimum"
                elif np.max(np.abs(state.dq)) > LIMITS["speed_max_rad_s"]:
                    failure = "Joint speed cutoff"
                before, start = len(sent), time.perf_counter()
                if failure is None:
                    coordinator._tick_loop._tick()
                tick_ms = (time.perf_counter() - start) * 1000
                status = coordinator.task_invoke("control", "status")
                command = sent[-1] if len(sent) > before else None
                if failure is None and (status["fault_reason"] or command is None):
                    failure = status["fault_reason"] or "Missing motor publication"
                row = dict(
                    frame=frame,
                    sim_time=float(data.time),
                    pose=np.r_[state.position, state.quat].tolist(),
                    qpos=data.qpos.tolist(),
                    qvel=data.qvel.tolist(),
                    status=status,
                    tick_ms=tick_ms,
                    lag_ms=lag_ms,
                    input=asdict(value),
                    reference_mode=status["reference_mode"],
                    reference_keypoints=references.tolist(),
                    actual_wrist_local=local_positions.tolist(),
                    wrist_error_m=wrist_errors.tolist(),
                    wrist_orientation_error_rad=orientation_errors.tolist(),
                    motor={key: getattr(command, key) for key in ("q", "dq", "tau", "kp", "kd")}
                    if command
                    else None,
                    failure=failure,
                )
                stream.append(row, ts=float(data.time))
                rows.append(row)
                if failure is not None:
                    break
                assert command is not None
                env.backend.advance(
                    round(0.02 / model.opt.timestep),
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
            before = len(sent)
            coordinator.set_estop(True)
            coordinator._tick_loop._tick()
            metrics = operator_metrics(
                rows, scenario=scenario, activated=activated, estop=len(sent) == before
            )
            if failure is not None:
                metrics.update(failure=failure, passed=False)
            env.artifacts["metrics"].write_text(json.dumps(metrics, indent=2) + "\n")
        trajectory = TrajectoryBuilder(inputs, name="OperatorSubject", model=policy)
        trajectory.step(
            message=json.dumps(metrics),
            request=env.artifacts["manifest"],
            response=env.artifacts["metrics"],
        )
        return trajectory.build("answer")
