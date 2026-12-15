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

"""Bounded pick/place reference program over the existing raw arm control API.

This evaluation binding uses measured TCP poses and simulator object poses.
It is not a planner or a substitute for the arm's coordinator and deadman.
"""

from collections import deque
from collections.abc import Iterator
from contextlib import contextmanager
import hashlib
import json
from pathlib import Path
import threading
import time
from typing import Any

import numpy as np
from pydantic import BaseModel, ConfigDict, Field
from scipy.spatial.transform import Rotation

from dimos.autoresearch.artifact import digest, open_candidate
from dimos.evals.agents.base import EvalSubject, SubjectConfig
from dimos.evals.agents.lib.trajectory_builder import TrajectoryBuilder
from dimos.evals.environments.arm_transfer import ArmTransferEnvironment
from dimos.evals.environments.base import Environment
from dimos.evals.environments.lib.recorded_poses import last_body_transform
from dimos.evals.types import RunningEnvironment, Trajectory
from dimos.memory.store.sqlite import SqliteStore
from dimos.robot.manipulators.xarm.config import XARM7_SIM_PATH, XARM_ROS2_REF
from dimos.robot.raw_robot_bridge import RawTopics

RUNTIME = "dimos.evals.raw_arm/v1"


class ArmCandidate(BaseModel):
    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    speed: float = Field(default=0.06, gt=0, le=0.08)
    tcp_below_center: float = Field(default=0.025, ge=0.01, le=0.035)
    lift: float = Field(default=0.16, ge=0.1, le=0.2)
    # Relative to the grasp. Never command a release above the object centre.
    place_relief_m: float = Field(default=0, ge=0, le=0.025)

    @property
    def place_depth_m(self) -> float:
        return max(0.0, self.tcp_below_center - self.place_relief_m)


def arm_contract() -> bytes:
    scene_root = Path(str(XARM7_SIM_PATH)).parent
    return json.dumps(
        {
            "schema": ArmCandidate.model_json_schema(),
            "runtime_source": digest(Path(__file__)),
            "embodiment": {
                "robot": "xArm7 with xArm gripper, existing xarm-sim scene",
                "joint_order": [f"arm/joint{i}" for i in range(1, 8)],
                "planning_description_revision": XARM_ROS2_REF,
                "scene_assets": {
                    p.relative_to(scene_root).as_posix(): digest(p)
                    for p in sorted(scene_root.rglob("*"))
                    if p.is_file()
                },
            },
            "observation": {
                "tcp": "world xyz metres, quaternion XYZW",
                "object": "privileged simulator body pose",
                "maximum_state_age_s": 0.3,
            },
            "action": {
                "arm/twist/json": "world linear m/s and angular rad/s; t is hold duration, NOT timestamp",
                "arm/gripper/json": "opening0 closed,1 open",
                "refresh_hz": 20,
                "lease_s": 0.15,
            },
            "lifecycle": "existing coordinator owns joints and estop; zero twist on exit with measured stationary feedback, expiring velocity lease, unresolved stop raises infrastructure failure, no automatic retry; evaluation owns fresh simulated scene",
        },
        sort_keys=True,
    ).encode()


def validate_arm_state(state: dict[str, Any], now: float) -> None:
    """Reject incompatible or stale feedback before issuing another command."""
    if not 0 <= now - state["t"] <= 0.3:
        raise ValueError("Arm source timestamp is stale or in the future")
    if state["joint_names"] != [f"arm/joint{i}" for i in range(1, 8)]:
        raise ValueError("This task binding requires the declared xArm7 joint order")
    pose = state.get("ee_pose")
    if pose is None or pose["frame"] != "world":
        raise ValueError("Arm program requires world-frame TCP feedback")
    for value, size in (
        (state["positions"], 7),
        (state["velocities"], 7),
        (pose["xyz"], 3),
        (pose["quaternion_xyzw"], 4),
    ):
        if len(value) != size or not np.isfinite(value).all():
            raise ValueError("Invalid arm feedback shape or non-finite value")
    if abs(float(np.linalg.norm(pose["quaternion_xyzw"])) - 1) > 0.01:
        raise ValueError("Arm orientation is not a unit XYZW quaternion")


@contextmanager
def candidate_config(path: Path) -> Iterator[ArmCandidate]:
    if path.suffix == ".json":
        yield ArmCandidate.model_validate_json(path.read_bytes())
    else:
        with open_candidate(path, runtime=RUNTIME, contract=arm_contract()) as bundle:
            yield ArmCandidate.model_validate_json(bundle.entrypoint.read_bytes())


class RawArmConfig(SubjectConfig):
    candidate: Path


class RawArmSubject(EvalSubject):
    config: RawArmConfig

    def preflight(self, environment: Environment) -> None:
        if (
            not isinstance(environment, ArmTransferEnvironment)
            or not environment.provides_raw_robot
            or self.config.modules
        ):
            raise ValueError("RawArmSubject requires the existing raw arm bridge")
        with candidate_config(self.config.candidate):
            pass

    def run(
        self, inputs: str, env: RunningEnvironment, run_dir: Path, *, timeout_s: float
    ) -> Trajectory:
        if env.raw_endpoint is None:
            raise ValueError("No raw arm endpoint")
        declaration = json.loads(env.artifacts["task"].read_text())
        with candidate_config(self.config.candidate) as candidate:
            return self._execute(inputs, env, run_dir, timeout_s, candidate, declaration)

    def _execute(
        self,
        inputs: str,
        env: RunningEnvironment,
        run_dir: Path,
        timeout_s: float,
        candidate: ArmCandidate,
        declaration: dict[str, Any],
    ) -> Trajectory:
        assert env.raw_endpoint is not None
        deadline = time.monotonic() + timeout_s
        changed = threading.Condition()
        latest: dict[str, Any] = {}
        received = -float("inf")
        trace = TrajectoryBuilder(inputs, name="RawArmSubject")
        topics = RawTopics(env.raw_endpoint, listen=False)
        log = (run_dir / "control.jsonl").open("w")

        def observe(payload: bytes, stamp: float | None) -> None:
            nonlocal latest, received
            state = json.loads(payload)
            with changed:
                latest, received = state, time.monotonic()
                changed.notify_all()

        subscription = topics.subscribe("arm/state/json", observe)

        def state() -> dict[str, Any]:
            with changed:
                if not latest:
                    changed.wait_for(lambda: bool(latest), timeout=3)
                if time.monotonic() - received > 0.3 or latest.get("ee_pose") is None:
                    raise RuntimeError("Arm feedback expired or TCP is unavailable")
                validate_arm_state(latest, time.time())
                return latest

        def command(velocity: np.ndarray) -> None:
            value = dict(zip(("vx", "vy", "vz", "wx", "wy", "wz"), velocity.tolist(), strict=True))
            value["t"] = 0.15
            topics.put("arm/twist/json", json.dumps(value))
            log.write(json.dumps({"ts": time.time(), "command": value, "state": latest}) + "\n")
            log.flush()

        stalled: dict[str, Any] | None = None

        def move(target: np.ndarray, rotation: Rotation, label: str) -> None:
            nonlocal stalled
            residuals: deque[np.ndarray] = deque(maxlen=10)
            stage_deadline = min(deadline, time.monotonic() + 15)
            stable: float | None = None
            while time.monotonic() < stage_deadline:
                measured = state()["ee_pose"]
                delta = target - np.asarray(measured["xyz"])
                residuals.append(delta)
                turn = (
                    rotation * Rotation.from_quat(measured["quaternion_xyzw"]).inv()
                ).as_rotvec()
                if np.linalg.norm(delta) < 0.003 and np.linalg.norm(turn) < 0.03:
                    stable = time.monotonic() if stable is None else stable
                    command(np.zeros(6))
                    if time.monotonic() - stable >= 0.2:
                        trace.event(f"{label}: measured TCP reached target")
                        return
                else:
                    stable = None
                    linear = delta * 2
                    linear *= min(1.0, candidate.speed / max(float(np.linalg.norm(linear)), 1e-9))
                    angular = turn * 2
                    angular *= min(1.0, 0.3 / max(float(np.linalg.norm(angular)), 1e-9))
                    command(np.r_[linear, angular])
                with changed:
                    changed.wait(timeout=0.05)
            if len(residuals) == residuals.maxlen:
                errors = np.stack(residuals)
                stalled = dict(
                    stage=label,
                    remaining_m=np.median(errors, axis=0).tolist(),
                    span_m=float(np.linalg.norm(np.ptp(errors, axis=0))),
                )
            raise TimeoutError(f"{label}: measured TCP did not reach target before deadline")

        def gripper(opening: float) -> None:
            topics.put("arm/gripper/json", json.dumps({"opening": opening}))
            end = min(deadline, time.monotonic() + 1.0)
            while time.monotonic() < end:
                state()
                with changed:
                    changed.wait(timeout=0.05)
            trace.event(f"Gripper requested opening {opening}")

        failure = None
        stop_error: Exception | None = None
        try:
            initial = state()
            rotation = Rotation.from_quat(initial["ee_pose"]["quaternion_xyzw"])
            with SqliteStore(path=env.artifacts["recording"], read_only=True) as store:
                observed = last_body_transform(store, declaration["body"])
                pickup = observed.translation.to_numpy()
            if time.time() - observed.ts > 0.3:
                raise RuntimeError("Object observation expired")
            target = np.asarray(declaration["target"])
            grasp = pickup - np.array([0, 0, candidate.tcp_below_center])
            deposit = target - np.array([0, 0, candidate.place_depth_m])
            up = np.array([0, 0, candidate.lift])
            gripper(1)
            move(grasp + up, rotation, "approach")
            move(grasp, rotation, "grasp height")
            gripper(0)
            move(grasp + up, rotation, "lift")
            move(deposit + up, rotation, "carry")
            move(deposit, rotation, "place")
            gripper(1)
            move(deposit + up, rotation, "retract")
            trace.event(
                "Reference program completed; outcome comes from recorded object and gripper state"
            )
        except (ValueError, RuntimeError, TimeoutError) as error:
            failure = str(error)
            trace.event(f"Program stopped: {failure}")
        finally:
            try:
                stopped_since: float | None = None
                stop_started = time.monotonic()
                while time.monotonic() - stop_started < 2:
                    command(np.zeros(6))
                    measured = state()
                    if (
                        received > stop_started
                        and max(abs(v) for v in measured["velocities"]) < 0.02
                    ):
                        stopped_since = time.monotonic() if stopped_since is None else stopped_since
                        if time.monotonic() - stopped_since >= 0.2:
                            trace.event(
                                "Stop verified: fresh measured joint speeds below0.02rad/s for0.2s"
                            )
                            break
                    else:
                        stopped_since = None
                    with changed:
                        changed.wait(timeout=0.05)
                else:
                    raise RuntimeError("Arm stop could not be verified within 2 s")
            except Exception as error:
                stop_error = error
            finally:
                subscription.undeclare()
                topics.close()
                log.close()
        env.artifacts["program"].write_text(
            json.dumps(
                {
                    "failure": failure,
                    "stalled": stalled,
                    "stop_verified": stop_error is None,
                    "stop_error": str(stop_error) if stop_error else None,
                    "candidate_sha256": hashlib.sha256(
                        self.config.candidate.read_bytes()
                    ).hexdigest(),
                }
            )
        )
        if stop_error is not None:
            raise RuntimeError("Unresolved arm stop; inspect/reset before retry") from stop_error
        return trace.build(
            "timeout" if isinstance(failure, str) and "deadline" in failure else "answer"
        )
