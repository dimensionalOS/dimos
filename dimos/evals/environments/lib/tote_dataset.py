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

"""Project a completed tote physics trace into the maintained DataPrep path.

This is an offline binding for existing evaluation evidence. It does not
synthesize camera observations, operator episode events, or teacher labels at
unvisited states. A physically successful transfer can still have poor gait.
"""

import argparse
from dataclasses import asdict
import json
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

from dimos.autoresearch.artifact import digest
from dimos.control.holosoma.policy import CONTROL_RATE, JOINT_NAMES
from dimos.evals.agents.g1_tracker import read_state
from dimos.evals.environments.lib.gait import measure_gait
from dimos.hardware.end_effectors.unitree.dex1.model import FINGER_NAMES
from dimos.imitation.dataprep.build import run_dataprep
from dimos.imitation.dataprep.schema import (
    DataPrepConfig,
    EpisodeExtractor,
    FeatureSpec,
    OutputConfig,
    QualityConfig,
    RecordingSchema,
    SyncConfig,
)
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.sensor_msgs.JointState import JointState

_SIDES = ("left", "right")
_GRIPPERS = [f"{side}_dex1/{FINGER_NAMES[0]}" for side in _SIDES]


def _snapshot(stream: str, field: str, names: list[str]) -> FeatureSpec:
    # Each control tick contains complete vectors. Reconstructing these as
    # sparse updates can pick the previous target when a simulator timestamp
    # is a few ulps later than the nominal 50 Hz grid.
    return FeatureSpec(
        stream=stream, field=field, dtype="float32", shape=(len(names),), names=names
    )


def _tote_schema(
    first: float, last: float, metadata: dict[str, Any], *, include_hands: bool
) -> RecordingSchema:
    names = [f"g1/{name}" for name in JOINT_NAMES]
    observations = {
        "observation.joint_position": _snapshot("coordinator_joint_state", "position", names),
        "observation.joint_velocity": _snapshot("coordinator_joint_state", "velocity", names),
        "observation.orientation": _snapshot(
            "imu_features", "orientation_wxyz", ["qw", "qx", "qy", "qz"]
        ),
        "observation.angular_velocity": _snapshot(
            "imu_features", "angular_velocity_pelvis", ["x", "y", "z"]
        ),
    }
    actions = {
        "action": _snapshot("coordinator_joint_command", "position", names),
        "action.joint_velocity": _snapshot("coordinator_joint_command", "velocity", names),
        "action.feedforward": _snapshot("coordinator_joint_command", "effort", names),
        "action.kp": _snapshot("coordinator_gains", "kp", names),
        "action.kd": _snapshot("coordinator_gains", "kd", names),
    }
    if include_hands:
        observations["observation.gripper_position"] = _snapshot(
            "dex1_joint_state", "position", _GRIPPERS
        )
        observations["observation.gripper_velocity"] = _snapshot(
            "dex1_joint_state", "velocity", _GRIPPERS
        )
        actions["action.gripper_position"] = _snapshot(
            "dex1_position_command", "position", _GRIPPERS
        )
    return RecordingSchema(
        name="g1_tote_wbc_dex1" if include_hands else "g1_tote_wbc",
        robot_type="unitree_g1",
        payload="recording.db",
        metadata=metadata,
        episodes=EpisodeExtractor(extractor="ranges", ranges=[(first, last)]),
        observation=observations,
        action=actions,
        sync=SyncConfig(anchor="observation.joint_position", rate_hz=CONTROL_RATE, tolerance_ms=1),
        quality=QualityConfig(mode="strict", max_alignment_error_ms=1),
    )


def prepare_tote_dataset(trial: Path, destination: Path) -> Path:
    """Export measured proprioception and complete coordinator commands at 50 Hz.

    The observation vector contains proprioception only. Reconstruct IMU
    orientation and gyro from the saved model and state in the sensor frame.
    Reference poses and privileged object observations stay in the trial.
    """
    metrics = json.loads((trial / "metrics.json").read_text())
    if (
        metrics["failure"]
        or not metrics["program_completed"]
        or not metrics["physical_result"]["success"]
    ):
        raise ValueError(
            "Only complete physically successful trials may be exported by this binding"
        )
    manifest = json.loads((trial / "manifest.json").read_text())
    if metrics["candidate_sha256"] != manifest["candidate_sha256"]:
        raise ValueError("The metrics and trial identify different candidates")
    model_path = trial / "plant.mjb"
    if digest(model_path) != manifest["plant_sha256"]:
        raise ValueError("Saved plant does not match the trial manifest")
    destination.mkdir(parents=True, exist_ok=False)
    model = mujoco.MjModel.from_binary_path(str(model_path))
    data = mujoco.MjData(model)
    joints = [model.joint(f"main/{name}").id for name in JOINT_NAMES]
    q = np.asarray(model.jnt_qposadr[joints], dtype=np.int32)
    v = np.asarray(model.jnt_dofadr[joints], dtype=np.int32)
    root = model.body("main/pelvis").id
    source = trial / "recording.db"
    projected = destination / "recording.db"
    first: float | None = None
    last = 0.0
    names = [f"g1/{name}" for name in JOINT_NAMES]
    include_hands = False
    with SqliteStore(path=source, read_only=True) as original, SqliteStore(path=projected) as store:
        gait = measure_gait([row.data for row in original.streams["gait_physics"]])
        measured = store.stream("coordinator_joint_state", JointState)
        commanded = store.stream("coordinator_joint_command", JointState)
        imu = store.stream("imu_features", dict, codec="pickle")
        gains = store.stream("coordinator_gains", dict, codec="pickle")
        for row in original.streams["tote"]:
            record = row.data
            if record["phase"] == "prepare":
                continue
            command = record["command"]
            if command is None:
                raise ValueError("Missing coordinator command during execution")
            if first is None:
                include_hands = "finger_targets_m" in record
                if include_hands:
                    # Each Dex has one motor. Use the same mean of the opposing
                    # prismatic joints as Dex1Sim._read_motor.
                    fingers = np.array(
                        [
                            [
                                model.joint(f"main/{side}_hand/{name}_joint").id
                                for name in FINGER_NAMES
                            ]
                            for side in _SIDES
                        ]
                    )
                    hand_q = model.jnt_qposadr[fingers]
                    hand_v = model.jnt_dofadr[fingers]
                    hand_state = store.stream("dex1_joint_state", JointState)
                    hand_action = store.stream("dex1_position_command", JointState)
            if include_hands != ("finger_targets_m" in record):
                raise ValueError("Inconsistent gripper command coverage")
            data.qpos[:] = record["qpos"]
            data.qvel[:] = record["qvel"]
            state = read_state(model, data, q, v, root)
            timestamp = float(record["sim_time"])
            if not np.isfinite(timestamp) or (
                first is not None and abs(timestamp - last - 1 / CONTROL_RATE) > 1e-8
            ):
                raise ValueError("Expected one complete command per control tick")
            first = timestamp if first is None else first
            last = timestamp
            measured.append(
                JointState(
                    ts=timestamp, name=names, position=state.q.tolist(), velocity=state.dq.tolist()
                ),
                ts=timestamp,
            )
            commanded.append(
                JointState(
                    ts=timestamp,
                    name=names,
                    position=command["q"],
                    velocity=command["dq"],
                    effort=command["tau"],
                ),
                ts=timestamp,
            )
            gains.append({"kp": command["kp"], "kd": command["kd"]}, ts=timestamp)
            if include_hands:
                requested = record["finger_targets_m"]
                if set(requested) != {f"{joint}/position" for joint in _GRIPPERS}:
                    raise ValueError("Expected both calibrated gripper commands")
                hand_state.append(
                    JointState(
                        ts=timestamp,
                        name=_GRIPPERS,
                        position=data.qpos[hand_q].mean(axis=1).tolist(),
                        velocity=data.qvel[hand_v].mean(axis=1).tolist(),
                    ),
                    ts=timestamp,
                )
                hand_action.append(
                    JointState(
                        ts=timestamp,
                        name=_GRIPPERS,
                        position=[requested[f"{joint}/position"] for joint in _GRIPPERS],
                    ),
                    ts=timestamp,
                )
            imu.append(
                {
                    "orientation_wxyz": state.quat.tolist(),
                    "angular_velocity_pelvis": state.gyro.tolist(),
                },
                ts=timestamp,
            )
    if first is None:
        raise ValueError("No executed control samples")

    metadata: dict[str, Any] = {
        "candidate_sha256": metrics["candidate_sha256"],
        "source_recording_sha256": digest(source),
        "source_manifest_sha256": digest(trial / "manifest.json"),
        "plant_sha256": manifest["plant_sha256"],
        "teacher_physical_result": metrics["physical_result"],
        "gait_recomputed": asdict(gait),
        "observation_scope": "proprioception only; no RGB, depth or object truth in features",
        "action_semantics": "Issued position (rad), velocity (rad/s), feedforward torque (Nm), kp (Nm/rad) and kd (Nm s/rad) in controller order",
        "gripper_semantics": (
            "One coupled finger position per Dex in m, velocity in m/s, target before driver slew limiting"
            if include_hands
            else "Legacy recording without coordinator hand targets"
        ),
        "controller_model_sha256": manifest["model_sha256"],
        "execution_id": manifest.get("execution_id"),
        "protocol_sha256": manifest["protocol_sha256"],
        "seed": metrics["seed"],
        "physics_diagnostics": metrics.get("dynamics"),
        "clock": "isolated simulation seconds, source and action same tick",
        "qualification": "Physical completion in isolated simulation. Validate gait and release diagnostics separately before using for training.",
    }
    schema = _tote_schema(first, last, metadata, include_hands=include_hands)
    (destination / "schema.json").write_text(schema.model_dump_json(indent=2))
    config = DataPrepConfig(
        recording_schema=schema,
        source=str(projected),
        output=OutputConfig(format="hdf5", path=destination / "dataset.hdf5", metadata=metadata),
    )
    (destination / "dataprep.json").write_text(config.model_dump_json(indent=2))
    return run_dataprep(config)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    print(prepare_tote_dataset(args.trial, args.destination))


if __name__ == "__main__":
    main()
