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
from dimos.control.holosoma.policy import JOINT_NAMES
from dimos.evals.agents.g1_tracker import read_state
from dimos.evals.environments.lib.gait import measure_gait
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


def prepare_tote_dataset(trial: Path, destination: Path) -> Path:
    """Export measured proprioception and actual commanded joint targets at50Hz.

    Privileged root/object truth is retained in the source evaluation evidence;
    it is not included in the exported observation vector. The measured root
    orientation/gyro are reconstructed from the saved model/state, matching the
    live IMU convention. This is a low-level WBC action dataset, not an S1
    task-policy training demonstration or a claim that vision was collected.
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
    with SqliteStore(path=source, read_only=True) as original, SqliteStore(path=projected) as store:
        gait = measure_gait([row.data for row in original.streams["gait_physics"]])
        measured = store.stream("coordinator_joint_state", JointState)
        commanded = store.stream("coordinator_joint_command", JointState)
        imu = store.stream("imu_features", dict, codec="pickle")
        for row in original.streams["tote"]:
            record = row.data
            if record["command"] is None or record["phase"] == "prepare":
                continue
            data.qpos[:] = record["qpos"]
            data.qvel[:] = record["qvel"]
            state = read_state(model, data, q, v, root)
            timestamp = float(record["sim_time"])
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
                    position=record["command"]["q"],
                    velocity=record["command"]["dq"],
                    effort=record["command"]["tau"],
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

    def joint_feature(stream: str, field: str, *, commands: bool = False) -> FeatureSpec:
        return FeatureSpec(
            stream=stream,
            field=field,
            dtype="float32",
            shape=(29,),
            names=names,
            source_kind="joint_position_updates" if commands else "snapshot",
        )

    metadata: dict[str, Any] = {
        "candidate_sha256": metrics["candidate_sha256"],
        "source_recording_sha256": digest(source),
        "source_manifest_sha256": digest(trial / "manifest.json"),
        "plant_sha256": manifest["plant_sha256"],
        "teacher_physical_result": metrics["physical_result"],
        "gait_recomputed": asdict(gait),
        "observation_scope": "proprioception only; no RGB, depth or object truth in features",
        "action_semantics": "actual issued29jointPDpositiontargets, radians; fixed checkpoint gains retained in original trace",
        "clock": "isolated simulation seconds, source and action same tick",
        "qualification": "successful isolated teacher trace; not a trained task policy or validated student",
    }
    schema = RecordingSchema(
        name="g1_tote_wbc",
        robot_type="unitree_g1",
        payload="recording.db",
        metadata=metadata,
        episodes=EpisodeExtractor(extractor="ranges", ranges=[(first, last)]),
        observation={
            "observation.joint_position": joint_feature("coordinator_joint_state", "position"),
            "observation.joint_velocity": joint_feature("coordinator_joint_state", "velocity"),
            "observation.orientation": FeatureSpec(
                stream="imu_features",
                field="orientation_wxyz",
                dtype="float32",
                shape=(4,),
                names=["qw", "qx", "qy", "qz"],
            ),
            "observation.angular_velocity": FeatureSpec(
                stream="imu_features",
                field="angular_velocity_pelvis",
                dtype="float32",
                shape=(3,),
                names=["x", "y", "z"],
            ),
        },
        action={"action": joint_feature("coordinator_joint_command", "position", commands=True)},
        sync=SyncConfig(anchor="observation.joint_position", rate_hz=50, tolerance_ms=1),
        quality=QualityConfig(mode="strict", max_alignment_error_ms=1),
    )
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
