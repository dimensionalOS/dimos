# Copyright 2026-2027 Dimensional Inc.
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

"""Smoke test of an installed dimos-imitation.

bin/check-packages runs it in an environment that holds only the wheel and what it declares.
"""

from pathlib import Path
import subprocess
import sys
import tempfile

import h5py

from dimos.imitation.collection.episode import EpisodeStatus
from dimos.imitation.dataprep.build import run_dataprep
from dimos.imitation.dataprep.schema import FeatureSpec, OutputConfig, RecordingSchema, SyncConfig
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.String import String

JOINTS = ["left", "right"]
STAMPS = [10.0, 11.0, 12.0]


def status(ts: float, state: str, event: str, saved: int) -> String:
    document = EpisodeStatus(
        ts=ts, state=state, last_event=event, episodes_saved=saved, episodes_discarded=0
    )
    return String(document.to_json())


if __name__ == "__main__":
    dimos = Path(sys.executable).with_name("dimos")
    subprocess.run([dimos, "imitation", "--help"], check=True, stdout=subprocess.DEVNULL)

    # A recording as a collection leaves it: one saved episode of three joint states.
    joints = FeatureSpec(
        stream="measured", field="position", dtype="float32", shape=(2,), names=JOINTS
    )
    schema = RecordingSchema(
        name="smoke",
        robot_type="custom",
        payload="recording.db",
        observation={"state": joints},
        action={"action": joints},
        sync=SyncConfig(anchor="state", rate_hz=1, tolerance_ms=20),
    )
    with tempfile.TemporaryDirectory() as folder:
        recording = Path(folder)
        (recording / "schema.json").write_text(schema.model_dump_json())
        with SqliteStore(path=str(recording / schema.payload)) as store:
            episodes = store.stream("status", String, codec="json")
            measured = store.stream("measured", JointState, codec="lcm")
            episodes.append(status(STAMPS[0], "recording", "start", 0), ts=STAMPS[0])
            for ts in STAMPS:
                measured.append(JointState(ts=ts, name=JOINTS, position=[ts, -ts]), ts=ts)
            episodes.append(status(STAMPS[-1], "idle", "save", 1), ts=STAMPS[-1])

        saved = RecordingSchema.read(recording)
        config = saved.dataprep_config(
            recording, OutputConfig(format="hdf5", path=recording / "dataset.h5")
        )
        with h5py.File(run_dataprep(config), "r") as dataset:
            states = dataset["episodes/episode_000000/observation/state"][:].tolist()
    print(f"{len(states)} frames in the dataset: {states}")
    assert states == [[ts, -ts] for ts in STAMPS]
