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

"""Native OpenYAM collection interoperability over the production transport."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
from typing import Any, cast
import uuid

import numpy as np
import pytest

pytest.importorskip("dimos.registry.hardware", reason="dimos-hardware is not installed")
pytest.importorskip("dimos.registry.imitation", reason="dimos-imitation is not installed")
pytest.importorskip("dimos.registry.teleop", reason="dimos-teleop is not installed")

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.core.global_config import global_config
from dimos.core.transport import ZenohTransport
from dimos.imitation.collection.episode import EpisodeStatus
from dimos.imitation.dataprep.core import extract_episodes
from dimos.imitation.dataprep.schema import EpisodeExtractor
from dimos.memory.registry import InvalidRecordingError
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.protocol import DimosMsg
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.String import String
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.protocol.pubsub.impl.zenohpubsub import QOS_NEVER_DROP, Topic
from dimos.robot.manipulators.openyam.blueprints.learning_quest_collection import (
    openyam_quest_collection,
)
from dimos.utils.testing.waiting import wait_until

pytestmark = [
    pytest.mark.native_e2e,
    pytest.mark.skipif_macos,
    pytest.mark.skipif_aarch64,
]

_RUST_WORKSPACE = (
    DIMOS_PROJECT_ROOT / "packages" / "dimos-core" / "crates" / "dimos-memory-recorder"
)
_EXECUTABLE = Path(
    os.environ.get(
        "DIMOS_MEMORY_RECORDER_TEST_EXECUTABLE",
        str(DIMOS_PROJECT_ROOT / "target" / "debug" / "dimos-memory-recorder"),
    )
)


@pytest.fixture(scope="module")
def native_recorder_executable() -> Path:
    if "DIMOS_MEMORY_RECORDER_TEST_EXECUTABLE" not in os.environ:
        subprocess.run(
            ["cargo", "build", "--locked", "-p", "dimos-memory-recorder"],
            cwd=_RUST_WORKSPACE,
            check=True,
        )
    return _EXECUTABLE


def _stream_count(path: Path, name: str) -> int:
    try:
        store = SqliteStore(path=str(path), read_only=True)
    except (FileNotFoundError, InvalidRecordingError):
        return 0  # The native writer has not created the file or registry yet.
    with store:
        return store.stream(name).count() if name in store.list_streams() else 0


def test_native_collection_records_typed_zenoh_streams(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    native_recorder_executable: Path,
) -> None:
    monkeypatch.setattr(global_config, "transport", "zenoh")
    directory = tmp_path / "native-openyam"
    artifact = directory / "recording.db"
    atom = next(
        atom
        for atom in openyam_quest_collection.solidify().active_blueprints
        if atom.name == "recorder"
    )
    recorder = atom.module(
        executable=str(native_recorder_executable),
        source_dir=None,
        build_command=None,
        **{**atom.kwargs, "recording": directory, "format": "sqlite"},
    )
    topic_prefix = f"dimos/test/native-collection/{uuid.uuid4().hex}"
    payload_types: dict[str, type[Any]] = {
        "wrist_image": Image,
        "coordinator_joint_state": JointState,
        "coordinator_joint_command": JointState,
        "status": String,
        "tf": TFMessage,
    }
    publishers: dict[str, ZenohTransport[Any]] = {}
    for name, payload_type in payload_types.items():
        transport = ZenohTransport(
            Topic(
                f"{topic_prefix}/{name}",
                cast("type[DimosMsg]", payload_type),
                qos=QOS_NEVER_DROP,
            )
        )
        getattr(recorder, name).transport = transport
        publishers[name] = transport

    def publish(name: str, message: Any) -> None:
        publishers[name].broadcast(
            None, String(message.to_json()) if isinstance(message, EpisodeStatus) else message
        )

    try:
        recorder.build()
        recorder.start()
        ready = EpisodeStatus(
            ts=1.0,
            state="idle",
            last_event="init",
            episodes_saved=0,
            episodes_discarded=0,
        )
        wait_until(
            lambda: (publish("status", ready), _stream_count(artifact, "status") > 0)[1],
            timeout=10.0,
            interval=0.1,
            message="native recorder did not receive the Zenoh status stream",
        )

        publish(
            "status",
            EpisodeStatus(
                ts=10.0,
                state="recording",
                last_event="start",
                episodes_saved=0,
                episodes_discarded=0,
                task_label="pick",
            ),
        )
        publish(
            "wrist_image",
            Image(
                ts=10.0,
                frame_id="wrist_camera_link",
                format=ImageFormat.RGB,
                data=np.full((16, 16, 3), 127, dtype=np.uint8),
            ),
        )
        publish(
            "coordinator_joint_state",
            JointState(
                ts=10.0,
                frame_id="coordinator",
                name=["shoulder", "wrist"],
                position=[0.25, -0.5],
                velocity=[0.0, 0.0],
                effort=[0.0, 0.0],
            ),
        )
        publish(
            "coordinator_joint_command",
            JointState(
                ts=10.0,
                frame_id="coordinator",
                name=["shoulder", "wrist"],
                position=[0.3, -0.4],
                velocity=[],
                effort=[],
            ),
        )
        publish(
            "status",
            EpisodeStatus(
                ts=11.0,
                state="idle",
                last_event="save",
                episodes_saved=1,
                episodes_discarded=0,
                task_label="pick",
            ),
        )
        wait_until(
            lambda: all(
                _stream_count(artifact, name) >= count
                for name, count in {
                    "wrist_image": 1,
                    "coordinator_joint_state": 1,
                    "coordinator_joint_command": 1,
                    "status": 3,
                }.items()
            ),
            timeout=10.0,
            interval=0.05,
            message="native recorder did not persist every collection stream",
        )
    finally:
        recorder.stop()
        for publisher in publishers.values():
            publisher.stop()

    with SqliteStore(path=str(artifact), must_exist=True) as store:
        image_observation = store.stream("wrist_image", Image).last()
        image = image_observation.data
        image_ts = image_observation.ts
        joint_observation = store.stream("coordinator_joint_state", JointState).last()
        joints = joint_observation.data
        joint_ts = joint_observation.ts
        action = store.stream("coordinator_joint_command", JointState).last().data
        statuses = [
            (observation.ts, EpisodeStatus.from_json(observation.data.data).last_event)
            for observation in store.stream("status", String).to_list()
        ]
        episodes = extract_episodes(store, EpisodeExtractor(status_stream="status"))

    assert image_ts == 10.0
    assert image.frame_id == "wrist_camera_link"
    assert image.data.shape == (16, 16, 3)
    assert joint_ts == 10.0
    assert joints.position == [0.25, -0.5]
    assert action.position == [0.3, -0.4]
    assert statuses[-2:] == [
        (10.0, "start"),
        (11.0, "save"),
    ]
    assert [(episode.start_ts, episode.end_ts, episode.task_label) for episode in episodes] == [
        (10.0, 11.0, "pick")
    ]
