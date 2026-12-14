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

"""The live view: its arm scene, its episode follower and what its server sends."""

from collections.abc import Callable, Iterator
import json
import os
from pathlib import Path
import socket
import struct
import time
from typing import Any

import numpy as np
import pytest
import requests
from websockets.sync.client import ClientConnection, connect

from dimos.agents.robot_use import types as api
from dimos.agents.robot_use.live_view.scene import ArmScene, joint_positions
from dimos.agents.robot_use.live_view.server import LiveViewServer, LiveViewSettings
from dimos.agents.robot_use.live_view.sources import EpisodeTail
from dimos.agents.robot_use.perception import contours
from dimos.agents.robot_use.robot_use_module import event_value
from dimos.robot.manipulators.openyam.config import make_openyam_model_config


def _until(check: Callable[[], Any], timeout: float = 5.0) -> Any:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        value = check()
        if value:
            return value
        time.sleep(0.02)
    raise AssertionError("timed out")


def _free_port() -> int:
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        port: int = probe.getsockname()[1]
        return port


def _event(path: Path, **record: Any) -> None:
    with path.open("a") as events:
        events.write(json.dumps({"t": time.time(), "step": 1, **record}) + "\n")


def test_the_arm_scene_places_the_grasp_point_in_the_world() -> None:
    base = np.eye(4)
    base[2, 3] = 0.076
    scene = ArmScene(make_openyam_model_config().model, base, "gripper_tip")

    names = [f"arm/yam_joint{i}" for i in range(1, 7)]
    poses = scene.poses(joint_positions(names, [0.0, 1.047, 1.047, 0.0, 0.0, 0.0]))

    assert np.reshape(poses["base"], (4, 4))[2, 3] == pytest.approx(0.076)
    # The home posture's grasp point, as the robot API reports it.
    tip = np.reshape(poses["gripper_tip"], (4, 4))[:3, 3]
    assert tip == pytest.approx([0.3723, 0.0, 0.3295 + 0.076], abs=0.003)
    assert {"arm_link_1", "arm_link_6", "hand_left_finger"} <= set(scene.links)
    assert all(scene.glb(link)[:4] == b"glTF" for link in scene.links)


def test_the_episode_tail_follows_the_newest_episode(tmp_path: Path) -> None:
    first = tmp_path / "20260101-000000_standby"
    first.mkdir()
    _event(first / "events.jsonl", event="robot_call", name="state")
    seen: list[dict[str, Any]] = []
    tail = EpisodeTail(tmp_path, seen.append, poll_s=0.02)
    tail.start()
    try:
        _until(lambda: len(seen) == 2)
        # A line is handed on only once it is whole.
        with (first / "events.jsonl").open("a") as events:
            events.write('{"t": 1, "step": 2, "event": "robot_res')
            events.flush()
            time.sleep(0.1)
            events.write('ult", "name": "state"}\n')
        _until(lambda: len(seen) == 3)
        second = tmp_path / "20260101-000100_standby"
        second.mkdir()
        _event(second / "events.jsonl", event="robot_call", name="goto")
        os.utime(second / "events.jsonl", (time.time() + 5, time.time() + 5))
        _until(lambda: len(seen) == 5)
    finally:
        tail.stop()

    assert [(r["type"], r.get("name"), r.get("event")) for r in seen] == [
        ("episode", first.name, None),
        ("event", "state", "robot_call"),
        ("event", "state", "robot_result"),
        ("episode", second.name, None),
        ("event", "goto", "robot_call"),
    ]


@pytest.fixture
def served(tmp_path: Path) -> Iterator[tuple[LiveViewServer, Path]]:
    episode = tmp_path / "episodes" / "20260101-000000_standby"
    (episode / "pictures").mkdir(parents=True)
    (episode / "pictures" / "snapshot1_cam_head.jpg").write_bytes(b"\xff\xd8 not really")
    (tmp_path / "secret.jpg").write_bytes(b"outside")
    _event(episode / "events.jsonl", event="robot_call", name="state")
    server = LiveViewServer(
        LiveViewSettings(
            cameras=["cam_head"],
            episodes_dir=tmp_path / "episodes",
            gateway_sockets=[],
            port=_free_port(),
        )
    )
    server.start()
    try:
        _until(lambda: _up(server))
        yield server, episode
    finally:
        server.stop()


def _up(server: LiveViewServer) -> bool:
    try:
        _get(server, "")
    except requests.ConnectionError:
        return False
    return True


def _get(server: LiveViewServer, path: str) -> requests.Response:
    return requests.get(server.url + path, timeout=5)


def _messages(ws: ClientConnection, until: Callable[[list[Any]], bool]) -> list[Any]:
    got: list[Any] = []
    end = time.monotonic() + 5
    while not until(got):
        assert time.monotonic() < end, f"timed out with {got}"
        message = ws.recv(timeout=5)
        got.append(message if isinstance(message, bytes) else json.loads(message))
    return got


def test_a_browser_gets_the_setup_and_history_then_live_updates(
    served: tuple[LiveViewServer, Path],
) -> None:
    server, episode = served
    _until(lambda: len(server.hub.robot) == 2)  # the episode and its event

    with connect(server.url.replace("http", "ws") + "ws") as ws:
        first = _messages(ws, lambda got: len(got) == 3)
        assert [m["type"] for m in first] == ["hello", "episode", "event"]
        assert first[0]["cameras"] == ["cam_head"]

        _event(episode / "events.jsonl", event="robot_result", name="state", result="State()")
        server.on_joint_state(["arm/yam_joint1"], [0.5], [0.0], [1.5], 10.0)
        server.on_image("cam_head", np.zeros((48, 64, 3), np.uint8), 12.5)
        later = _messages(
            ws,
            lambda got: any(isinstance(m, bytes) for m in got)
            and any(isinstance(m, dict) and m["type"] == "joints" for m in got)
            and any(isinstance(m, dict) and m.get("event") == "robot_result" for m in got),
        )

    joints = next(m for m in later if isinstance(m, dict) and m["type"] == "joints")
    assert joints["position"] == [0.5]
    assert joints["effort"] == [1.5]
    frame = next(m for m in later if isinstance(m, bytes))
    name_length = frame[1]
    assert frame[0] == 1
    assert frame[2 : 2 + name_length] == b"cam_head"
    assert struct.unpack("<d", frame[2 + name_length : 10 + name_length]) == (12.5,)
    assert frame[10 + name_length : 12 + name_length] == b"\xff\xd8"  # a JPEG


def test_the_page_serves_episode_pictures_and_nothing_outside(
    served: tuple[LiveViewServer, Path],
) -> None:
    server, episode = served

    assert _get(server, f"episodes/{episode.name}/pictures/snapshot1_cam_head.jpg").ok
    assert _get(server, "episodes/%2e%2e/secret.jpg").status_code == 404
    assert _get(server, f"episodes/{episode.name}/events.jsonl").status_code == 404
    assert "<title>Robot live view</title>" in _get(server, "").text


def test_mask_outlines_follow_the_mask() -> None:
    mask = np.zeros((100, 120), bool)
    mask[20:40, 30:90] = True
    mask[70:75, 10:15] = True

    outlines = contours(mask)

    assert len(outlines) == 2
    big = np.array(outlines[0])
    assert sorted(map(tuple, big)) == [(30, 20), (30, 39), (89, 20), (89, 39)]


def test_robot_results_are_logged_as_plain_json() -> None:
    move = api.Move(
        arm="arm",
        ok=True,
        stop="reached",
        blocked=False,
        steps=3,
        error_mm=1.25,
        error_deg=0.5,
        lag_mm=0.0,
        tip=[0.1, 0.2, 0.3],
        steps_left=None,
    )

    value = event_value([move, np.float32(2.5), np.arange(3)])

    assert json.loads(json.dumps(value)) == value
    assert value[0]["error_mm"] == 1.25
    assert value[1:] == [2.5, [0, 1, 2]]
    assert event_value(np.zeros(10_000)) is None  # too big for an event
    assert event_value(object()) is None
