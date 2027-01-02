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

import json
import math
from pathlib import Path
from queue import Queue
import struct
from typing import Any, BinaryIO

import numpy as np
import pytest

from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.nav_msgs.Path import Path as NavPath
from dimos.msgs.raw.actionlib_msgs.GoalStatus import GoalStatus
from dimos.msgs.raw.std_msgs.Time import Time
from dimos.robot.deeprobotics.m20.sim2.video.record import (
    STATE_LENGTH,
    EventLog,
    FrameSchedule,
    path_event,
    save_recording,
    start_streaming,
    wait_for_goal_end,
)


def load_recording(out: Path) -> dict[str, Any]:
    """A recording: its npz, or, for a run stopped before writing it, the world USD and states streamed beside it as they came (``<out>.usd``, ``<out>.states``)."""
    if out.exists():
        with np.load(out, allow_pickle=False) as archive:
            blob = archive["states"].tobytes()
            ends = np.cumsum(archive["state_sizes"])
            meta = json.loads(str(archive["meta"]))
            return {
                "usd": archive["usd"].tobytes().decode(),
                "states": [
                    blob[end - size : end]
                    for size, end in zip(archive["state_sizes"], ends, strict=True)
                ],
                "commands": [
                    (int(time_ns), float(vx), float(wz))
                    for time_ns, vx, wz in zip(
                        archive["command_ns"],
                        archive["command_vx"],
                        archive["command_wz"],
                        strict=True,
                    )
                ],
                "status": meta["status"],
                "hz": meta["hz"],
            }
    data = Path(f"{out}.states").read_bytes()
    states, at = [], 0
    while at + STATE_LENGTH.size <= len(data):
        (size,) = STATE_LENGTH.unpack_from(data, at)
        if at + STATE_LENGTH.size + size > len(data):
            break
        states.append(data[at + STATE_LENGTH.size : at + STATE_LENGTH.size + size])
        at += STATE_LENGTH.size + size
    meta = json.loads(Path(f"{out}.meta.json").read_text())
    return {
        "usd": Path(f"{out}.usd").read_text(),
        "states": states,
        "commands": [],
        "status": {},
        "hz": meta["hz"],
    }


def test_a_plan_whose_poses_have_no_heading_is_logged_with_null_yaws() -> None:
    plan = NavPath(
        frame_id="world",
        poses=[
            PoseStamped(position=[1.0, 2.0, 0.5], orientation=[0.0, 0.0, 0.0, 0.0]),
            PoseStamped(position=[1.5, 2.0, 0.5], orientation=[0.0, 0.0, 0.7071068, 0.7071068]),
        ],
    )
    logged = path_event("global", plan)
    assert logged["xyz"] == [[1.0, 2.0, 0.5], [1.5, 2.0, 0.5]]
    assert logged["yaw"] == [None, pytest.approx(math.pi / 2)]


def test_a_saved_recording_loads_back_the_same(tmp_path: Path) -> None:
    sent = {
        "usd": '#usda 1.0\ndef Xform "world" {}\n',
        "states": [b"\x00\x01", b"", b"state three"],
        "commands": [(1_700_000_000_123_456_789, 0.8, -0.35)],
        "status": {"steps": 12},
        "hz": 30.0,
    }
    save_recording(tmp_path / "run.rec", sent)
    assert load_recording(tmp_path / "run.rec") == sent


def test_a_save_cut_short_leaves_the_streamed_recording_to_load(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    out = tmp_path / "run.rec"
    Path(f"{out}.usd").write_text("#usda 1.0\n")
    Path(f"{out}.states").write_bytes(struct.pack("<I", 3) + b"abc")
    Path(f"{out}.meta.json").write_text(json.dumps({"hz": 30.0}))

    def disk_full(file: BinaryIO, **arrays: object) -> None:
        file.write(b"PK\x03\x04")
        raise OSError("no space left on device")

    monkeypatch.setattr(np, "savez", disk_full)
    with pytest.raises(OSError):
        save_recording(out, {"usd": "", "states": [], "commands": [], "status": {}, "hz": 30.0})
    assert load_recording(out)["states"] == [b"abc"]


def test_frames_keep_the_requested_rate_from_a_faster_stream() -> None:
    schedule = FrameSchedule(30.0)
    tick_ns = 5_000_000
    kept = [tick for tick in range(201) if schedule.due(tick * tick_ns)]
    # 0 to 1 s at 30 Hz: deadlines k / 30 s for k = 0..30, each kept on the first 200 Hz tick at or after it
    assert len(kept) == 31
    for frame, tick in enumerate(kept):
        assert 0 <= tick * tick_ns - frame * schedule.step_ns < tick_ns


def test_a_replaced_goals_preempted_is_not_the_new_goals_end() -> None:
    over: Queue[tuple[int, int, int] | None] = Queue()
    over.put((GoalStatus.PREEMPTED, 10, 5))
    over.put((GoalStatus.SUCCEEDED, 11, 7))
    assert wait_for_goal_end(over, Time(11, 7)) == GoalStatus.SUCCEEDED


def test_a_goal_one_ns_off_is_another_goal() -> None:
    over: Queue[tuple[int, int, int] | None] = Queue()
    over.put((GoalStatus.ABORTED, 1766000000, 99999904))
    over.put((GoalStatus.SUCCEEDED, 1766000000, 99999905))
    assert wait_for_goal_end(over, Time(1766000000, 99999905)) == GoalStatus.SUCCEEDED


def test_a_new_recording_over_an_old_one_loads_as_the_new_run(tmp_path: Path) -> None:
    out = tmp_path / "run.rec"
    save_recording(
        out,
        {"usd": "#usda 1.0\n", "states": [b"old"], "commands": [], "status": {}, "hz": 30.0},
    )
    with start_streaming(out, "#usda 1.0\n", 30.0) as streamed:
        streamed.write(struct.pack("<I", 3) + b"new")
    assert load_recording(out)["states"] == [b"new"]


def test_a_new_recording_whose_scene_write_fails_leaves_no_older_states_beside_it(
    tmp_path: Path, mocker: Any
) -> None:
    out = tmp_path / "run.rec"
    Path(f"{out}.states").write_bytes(struct.pack("<I", 3) + b"old")
    mocker.patch.object(Path, "write_text", side_effect=OSError("disk full"))
    with pytest.raises(OSError):
        start_streaming(out, "#usda 1.0\n", 30.0)
    assert not Path(f"{out}.states").exists()


def test_an_event_after_the_log_closes_is_dropped(tmp_path: Path) -> None:
    path = tmp_path / "run.events"
    log = EventLog(path.open("w"))
    log.write("battery", {"percentage": 0.5})
    log.close()
    log.write("battery", {"percentage": 0.4})
    assert [json.loads(line)["percentage"] for line in path.read_text().splitlines()] == [0.5]
