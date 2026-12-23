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


from io import StringIO
from typing import Any

import pytest
from rich.console import Console

from dimos.imitation.dataprep.inspection import print_inspection


@pytest.fixture
def recording_info():
    return {
        "format": "recording",
        "path": "/recordings/session-001/recording.mcap",
        "streams": {"coordinator_joint_state": 6206, "status": 2, "wrist_image": 1953},
        "status_stream": "status",
        "episodes": 1,
        "saved_episodes": 1,
        "discarded_episodes": 0,
        "incomplete_episodes": [],
        "quality": [
            {
                "episode_id": "ep_000000",
                "valid": True,
                "mode": "strict",
                "expected_frames": 673,
                "emitted_frames": 673,
                "filled_frames": 0,
                "source_rates_hz": {"observation.images.wrist": 30.000210029462686},
                "max_gaps_ms": {"observation.images.wrist": 34.532785415649414},
                "max_alignment_error_ms": 5.251407623291016,
                "rejection_reasons": [],
            }
        ],
    }


def render(info, *, verbose=False, width=100):
    output = StringIO()
    print_inspection(
        info, console=Console(file=output, width=width, color_system=None), verbose=verbose
    )
    return output.getvalue()


def test_recording_summary_rounds_metrics_and_omits_successful_episode_details(recording_info):
    output = render(recording_info)
    for value in (
        "Recording · session-001",
        "1 saved",
        "6,206",
        "1,953",
        "PASS",
        "673 emitted / 673 expected",
        "0 filled",
        "30.00 Hz",
        "34.53 ms",
        "5.25 ms",
    ):
        assert value in output
    assert "ep_000000" not in output
    assert "30.000210029462686" not in output
    assert "Camera spread" not in output
    assert "Video reuse" not in output
    assert "Command age" not in output


def test_timing_metrics_summarize_measured_episodes(recording_info: dict[str, Any]) -> None:
    first = recording_info["quality"][0]
    first.update(max_camera_spread_ms=0.0, reused_video_frames={"top": 1, "side": 2})
    first["max_command_age_ms"] = {"action": 0.0}
    recording_info.update(saved_episodes=3, episodes=3)
    recording_info["quality"].extend(
        [
            dict(
                first,
                episode_id="ep_000001",
                max_camera_spread_ms=30.0,
                max_command_age_ms={"arm": 3.0, "grip": 30.333},
            ),
            dict(
                first,
                episode_id="ep_000002",
                max_camera_spread_ms=None,
                reused_video_frames={"top": 0},
                max_command_age_ms={},
            ),
        ]
    )

    output = " ".join(render(recording_info, verbose=True, width=80).split())

    assert output.count("Camera spread 30.00 ms") == 2
    assert output.count("Camera spread 0.00 ms") == 1
    assert "Video reuse 6" in output
    assert output.count("Video reuse 3") == 2
    assert "Video reuse 0" in output
    assert output.count("Command age 30.33 ms") == 2
    assert output.count("Command age 0.00 ms") == 1


def test_summary_aggregates_metrics_and_always_shows_issues(recording_info):
    failed = {
        **recording_info["quality"][0],
        "episode_id": "ep_000001",
        "valid": False,
        "emitted_frames": 600,
        "filled_frames": 5,
        "source_rates_hz": {"observation.images.wrist": 20.0},
        "max_gaps_ms": {"observation.images.wrist": 100.0},
        "max_alignment_error_ms": 25.0,
        "rejection_reasons": ["Missing action samples"],
    }
    recording_info.update(saved_episodes=2, episodes=3, discarded_episodes=1)
    recording_info["quality"].append(failed)
    recording_info["incomplete_episodes"] = [{"start_ts": 123.456, "task_label": "pick [cube]"}]
    output = render(recording_info)
    for value in (
        "2 saved · 1 discarded · 1 incomplete",
        "FAIL",
        "1/2 assessed",
        "1,273 emitted / 1,346 expected",
        "5 filled",
        "20.00-30.00 Hz",
        "100.00 ms",
        "25.00 ms",
        "ep_000001",
        "Missing action samples",
        "pick [cube]",
        "123.46 s",
    ):
        assert value in output
    assert "ep_000000" not in output


def test_verbose_shows_successful_episode_and_mode(recording_info):
    output = render(recording_info, verbose=True)
    assert "ep_000000 · PASS · strict" in output
    assert output.count("673 emitted / 673 expected") == 2


def test_camera_misses_only_in_verbose_output(recording_info: dict[str, Any]) -> None:
    recording_info["quality"][0].update(
        camera_misses=[
            dict(
                feature="wrist",
                stream="[left]",
                target_ts=0.5,
                nearest_error_ms=None,
                tolerance_ms=12,
            ),
            dict(
                feature="front",
                stream="front",
                target_ts=1.0,
                nearest_error_ms=25,
                tolerance_ms=20,
            ),
            dict(
                feature="side",
                stream="side",
                target_ts=1.5,
                nearest_error_ms=20.000000000000018,
                tolerance_ms=20,
            ),
            dict(
                feature="top",
                stream="top",
                target_ts=2.0,
                nearest_error_ms=10.75,
                tolerance_ms=10.75,
            ),
        ],
        omitted_camera_misses=14,
    )
    assert "Camera misses" not in render(recording_info)
    output = render(recording_info, verbose=True)
    for value in (
        "Camera misses (14 omitted)",
        "wrist ([left]) at 0.500000 s · nearest unavailable · tolerance 12 ms",
        "front at 1.000000 s · nearest 25 ms · tolerance 20 ms",
        "side at 1.500000 s · nearest 20 ms (just over the limit) · tolerance 20 ms",
        "top at 2.000000 s · nearest 10.75 ms (just over the limit) · tolerance 10.75 ms",
    ):
        assert value in output
    assert output.count("just over the limit") == 2


@pytest.mark.parametrize("empty", [False, True])
def test_unassessed_recordings_never_report_pass(recording_info, empty):
    recording_info.pop("quality")
    if empty:
        recording_info.update(episodes=0, saved_episodes=0, streams={}, status_stream=None)
    output = render(recording_info)
    assert "Not assessed" in output
    assert "PASS" not in output
    if empty:
        assert "No episodes" in output
        assert "No recorded streams" in output
        assert "Episode markers: unavailable" in output


@pytest.mark.parametrize("kind", ["hdf5", "lerobot"])
def test_dataset_summary(kind):
    info = {
        "format": kind,
        "path": "/datasets/pick",
        "version": "v3.0",
        "robot": "openyam",
        "episodes": 2,
        "frames": 1234,
        "fps": 30.0,
        "episode_lengths": {"min": 600, "max": 634, "mean": 617.0, "uniform": False},
        "shapes_uniform": True,
        "has_stats": False,
        "observation": {"wrist": {"shape": [480, 640, 3], "dtype": "uint8"}},
        "action": {"action": {"shape": [7], "dtype": "float32"}},
    }
    output = render(info)
    for value in (
        kind.upper(),
        "v3.0",
        "openyam",
        "1,234",
        "30.00 Hz",
        "600-634 frames",
        "617.00",
        "480 x 640 x 3",
        "float32",
        "Not available",
    ):
        assert value in output


def test_narrow_output_preserves_literal_paths_and_reasons(recording_info):
    recording_info["path"] = "/recordings/[bold]literal[/bold]/recording.mcap"
    recording_info["quality"][0].update(
        valid=False, rejection_reasons=["Missing [red]camera[/red] samples at recording end"]
    )
    output = render(recording_info, width=40)
    compact = "".join(output.split())
    assert "/recordings/[bold]literal[/bold]/recording.mcap" in compact
    assert "Missing[red]camera[/red]samplesatrecordingend" in compact
    assert "\x1b[" not in output
