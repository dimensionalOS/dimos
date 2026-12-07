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

import json
from pathlib import Path
import subprocess
from typing import Any

import pytest
from typer.testing import CliRunner

from dimos.cli.dimos import main
from dimos.core.resource_monitor import profile
from dimos.core.resource_monitor.profile import (
    count_gil_samples,
    is_off,
    suggest_request,
    summarize,
)


def _worker(pid: int, modules: list[str], cpu: float, **fields: Any) -> dict[str, Any]:
    return {
        "pid": pid,
        "alive": True,
        "modules": modules,
        "dedicated": False,
        "cpu_requested": 0.1 * len(modules),
        "cpu_percent": cpu,
        "pss": 50 * 1048576,
        "wakeup_p99_ms": 1.0,
        "wakeup_max_ms": 2.0,
        **fields,
    }


def _row(**fields: Any) -> dict[str, Any]:
    return {
        "modules": ["Planner"],
        "dedicated": False,
        "cpu_request": 0.1,
        "gil_share": 0.02,
        "gil_peak": 0.03,
        "wakeup_p99_ms": 1.0,
        "cpu_percent_mean": 4.0,
        "cpu_percent_p95": 9.0,
        "pss_mb": 50.0,
        "wakeup_max_ms": 2.0,
        **fields,
    }


@pytest.mark.parametrize(
    ("gil_peak", "wakeup_p99_ms", "expected"),
    [
        pytest.param(0.0, 0.0, 0.05, id="idle-gets-the-smallest-step"),
        pytest.param(0.02, 5.0, 0.1, id="scaled-then-rounded-up"),
        pytest.param(0.05, 5.0, 0.25, id="next-step"),
        pytest.param(0.15, 5.0, 0.5, id="largest-step"),
        pytest.param(0.2, 5.0, None, id="above-the-budget"),
        pytest.param(0.01, 25.0, None, id="long-holds"),
    ],
)
def test_suggest_request(gil_peak: float, wakeup_p99_ms: float, expected: float | None) -> None:
    assert suggest_request(gil_peak, wakeup_p99_ms, scale=3.0) == expected


def test_count_gil_samples_counts_a_stack_for_the_innermost_process() -> None:
    # A forkserver command line holds semicolons and quotes of its own.
    forkserver = 'process 10:"dimos run";process 11:"python -c from x import main; main(4)"'
    raw = (
        f'{forkserver};process 20:"python -c from x import main; main(4)";run (a.py:1) 7\n'
        f'{forkserver};process 20:"python -c from x import main; main(4)";step (b.py:2) 3\n'
        f'{forkserver};process 21:"python -c from x import main; main(4)";run (a.py:1) 5\n'
        'process 10:"dimos run";loop (c.py:3) 2\n'
    )

    assert count_gil_samples(raw) == {20: 10, 21: 5, 10: 2}


def test_summarize_makes_a_row_per_worker_with_the_busiest_first() -> None:
    messages = [
        {
            "workers": [
                _worker(20, ["Planner"], cpu, wakeup_p99_ms=p99, wakeup_max_ms=p99 * 2),
                _worker(21, ["Mapper", "Costs"], 50.0, wakeup_p99_ms=None, wakeup_max_ms=None),
                {"pid": 0, "alive": False},
            ]
        }
        for cpu, p99 in [(2.0, 1.0), (4.0, 6.0), (30.0, 3.0)]
    ]

    chunks = [count_gil_samples(f'process 21:"x";f {count}\n') for count in (100, 500)]

    mapper, planner = summarize(messages, chunks, 1000)

    assert (mapper["modules"], mapper["cpu_request"]) == (["Mapper", "Costs"], 0.2)
    assert (mapper["gil_share"], mapper["gil_peak"]) == (0.3, 0.5)
    assert (mapper["wakeup_p99_ms"], mapper["wakeup_max_ms"]) == (0.0, 0.0)
    assert planner["gil_share"] == 0.0
    assert (planner["cpu_percent_mean"], planner["cpu_percent_p95"]) == (12.0, 4.0)
    # One report with a long wait moves the max and not the p99.
    assert (planner["wakeup_p99_ms"], planner["wakeup_max_ms"], planner["pss_mb"]) == (
        3.0,
        12.0,
        50.0,
    )


@pytest.mark.parametrize(
    ("fields", "expected"),
    [
        pytest.param({"gil_peak": 0.03}, False, id="within-2x"),
        pytest.param({"gil_peak": 0.04, "cpu_request": 0.25}, False, id="rounded-up-to-it"),
        pytest.param({"gil_peak": 0.0}, False, id="light-module-on-the-default"),
        pytest.param({"gil_peak": 0.0, "cpu_request": 0.25}, True, id="asks-too-much"),
        pytest.param({"gil_peak": 0.08}, True, id="asks-too-little"),
        pytest.param({"wakeup_p99_ms": 30.0}, True, id="should-be-dedicated"),
        pytest.param({"gil_peak": 0.4, "dedicated": True}, False, id="already-dedicated"),
        pytest.param({"gil_peak": 0.4, "modules": ["A", "B"]}, False, id="shared-worker"),
    ],
)
def test_is_off(fields: dict[str, Any], expected: bool) -> None:
    assert is_off(_row(**fields), scale=3.0) is expected


def test_profile_measures_the_running_stack(mocker, tmp_path: Path) -> None:
    message = {
        "coordinator": {"pid": 10},
        "workers": [_worker(20, ["Planner"], 4.0), _worker(21, ["Mapper"], 60.0)],
    }
    startup = {"coordinator": {"pid": 10}, "workers": [_worker(20, ["Planner"], 99.0)]}

    def py_spy(command: list[str], **_: Any) -> subprocess.CompletedProcess[str]:
        assert "--pid=10" in command and "--duration=10" in command
        # The stats of the measured window arrive while py-spy records.
        transport.subscribe.call_args.args[0](message)
        output = next(arg for arg in command if arg.startswith("--output="))
        raw = b'process 21:"not utf-8: \xff";f %d\n' % next(counts)
        Path(output.removeprefix("--output=")).write_bytes(raw)
        return subprocess.CompletedProcess(command, 0, "", "")

    # The recording is made in two chunks, and the second one is the busy one.
    counts = iter([200, 600])

    transport = mocker.patch.object(profile, "make_transport").return_value
    transport.subscribe.side_effect = lambda on_stats: on_stats(startup)
    mocker.patch.object(profile.shutil, "which", return_value="py-spy")
    mocker.patch.object(profile.subprocess, "run", side_effect=py_spy)
    report = tmp_path / "report.json"

    result = CliRunner().invoke(main, ["profile", "--seconds", "20", "--json", str(report)])

    assert result.exit_code == 0, result.output
    lines = result.output.splitlines()
    assert (
        lines[1].split() == "Mapper 0.400 0.600 60% 60% 50 MB 1.0 ms 2.0 ms 0.10 dedicated".split()
    )
    assert lines[2].split() == "Planner 0.000 0.000 4% 4% 50 MB 1.0 ms 2.0 ms 0.10 0.05".split()
    assert lines[3].startswith("2 workers (0 dedicated), 100 MB PSS in total.")
    saved = json.loads(report.read_text())
    assert (saved["seconds"], saved["scale"]) == (20, 3.0)
    assert [row["modules"] for row in saved["workers"]] == [["Mapper"], ["Planner"]]
    transport.stop.assert_called_once()


def test_profile_without_a_dtop_run_says_how_to_start_one(mocker) -> None:
    mocker.patch.object(profile, "make_transport")
    mocker.patch.object(profile.shutil, "which", return_value="py-spy")
    mocker.patch.object(profile, "_STATS_TIMEOUT", 0.0)

    result = CliRunner().invoke(main, ["profile"])

    assert result.exit_code == 1
    assert "dimos --dtop run" in result.output


def test_compare_lists_modules_whose_current_request_is_off(mocker, tmp_path: Path) -> None:
    # GilBurner declares the default request of 0.1, and it is not dedicated.
    mocker.patch.dict(
        profile.all_modules, {"gil-burner": "dimos.core.demos.gil_burner.GilBurner"}, clear=True
    )
    report = tmp_path / "report.json"
    rows = [
        # Ran dedicated, when its request did not matter. The checkout now shares it on 0.1.
        _row(modules=["GilBurner"], gil_peak=0.1, cpu_request=0.5, dedicated=True),
        _row(modules=["NotRegistered"], gil_peak=0.03),
    ]
    report.write_text(json.dumps({"seconds": 60, "scale": 3.0, "workers": rows}))

    result = CliRunner().invoke(main, ["profile", "--compare", str(report)])

    assert result.exit_code == 0, result.output
    _, *listed = result.output.splitlines()
    assert [line.split()[0] for line in listed] == ["GilBurner"]
    assert listed[0].split()[-2:] == ["0.10", "0.50"]
