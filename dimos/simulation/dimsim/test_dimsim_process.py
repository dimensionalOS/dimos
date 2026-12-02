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

from collections.abc import Callable, Iterator
import json
import os
import subprocess
import sys
import threading
import time

import pytest
from pytest_mock import MockerFixture

from dimos.protocol.service.zenoh_wire import make_zenoh_config
from dimos.protocol.service.zenohservice import ZenohConfig
from dimos.simulation.dimsim import dimsim_process
from dimos.simulation.dimsim.config import DimSimConfig
from dimos.simulation.dimsim.dimsim_process import DimSimProcess


@pytest.fixture
def fake_dimsim() -> Iterator[Callable[[str], DimSimProcess]]:
    """A DimSimProcess around a python child standing in for the deno bridge."""
    started: list[DimSimProcess] = []

    def make(script: str) -> DimSimProcess:
        proc = DimSimProcess(DimSimConfig())
        proc.process = subprocess.Popen(
            [sys.executable, "-u", "-c", script],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        proc._start_log_reader()
        started.append(proc)
        return proc

    yield make
    for proc in started:
        proc.stop()


def test_ready_line_unblocks(fake_dimsim: Callable[[str], DimSimProcess]) -> None:
    proc = fake_dimsim(
        "import time\n"
        "print('[bridge] :8090 (zenoh bridge)')\n"
        "print('[bridge:default] ready')\n"
        "time.sleep(30)\n"
    )
    proc.wait_until_ready(timeout=10.0)


def test_exit_before_ready_fails_fast(fake_dimsim: Callable[[str], DimSimProcess]) -> None:
    proc = fake_dimsim("import sys\nprint('[dimsim] vite build failed (exit 1).')\nsys.exit(3)\n")
    with pytest.raises(RuntimeError, match="code 3"):
        proc.wait_until_ready(timeout=10.0)


def test_silent_process_times_out(fake_dimsim: Callable[[str], DimSimProcess]) -> None:
    proc = fake_dimsim("import time\nprint('[headless] Launching: render=cpu')\ntime.sleep(30)\n")
    with pytest.raises(TimeoutError, match="did not report ready"):
        proc.wait_until_ready(timeout=0.6)


def test_zenoh_settings_reach_only_the_child(mocker: MockerFixture) -> None:
    mocker.patch.object(dimsim_process, "_check_lfs_stubs")
    mocker.patch.object(dimsim_process, "ensure_deno", return_value="deno")
    launch = mocker.patch("subprocess.Popen")
    mocker.patch.object(DimSimProcess, "_start_log_reader")
    proc = DimSimProcess(DimSimConfig(headless=False), zenoh_key="dimos/dimsim/abc")

    proc.start()

    env = launch.call_args.kwargs["env"]
    assert env["DIMSIM_ZENOH_KEY"] == "dimos/dimsim/abc"
    expected = make_zenoh_config(ZenohConfig().to_wire())
    assert json.loads(env["DIMSIM_ZENOH_CONFIG"]) == json.loads(str(expected))
    assert "DIMSIM_ZENOH_KEY" not in os.environ


def test_a_set_cancel_launches_nothing(mocker: MockerFixture) -> None:
    mocker.patch.object(dimsim_process, "_check_lfs_stubs")
    mocker.patch.object(dimsim_process, "ensure_deno", return_value="deno")
    mocker.patch.object(dimsim_process, "ensure_playwright_chromium")
    launch = mocker.patch("subprocess.Popen")
    cancel = threading.Event()
    cancel.set()

    DimSimProcess(DimSimConfig()).start(cancel)

    launch.assert_not_called()


def test_cancel_ends_the_ready_wait(fake_dimsim: Callable[[str], DimSimProcess]) -> None:
    proc = fake_dimsim("import time\ntime.sleep(30)\n")
    cancel = threading.Event()
    # A cancelled start's caller sets cancel, then stops the child.
    timer = threading.Timer(0.2, lambda: (cancel.set(), proc.stop()))
    timer.start()
    began = time.monotonic()
    try:
        proc.wait_until_ready(timeout=10.0, cancel=cancel)
    finally:
        timer.join()

    assert time.monotonic() - began < 2


def test_two_stops_at_once_stop_the_child_once(
    fake_dimsim: Callable[[str], DimSimProcess],
) -> None:
    proc = fake_dimsim("import time\ntime.sleep(30)\n")
    errors: list[BaseException] = []

    def stop() -> None:
        try:
            proc.stop()
        except BaseException as error:
            errors.append(error)

    stops = [threading.Thread(target=stop) for _ in range(2)]
    for thread in stops:
        thread.start()
    for thread in stops:
        thread.join(10)

    assert not any(thread.is_alive() for thread in stops)
    assert errors == []
    assert proc.process is None
