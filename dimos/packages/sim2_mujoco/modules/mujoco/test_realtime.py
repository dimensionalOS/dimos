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

import asyncio
import os
import sys
import threading
from typing import Any

import pytest

from dimos.packages.sim2.protocols import realtime
from dimos.packages.sim2.protocols.environments import LOGISTICS
from dimos.packages.sim2_mujoco.modules.mujoco import module as mujoco_sim
from dimos.packages.sim2_mujoco.modules.mujoco.module import MujocoSim


class _Mach:
    """libSystem's thread_policy_set, recording the policy it was given."""

    def __init__(self, result: int) -> None:
        self.result = result
        self.policy: Any = None
        self.mach_thread_self = lambda: 7

    def mach_timebase_info(self, timebase: Any) -> None:
        timebase._obj.numer, timebase._obj.denom = 1, 1

    def thread_policy_set(self, thread: int, flavor: int, policy: Any, count: int) -> int:
        self.policy = policy._obj
        return self.result


class _Libc:
    def __init__(self, prctl_result: int) -> None:
        self.prctl_result = prctl_result
        self.slack: Any = None

    def prctl(self, option: int, value: int, *_: int) -> int:
        self.slack = (option, value)
        return self.prctl_result


def _on(monkeypatch: pytest.MonkeyPatch, platform: str, library: Any) -> None:
    monkeypatch.setattr(sys, "platform", platform)
    monkeypatch.setattr(realtime.ctypes, "CDLL", lambda *_args, **_kwargs: library)


def _linux(monkeypatch: pytest.MonkeyPatch, rtprio: int, euid: int, setscheduler: Any) -> _Libc:
    libc = _Libc(0)
    _on(monkeypatch, "linux", libc)
    monkeypatch.setattr(realtime.resource, "getrlimit", lambda _limit: (rtprio, rtprio))
    monkeypatch.setattr(realtime.resource, "RLIMIT_RTPRIO", 14, raising=False)
    monkeypatch.setattr(realtime.os, "geteuid", lambda: euid)
    monkeypatch.setattr(realtime.os, "SCHED_FIFO", 1, raising=False)
    monkeypatch.setattr(realtime.os, "sched_param", lambda priority: priority, raising=False)
    monkeypatch.setattr(realtime.os, "sched_setscheduler", setscheduler, raising=False)
    return libc


def test_macos_gets_a_time_constraint_from_the_timestep(monkeypatch: pytest.MonkeyPatch) -> None:
    mach = _Mach(0)
    _on(monkeypatch, "darwin", mach)
    assert realtime.request_realtime(0.002, 0.6).startswith("time-constraint")
    policy = mach.policy
    assert (policy.period, policy.computation, policy.constraint, policy.preemptible) == (
        2_000_000,
        1_200_000,
        2_000_000,
        1,
    )


def test_macos_refusing_the_policy_is_reported(monkeypatch: pytest.MonkeyPatch) -> None:
    _on(monkeypatch, "darwin", _Mach(5))
    assert realtime.request_realtime(0.002, 0.6) == "none (thread_policy_set returned 5)"


def test_linux_without_rtprio_gets_least_timer_slack_only(monkeypatch: pytest.MonkeyPatch) -> None:
    def never(*_: Any) -> None:
        raise AssertionError("SCHED_FIFO asked for without RLIMIT_RTPRIO")

    libc = _linux(monkeypatch, rtprio=0, euid=1000, setscheduler=never)
    assert realtime.request_realtime(0.002, 0.6) == (
        "SCHED_OTHER, timer slack 1 ns (RLIMIT_RTPRIO is 0)"
    )
    assert libc.slack == (realtime._PR_SET_TIMERSLACK, 1)


def test_linux_with_rtprio_gets_sched_fifo(monkeypatch: pytest.MonkeyPatch) -> None:
    asked: list[Any] = []
    _linux(monkeypatch, rtprio=10, euid=1000, setscheduler=lambda *args: asked.append(args))
    assert realtime.request_realtime(0.002, 0.6) == "SCHED_FIFO 1, timer slack 1 ns"
    assert asked == [(0, 1, realtime._FIFO_PRIORITY)]


def test_linux_refusing_sched_fifo_stays_normal(monkeypatch: pytest.MonkeyPatch) -> None:
    def refuse(*_: Any) -> None:
        raise PermissionError(1, "Operation not permitted")

    _linux(monkeypatch, rtprio=0, euid=0, setscheduler=refuse)
    assert realtime.request_realtime(0.002, 0.6) == (
        "SCHED_OTHER, timer slack 1 ns (SCHED_FIFO refused: Operation not permitted)"
    )


def test_other_oses_and_failures_never_raise(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(sys, "platform", "win32")
    assert realtime.request_realtime(0.002, 0.6) == "none (unsupported OS)"

    def missing(*_: Any, **__: Any) -> None:
        raise OSError("no libc")

    monkeypatch.setattr(sys, "platform", "linux")
    monkeypatch.setattr(realtime.ctypes, "CDLL", missing)
    assert realtime.request_realtime(0.002, 0.6) == "none (no libc)"


def test_this_os_takes_the_request_without_raising() -> None:
    """The real call, on a throwaway thread so the test runner's own scheduling is left alone."""
    got: list[str] = []
    thread = threading.Thread(target=lambda: got.append(realtime.request_realtime(0.002, 0.6)))
    thread.start()
    thread.join()
    if sys.platform == "darwin":
        assert got[0].startswith("time-constraint")
    elif sys.platform.startswith("linux"):
        assert "timer slack 1 ns" in got[0]
        # Only that thread: the runner's own thread keeps normal scheduling.
        assert os.sched_getscheduler(0) == os.SCHED_OTHER


class _Backend:
    timestep = 0.002

    def restart_clock(self) -> None:
        pass

    def step(self, hold: bool = False) -> None:
        raise _SteppedError

    def close(self) -> None:
        pass


class _SteppedError(Exception):
    pass


class _Publisher:
    def offer(self, _frame: Any) -> None:
        pass

    def close(self) -> None:
        pass


@pytest.mark.parametrize("enabled", [True, False])
def test_the_stepping_loop_asks_only_when_enabled(
    monkeypatch: pytest.MonkeyPatch, enabled: bool
) -> None:
    asked: list[tuple[float, float]] = []
    monkeypatch.setattr(mujoco_sim, "MujocoBackend", _Backend)
    monkeypatch.setattr(mujoco_sim, "request_realtime", lambda *args: asked.append(args))
    sim_module = MujocoSim(env=LOGISTICS, realtime_thread=enabled, realtime_cpu_share=0.5)
    sim_module._backend, sim_module._publisher = _Backend(), _Publisher()  # type: ignore[assignment]
    sim_module._first_frame = None  # type: ignore[assignment]
    sim_module._built.set()
    try:
        with pytest.raises(_SteppedError):
            asyncio.run(sim_module._run())
    finally:
        sim_module.stop()
    assert asked == ([(0.002, 0.5)] if enabled else [])
