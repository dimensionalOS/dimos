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

"""Asks the OS to wake the calling thread on time: the world sleeps one timestep between steps."""

import ctypes
import ctypes.util
import os
import resource
import sys

from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# macOS <mach/thread_policy.h>
_THREAD_TIME_CONSTRAINT_POLICY = 2
# Linux <linux/prctl.h>
_PR_SET_TIMERSLACK = 29
# The lowest SCHED_FIFO priority: above every normal thread, below anything the system made real-time on purpose.
_FIFO_PRIORITY = 1


class _TimeConstraint(ctypes.Structure):
    _fields_ = [
        ("period", ctypes.c_uint32),
        ("computation", ctypes.c_uint32),
        ("constraint", ctypes.c_uint32),
        ("preemptible", ctypes.c_int),
    ]


class _Timebase(ctypes.Structure):
    _fields_ = [("numer", ctypes.c_uint32), ("denom", ctypes.c_uint32)]


def request_realtime(period: float, cpu_share: float) -> str:
    """Puts the calling thread under real-time scheduling for a loop that runs every ``period`` seconds and uses ``cpu_share`` of it; returns what it got. Never raises."""
    try:
        if sys.platform == "darwin":
            mode = _time_constraint(period, cpu_share)
        elif sys.platform.startswith("linux"):
            mode = _linux()
        else:
            mode = "none (unsupported OS)"
    except Exception as error:
        mode = f"none ({error})"
    logger.info(f"sim2: the stepping thread's scheduling: {mode}")
    return mode


def _time_constraint(period: float, cpu_share: float) -> str:
    system = ctypes.CDLL(ctypes.util.find_library("System"))
    timebase = _Timebase()
    system.mach_timebase_info(ctypes.byref(timebase))

    # Mach absolute time counts ticks of numer/denom nanoseconds.
    period_ticks = int(period * 1e9 * timebase.denom / timebase.numer)
    # Preemptible: past its computation in a period the kernel only drops it back to normal priority.
    policy = _TimeConstraint(period_ticks, int(period_ticks * cpu_share), period_ticks, 1)
    system.mach_thread_self.restype = ctypes.c_uint32
    result = system.thread_policy_set(
        system.mach_thread_self(),
        _THREAD_TIME_CONSTRAINT_POLICY,
        ctypes.byref(policy),
        # The policy's length in integer_t words, as THREAD_TIME_CONSTRAINT_POLICY_COUNT defines it.
        ctypes.sizeof(_TimeConstraint) // ctypes.sizeof(ctypes.c_int),
    )
    if result != 0:
        return f"none (thread_policy_set returned {result})"
    return f"time-constraint (period {period * 1e3:.3g} ms, computation {period * cpu_share * 1e3:.3g} ms)"


def _linux() -> str:
    libc = ctypes.CDLL(ctypes.util.find_library("c"), use_errno=True)
    # The least slack the kernel adds to this thread's sleeps (50 us by default), so they end when asked.
    slack = (
        "timer slack 1 ns"
        if libc.prctl(_PR_SET_TIMERSLACK, 1, 0, 0, 0) == 0
        else "default timer slack"
    )
    allowed = resource.getrlimit(resource.RLIMIT_RTPRIO)[0]
    if os.geteuid() != 0 and allowed != resource.RLIM_INFINITY and allowed < _FIFO_PRIORITY:
        return f"SCHED_OTHER, {slack} (RLIMIT_RTPRIO is {allowed})"
    try:
        # pid 0 is the calling thread on Linux, not the whole process.
        os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(_FIFO_PRIORITY))
    except OSError as error:
        return f"SCHED_OTHER, {slack} (SCHED_FIFO refused: {error.strerror})"
    return f"SCHED_FIFO {_FIFO_PRIORITY}, {slack}"
