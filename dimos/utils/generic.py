# Copyright 2025-2026 Dimensional Inc.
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

from collections.abc import Callable, Collection, Iterator
from contextlib import contextmanager, suppress
import gc
import hashlib
from ipaddress import ip_address
import json
import math
import os
import socket
import string
from typing import Any, Generic, TypeVar, overload
import uuid

import psutil


def pin_worker(cpu: int | Collection[int]) -> None:
    """Bind this dedicated Linux worker, including already running threads."""
    cpus = {cpu} if isinstance(cpu, int) else set(cpu)
    if not cpus or not hasattr(os, "sched_setaffinity"):
        return
    for thread in psutil.Process().threads():
        with suppress(ProcessLookupError):  # A short-lived executor thread may have exited.
            os.sched_setaffinity(thread.id, cpus)  # type: ignore[attr-defined]  # Linux


def set_worker_nice(nice: int) -> None:
    """Best-effort Linux scheduling priority adjustment for a dedicated worker."""
    if not hasattr(os, "setpriority"):
        return
    with suppress(PermissionError, OSError):
        os.setpriority(os.PRIO_PROCESS, 0, nice)


@contextmanager
def high_rate_worker_gc() -> Iterator[None]:
    """Give transient message bursts more room in a dedicated Python worker.

    This affects the whole interpreter. Use only in an isolated process.
    With the CPython 700 allocation default, full collections interrupted
    500 Hz simulation and high-rate recording for tens of milliseconds.
    A tenfold young-generation budget keeps collection enabled and avoids
    changing custom thresholds or how often older generations are visited
    relative to the young generation.
    """
    threshold = gc.get_threshold()[0]
    if threshold != 700:
        yield
        return
    gc.set_threshold(7000)
    try:
        yield
    finally:
        gc.set_threshold(threshold)


def get_local_ips(*, family: socket.AddressFamily = socket.AF_INET) -> list[tuple[str, str]]:
    """Return non-loopback ``(ip, interface_name)`` pairs, using IPv4 by default.

    Picks up physical, virtual, and VPN interfaces (including Tailscale).
    IPv6 link-local addresses are excluded: their scope is local to the host,
    so they cannot be used directly in browser links on another device.
    """
    results: list[tuple[str, str]] = []
    for iface, addrs in psutil.net_if_addrs().items():
        for addr in addrs:
            if addr.family != family:
                continue
            ip = ip_address(addr.address)
            if ip.is_loopback or (ip.version == 6 and ip.is_link_local):
                continue
            results.append((addr.address, iface))
    return results


def connect_host(bind_host: str) -> str:
    """The host a client on this machine dials to reach a server bound to ``bind_host``."""
    if bind_host in ("0.0.0.0", "::"):
        return "localhost"
    return f"[{bind_host}]" if ":" in bind_host else bind_host


_T = TypeVar("_T")


def truncate_display_string(arg: Any, max: int | None = None) -> str:
    """
    If we print strings that are too long that potentially obscures more important logs.

    Use this function to truncate it to a reasonable length (configurable from the env).
    """
    string = str(arg)

    if max is not None:
        max_chars = max
    else:
        max_chars = int(os.getenv("TRUNCATE_MAX", "2000"))

    if max_chars == 0 or len(string) <= max_chars:
        return string

    return string[:max_chars] + "...(truncated)..."


def extract_json_from_llm_response(response: str) -> Any:
    start_idx = response.find("{")
    end_idx = response.rfind("}") + 1

    if start_idx >= 0 and end_idx > start_idx:
        json_str = response[start_idx:end_idx]
        try:
            return json.loads(json_str)
        except Exception:
            pass

    return None


def finite_number(value: Any, name: str) -> float:
    """Validate an untrusted JSON number: not a bool, not a string, finite."""
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number, got {value!r}")
    return float(value)


def short_id(from_string: str | None = None) -> str:
    alphabet = string.digits + string.ascii_letters
    base = len(alphabet)

    if from_string is None:
        num = uuid.uuid4().int
    else:
        hash_bytes = hashlib.sha1(from_string.encode()).digest()[:16]
        num = int.from_bytes(hash_bytes, "big")

    min_chars = 18

    chars: list[str] = []
    while num > 0 or len(chars) < min_chars:
        num, rem = divmod(num, base)
        chars.append(alphabet[rem])

    return "".join(reversed(chars))[:min_chars]


class classproperty(Generic[_T]):
    def __init__(self, fget: Callable[..., _T]) -> None:
        self.fget = fget

    @overload
    def __get__(self, obj: None, cls: type) -> _T: ...
    @overload
    def __get__(self, obj: object, cls: type) -> _T: ...
    def __get__(self, obj: object | None, cls: type) -> _T:
        return self.fget(cls)
