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

from __future__ import annotations

import platform
import plistlib
import shutil
import socket
import subprocess
import time
from typing import Any

import psutil


class SystemSampler:
    """Bounded host sampling for dtop. No RPCs or work in control processes.

    OS counters stay on this monitor's thread. GPU tools run at most once per
    five seconds, with a deadline; unavailable measurements remain explicit.
    CPU percentages here are machine-normalized, process percentages are not.
    """

    def __init__(self) -> None:
        self._net: dict[str, Any] = {}
        self._at: float | None = None
        self._gpu_at = 0.0
        self._gpu: dict[str, Any] = {"available": False, "reason": "not sampled"}
        self._primed = False

    def sample(self) -> dict[str, Any]:
        now = time.monotonic()
        cores = psutil.cpu_percent(interval=None, percpu=True)
        memory = psutil.virtual_memory()
        swap = psutil.swap_memory()
        counters = psutil.net_io_counters(pernic=True)
        links = psutil.net_if_stats()
        elapsed = now - self._at if self._at is not None else None
        network = []
        for name, count in counters.items():
            before = self._net.get(name)
            link = links.get(name)
            network.append(
                {
                    "name": name,
                    "up": link.isup if link else None,
                    "speed_mbps": link.speed or None if link else None,
                    "rx_bytes_sec": counter_rate(count, before, elapsed, "bytes_recv"),
                    "tx_bytes_sec": counter_rate(count, before, elapsed, "bytes_sent"),
                    "rx_drops_sec": counter_rate(count, before, elapsed, "dropin"),
                    "tx_drops_sec": counter_rate(count, before, elapsed, "dropout"),
                    "rx_errors_sec": counter_rate(count, before, elapsed, "errin"),
                    "tx_errors_sec": counter_rate(count, before, elapsed, "errout"),
                }
            )
        self._net, self._at = counters, now
        if now - self._gpu_at >= 5:
            self._gpu = gpu_sample()
            self._gpu_at = now
        result = {
            "hostname": socket.gethostname(),
            "platform": platform.system(),
            "sampled_at": time.time(),
            "sample_interval_s": elapsed,
            "cpu_percent": sum(cores) / len(cores) if cores and self._primed else None,
            "cpu_per_core": cores if self._primed else [],
            "cpu_count": len(cores),
            "memory_used": memory.total - memory.available,
            "memory_total": memory.total,
            "memory_percent": memory.percent,
            "swap_used": swap.used,
            "load_average": list(psutil.getloadavg()),
            "network": network,
            "gpu": {**self._gpu, "age_s": now - self._gpu_at},
        }
        self._primed = True
        return result


def gpu_sample() -> dict[str, Any]:
    """Read documented device counters where available, without root/powermetrics."""
    try:
        if platform.system() == "Darwin":
            output = subprocess.run(
                ["/usr/sbin/ioreg", "-r", "-d", "1", "-c", "IOAccelerator", "-a"],
                capture_output=True,
                timeout=0.5,
                check=True,
            )
            devices = []
            for item in plistlib.loads(output.stdout):
                metrics = item.get("PerformanceStatistics", {})
                if "Device Utilization %" in metrics:
                    devices.append(
                        {
                            "name": item.get("IOClass", "GPU"),
                            "utilization_percent": metrics["Device Utilization %"],
                            "renderer_percent": metrics.get("Renderer Utilization %"),
                            "tiler_percent": metrics.get("Tiler Utilization %"),
                            "memory_used": metrics.get("In use system memory"),
                        }
                    )
            return {
                "available": bool(devices),
                "source": "IOAccelerator",
                "devices": devices,
                "reason": None if devices else "OS exposes no GPU utilization counter",
            }
        if command := shutil.which("nvidia-smi"):
            nvidia_output = subprocess.run(
                [
                    command,
                    "--query-gpu=name,utilization.gpu,memory.used,memory.total,temperature.gpu",
                    "--format=csv,noheader,nounits",
                ],
                capture_output=True,
                text=True,
                timeout=0.5,
                check=True,
            )
            devices = []
            for line in nvidia_output.stdout.strip().splitlines():
                name, busy, used, total, temperature = (part.strip() for part in line.split(","))
                devices.append(
                    {
                        "name": name,
                        "utilization_percent": float(busy),
                        "memory_used": float(used) * 1048576,
                        "memory_total": float(total) * 1048576,
                        "temperature_c": float(temperature),
                    }
                )
            return {"available": True, "source": "nvidia-smi", "devices": devices}
        return {
            "available": False,
            "reason": "No supported GPU counter provider (IOAccelerator or nvidia-smi)",
        }
    except (
        OSError,
        ValueError,
        subprocess.SubprocessError,
        plistlib.InvalidFileException,
    ) as error:
        return {"available": False, "reason": f"GPU counter unavailable: {type(error).__name__}"}


def counter_rate(current: Any, previous: Any, elapsed: float | None, key: str) -> float | None:
    if previous is None or elapsed is None or elapsed <= 0:
        return None
    delta = getattr(current, key) - getattr(previous, key)
    return delta / elapsed if delta >= 0 else None
