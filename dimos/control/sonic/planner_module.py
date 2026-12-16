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

"""Dedicated SONIC trajectory inference for trackers that consume dense poses."""

from pathlib import Path
import time
from typing import Any, ClassVar, Protocol

import numpy as np
from numpy.typing import NDArray
from pydantic import Field

from dimos.control.sonic.models import sonic_model_directory
from dimos.control.sonic.motion_planner import SonicMotionPlanner
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.spec.utils import Spec
from dimos.utils.generic import pin_worker


class SonicPlannerSpec(Spec, Protocol):
    def plan_locomotion(
        self,
        context: NDArray[Any],
        *,
        mode: int,
        movement: NDArray[Any],
        facing: NDArray[Any],
        speed: float,
    ) -> NDArray[np.float32]: ...


class SonicPlannerConfig(ModuleConfig):
    model_path: Path = Field(default_factory=lambda: sonic_model_directory() / "planner_sonic.onnx")
    cpu_simulation: bool = False
    cpu: int | None = None


class SonicPlanner(Module):
    """Own the model and its CUDA session. The requesting policy owns playback."""

    config: SonicPlannerConfig
    dedicated_worker: ClassVar[bool] = True

    @rpc
    def build(self) -> None:
        super().build()
        if self.config.cpu is not None:
            pin_worker(self.config.cpu)
        self._planner = SonicMotionPlanner(
            self.config.model_path, cpu_simulation=self.config.cpu_simulation
        )
        self._last_ms = 0.0
        self._calls = 0

    @rpc
    def plan_locomotion(
        self,
        context: NDArray[Any],
        *,
        mode: int,
        movement: NDArray[Any],
        facing: NDArray[Any],
        speed: float,
    ) -> NDArray[np.float32]:
        """Generate a dense 50 Hz trajectory from four context poses in G1 joint order."""
        started = time.perf_counter()
        poses = self._planner.generate(
            context, mode=mode, movement=movement, facing=facing, speed=speed
        )
        self._last_ms = (time.perf_counter() - started) * 1000
        self._calls += 1
        return poses

    @rpc
    def planner_status(self) -> dict[str, float | int]:
        """Report worker execution time separately from the consumer's full request latency."""
        return {"calls": self._calls, "last_generate_ms": self._last_ms}
