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

"""A bad neighbor: a module that holds the GIL of its worker."""

from __future__ import annotations

from collections.abc import AsyncIterator
import ctypes
import threading

from pydantic import Field

from dimos.core.module import Module, ModuleConfig


class GilBurnerConfig(ModuleConfig):
    # A zero share provides an idle baseline.
    share: float = Field(default=0.3, ge=0, le=1)
    # Length of one hold. Nothing interrupts a hold. Python code is different: it
    # gives the GIL up after the switch interval, which is 5 ms.
    hold_ms: float = Field(default=5.0, ge=0.001, allow_inf_nan=False)


class GilBurner(Module):
    """Holds the GIL for a set share of the time, in holds of a set length.

    Put it in the worker of a module under test (``--n-workers 1`` puts every
    shared module in one worker) and watch that module's output. It shows how the
    module copes with a busy neighbor.
    """

    config: GilBurnerConfig

    async def main(self) -> AsyncIterator[None]:
        if self.config.share == 0:
            yield
            return
        stopping = threading.Event()
        thread = threading.Thread(
            target=self._burn, args=(stopping,), name="gil-burner", daemon=True
        )
        thread.start()
        try:
            yield
        finally:
            stopping.set()
            thread.join()

    def _burn(self, stopping: threading.Event) -> None:
        # A PyDLL call keeps the GIL until it returns, and usleep uses no CPU while it does.
        hold_gil = ctypes.PyDLL(None).usleep
        hold = self.config.hold_ms / 1000
        idle = hold / self.config.share - hold
        while not stopping.wait(idle):
            hold_gil(int(hold * 1_000_000))


demo_gil_burner = GilBurner.blueprint()
