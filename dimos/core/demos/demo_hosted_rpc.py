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

"""Minimal hosted-module RPC demo blueprint.

Places ``HostedRpcProvider`` on a Host tagged ``role=provider`` and
``HostedRpcCaller`` on a Host tagged ``role=consumer``. The caller invokes
``GreeterSpec`` RPC methods across Hosts over Zenoh and logs the results.

Run with Docker Compose::

    docker compose -f docker/hosted-rpc-demo/compose.yaml up --build
"""

from __future__ import annotations

import asyncio
from collections.abc import AsyncIterator
from contextlib import suppress
import os
import socket
from typing import Protocol

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.spec.utils import Spec
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class GreeterSpec(Spec, Protocol):
    def greet(self, name: str) -> str: ...
    def add(self, a: int, b: int) -> int: ...


class HostedRpcProvider(Module):
    """Serves simple RPC methods on the provider Host."""

    @rpc
    def greet(self, name: str) -> str:
        """Return a greeting identifying the Host and PID that handled the RPC."""
        return f"Hello {name} from {socket.gethostname()} (pid={os.getpid()})"

    @rpc
    def add(self, a: int, b: int) -> int:
        """Add two integers on the provider Host."""
        return a + b


class HostedRpcCallerConfig(ModuleConfig):
    caller_name: str = "consumer"
    a: int = 20
    b: int = 22
    count: int = 3
    interval_seconds: float = 2.0


class HostedRpcCaller(Module):
    """Calls ``GreeterSpec`` RPCs across Hosts from the consumer Host."""

    config: HostedRpcCallerConfig
    greeter: GreeterSpec

    async def main(self) -> AsyncIterator[None]:
        task = asyncio.create_task(self._call_loop())
        try:
            yield
        finally:
            task.cancel()
            with suppress(asyncio.CancelledError):
                await task

    async def _call_loop(self) -> None:
        caller_host = socket.gethostname()
        total = max(self.config.count, 1)
        for index in range(1, total + 1):
            greeting = await asyncio.to_thread(
                self.greeter.greet, f"{self.config.caller_name}@{caller_host}#{index}"
            )
            total_sum = await asyncio.to_thread(self.greeter.add, self.config.a, self.config.b)
            logger.info(
                "Cross-Host RPC succeeded",
                call=index,
                caller_host=caller_host,
                greeting=greeting,
                sum=total_sum,
            )
            if index < total:
                await asyncio.sleep(self.config.interval_seconds)


demo_hosted_rpc = autoconnect(
    HostedRpcProvider.blueprint().hosted(tags={"role": "provider"}),
    HostedRpcCaller.blueprint().hosted(tags={"role": "consumer"}),
).global_config(
    n_workers=1,
    transport="zenoh",
    viewer="none",
    zenoh_shm=False,
)
