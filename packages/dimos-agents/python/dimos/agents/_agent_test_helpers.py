# Copyright 2026-2027 Dimensional Inc.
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

"""Run the agent on a recorded conversation, for the tests of any package with skills."""

from collections.abc import Callable, Iterator
from contextlib import contextmanager
from pathlib import Path
from threading import Event
from typing import Any

from langchain_core.messages.base import BaseMessage

from dimos.agents.agent import Agent
from dimos.agents.mcp.mcp_server import McpServer
from dimos.agents.testing.agent_test_runner import AgentTestRunner
from dimos.core.coordination.blueprints import Blueprint, autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.global_config import global_config
from dimos.core.transport import pLCMTransport


@contextmanager
def agent_runner(
    fixtures: Path, test_name: str, mcp_port: int, lcm_url: str
) -> Iterator[Callable[..., list[BaseMessage]]]:
    """A function that runs blueprints with an agent and returns the conversation.

    Args:
        fixtures: The folder of the recorded model responses. RECORD=1 writes them.
        test_name: Names the recording, unless the call names another one.
        mcp_port: The port of the MCP server.
        lcm_url: The bus of the test.
    """
    coordinator = None
    transports: list[pLCMTransport[Any]] = []
    unsubs: list[Callable[[], None]] = []

    def run(
        *,
        blueprints: list[Blueprint],
        messages: list[BaseMessage],
        system_prompt: str | None = None,
        fixture: str | None = None,
        mcp_server_last: bool = False,
    ) -> list[BaseMessage]:
        history: list[BaseMessage] = []
        finished_event = Event()

        agent_transport: pLCMTransport[BaseMessage] = pLCMTransport("/agent", url=lcm_url)
        finished_transport: pLCMTransport[Any] = pLCMTransport("/finished", url=lcm_url)
        transports.extend([agent_transport, finished_transport])

        unsubs.append(agent_transport.subscribe(history.append))
        unsubs.append(finished_transport.subscribe(lambda _: finished_event.set()))

        # Always a fixture, or the agent asks a real model. MockModel plays it back and fails
        # when it is missing. With RECORD=1 it asks a real model and writes the fixture.
        model_fixture = str(fixtures / (fixture or f"{test_name}.json"))

        blueprint = autoconnect(
            *blueprints,
            McpServer.blueprint(port=mcp_port),
            Agent.blueprint(system_prompt=system_prompt, model_fixture=model_fixture),
            AgentTestRunner.blueprint(messages=messages),
        )
        if mcp_server_last:
            blueprint = autoconnect(blueprint, McpServer.blueprint(port=mcp_port))

        global_config.update(viewer="none", transport="lcm")  # fixture uses pLCMTransport sidecars

        nonlocal coordinator
        coordinator = ModuleCoordinator.build(blueprint)

        if not finished_event.wait(60):
            raise TimeoutError("Timed out waiting for agent to finish processing messages.")

        return history

    try:
        yield run
    finally:
        if coordinator is not None:
            coordinator.stop()

        for transport in transports:
            transport.stop()

        for unsub in unsubs:
            unsub()
