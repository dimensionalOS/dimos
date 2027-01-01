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

from collections.abc import Iterable
from threading import Event, Thread
from typing import Any

from langchain_core.messages import AIMessage
from langchain_core.messages.base import BaseMessage
from reactivex.disposable import Disposable

from dimos.agents.agent_spec import AgentSpec
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.module_events import ModuleEvent
from dimos.core.rpc_client import RPCClient
from dimos.core.stream import In, Out


class Config(ModuleConfig):
    messages: Iterable[BaseMessage]


class AgentTestRunner(Module):
    config: Config
    agent_spec: AgentSpec
    agent: In[BaseMessage]
    agent_idle: In[bool]
    finished: Out[bool]
    added: Out[bool]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._idle_event = Event()
        self._subscription_ready = Event()
        self._thread = Thread(target=self._thread_loop, daemon=True)
        # Only the module events thread reads and sets it.
        self._sending = False

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(Disposable(self.agent.subscribe(self._on_agent_message)))
        self.register_disposable(Disposable(self.agent_idle.subscribe(self._on_agent_idle)))
        # Signal that subscription is ready
        self._subscription_ready.set()
        agent = self.agent_spec
        assert isinstance(agent, RPCClient)
        self.watch_modules(self._on_agent_event, agent.remote_name)

    @rpc
    def stop(self) -> None:
        super().stop()

    def _on_agent_event(self, event: ModuleEvent) -> None:
        # The agent says module_ready each time it has its tools. The first one starts the messages.
        if event.event == "module_ready" and not self._sending:
            self._sending = True
            self._thread.start()

    def _on_agent_idle(self, idle: bool) -> None:
        if idle:
            self._idle_event.set()

    def _on_agent_message(self, message: BaseMessage) -> None:
        # Check for final AIMessage (no tool calls) to signal completion
        is_ai = isinstance(message, AIMessage)
        has_tool_calls = hasattr(message, "tool_calls") and message.tool_calls
        if is_ai and not has_tool_calls:
            self.added.publish(True)

    def _thread_loop(self) -> None:
        # Ensure subscription is ready before sending messages
        if not self._subscription_ready.wait(5):
            raise TimeoutError("Timed out waiting for subscription to be ready.")

        for message in self.config.messages:
            self._idle_event.clear()
            self.agent_spec.add_message(message)
            if not self._idle_event.wait(60):
                raise TimeoutError("Timed out waiting for message to be processed.")

        self.finished.publish(True)
