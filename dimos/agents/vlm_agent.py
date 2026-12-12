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

from typing import TYPE_CHECKING, Any

from langchain_core.messages import AIMessage, HumanMessage, SystemMessage
from reactivex.disposable import Disposable

from dimos.agents.system_prompt import SYSTEM_PROMPT
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.sensor_msgs.Image import Image
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from langchain_core.language_models.chat_models import BaseChatModel

logger = setup_logger()


class VLMAgentConfig(ModuleConfig):
    model: str = "gpt-4o"
    system_prompt: str | None = SYSTEM_PROMPT


class VLMAgent(Module):
    """Stream-first agent for vision queries with optional RPC access."""

    config: VLMAgentConfig

    color_image: In[Image]
    query_stream: In[HumanMessage]
    answer_stream: Out[AIMessage]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)

        # ~2s: langchain's chat-model machinery pulls transformers+torch; deferred
        # to keep module import (test collection, CLI startup) light.
        from langchain.chat_models import init_chat_model

        if self.config.model.startswith("ollama:"):
            from dimos.agents.ollama_agent import ensure_ollama_model

            ensure_ollama_model(self.config.model.removeprefix("ollama:"))

        self._llm: BaseChatModel = init_chat_model(self.config.model)
        logger.info(
            "VLM agent model ready.", model=self.config.model, backend=type(self._llm).__name__
        )
        self._latest_image: Image | None = None
        self._history: list[AIMessage | HumanMessage] = []
        self._system_message = SystemMessage(self.config.system_prompt or SYSTEM_PROMPT)

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(Disposable(self.color_image.subscribe(self._on_image)))
        self.register_disposable(Disposable(self.query_stream.subscribe(self._on_query)))

    @rpc
    def stop(self) -> None:
        super().stop()

    def _on_image(self, image: Image) -> None:
        self._latest_image = image

    def _on_query(self, msg: HumanMessage) -> None:
        if not self._latest_image:
            self.answer_stream.publish(AIMessage(content="No image available yet."))
            return

        query_text = self._extract_text(msg)
        response = self._invoke_image(self._latest_image, query_text)
        self.answer_stream.publish(response)

    def _extract_text(self, msg: HumanMessage) -> str:
        content = msg.content
        if isinstance(content, str):
            return content
        if isinstance(content, list):
            for part in content:
                if isinstance(part, dict) and part.get("type") == "text":
                    return str(part.get("text", ""))
        return str(content)

    def _invoke(self, msg: HumanMessage, **kwargs: Any) -> AIMessage:
        messages = [self._system_message, msg]
        response = self._llm.invoke(messages, **kwargs)
        self._history.extend([msg, response])
        return response

    def _invoke_image(
        self, image: Image, query: str, response_format: dict[str, Any] | None = None
    ) -> AIMessage:
        content = [{"type": "text", "text": query}, *image.agent_encode()]
        kwargs: dict[str, Any] = {}
        if response_format and self.config.model.startswith("ollama:"):
            match response_format:
                case {"type": "json_object"}:
                    kwargs["format"] = "json"
                case {"type": "json_schema", "json_schema": {"schema": dict() as schema}}:
                    kwargs["format"] = schema
                case {"type": "text"}:
                    pass
                case _:
                    raise ValueError("Expected a json_object, json_schema or text response format")
        elif response_format:
            kwargs["response_format"] = response_format
        return self._invoke(HumanMessage(content=content), **kwargs)

    @rpc
    def clear_history(self) -> None:
        self._history.clear()

    @rpc
    def query(self, query: str) -> str:
        response = self._invoke(HumanMessage(query))
        content = response.content
        return content if isinstance(content, str) else str(content)

    @rpc
    def query_image(
        self, image: Image, query: str, response_format: dict[str, Any] | None = None
    ) -> str:
        response = self._invoke_image(image, query, response_format=response_format)
        content = response.content
        return content if isinstance(content, str) else str(content)
