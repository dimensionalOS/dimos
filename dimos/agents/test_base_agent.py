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

from collections.abc import Iterator
from dataclasses import dataclass
from typing import Any, Generic, TypeVar

from langchain_core.messages import AIMessage, HumanMessage
import numpy as np
from numpy.typing import NDArray
import pytest
from pytest_mock import MockerFixture
from typing_extensions import TypedDict  # pydantic refuses typing.TypedDict before 3.12

from dimos.agents.agent import Agent
from dimos.agents.base_agent import BaseAgent
from dimos.agents.typesafe.types import SystemOneRequest
from dimos.agents.vlm_agent import VLMAgent
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.core import rpc
from dimos.core.global_config import GlobalConfig
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.protocol.encode import cbor

T = TypeVar("T")


@dataclass(frozen=True)
class ImageQuery:
    text: str
    images: tuple[Image, ...] = ()


@dataclass(frozen=True)
class RobotQuery:
    state: JointState
    odom: Odometry
    command: str


class Reading(TypedDict):
    sensor: str
    value: float


class TextAgent(BaseAgent[str, str]):
    @rpc
    def infer(self, x: str) -> str:
        return x.upper()


class LoudTextAgent(TextAgent):
    pass


class CaptionAgent(BaseAgent[ImageQuery, str]):
    @rpc
    def infer(self, x: ImageQuery) -> str:
        shapes = ", ".join(f"{image.width}x{image.height}" for image in x.images)
        return f"{x.text}: {shapes}"


class RobotAgent(BaseAgent[RobotQuery, dict[str, float]]):
    @rpc
    def infer(self, x: RobotQuery) -> dict[str, float]:
        return {
            "joints": float(len(x.state.name)),
            "x": x.odom.pose.position.x,
            "words": float(len(x.command.split())),
        }


class DictAgent(BaseAgent[dict[str, float], list[str]]):
    @rpc
    def infer(self, x: dict[str, float]) -> list[str]:
        return sorted(x)


class ReadingAgent(BaseAgent[Reading, float]):
    pass


class Embedder(BaseAgent[tuple[str | Image, ...], NDArray[np.float32]]):
    pass


class OneInput(BaseAgent[T, str], Generic[T]):
    pass


class BytesAgent(OneInput[bytes]):
    pass


class Batch(BaseAgent[list[T], str], Generic[T]):
    pass


class IntBatch(Batch[int]):
    pass


def _image() -> Image:
    return Image(data=np.zeros((4, 6, 3), dtype=np.uint8), format=ImageFormat.RGB)


def _robot_query() -> RobotQuery:
    return RobotQuery(
        state=JointState(name=["hip", "knee"], position=[0.1, 0.2]),
        odom=Odometry(pose=Pose(1.5, 0.0, 0.0)),
        command="walk to the door",
    )


@pytest.mark.parametrize(
    "agent, input_type, output_type",
    [
        (TextAgent, str, str),
        (LoudTextAgent, str, str),
        (DictAgent, dict[str, float], list[str]),
        (BytesAgent, bytes, str),
        (IntBatch, list[int], str),
    ],
)
def test_an_agent_carries_the_types_it_names(
    agent: type[BaseAgent[Any, Any]], input_type: object, output_type: object
) -> None:
    assert (agent.input_type, agent.output_type) == (input_type, output_type)


def test_an_agent_without_types_is_refused_when_defined() -> None:
    with pytest.raises(TypeError, match="must name its input and output types"):
        type("Untyped", (BaseAgent,), {})


def test_an_agent_that_leaves_a_type_open_is_refused_when_defined() -> None:
    with pytest.raises(TypeError, match="unbound"):
        type("Open", (OneInput,), {})


@pytest.mark.parametrize(
    "agent, value, accepted",
    [
        (TextAgent, "hello", True),
        (TextAgent, 3, False),
        (CaptionAgent, ImageQuery("what is this?"), True),
        (CaptionAgent, "what is this?", False),
        (RobotAgent, None, False),
        (DictAgent, {"a": 1.0}, True),
        (DictAgent, {"a": "one"}, False),
        (DictAgent, {1: 1.0}, False),
        (ReadingAgent, {"sensor": "lidar", "value": 0.5}, True),
        (ReadingAgent, {"sensor": "lidar"}, False),
        (Embedder, ("a door", _image()), True),
        (Embedder, ("a door", 3), False),
        (IntBatch, [1, 2], True),
        (IntBatch, ["a"], False),
    ],
)
def test_accepts_checks_a_value_against_the_input_type(
    agent: type[BaseAgent[Any, Any]], value: object, accepted: bool
) -> None:
    assert agent.accepts(value) is accepted


@pytest.fixture
def coordinator() -> Iterator[ModuleCoordinator]:
    mc = ModuleCoordinator(g=GlobalConfig(n_workers=1, viewer="none"))
    mc.start()
    try:
        yield mc
    finally:
        mc.stop()


def test_infer_runs_over_rpc_with_each_kind_of_input(coordinator: ModuleCoordinator) -> None:
    for agent in (TextAgent, CaptionAgent, RobotAgent, DictAgent):
        coordinator.load_module(agent)

    assert coordinator.get_instance(TextAgent).infer("hello") == "HELLO"
    assert (
        coordinator.get_instance(CaptionAgent).infer(ImageQuery("two views", (_image(), _image())))
        == "two views: 6x4, 6x4"
    )
    assert coordinator.get_instance(RobotAgent).infer(_robot_query()) == {
        "joints": 2.0,
        "x": 1.5,
        "words": 4.0,
    }
    assert coordinator.get_instance(DictAgent).infer({"b": 2.0, "a": 1.0}) == ["a", "b"]


def test_the_messages_an_agent_takes_and_returns_survive_the_wire() -> None:
    human = HumanMessage(
        content=[{"type": "text", "text": "what is this?"}, *_image().agent_encode()]
    )
    answer = AIMessage(content="a door", tool_calls=[{"name": "observe", "args": {}, "id": "c1"}])
    request = SystemOneRequest(
        state={"goal": "chair"},
        questions={"seen": {"type": "noul", "instructions": "Is it visible?"}},
    )

    for value in (human, answer):
        back = cbor.decode(cbor.encode(value))
        assert type(back) is type(value) and back.content == value.content
    assert cbor.decode(cbor.encode(answer)).tool_calls == answer.tool_calls
    assert cbor.decode(cbor.encode(request)) == request
    assert Agent.accepts(cbor.decode(cbor.encode(human)))


@pytest.mark.parametrize(
    "response_format, expected",
    [
        ({"type": "json_object"}, {"format": "json"}),
        (
            {"type": "json_schema", "json_schema": {"schema": {"type": "object"}}},
            {"format": {"type": "object"}},
        ),
        ({"type": "text"}, {}),
        ({"type": "json_schema"}, None),
    ],
)
def test_ollama_image_response_format(
    mocker: MockerFixture, response_format: dict[str, Any], expected: dict[str, Any] | None
) -> None:
    mocker.patch("dimos.agents.ollama_agent.ensure_ollama_model")
    model = mocker.patch("langchain.chat_models.init_chat_model").return_value
    model.invoke.return_value = AIMessage(content="answer")
    agent = VLMAgent(model="ollama:qwen3-vl:8b")
    try:
        if expected is None:
            with pytest.raises(ValueError):
                agent.query_image(_image(), "describe", response_format=response_format)
            model.invoke.assert_not_called()
            return
        agent.query_image(_image(), "describe", response_format=response_format)
        assert model.invoke.call_args.kwargs == expected
    finally:
        agent.stop()

    other = VLMAgent(model="gpt-4o")
    try:
        other.query_image(_image(), "describe", response_format=response_format)
        assert model.invoke.call_args.kwargs == {"response_format": response_format}
    finally:
        other.stop()
