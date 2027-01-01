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
"""The generic agent: a trigger stream, a state, questions, and typed answers out."""

from collections.abc import Iterator
import threading
import time

import pytest
from reactivex import Observable
from reactivex.scheduler import ThreadPoolScheduler

from dimos.agents.typesafe.agent import TypeSafeAgent
from dimos.agents.typesafe.types import Answers, Question, SystemOneRequest, noul
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.stream import In
from dimos.core.transport import pLCMTransport


class EchoAgent(TypeSafeAgent):
    """Asks one Noul about each text that arrives."""

    text: In[str]

    def trigger(self) -> Observable[object]:
        return self.text.observable()

    def state(self, trigger: object) -> object | None:
        return {"text": trigger}

    def questions(self, state: object) -> dict[str, Question]:
        return {"urgent": noul("Is `text` urgent?")}

    def on_answers(self, state: object, answers: Answers) -> None:
        self.seen.append((state, answers))


def test_help_explains_where_to_create_the_required_api_key() -> None:
    help_text = BlueprintConfigParser(EchoAgent.blueprint()).format_help()

    assert "--echoagent.api-key <str> [required]" in help_text
    assert "https://console.typesafe.ai/settings/keys" in help_text


@pytest.fixture
def agent(
    monkeypatch: pytest.MonkeyPatch,
) -> Iterator[tuple[EchoAgent, list[Answers], threading.Event]]:
    scheduler = ThreadPoolScheduler(max_workers=2)
    monkeypatch.setattr("dimos.utils.reactive.get_scheduler", lambda: scheduler)
    a = EchoAgent(max_hz=None, api_key="test-typesafe-key")
    for name in ("text", "choices", "scores", "nouls"):
        getattr(a, name).transport = pLCMTransport(f"/test_typesafe_agent/{name}")
    a.seen = []  # type: ignore[attr-defined]
    calls = threading.Event()

    def fake_post(state: object, qs: dict[str, Question]) -> Answers:
        calls.set()
        return {"urgent": {"type": "noul", "noul": 0.9 if "ASAP" in str(state) else 0.1}}

    a._post = fake_post  # type: ignore[method-assign]
    published: list[Answers] = []
    unsub = a.nouls.transport.subscribe(published.append)
    a.start()
    yield a, published, calls
    unsub()
    a.stop()
    scheduler.executor.shutdown(wait=True)


def test_trigger_drives_inference_and_answers_publish_by_type(
    agent: tuple[EchoAgent, list[Answers], threading.Event],
) -> None:
    a, published, calls = agent
    a.text.transport.publish("fix this ASAP")
    assert calls.wait(3)
    # `published` fills on the nouls transport's LCM thread; `seen` fills on the
    # inference thread, after the publish. Neither implies the other: wait for both.
    deadline = time.monotonic() + 3
    while not (published and a.seen) and time.monotonic() < deadline:
        time.sleep(0.02)
    assert published[0]["urgent"]["noul"] == 0.9  # type: ignore[typeddict-item]
    assert a.seen[0][0] == {"text": "fix this ASAP"}  # type: ignore[attr-defined]


def test_infer_answers_one_request(
    agent: tuple[EchoAgent, list[Answers], threading.Event],
) -> None:
    a, _, _ = agent
    request = SystemOneRequest({"text": "reply ASAP"}, {"urgent": noul("Is `text` urgent?")})

    assert a.infer(request) == {"urgent": {"type": "noul", "noul": 0.9}}
    assert EchoAgent.input_type is SystemOneRequest
