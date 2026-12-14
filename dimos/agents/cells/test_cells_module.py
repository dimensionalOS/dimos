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

from collections.abc import Callable, Iterator
import json
from pathlib import Path
from typing import Any

from pydantic import ValidationError
import pytest

from dimos.agents.cells import cells_module
from dimos.agents.cells.cells_module import CellReply, CellsModule
from dimos.agents.harness.runtime.constants import CONVERSATION_META


def _as(conversation: int | None) -> dict[str, Any]:
    return {
        "_mcp_context": {"meta": {} if conversation is None else {CONVERSATION_META: conversation}}
    }


@pytest.fixture
def make() -> Iterator[Callable[..., CellsModule]]:
    made: list[CellsModule] = []

    def build(**config: Any) -> CellsModule:
        module = CellsModule(**config)
        made.append(module)
        return module

    yield build
    for module in made:
        module.stop()


def _response(reply: CellReply) -> dict[str, Any]:
    assert reply.metadata == {"state": "done"}, reply.message
    response: dict[str, Any] = json.loads(reply.message)
    return response


def test_each_conversation_has_its_own_namespace(make: Callable[..., CellsModule]) -> None:
    cells = make()
    cells.python(code="x = 'seven'", **_as(7))
    cells.python(code="x = 'eight'", **_as(8))
    assert _response(cells.python(code="x", **_as(7)))["output"].strip() == "'seven'"
    assert _response(cells.python(code="x", **_as(8)))["output"].strip() == "'eight'"
    shared = _response(cells.python(code="x", **_as(None)))
    assert "NameError" in shared["error"]
    assert set(shared["status"]) == {"seconds"}


def test_a_long_cell_is_awaited_with_python_wait(make: Callable[..., CellsModule]) -> None:
    cells = make(poll_s=0.5)
    running = cells.python(code="import time\ntime.sleep(2)\n'slept'", **_as(1))
    assert running.metadata == {"state": "running", "cell": 1}
    assert running.message == "cell 1 is still running"
    reply = running
    while reply.metadata["state"] == "running":
        reply = cells.python_wait(cell=1)
    assert _response(reply)["output"].strip() == "'slept'"
    assert "no running cell 1" in cells.python_wait(cell=1).message


def test_poll_s_must_be_below_the_rpc_timeout() -> None:
    with pytest.raises(ValidationError, match="RPC timeout"):
        CellsModule(poll_s=120.0)


def test_a_finished_cell_nobody_collects_is_dropped(
    make: Callable[..., CellsModule], monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(cells_module, "UNCOLLECTED_KEEP_S", 0.0)
    cells = make(poll_s=0.1)
    assert (
        cells.python(code="import time\ntime.sleep(0.5)", **_as(1)).metadata["state"] == "running"
    )
    assert cells._cells[1].done.wait(10)
    cells.python(code="1", **_as(2))
    assert "no running cell 1" in cells.python_wait(cell=1).message


def test_pictures_go_as_images_and_into_the_log(
    make: Callable[..., CellsModule], tmp_path: Path
) -> None:
    cells = make(log_dir=str(tmp_path))
    reply = cells.python(
        code="import numpy as np\nshow(np.zeros((4, 6, 3), dtype=np.uint8), 'head')", **_as(3)
    )
    response = _response(reply)
    assert response["pictures"] == ["head"]
    content = reply.agent_encode()
    assert [item["type"] for item in content] == ["text", "image_url"]
    assert content[0]["text"] == reply.message
    assert content[1]["image_url"]["url"].startswith("data:image/jpeg;base64,/9j/")
    record = json.loads((tmp_path / "conversation-3" / "cells.jsonl").read_text())
    assert record["cell"] == 1 and record["images"] == ["0001_head.jpg"]
    assert (tmp_path / "conversation-3" / "images" / "0001_head.jpg").exists()


def test_idle_sessions_past_the_limit_close(make: Callable[..., CellsModule]) -> None:
    cells = make(max_sessions=1)
    cells.python(code="x = 1", **_as(1))
    cells.python(code="x = 2", **_as(2))
    assert list(cells._sessions) == [2]
    assert "NameError" in _response(cells.python(code="x", **_as(1)))["error"]
