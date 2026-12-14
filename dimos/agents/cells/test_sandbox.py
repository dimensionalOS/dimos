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
import multiprocessing
from multiprocessing.queues import Queue
from typing import Any

import cv2
import numpy as np
import pytest

from dimos.agents.cells.sandbox import (
    Sandbox,
    SandboxOptions,
    Session,
    encode_picture,
    run_cell,
)
from dimos.core.global_config import global_config
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat


class Refused(Exception):  # noqa: N818 - as the robot API names its errors
    def __init__(self, message: str, details: dict[str, Any]) -> None:
        super().__init__(message)
        self.details = details


def counting_setup(session: Session) -> None:
    """A setup for these tests: ``answer``, ``Refused``, and a cell counter in the status."""
    cells = [0]
    session.namespace.update(answer=42, Refused=Refused, conversation=session.conversation)

    def after_cell() -> dict[str, Any]:
        cells[0] += 1
        return {"cells": cells[0]}

    session.after_cell(after_cell)


def broken_setup(session: Session) -> None:
    raise RuntimeError("no robot here")


def run_in_a_daemon(results: Queue[str]) -> None:
    box = Sandbox(SandboxOptions())
    try:
        results.put(box.run("1 + 1").output.strip())
    finally:
        box.close()


@pytest.fixture
def sandbox() -> Iterator[Sandbox]:
    box = Sandbox(SandboxOptions(cell_timeout_s=5))
    yield box
    box.close()


def test_namespace_persists_and_last_expression_prints(sandbox: Sandbox) -> None:
    assert sandbox.run("x = 41").error is None
    result = sandbox.run("x + 1")
    assert result.output.strip() == "42"
    assert result.pictures == [] and result.status == {}


def test_errors_point_at_the_cell_line_with_details(sandbox: Sandbox) -> None:
    result = sandbox.run("a = 1\nb = a / 0")
    assert result.error is not None
    assert "line 2: b = a / 0" in result.error
    assert "ZeroDivisionError" in result.error
    syntax = sandbox.run("def (")
    assert (syntax.error or "").startswith("SyntaxError")


def test_a_runaway_cell_is_stopped_and_the_sandbox_restarts(sandbox: Sandbox) -> None:
    sandbox.run("keep = 1")
    result = sandbox.run("while True: pass")
    assert "ran longer than 5 s" in (result.error or "")
    after = sandbox.run("print('alive'); print('keep' in globals())")
    assert after.output.split() == ["alive", "False"]


def test_a_crashed_sandbox_is_restarted(sandbox: Sandbox) -> None:
    result = sandbox.run("import os, signal\nos.kill(os.getpid(), signal.SIGKILL)")
    assert "crashed" in (result.error or "")
    assert sandbox.run("1 + 1").output.strip() == "2"


def test_a_daemonic_worker_can_start_a_sandbox() -> None:
    """DimOS workers are daemonic, and multiprocessing refuses a daemon's children."""
    context = multiprocessing.get_context("spawn")
    results: Queue[str] = context.Queue()
    worker = context.Process(target=run_in_a_daemon, args=(results,), daemon=True)
    worker.start()
    try:
        output = results.get(timeout=60)
    finally:
        worker.join(timeout=10)
    assert output == "2"


def test_long_output_is_cut_in_the_middle() -> None:
    box = Sandbox(SandboxOptions(output_chars=100))
    try:
        result = box.run("print('a' * 500 + 'END')")
    finally:
        box.close()
    assert len(result.output) < 200
    assert "characters cut" in result.output and result.output.rstrip().endswith("END")


def test_show_adds_pictures_to_the_reply(sandbox: Sandbox) -> None:
    result = sandbox.run(
        "import numpy as np\n"
        "show(np.zeros((8, 10, 3), dtype=np.uint8), 'black')\nshow(np.ones((4, 4)))"
    )
    assert result.error is None, result.error
    assert [label for label, _ in result.pictures] == ["black", "picture 2"]
    decoded = cv2.imdecode(np.frombuffer(result.pictures[0][1], np.uint8), cv2.IMREAD_COLOR)
    assert decoded.shape == (8, 10, 3)
    assert sandbox.run("1").pictures == []


def test_encode_picture_takes_arrays_and_images() -> None:
    red = np.zeros((6, 6, 3), dtype=np.uint8)
    red[..., 0] = 255
    for image in (red, Image(data=red, format=ImageFormat.RGB), np.dstack([red, red[..., :1]])):
        bgr = cv2.imdecode(np.frombuffer(encode_picture(image), np.uint8), cv2.IMREAD_COLOR)
        assert bgr[3, 3, 2] > 200 and bgr[3, 3, 0] < 50
    with pytest.raises(ValueError, match="HxW"):
        encode_picture(np.zeros((2, 2, 5)))


def test_the_sandbox_adopts_the_hosts_global_config() -> None:
    config = {**global_config.model_dump(), "zenoh_domain": "cells-test"}
    box = Sandbox(SandboxOptions(config=config))
    try:
        result = box.run(
            "from dimos.core.global_config import global_config\nglobal_config.zenoh_domain"
        )
    finally:
        box.close()
    assert result.output.strip() == "'cells-test'"


def test_setup_fills_the_namespace_and_reports_status() -> None:
    box = Sandbox(
        SandboxOptions(setup="dimos.agents.cells.test_sandbox:counting_setup", conversation=7)
    )
    try:
        first = box.run("answer, conversation")
        raised = box.run("raise Refused('no', {'why': 'test'})")
    finally:
        box.close()
    assert first.output.strip() == "(42, 7)"
    assert first.status == {"cells": 1}
    assert raised.status == {"cells": 2}
    assert raised.error is not None and "Refused: no\ndetails: {'why': 'test'}" in raised.error


def test_a_failed_setup_is_reported_on_the_first_cell() -> None:
    box = Sandbox(SandboxOptions(setup="dimos.agents.cells.test_sandbox:broken_setup"))
    try:
        first = box.run("1")
        second = box.run("2")
    finally:
        box.close()
    assert "setup dimos.agents.cells.test_sandbox:broken_setup failed" in (first.error or "")
    assert "no robot here" in (first.error or "")
    assert first.output.strip() == "1"
    assert second.error is None


def test_session_hooks_and_pictures_in_process() -> None:
    session = Session(None)
    counting_setup(session)
    run_cell("show(np.zeros((2, 2), dtype=np.uint8))", {**session.namespace, "np": np})
    pictures, status = session.end_cell()
    assert len(pictures) == 1 and status == {"cells": 1}
    assert session.end_cell()[0] == []
    assert repr(session.namespace["app"]) == "<app: the running DimOS stack>"
