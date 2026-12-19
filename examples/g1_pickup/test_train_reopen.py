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

"""Tests for logged closing decisions and their exported aperture action."""

import json
from pathlib import Path

import numpy as np
from onnx import TensorProto, helper
import onnxruntime as ort
from train_reopen import Close, export, fit, read_closes, report


def test_repeated_reach_resets_shaft_history_and_clamps_progress(tmp_path: Path) -> None:
    rows = [
        {"phase": "close", "tick": tick, "shaft_rad": shaft}
        for tick, shaft in ((1, 4), (2, 2), (3, 5), (5, 5))
    ]
    (tmp_path / "decisions.json").write_text(json.dumps(rows))
    np.savez(
        tmp_path / "objective.npz",
        dt=0.002,
        force=np.zeros((70, 3)),
        phase=["lower", "close", "close", "close", "open", "close", "cancelled"],
    )
    first, second = read_closes(tmp_path, 0.02)
    np.testing.assert_allclose(first.observed, [[0, 4], [1, 2], [1, 2]])
    np.testing.assert_allclose(second.observed, [[0, 5]])
    assert first.next_phase == "open" and second.missed


def test_wide_stalled_close_diverges_from_successful_and_empty_closes() -> None:
    closes = [
        Close(np.array([[0, 5.2], [0.5, 4], [1, 3.8]]), "lift"),
        Close(np.array([[0, 5.1], [0.6, 1.8], [1, 1.7]]), "open"),
        Close(np.array([[0, 5.2], [0.5, 5], [1, 5]]), "cancelled"),
    ]
    params = fit(closes)
    assert report(closes, params) == {"lift_keep": 1, "open_keep": 1, "cancelled_reopen": 1}
    inputs = [
        helper.make_tensor_value_info(name, TensorProto.FLOAT, [1, n])
        for name, n in (("grasp", 5), ("old", 4))
    ]
    outputs = [helper.make_tensor_value_info("command", TensorProto.FLOAT, [1, 4])]
    graph = helper.make_graph(
        [helper.make_node("Identity", ["old"], ["command"])], "residual", inputs, outputs
    )
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 18)], ir_version=9)
    export(model, params)
    session = ort.InferenceSession(model.SerializeToString(), providers=["CPUExecutionProvider"])
    command = np.array([[0.5, -0.5, 0.25, 0.0]], dtype=np.float32)

    def infer(progress: float, shaft: float, closing: int) -> np.ndarray:
        grasp = np.array([[progress, 1.0, shaft, -0.3, closing]], dtype=np.float32)
        return session.run(None, {"grasp": grasp, "old": command})[0]

    np.testing.assert_array_equal(infer(1, 5, 0), command)
    np.testing.assert_array_equal(infer(0, 5, 1), command)
    np.testing.assert_array_equal(infer(1, 3.8, 1), command)
    np.testing.assert_array_equal(infer(1, 5, 1), [[0.5, -0.5, 0.25, 1.0]])
