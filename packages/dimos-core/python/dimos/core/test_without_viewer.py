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

from importlib.machinery import ModuleSpec
from pathlib import Path
import runpy
import subprocess
import sys
from types import ModuleType

import pytest

from dimos.visualization.vis_module import vis_module


def test_a_blueprint_runs_without_the_viewer() -> None:
    result = subprocess.run(
        [sys.executable, "-m", "dimos.core._test_without_viewer"],
        capture_output=True,
        text=True,
        timeout=300,
    )
    assert result.returncode == 0, result.stderr


def test_sdk_without_bridge_defaults_to_no_viewer(tmp_path, monkeypatch) -> None:
    (tmp_path / "rerun.py").touch()
    monkeypatch.syspath_prepend(tmp_path)
    monkeypatch.delitem(sys.modules, "rerun", raising=False)
    monkeypatch.setitem(sys.modules, "dimos.visualization.rerun.bridge", None)

    # The viewer default is chosen when GlobalConfig is defined.
    config = runpy.run_path(str(Path(__file__).with_name("global_config.py")))["GlobalConfig"]

    assert config.model_fields["viewer"].default == "none"
    with pytest.raises(ImportError, match="viewer=rerun needs dimos-visualization: pip install"):
        vis_module("rerun")


def test_a_checkout_without_the_sdk_names_the_extra(monkeypatch) -> None:
    bridge = ModuleType("dimos.visualization.rerun.bridge")
    bridge.__spec__ = ModuleSpec(bridge.__name__, None)
    monkeypatch.setitem(sys.modules, bridge.__name__, bridge)
    monkeypatch.setitem(sys.modules, "rerun", None)

    with pytest.raises(ImportError, match="viewer=rerun needs the visualization extra: uv sync"):
        vis_module("rerun")
