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

from pathlib import Path

from langchain_core.messages import HumanMessage
import pytest

from dimos.agents._agent_test_helpers import agent_runner


def test_a_missing_recording_fails_and_asks_no_model(
    tmp_path: Path, mcp_port: int, lcm_url: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.delenv("RECORD", raising=False)

    with agent_runner(tmp_path, "missing", mcp_port, lcm_url) as run:
        with pytest.raises(FileNotFoundError) as error:
            run(blueprints=[], messages=[HumanMessage("Hello")])
    assert str(tmp_path / "missing.json") in str(error.value.__cause__)
