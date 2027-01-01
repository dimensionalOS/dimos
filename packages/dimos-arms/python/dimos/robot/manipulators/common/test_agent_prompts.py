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

"""The prompts tell the agent to recover with skills that exist."""

import pytest

from dimos.manipulation.manipulation_skills import ManipulationSkills
from dimos.robot.manipulators.common.agent_prompts import (
    BASE_MANIPULATION_AGENT_SYSTEM_PROMPT,
    MANIPULATION_AGENT_SYSTEM_PROMPT,
)


@pytest.mark.parametrize(
    "prompt", [BASE_MANIPULATION_AGENT_SYSTEM_PROMPT, MANIPULATION_AGENT_SYSTEM_PROMPT]
)
def test_recovery_prompts_use_available_cancel_skill(prompt: str) -> None:
    assert "reset" not in prompt.lower()
    assert "planning failure, inspect the error, correct the target, and retry" in prompt
    assert "cancel" in prompt
    assert ManipulationSkills.cancel.__skill__
