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

"""The policy server RoboDojo's harness starts for the dimos policy. It gives no actions:
dimos sends the joint targets to RoboDojo's eval client over the bridge (see deploy.py)."""

from __future__ import annotations

from typing import Any

from XPolicyLab.model_template import ModelTemplate  # type: ignore[import-not-found]


class Model(ModelTemplate):  # type: ignore[misc]
    def __init__(self, model_cfg: dict[str, Any]) -> None:
        self.model_cfg = model_cfg
        self.model = None

    def update_obs(self, obs: Any) -> None:
        return None

    def update_obs_batch(self, obs_list: Any) -> None:
        return None

    def get_action(self) -> list[Any]:
        return []

    def get_action_batch(self, env_idx_list: Any = None) -> list[Any]:
        return []

    def reset(self) -> None:
        return None
