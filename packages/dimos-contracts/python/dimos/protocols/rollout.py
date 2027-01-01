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

"""The RPC lifecycle of one configured behavior, independent of its command type."""

from typing import Protocol, TypedDict

from typing_extensions import NotRequired

from dimos.spec.utils import Spec


class RolloutStatus(TypedDict):
    """Operator-facing state of the configured policy rollout."""

    active: bool
    task: str
    policy_ready: bool
    observations_ready: bool
    last_error: str | None
    """The latest problem of any kind, for the operator."""
    rollout_error: str | None
    """Why the rollout ended by itself: the policy or its trajectory failed."""
    stop_error: str | None
    """Why the halt is not confirmed: the worker did not stop or the cancel failed."""

    # Optional provider telemetry. LeRobot keeps its existing wire fields.
    policy_path: NotRequired[str]
    device: NotRequired[str | None]
    chunks_accepted: NotRequired[int]
    candidate_sha256: NotRequired[str]
    execution_id: NotRequired[str | None]


class RolloutControlSpec(Spec, Protocol):
    """Controls for one configured behavior, discoverable by attached clients."""

    def preflight_rollout(self) -> RolloutStatus: ...
    def start_rollout(self) -> RolloutStatus: ...
    def stop_rollout(self) -> RolloutStatus: ...
    def rollout_status(self) -> RolloutStatus: ...
    def set_task(self, task: str) -> RolloutStatus: ...
