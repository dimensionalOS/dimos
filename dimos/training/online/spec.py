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

"""Two-level pluggable contracts for online policy learning and human takeover.

No PyTorch is imported at runtime so CPU-only robot actor processes can import
these protocols without pulling in GPU dependencies.
"""

from __future__ import annotations

from collections.abc import Mapping
from pathlib import Path
import threading
from typing import TYPE_CHECKING, Any, Literal, Protocol, TypedDict, runtime_checkable

import numpy as np
from numpy.typing import NDArray

from dimos.spec.utils import Spec

if TYPE_CHECKING:
    import torch

PrecisionMode = Literal["auto", "bf16", "fp16", "fp32"]


@runtime_checkable
class OnlineModelSpec(Protocol):
    """Inner model contract wrapped by :class:`OnlineChunkRuntime`.

    Implementations only provide forward chunk prediction, one-microbatch loss,
    and trainable weight serialization (so frozen foundation VLAs / planners with
    small residual or LoRA heads only optimize, checkpoint, and sync trainable
    weights across GPUs).
    """

    def prepare_device(self, device: torch.device) -> None: ...

    def make_optimizers(self) -> dict[str, torch.optim.Optimizer]: ...

    def clone_for_inference(self, device: torch.device) -> OnlineModelSpec: ...

    def predict_chunks(
        self, images_nchw_01: torch.Tensor, qpos_norm: torch.Tensor, candidates: int
    ) -> torch.Tensor: ...

    def loss(
        self,
        images_nhwc_01: torch.Tensor,
        qpos_norm: torch.Tensor,
        actions_norm: torch.Tensor,
        valid: torch.Tensor,
    ) -> torch.Tensor: ...

    def trainable_state_dict(self) -> dict[str, Any]: ...

    def load_trainable_state_dict(self, state: Mapping[str, Any]) -> None: ...

    def train(self, mode: bool = True) -> Any: ...

    def eval(self) -> Any: ...


@runtime_checkable
class OnlineLearnerSpec(Protocol):
    """Outer learner contract driven by ``LiveLearnerServer`` and offline training.

    Chunked BC / residual / LoRA models satisfy this via ``OnlineChunkRuntime``.
    Algorithms with distinct loops (such as online RL / HIL-SERL with critic and
    reward grader updates) can implement ``OnlineLearnerSpec`` directly.
    """

    updates: int

    @property
    def num_rows(self) -> int: ...

    def add_episode(self, ep: dict[str, Any]) -> int: ...

    def pop_last_episode(self) -> int: ...

    def infer(
        self, header: dict[str, Any], arrays: dict[str, NDArray[Any]]
    ) -> tuple[NDArray[np.float32], dict[str, Any]]: ...

    def train_block(
        self,
        updates: int | None = None,
        *,
        stop_event: threading.Event | None = None,
    ) -> dict[str, float | int] | None: ...

    def save_checkpoint(self, run_dir: Path) -> Path: ...

    def load_checkpoint(self, path: Path, *, weights_only_init: bool = False) -> bool: ...

    def close(self) -> None: ...


@runtime_checkable
class WeightSyncSpec(Protocol):
    """Optional compact trainable-weight export/import for remote-train + local-infer splits."""

    def export_trainable_bytes(self, *, half: bool = True) -> tuple[bytes, int]: ...

    def import_trainable_bytes(self, raw: bytes, *, updates: int | None = None) -> None: ...


class TakeoverAuthority(TypedDict):
    """Per-tick operator-vs-policy authority payload aligned with ``PolicyTeleopTask``."""

    weights: dict[str, float]
    operator_present: list[str]
    policy_present: list[str]


class TakeoverSpec(Spec, Protocol):
    """Optional human-takeover interface unifying 0-grav float and teleop blenders."""

    def engage_human(self) -> bool: ...

    def release_human(self) -> bool: ...
