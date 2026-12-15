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

"""Backend registry resolving built-in and user-supplied online models or learners."""

from __future__ import annotations

from collections.abc import Callable, Mapping
import importlib
from typing import Any

import numpy as np
import torch

from dimos.training.online.runtime import OnlineChunkRuntime, OnlineRuntimeConfig
from dimos.training.online.spec import OnlineLearnerSpec, OnlineModelSpec

BackendFactory = Callable[
    [dict[str, Any], dict[str, Any], OnlineRuntimeConfig, Mapping[str, Any]],
    OnlineModelSpec | OnlineLearnerSpec,
]


def _build_live_diffusion(
    spec: dict[str, Any],
    _norm: dict[str, Any],
    config: OnlineRuntimeConfig,
    kwargs: Mapping[str, Any],
) -> OnlineModelSpec:
    from dimos.models.policy.live_diffusion import LiveDiffusionModel

    shape = spec["image_shape"]
    return LiveDiffusionModel(
        (int(shape[0]), int(shape[1]), int(shape[2])),
        int(spec["dim"]),
        int(spec["chunk"]),
        drq_pad=int(kwargs.get("drq_pad", config.drq_pad)),
        compile_model=bool(kwargs.get("compile", config.compile)),
    )


def _build_residual(
    spec: dict[str, Any],
    norm: dict[str, Any],
    _config: OnlineRuntimeConfig,
    kwargs: Mapping[str, Any],
) -> OnlineModelSpec:
    from dimos.models.policy.residual import FrozenBaseResidualModel

    shape = spec["image_shape"]
    return FrozenBaseResidualModel(
        (int(shape[0]), int(shape[1]), int(shape[2])),
        int(spec["dim"]),
        int(spec["chunk"]),
        base_fn=kwargs.get("base_fn"),
        hidden=int(kwargs.get("hidden", 256)),
        embed_dim=int(kwargs.get("embed_dim", 128)),
        residual_scale=float(kwargs.get("residual_scale", 1.0)),
        lr=float(kwargs.get("lr", 3e-4)),
        norm=norm,
    )


_BUILTIN_BACKENDS: dict[str, BackendFactory] = {
    "live_diffusion": _build_live_diffusion,
    "diffusion": _build_live_diffusion,
    "residual": _build_residual,
}


def available_backends() -> list[str]:
    """Return sorted built-in backend names."""
    return sorted(_BUILTIN_BACKENDS)


def _load_factory(backend: str) -> BackendFactory:
    if backend in _BUILTIN_BACKENDS:
        return _BUILTIN_BACKENDS[backend]
    module_name, sep, attr_name = backend.partition(":")
    if not sep or not module_name or not attr_name:
        raise ValueError(
            f"unknown backend {backend!r}; expected one of {available_backends()} "
            "or 'package.module:factory'"
        )
    mod = importlib.import_module(module_name)
    factory = getattr(mod, attr_name)
    if not callable(factory):
        raise TypeError(f"backend factory {backend!r} is not callable")
    return factory  # type: ignore[no-any-return]


def build_learner(
    backend: str,
    spec: dict[str, Any],
    norm: dict[str, Any],
    config: OnlineRuntimeConfig,
    *,
    backend_kwargs: Mapping[str, Any] | None = None,
) -> OnlineLearnerSpec:
    """Instantiate a built-in or external ``pkg.mod:factory`` backend as ``OnlineLearnerSpec``.

    If the factory returns an :class:`OnlineModelSpec`, it is automatically wrapped in
    :class:`OnlineChunkRuntime`. If it already implements :class:`OnlineLearnerSpec`
    (for example an online RL / HIL-SERL backend), it is returned directly.
    """
    factory = _load_factory(backend)
    torch.manual_seed(config.seed)
    np.random.seed(config.seed)
    if torch.cuda.is_available():
        torch.cuda.manual_seed_all(config.seed)
    built = factory(spec, norm, config, backend_kwargs or {})
    if isinstance(built, OnlineLearnerSpec):
        return built
    if isinstance(built, OnlineModelSpec):
        return OnlineChunkRuntime(built, spec, norm, config)
    raise TypeError(
        f"backend {backend!r} returned {type(built).__name__}, "
        "expected OnlineModelSpec or OnlineLearnerSpec"
    )
