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

"""The Depth Pro 2 module's implementation, loaded only in the isolated process."""

from __future__ import annotations

import threading
import time
from typing import TYPE_CHECKING, Any

from depth_pro_2_runtime.lens import Straightening, straightening
import numpy as np
from numpy.typing import NDArray

from dimos.core.core import rpc
from dimos.models.depth.depth_pro_2 import DepthPro2, DepthPro2Config, DepthPro2Error
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from depth_pro_2_runtime.backend import Estimator

logger = setup_logger()


def _create_backend(config: DepthPro2Config) -> Estimator:
    # The intentional first-use boundary for torch: the runtime starts (and its tests run)
    # without importing it.
    from depth_pro_2_runtime.backend import Estimator

    return Estimator(config.model, config.device)


class DepthPro2Runtime(DepthPro2):
    """Serves ``estimate`` beside the model, which ``start`` loads."""

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._backend: Estimator | None = None
        # RPCs arrive on a thread pool; one picture at a time keeps GPU memory bounded.
        self._inference = threading.Lock()
        self._lenses: dict[tuple[Any, ...], Straightening] = {}

    @rpc
    def start(self) -> None:
        super().start()
        if self._backend is not None:
            return
        started = time.monotonic()
        try:
            self._backend = _create_backend(self.config)
        except Exception as exc:
            raise DepthPro2Error(
                f"failed to load Depth Pro 2 {self.config.model!r}: {type(exc).__name__}: {exc}"
            ) from exc
        logger.info(
            "Depth Pro 2 loaded",
            model=self.config.model,
            device=self._backend.device,
            load_s=round(time.monotonic() - started, 1),
        )

    @rpc
    def stop(self) -> None:
        self._backend = None
        super().stop()

    def _lens(
        self, width: int, height: int, K: list[float], D: list[float] | None, model: str
    ) -> Straightening:
        key = (width, height, tuple(K), tuple(D or ()), model)
        if key not in self._lenses:
            self._lenses[key] = straightening(
                width, height, K, D, model, self.config.max_canvas_scale
            )
        return self._lenses[key]

    @rpc
    def estimate(
        self,
        image: NDArray[np.uint8],
        K: list[float],
        D: list[float] | None = None,
        distortion_model: str = "plumb_bob",
    ) -> NDArray[np.float32]:
        backend = self._backend
        if backend is None:
            raise DepthPro2Error("Depth Pro 2 has not been started")
        pixels = np.ascontiguousarray(image, dtype=np.uint8)
        if pixels.ndim != 3 or pixels.shape[2] != 3:
            raise ValueError(f"image must be RGB with shape (H, W, 3), not {pixels.shape}")
        if len(K) != 9:
            raise ValueError(f"K must be 3x3 row-major (9 values), not {len(K)}")
        height, width = pixels.shape[:2]
        with self._inference:
            lens = self._lens(width, height, [float(k) for k in K], D, distortion_model)
            try:
                depth = backend.depth(lens.straighten(pixels), lens.fx)
            except Exception as exc:
                raise DepthPro2Error(
                    f"Depth Pro 2 inference failed: {type(exc).__name__}: {exc}"
                ) from exc
        back = lens.back(np.ascontiguousarray(depth, dtype=np.float32))
        return np.where(np.isfinite(back) & (back > 0), back, 0.0).astype(np.float32)
