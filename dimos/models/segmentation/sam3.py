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

"""SAM 3 text- and box-prompted segmentation as an isolated Python module.

The model runs in ``native/python/sam3``, its own uv project, because SAM 3 needs a newer
transformers than dimOS pins. :class:`Sam3Segmentation` is the host contract; the runtime
in that project loads the checkpoint in ``start()``.

Add ``Sam3Segmentation.blueprint(model_path=...)`` to a blueprint (or set
``--sam3segmentation.model-path`` on ``dimos run``) and take it in another module as a
:class:`~dimos.models.segmentation.prompted.PromptedSegmentationSpec` attribute. In tests,
``dimos.models.segmentation.fake_sam3.FakeSam3Segmentation`` needs no model.
"""

from __future__ import annotations

import numpy as np
from numpy.typing import NDArray
from pydantic import Field

from dimos.core.core import rpc
from dimos.experimental.isolated_python.module import (
    IsolatedPythonModule,
    IsolatedPythonModuleConfig,
)
from dimos.models.segmentation.prompted import Segment
from dimos.protocol.rpc.spec import DEFAULT_RPC_TIMEOUTS


class Sam3Error(RuntimeError):
    """SAM 3 could not load or run."""


class Sam3SegmentationConfig(IsolatedPythonModuleConfig):
    """SAM 3 settings.

    Attributes:
        model_path: A Hugging Face SAM 3 checkpoint (folder or hub id).
        device: Torch device; ``None`` picks CUDA when it is available.
        threshold: Least score an instance needs, unless a call passes its own.
        mask_threshold: Probability above which a pixel belongs to a mask, unless a call
            passes its own.
    """

    model_path: str = Field(min_length=1)
    device: str | None = None
    threshold: float = Field(default=0.4, ge=0.0, le=1.0)
    mask_threshold: float = Field(default=0.5, ge=0.0, le=1.0)
    # The model loads in start (DEFAULT_RPC_TIMEOUTS gives it 20 minutes, as long as the
    # coordinator waits). A call on CPU can take far longer than on a GPU.
    rpc_timeouts: dict[str, float] = Field(
        default_factory=lambda: {**DEFAULT_RPC_TIMEOUTS, "segment": 300.0}
    )


class Sam3Segmentation(IsolatedPythonModule):
    """SAM 3 promptable concept segmentation, run in its own Python environment."""

    project_dir = "native/python/sam3"
    implementation = "sam3_runtime.runtime:Sam3SegmentationRuntime"
    config: Sam3SegmentationConfig

    @rpc
    def segment(
        self,
        image: NDArray[np.uint8],
        text: str | None = None,
        *,
        boxes: list[list[float]] | None = None,
        threshold: float | None = None,
        mask_threshold: float | None = None,
    ) -> list[Segment]:
        """Every instance of ``text`` (and/or inside ``boxes``) in an RGB image, best first.

        Args:
            image: RGB pixels, ``(H, W, 3)``.
            text: A noun phrase, e.g. ``"white bowl"``.
            boxes: ``[[x0, y0, x1, y1], ...]`` in pixels around the instances wanted.
            threshold: Least instance score; ``None`` uses the config's.
            mask_threshold: Mask pixel probability cut-off; ``None`` uses the config's.
        """
        raise NotImplementedError
