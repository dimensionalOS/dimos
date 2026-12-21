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

"""The swappable models behind localize's stages, as one disposable resource.

``localize`` sees three interfaces only: the embedder is any dimos
``EmbeddingModel`` (index frames and queries), a ``Detector`` scores every
query against every box it proposes, a ``Segmenter`` turns those boxes into
masks. Each stage takes a registry name, a ``module:attr`` path to a class
or factory, or a built model. Enter once, query many times on warm weights;
``stop()`` releases whatever loaded, after the live embedding that uses them.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
import importlib
from typing import TYPE_CHECKING, Any, Protocol

from dimos.core.packages import name_missing_package
from dimos.core.resource import Resource
from dimos.perception.localize.localize import index_frames, localize
from dimos.perception.localize.types import Localization, LocalizeParams

if TYPE_CHECKING:
    from collections.abc import Callable

    import numpy as np
    from reactivex.abc import DisposableBase

    from dimos.memory.stream import Stream
    from dimos.models.embedding.base import EmbeddingModel
    from dimos.msgs.sensor_msgs.Image import Image
    from dimos.perception.detection.type.detection2d.imageDetections2D import ImageDetections2D
    from dimos.perception.localize.localize import LocalizeTrace
    from dimos.perception.localize.memento import Memento, Span
    from dimos.perception.localize.rig import Rig


class Detector(Protocol):
    def query_score_rows(
        self, image: Image, queries: list[str], threshold: float
    ) -> tuple[np.ndarray, np.ndarray]:
        """Pixel ``(x1, y1, x2, y2)`` boxes whose best query scores above
        ``threshold``, and their ``(n_boxes, n_queries)`` scores."""
        ...

    def stop(self) -> None: ...


class Segmenter(Protocol):
    def segment(self, detections: ImageDetections2D[Any]) -> ImageDetections2D[Any]:
        """The detections as masks, each keeping its ``track_id``; any may be dropped."""
        ...

    def stop(self) -> None: ...


class NoSegmenter:
    """Boxes lift as they are; the lift keeps the depth cluster at the box median."""

    def segment(self, detections: ImageDetections2D[Any]) -> ImageDetections2D[Any]:
        return detections

    def stop(self) -> None:
        pass


def _owlv2() -> Detector:
    with name_missing_package("the OWLv2 detector"):
        from dimos.perception.detection.detectors.owlv2 import Owlv2Detector
    # Below the detector, so that an install without dimos-models names the package, not torch.
    import torch

    return Owlv2Detector(dtype=torch.float16)


@dataclass(frozen=True)
class Option:
    """A registered model: how to build it, and the score deltas its scale shifts from OWLv2."""

    build: str | Callable[[], Any]  # "module:attr" of a class or factory, or the callable
    shift: dict[str, float] = field(default_factory=dict)


EMBEDDERS: dict[str, Option] = {
    "siglip": Option("dimos.models.embedding.siglip:SigLIPModel"),
    "clip": Option("dimos.models.embedding.clip:CLIPModel"),
}
DETECTORS: dict[str, Option] = {
    "owlv2": Option(_owlv2),
    "omdet": Option(
        "dimos.perception.detection.detectors.omdet:OmDetDetector",
        {"candidate_floor": -0.10, "accept_score": -0.10},
    ),
    "gdino": Option(
        "dimos.perception.detection.detectors.grounding_dino:GroundingDinoDetector",
        {"candidate_floor": 0.10, "accept_score": 0.15},
    ),
}
SEGMENTERS: dict[str, Option] = {
    "edgetam": Option("dimos.models.segmentation.edge_tam:EdgeTAMImageSegmenter"),
    "yoloe": Option("dimos.models.segmentation.yoloe:YoloeBoxSegmenter"),
    "none": Option(NoSegmenter),
}


def _option(registry: dict[str, Option], spec: Any) -> Option:
    if not isinstance(spec, str):
        return Option(lambda: spec)
    if spec in registry:
        return registry[spec]
    if ":" not in spec:
        raise ValueError(f"unknown model {spec!r}: one of {', '.join(registry)} or module:attr")
    return Option(spec)


def _build(option: Option) -> Any:
    if not isinstance(option.build, str):
        return option.build()
    module, _, attr = option.build.partition(":")
    with name_missing_package(f"the model {option.build}"):
        factory = getattr(importlib.import_module(module), attr)
    return factory()


STAGES = ("embedder", "detector", "segmenter")


class DanDetector(Resource):
    """One embedder, detector and segmenter; the HuggingFace models load on first use."""

    embedder: EmbeddingModel
    detector: Detector
    segmenter: Segmenter

    def __init__(
        self, embedder: Any = "siglip", detector: Any = "owlv2", segmenter: Any = "edgetam"
    ) -> None:
        specs = (embedder, detector, segmenter)
        self.names = tuple(s if isinstance(s, str) else type(s).__name__ for s in specs)
        self.options = tuple(
            _option(registry, spec)
            for registry, spec in zip((EMBEDDERS, DETECTORS, SEGMENTERS), specs, strict=True)
        )
        self._live: list[DisposableBase] = []

    def start(self) -> None:
        try:
            for stage, option in zip(STAGES, self.options, strict=True):
                setattr(self, stage, _build(option))
        except BaseException:
            self.stop()
            raise

    def stop(self) -> None:
        for disposable in self._live:
            disposable.dispose()
        self._live.clear()
        for stage in STAGES:
            if hasattr(self, stage):
                getattr(self, stage).stop()
                delattr(self, stage)

    def shifted(self, base: LocalizeParams, fields: dict[str, Any] | None = None) -> LocalizeParams:
        """``base`` shifted onto these models' score scales, then ``fields``.

        Each model's shift is a delta relative to the OWLv2 baseline that
        ``LocalizeParams`` was fit on; explicit overrides in ``fields`` take
        precedence.
        """
        shifts = {
            key: round(getattr(base, key) + delta, 6)
            for option in self.options
            for key, delta in option.shift.items()
        }
        return replace(base, **{**shifts, **(fields or {})})

    def embed_live(
        self,
        rig: Rig,
        source: Stream[Any, Any],
        index: Stream[Any, Any],
        embed_hz: float | None = None,
    ) -> None:
        """Tail ``source`` into ``index`` on a background thread while the resource is open."""
        with name_missing_package("live frame embedding"):
            from dimos.memory.embed import EmbedImages

        pipeline = (
            index_frames(rig, source.live(), embed_hz=embed_hz)
            .transform(EmbedImages(self.embedder, batch_size=1))
            .save(index)
        )
        self._live.append(pipeline.drain_thread())

    def localize(
        self,
        queries: list[str],
        *,
        index: Stream[Any, Any],
        window: Span,
        head: float,
        rig: Rig,
        params: LocalizeParams = LocalizeParams(),
        fields: dict[str, Any] | None = None,
        memento: Memento | None = None,
        traces: list[LocalizeTrace] | None = None,
    ) -> list[list[Localization]]:
        """:func:`localize` on this resource's models, with ``params`` shifted onto their scales."""
        return localize(
            queries,
            index=index,
            window=window,
            head=head,
            rig=rig,
            embedder=self.embedder,
            detector=self.detector,
            segmenter=self.segmenter,
            params=self.shifted(params, fields),
            memento=memento,
            traces=traces,
        )
