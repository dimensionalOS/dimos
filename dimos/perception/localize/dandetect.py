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
masks. A ``MaskDetector`` (text-prompted segmentation, such as SAM 3) gives
its masks with its boxes. Each stage takes a registry name, a ``module:attr``
path to a class or factory, or a built model. A registered stage that runs on
a segmentation module (``Option.on_segmentation``, such as ``sam3``) is built
on the module ref ``DanDetector`` is given. Enter once, query many times on warm
weights; ``stop()`` releases whatever loaded, after the live embedding that uses them.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
import importlib
from typing import TYPE_CHECKING, Any, Protocol, runtime_checkable

from dimos.core.resource import Resource
from dimos.memory.embed import EmbedImages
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
    from dimos.perception.detection.type.detection2d.seg import Detection2DSeg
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


@runtime_checkable
class MaskDetector(Detector, Protocol):
    """A detector that segments as it detects: ``detect`` keeps its masks."""

    def query_masks(
        self,
        image: Image,
        queries: list[str],
        threshold: float,
        boxes: list[list[float]] | None = None,
    ) -> ImageDetections2D[Detection2DSeg]:
        """Every instance scoring ``threshold`` or more for a query, as masks; each
        detection's ``class_id`` is its query's index. ``boxes`` (pixels), when given,
        limit it to instances like the ones inside them."""
        ...


class NoEmbedder:
    """For rigs that never embed (RGB-only, answered from the newest views): refuses to."""

    def embed(self, *images: Any) -> Any:
        raise RuntimeError("this localize runs without an embedder")

    def embed_text(self, *texts: str) -> Any:
        raise RuntimeError("this localize runs without an embedder")

    def stop(self) -> None:
        pass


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
    import torch

    from dimos.perception.detection.detectors.owlv2 import Owlv2Detector

    return Owlv2Detector(dtype=torch.float16)


@dataclass(frozen=True)
class Option:
    """A registered model: how to build it, and the score deltas its scale shifts from OWLv2.

    Attributes:
        build: ``"module:attr"`` of a class or factory, or the callable.
        shift: Score deltas of its scale from OWLv2's.
        on_segmentation: It runs on a segmentation module (a ``PromptedSegmentationSpec``
            ref, such as the blueprint's ``Sam3Segmentation``): built as ``build(ref)``.
    """

    build: str | Callable[..., Any]
    shift: dict[str, float] = field(default_factory=dict)
    on_segmentation: bool = False


EMBEDDERS: dict[str, Option] = {
    "siglip": Option("dimos.models.embedding.siglip:SigLIPModel"),
    "clip": Option("dimos.models.embedding.clip:CLIPModel"),
    "none": Option(NoEmbedder),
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
    # Untuned on recordings: the shift puts the default floor (0.25) at SAM 3's own default
    # instance threshold, 0.40.
    "sam3": Option(
        "dimos.models.segmentation.sam3_detector:Sam3Detector",
        {"candidate_floor": 0.15},
        on_segmentation=True,
    ),
}
SEGMENTERS: dict[str, Option] = {
    "edgetam": Option("dimos.models.segmentation.edge_tam:EdgeTAMImageSegmenter"),
    "yoloe": Option("dimos.models.segmentation.yoloe:YoloeBoxSegmenter"),
    "sam3": Option(
        "dimos.models.segmentation.sam3_detector:Sam3BoxSegmenter", on_segmentation=True
    ),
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


def _factory(build: str | Callable[..., Any]) -> Callable[..., Any]:
    if not isinstance(build, str):
        return build
    module, _, attr = build.partition(":")
    factory: Callable[..., Any] = getattr(importlib.import_module(module), attr)
    return factory


def _build(option: Option) -> Any:
    return _factory(option.build)()


def _on_segmentation(option: Option, segmentation: Any) -> Option:
    """``option``, built on the ``segmentation`` module ref when it runs on one."""
    if not option.on_segmentation:
        return option
    if segmentation is None:
        raise ValueError(
            f"{option.build} runs on a segmentation module: add one to the blueprint "
            "(such as Sam3Segmentation)"
        )

    def build() -> Any:
        return _factory(option.build)(segmentation)

    return Option(build, option.shift)


class DanDetector(Resource):
    """One embedder, detector and segmenter; the HuggingFace models load on first use.

    Args:
        embedder: A registry name, ``module:attr`` path, or built model.
        detector: As ``embedder``.
        segmenter: As ``embedder``.
        segmentation: The segmentation module ref the ``on_segmentation`` stages run on;
            such a stage without one raises ``ValueError``.
    """

    embedder: EmbeddingModel
    detector: Detector
    segmenter: Segmenter

    def __init__(
        self,
        embedder: Any = "siglip",
        detector: Any = "owlv2",
        segmenter: Any = "edgetam",
        *,
        segmentation: Any = None,
    ) -> None:
        specs = (embedder, detector, segmenter)
        self.names = tuple(s if isinstance(s, str) else type(s).__name__ for s in specs)
        self.options = tuple(
            _on_segmentation(_option(registry, spec), segmentation)
            for registry, spec in zip((EMBEDDERS, DETECTORS, SEGMENTERS), specs, strict=True)
        )

    def start(self) -> None:
        self.embedder, self.detector, self.segmenter = (_build(o) for o in self.options)
        self._live: list[DisposableBase] = []

    def stop(self) -> None:
        for disposable in self._live:
            disposable.dispose()
        for model in (self.embedder, self.detector, self.segmenter):
            model.stop()
        del self.embedder, self.detector, self.segmenter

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
