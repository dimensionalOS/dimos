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

"""Perception localize: live object memory over a camera rig's ports.

The module consumes each camera's colour and ``camera_info`` ports, ``tf`` and
the geometry its ``geometry`` config names: each camera's ``depth_image``
aligned to its colour, or ``lidar``, a point cloud in the world frame or a
frame tf reaches. It keeps bounded memory, embeds the colour feeds, and answers
``localize`` from what it has embedded. It does not know whether the ports
carry a robot or a replay. Given a saved recording, ``localize`` instead embeds
the asked window of that file and answers from it with the same models.

``cameras`` lists each camera's port names; the default is one camera on
``color_image``, ``camera_info`` and ``depth_image``. A module for a rig with
more cameras subclasses this one to declare their ports.

``geometry=RgbLocalizeConfig(...)`` is a rig without depth or lidar: nothing is
embedded, and ``localize`` answers from the pictures every camera took at the
window's newest common moment through ``rgb.RgbLocalizer``: one label's outlines
matched across cameras and each object lifted from its silhouettes onto the
support plane. With a ``self_mask`` the robot's own links, posed by tf at each
picture's stamp, are blind.

A detector or segmenter that runs on a segmentation module (``sam3``) runs on the
blueprint's ``PromptedSegmentationSpec`` module (``Sam3Segmentation``).

Memory layout: the raw colour and geometry feeds are kept for ``feed_frames``
frames, only as long as the embed tail and the pairing need them. What
``localize`` reads is at index rate: the embedded frames, stored as JPEG, and
the depth frame or lidar scan paired with each of them, stored lz4. Both roll
over ``horizon_s`` seconds. A lidar call lifts through its window's scans
merged.

Agents calling ``state`` and ``localize`` over MCP: ``SKILL.md`` in this
package covers windows, watching labels, narrowing a position and params.
"""

from __future__ import annotations

from collections.abc import Iterator
from dataclasses import replace
import json
import threading
import time
from typing import Any, Literal

from pydantic import BaseModel, Field
from reactivex.disposable import CompositeDisposable, Disposable

from dimos.agents.annotation import skill
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.memory.blobstore.memory import MemoryBlobStore
from dimos.memory.observationstore.memory import ListObservationStore
from dimos.memory.store.memory import MemoryStore
from dimos.memory.store.sqlite import SqliteStore
from dimos.models.segmentation.prompted import PromptedSegmentationSpec
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.geometry_msgs.Pose import Pose
from dimos.msgs.raw.vision_msgs.BoundingBox3D import BoundingBox3D
from dimos.msgs.raw.vision_msgs.ObjectHypothesis import ObjectHypothesis
from dimos.msgs.raw.vision_msgs.ObjectHypothesisWithPose import ObjectHypothesisWithPose
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.Header import Header
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.msgs.vision_msgs.Detection3D import Detection3D
from dimos.msgs.vision_msgs.Detection3DArray import Detection3DArray
from dimos.perception.localize.dandetect import DanDetector
from dimos.perception.localize.localize import index_recording
from dimos.perception.localize.memento import Memento, Span
from dimos.perception.localize.rgb import RgbLocalizeConfig, RgbLocalizer, Sighted
from dimos.perception.localize.rig import (
    DEPTH_TOLERANCE,
    EMBED_HZ,
    WALK_EMBED_HZ,
    Rig,
    RigCamera,
    camera_hz,
)
from dimos.perception.localize.types import Localization, LocalizeParams
from dimos.protocol.tf.tf import TF
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

INDEX_STREAM = "color_image_embedded"
GEOMETRY_STREAM = "geometry_memory"
COLOR_CODEC = "jpeg"
GEOMETRY_CODEC = "lz4+lcm"
LIDAR_TOLERANCE = 0.2  # s - an embedded frame to its lidar scan


class LocalizeCamera(BaseModel):
    """One camera's input ports on the module, by name.

    Attributes:
        color: Its colour images, stamped in its optical frame.
        info: Its ``CameraInfo``, in the same frame.
        depth: Depth aligned to its colour (``geometry="depth"`` only).
    """

    color: str = "color_image"
    info: str = "camera_info"
    depth: str = "depth_image"


class PerceptionLocalizeConfig(ModuleConfig):
    world_frame: str = "world"
    # what lifts a detection: the aligned depth_image, the lidar, or on an RGB-only rig
    # several cameras' silhouettes at once (its support, tolerances and self-mask)
    geometry: Literal["depth", "lidar"] | RgbLocalizeConfig = "depth"
    # each camera's ports; a subclass declares any beyond the default one
    cameras: list[LocalizeCamera] = Field(default_factory=lambda: [LocalizeCamera()])
    # the camera rides a walking base: the index runs at WALK_EMBED_HZ
    mobile: bool = False
    horizon_s: float = 600.0
    # raw frames kept for the embed tail and the pairing
    feed_frames: int = 300
    # each a dandetect registry name or a module:attr path
    embedder: str = "siglip"
    detector: str = "owlv2"
    segmenter: str = "edgetam"
    # the rig's params, set on the blueprint; localize() can override fields per call
    params: LocalizeParams = LocalizeParams()


class PerceptionLocalize(Module):
    """Embed the colour feeds and answer ``localize`` from the paired depth or lidar.

    Each ``camera_info`` must be stamped in its colour frame, and ``tf`` must
    reach that frame from ``world_frame`` at every colour timestamp; frames
    without a pose are never embedded. Depth must be aligned to colour. On an
    RGB-only rig the colour feeds are kept, not embedded, and ``rgb.RgbLocalizer``
    answers.

    Detector or segmenter ``sam3`` runs on the blueprint's segmentation module
    (``Sam3Segmentation``, or ``FakeSam3Segmentation`` in tests).
    """

    config: PerceptionLocalizeConfig

    # The stages registered on a segmentation module (sam3) run on this one.
    _segmentation: PromptedSegmentationSpec | None = None
    # An RGB-only rig's localize, once the cameras' calibrations are in.
    _rgb: RgbLocalizer | None = None

    color_image: In[Image]
    depth_image: In[Image]
    lidar: In[PointCloud2]
    camera_info: In[CameraInfo]
    tf: In[TFMessage]

    detections: Out[Detection3DArray]

    _thread: threading.Thread | None = None
    # the one recording open: its path, store and rig
    _recording: tuple[str, SqliteStore, Rig] | None = None

    def _port(self, name: str) -> Any:
        port = getattr(self, name, None)
        if not isinstance(port, In):
            raise ValueError(
                f"{type(self).__name__} has no input port {name!r}: declare it on a subclass "
                f"to use it in cameras; inputs: {sorted(self.inputs)}"
            )
        return port

    @rpc
    def start(self) -> None:
        super().start()
        self._stop = threading.Event()
        self._ready = threading.Event()
        self._loaded = threading.Event()
        self._recording_lock = threading.Lock()
        self._camera_seen = threading.Event()
        cameras = self.config.cameras
        if not cameras:
            raise ValueError("localize needs at least one camera")
        self._infos: dict[int, CameraInfo] = {}
        self._camera: CameraInfo | None = None
        self._stage = "waiting for camera_info"
        rgb = self._rgb_config is not None
        # Unsubscribe inputs before closing the stores they write to.
        subscriptions = self.register_disposable(CompositeDisposable())
        self._memento = Memento()
        self.register_disposable(Disposable(self._memento.close))

        embed_hz = (
            WALK_EMBED_HZ
            if self.config.mobile and self.config.params.embed_hz == EMBED_HZ
            else self.config.params.embed_hz
        )
        self._embed_hz = embed_hz
        memory_frames = int(self.config.horizon_s * embed_hz)
        feed_frames = self.config.feed_frames
        geometry_type = Image if self.config.geometry == "depth" else PointCloud2
        self._memory = self.register_disposable(MemoryStore())

        def feed(name: str, kind: type, i: int) -> Any:
            name = name if i == 0 else f"{name}/{i}"
            return self._memory.stream(
                name, kind, observation_store=ListObservationStore(name=name, max_size=feed_frames)
            )

        def memory(name: str, i: int) -> Any:
            name = name if i == 0 else f"{name}/{i}"
            return self._memory.stream(
                name,
                geometry_type,
                codec=GEOMETRY_CODEC,
                blob_store=MemoryBlobStore(max_items=memory_frames),
                observation_store=ListObservationStore(name=name, max_size=memory_frames),
            )

        self._color_feeds = [feed("color_feed", Image, i) for i in range(len(cameras))]
        self._color_feed = self._color_feeds[0]
        # one geometry feed per depth camera, one for the lidar, none for rgb
        geometry_count = 0 if rgb else len(cameras) if self.config.geometry == "depth" else 1
        self._geometry_feeds = [
            feed("geometry_feed", geometry_type, i) for i in range(geometry_count)
        ]
        self._geometry_feed = self._geometry_feeds[0] if self._geometry_feeds else None
        self.index = self._memory.stream(
            INDEX_STREAM,
            Image,
            codec=COLOR_CODEC,
            blob_store=MemoryBlobStore(max_items=memory_frames),
            observation_store=ListObservationStore(name=INDEX_STREAM, max_size=memory_frames),
        )
        self._geometry_memories = [memory(GEOMETRY_STREAM, i) for i in range(geometry_count)]
        self._geometry_memory = self._geometry_memories[0] if self._geometry_memories else None
        # optical frame -> camera index, once its camera_info is in
        self._frame_index: dict[str, int] = {}
        self._tf_buffer = TF(self.tf, buffer_size=self.config.horizon_s)
        subscriptions.add(Disposable(self._tf_buffer.dispose))

        def on_camera_info(i: int) -> Any:
            def on_info(info: CameraInfo) -> None:
                if i not in self._infos:
                    self._infos[i] = info
                    if i == 0:
                        self._camera = info
                    if len(self._infos) == len(cameras):
                        self._camera_seen.set()

            return on_info

        def on_geometry(i: int) -> Any:
            return lambda msg: self._geometry_feeds[i].append(msg, ts=msg.ts)

        def on_color(i: int) -> Any:
            return lambda img: self._color_feeds[i].append(img, ts=img.ts)

        for i, camera in enumerate(cameras):
            subscriptions.add(Disposable(self._port(camera.color).subscribe(on_color(i))))
        if self.config.geometry == "depth":
            for i, camera in enumerate(cameras):
                subscriptions.add(Disposable(self._port(camera.depth).subscribe(on_geometry(i))))
        elif self.config.geometry == "lidar":
            subscriptions.add(Disposable(self.lidar.subscribe(on_geometry(0))))
        for i, camera in enumerate(cameras):
            subscriptions.add(Disposable(self._port(camera.info).subscribe(on_camera_info(i))))
        self._thread = threading.Thread(target=self._warm, name="localize-warmup", daemon=True)
        self._thread.start()

    @rpc
    def stop(self) -> None:
        if self._thread is not None:
            self._stop.set()
            self._ready.clear()
            self._loaded.clear()
            if self._thread.is_alive():
                self._thread.join(timeout=5.0)
        self._close_recording()
        super().stop()

    def _close_recording(self) -> None:
        if self._recording is not None:
            _, store, _ = self._recording
            self._recording = None
            store.stop()

    def _pair_geometry(self, upstream: Iterator[Any]) -> Iterator[Any]:
        """Move the depth frame or lidar scan of each embedded frame from the feed into memory."""
        tolerance = DEPTH_TOLERANCE if self.config.geometry == "depth" else LIDAR_TOLERANCE
        for obs in upstream:
            i = self._frame_index.get(obs.tags.get("camera", ""), 0)
            if self.config.geometry != "depth":
                i = 0
            try:
                paired = self._geometry_feeds[i].at(obs.ts, tolerance).first()
            except LookupError:
                yield obs
                continue
            self._geometry_memories[i].append(paired.data, ts=paired.ts)
            yield obs

    @property
    def _rgb_config(self) -> RgbLocalizeConfig | None:
        geometry = self.config.geometry
        return geometry if isinstance(geometry, RgbLocalizeConfig) else None

    def _warm(self) -> None:
        stages = (self.config.embedder, self.config.detector, self.config.segmenter)
        self._stage = f"loading {', '.join(stages)} weights"
        logger.info(f"localize: {self._stage}")
        self.detector = self.register_disposable(
            DanDetector(*stages, segmentation=self._segmentation)
        )
        self.detector.start()
        self._loaded.set()

        self._stage = "waiting for camera_info"
        logger.info(f"localize: {self._stage}")
        while not self._camera_seen.wait(0.5):
            if self._stop.is_set():
                return
        rgb = self._rgb_config
        cameras: dict[str, RigCamera] = {}
        for i in range(len(self.config.cameras)):
            info = self._infos[i]
            self._frame_index[info.frame_id] = i
            depth = self._geometry_memories[i] if self.config.geometry == "depth" else None
            cameras[info.frame_id] = RigCamera(
                info=info,
                # rgb answers from the raw feeds; otherwise the index holds the frames
                color=self.index if rgb is None else self._color_feeds[i],
                depth=depth,
                hz=camera_hz(self._color_feeds[i]),
            )
        self.rig = Rig(
            cameras=cameras,
            tf=self._tf_buffer,
            world_frame=self.config.world_frame,
            lidar=self._geometry_memory if self.config.geometry == "lidar" else None,
            mobile=self.config.mobile,
            embed_hz=self._embed_hz,
        )
        if rgb is not None:
            self._rgb = RgbLocalizer(
                rgb,
                self.rig,
                self.detector,
                self.config.params,
                None if rgb.self_mask is None else rgb.self_mask.hulls(),
            )
            self._stage = "waiting for a picture from every camera"
            logger.info(f"localize: {self._stage}")
            while not all(feed.count() for feed in self._color_feeds):
                if self._stop.is_set():
                    return
                time.sleep(0.2)
            self._stage = "ready"
            self._ready.set()
            logger.info(f"localize: ready on {len(cameras)} RGB cameras")
            return
        for feed in self._color_feeds:
            self.detector.embed_live(self.rig, feed, self.index, embed_hz=self.rig.embed_hz)
        self.register_disposable(self.index.live().transform(self._pair_geometry).drain_thread())

        self._stage = "waiting for the first posed frame of the feed"
        logger.info(f"localize: {self._stage}")
        while self.index.count() == 0:
            if self._stop.is_set():
                return
            time.sleep(0.5)

        self._stage = "ready"
        self._ready.set()
        logger.info(f"localize: ready on {self.index.count()} embedded frames")

    @skill
    def state(self) -> str:
        """Whether localize can answer yet, and what it is doing if not."""
        if self._ready.is_set():
            if self._rgb is not None:
                return f"ready: {len(self.rig.cameras)} RGB cameras, localize will answer"
            return f"ready: {self.index.count()} frames embedded, localize will answer"
        return f"not ready: {self._stage}"

    @skill
    def localize(
        self,
        objects: str,
        start: float = -10.0,
        duration: float = 10.0,
        params: str = "",
        recording: str = "",
    ) -> str:
        """Locate objects in a window of the robot's memory or of a saved recording.

        ``objects`` is one label, or several separated by commas.

        ``start`` and ``duration`` are seconds and name the window. A positive
        ``start`` counts forward from the beginning of the feed; a negative one
        counts back from the newest frame, so the default reads the last ten
        seconds. The answer holds only what was seen inside the window. A frame
        an earlier call detected for a label is answered from memory, not
        detected again, so an overlapping window detects only what is new.

        ``params`` is a JSON object of LocalizeParams field overrides for this
        call only, e.g. '{"accept_score": 0.45, "verify_radius_m": 2.0}'.
        The next call without ``params`` is back on the module's params.

        ``recording`` is the path of a saved recording, a dimos memory ``.db``.
        When set, the window is read from that file instead: ``start`` counts
        from its first or last frame, and only the window is embedded.

        Usage guide: dimos/perception/localize/SKILL.md.
        """
        # a recording needs only the models, not the live feed
        if not (self._loaded if recording else self._ready).is_set():
            return f"localize cannot answer yet: {self._stage}. Poll state() until it reads ready."

        queries = [q.strip() for q in objects.split(",") if q.strip()]
        overrides = json.loads(params) if params.strip() else None
        if recording:
            answer = self._localize_recording(recording, queries, start, duration, overrides)
        else:
            answer = self._localize(queries, start, duration, overrides)
        results, (lo, hi, first, head, frames) = answer

        lines: list[str] = [
            f"window {lo - first:.1f}s to {hi - first:.1f}s of "
            f"{head - first:.1f}s of feed, {frames} frames"
        ]
        for query, hits in zip(queries, results, strict=True):
            if not hits:
                lines.append(f"no verified detection of {query!r}")
            for hit in hits:
                x, y, z = hit.position_world_xyz
                lines.append(
                    f"{query!r} at ({x:.2f}, {y:.2f}, {z:.2f}) in {hit.frame_id} "
                    f"score={hit.semantic_score:.2f} views={hit.n_views} id={hit.instance_id} "
                    f"seen {max(0.0, head - hit.last_seen_timestamp):.0f}s ago, "
                    f"first {max(0.0, head - hit.first_seen_timestamp):.0f}s ago"
                )
        return "\n".join(lines)

    def _localize(
        self,
        queries: list[str],
        start: float,
        duration: float,
        overrides: dict[str, Any] | None,
    ) -> tuple[list[list[Localization]], tuple[float, float, float, float, int]]:
        """One localize call: the instances per query, and the window it read."""
        if self._rgb is not None:
            return self._localize_rgb(self._rgb, queries, start, duration, overrides)
        first, head = self.index.get_time_range()
        lo, hi = resolve_window(first, head, start, duration)
        # frames older than the feed's memory can no longer be asked for
        self._memento.forget(first)
        index = self.index.time_range(lo, hi)
        for frame, cam in self.rig.cameras.items():
            if cam.hz is None:
                cam.hz = camera_hz(self._color_feeds[self._frame_index.get(frame, 0)])
        rig = self.rig
        if rig.lidar is not None:
            rig = replace(rig, lidar=rig.lidar.time_range(lo, hi))
        results = self.detector.localize(
            queries,
            index=index,
            window=(lo, hi),
            head=head,
            rig=rig,
            params=self.config.params,
            fields=overrides,
            memento=self._memento,
        )
        self.detections.publish(as_detection_array(queries, results, rig.world_frame))
        return results, (lo, hi, first, head, index.count())

    def _head_time(self) -> float:
        """The newest frame's stamp: embedded, or on an RGB rig, in any camera's feed."""
        if self._rgb is not None:
            return self._rgb.time_range()[1]
        return self.index.get_time_range()[1]

    def _rgb_localizer(self) -> RgbLocalizer:
        if self._rgb is None:
            raise RuntimeError(f"no RGB-only localize here: {self._stage}")
        return self._rgb

    def locate_views(
        self,
        queries: list[str],
        ts: float | None = None,
        *,
        threshold: float | None = None,
        support_z: float | None = None,
        overrides: dict[str, Any] | None = None,
    ) -> list[list[Sighted]]:
        """RGB rig: each query's objects in the pictures every camera took at ``ts`` (the
        newest common moment by default), measured from their silhouettes."""
        return self._rgb_localizer().locate(
            queries, ts, threshold=threshold, support_z=support_z, overrides=overrides
        )

    @rpc
    def locate_things(
        self,
        queries: list[str],
        ts: float | None = None,
        threshold: float | None = None,
        support_z: float | None = None,
    ) -> list[list[dict[str, Any]]]:
        """RGB rig: :meth:`locate_views` as plain data, each object's measurement
        (``Sighted.as_dict``: centre, size, yaw, top and bottom z, shape, views, gap)."""
        found = self.locate_views(queries, ts, threshold=threshold, support_z=support_z)
        return [[sighted.as_dict() for sighted in objects] for objects in found]

    def measured(self, instance_id: str) -> Sighted | None:
        """RGB rig: the newest ``localize`` answer's object with this id, with its
        silhouette measurement; None for any other id or rig."""
        return None if self._rgb is None else self._rgb.measured(instance_id)

    def _localize_rgb(
        self,
        rgb: RgbLocalizer,
        queries: list[str],
        start: float,
        duration: float,
        overrides: dict[str, Any] | None,
    ) -> tuple[list[list[Localization]], tuple[float, float, float, float, int]]:
        """``_localize`` on an RGB rig: the window's newest moment every camera saw."""
        first, head = rgb.time_range()
        lo, hi = resolve_window(first, head, start, duration)
        results, cameras = rgb.localize(queries, lo, hi, overrides)
        self.detections.publish(as_detection_array(queries, results, self.rig.world_frame))
        return results, (lo, hi, first, head, cameras)

    def _localize_recording(
        self,
        path: str,
        queries: list[str],
        start: float,
        duration: float,
        overrides: dict[str, Any] | None,
    ) -> tuple[list[list[Localization]], tuple[float, float, float, float, int]]:
        """``_localize`` over the saved recording at ``path``, kept open read-only until
        another recording is asked for or the module stops."""
        with self._recording_lock:
            if self._recording is None or self._recording[0] != path:
                self._close_recording()
                store = SqliteStore(path=path, read_only=True)
                try:
                    rig = Rig.from_store(store)
                except Exception:
                    store.stop()
                    raise
                self._recording = (path, store, rig)
            _, store, rig = self._recording
            first, head = rig.time_range()
            lo, hi = resolve_window(first, head, start, duration)
            # as live: the default rate becomes the walking rate on a mobile rig
            hz = (overrides or {}).get("embed_hz", self.config.params.embed_hz)
            rig, index = index_recording(
                store,
                rig,
                self.detector.embedder,
                lo,
                hi,
                embed_hz=rig.embed_hz if hz == EMBED_HZ else hz,
            )
            # a fresh Memento per call: the index is rebuilt for each window, so its
            # frames differ from those an earlier call marked read
            results = self.detector.localize(
                queries,
                index=index,
                window=(lo, hi),
                head=head,
                rig=rig,
                params=self.config.params,
                fields=overrides,
            )
            return results, (lo, hi, first, head, index.count())


def resolve_window(first: float, head: float, start: float, duration: float) -> Span:
    """The window ``start`` and ``duration`` (s) name over frames from ``first`` to ``head``.

    A negative ``start`` counts back from ``head``, a positive one forward from ``first``.
    """
    lo = max(first, head + start if start < 0 else first + start)
    return lo, lo + duration


def as_detection_array(
    queries: list[str], results: list[list[Localization]], frame_id: str
) -> Detection3DArray:
    """One labelled box per verified instance, for the rerun bridge."""
    boxes = []
    latest = 0.0
    for query, hits in zip(queries, results, strict=True):
        for hit in hits:
            points = hit.point_cloud.as_numpy()[0]
            low, high = points.min(axis=0), points.max(axis=0)
            middle, extent = (low + high) / 2, high - low
            center = Vector3(*(float(v) for v in middle))
            size = Vector3(*(max(float(v), 1e-3) for v in extent))
            latest = max(latest, hit.last_seen_timestamp)
            boxes.append(
                Detection3D(
                    header=Header(hit.last_seen_timestamp, frame_id),
                    id=hit.instance_id,
                    results=[
                        ObjectHypothesisWithPose(
                            hypothesis=ObjectHypothesis(class_id=query, score=hit.semantic_score)
                        )
                    ],
                    results_length=1,
                    bbox=BoundingBox3D(
                        center=Pose(position=center, orientation=Quaternion(0.0, 0.0, 0.0, 1.0)),
                        size=size,
                    ),
                )
            )
    return Detection3DArray(
        detections_length=len(boxes),
        header=Header(latest, frame_id),
        detections=boxes,
    )
