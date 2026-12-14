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


import threading
import time
from typing import Any

import numpy as np
import pytest
from reactivex.disposable import Disposable
from reactivex.scheduler import ThreadPoolScheduler

from dimos.core.stream import In
from dimos.memory.store.memory import MemoryStore
from dimos.memory.store.sqlite import SqliteStore
from dimos.models.embedding.base import Embedding
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.perception.localize import dandetect
from dimos.perception.localize.dandetect import NoSegmenter, Option
from dimos.perception.localize.memento import Memento
from dimos.perception.localize.module import LocalizeCamera, PerceptionLocalize
from dimos.utils.testing.waiting import wait_until


@pytest.fixture
def localizer(mocker):
    module = PerceptionLocalize()
    for name in ("tf", "color_image", "depth_image", "lidar", "camera_info"):
        mocker.patch.object(
            getattr(module, name), "subscribe", return_value=mocker.Mock(name=f"unsubscribe_{name}")
        )
    mocker.patch("dimos.perception.localize.module.DanDetector", autospec=True)
    yield module
    module.stop()


def test_stop_without_start_disposes_registered_resources(localizer, mocker):
    cleanup = mocker.Mock()
    localizer.register_disposable(Disposable(cleanup))

    localizer.stop()

    cleanup.assert_called_once_with()


@pytest.mark.parametrize("geometry", ["depth", "lidar"])
def test_stop_after_subscription_failure_releases_earlier_resources(localizer, mocker, geometry):
    localizer.config.geometry = geometry
    close = mocker.spy(Memento, "close")
    stop_memory = mocker.spy(MemoryStore, "stop")
    localizer.camera_info.subscribe.side_effect = RuntimeError("subscription failed")

    with pytest.raises(RuntimeError, match="subscription failed"):
        localizer.start()
    localizer.stop()
    localizer.stop()

    localizer.tf.subscribe.return_value.assert_called_once_with()
    localizer.color_image.subscribe.return_value.assert_called_once_with()
    geometry_stream = localizer.depth_image if geometry == "depth" else localizer.lidar
    geometry_stream.subscribe.return_value.assert_called_once_with()
    close.assert_called_once_with(localizer._memento)
    stop_memory.assert_called_once_with(localizer._memory)


def test_stop_after_memory_setup_failure_closes_database(localizer, mocker):
    close = mocker.spy(Memento, "close")
    mocker.patch.object(MemoryStore, "stream", side_effect=RuntimeError("memory setup failed"))

    with pytest.raises(RuntimeError, match="memory setup failed"):
        localizer.start()
    localizer.stop()

    close.assert_called_once_with(localizer._memento)


def test_stop_after_thread_start_failure_releases_resources(localizer, mocker):
    close = mocker.spy(Memento, "close")
    start_thread = mocker.patch.object(
        threading.Thread, "start", side_effect=RuntimeError("thread start failed")
    )

    with pytest.raises(RuntimeError, match="thread start failed"):
        localizer.start()
    mocker.stop(start_thread)
    localizer.stop()

    localizer.camera_info.subscribe.return_value.assert_called_once_with()
    close.assert_called_once_with(localizer._memento)


def test_stop_after_start_releases_resources_once(localizer, mocker):
    close = mocker.spy(Memento, "close")

    localizer.start()
    localizer.stop()
    localizer.stop()

    localizer.tf.subscribe.return_value.assert_called_once_with()
    localizer.color_image.subscribe.return_value.assert_called_once_with()
    localizer.depth_image.subscribe.return_value.assert_called_once_with()
    localizer.camera_info.subscribe.return_value.assert_called_once_with()
    close.assert_called_once_with(localizer._memento)
    assert not localizer._thread.is_alive()


class _SameEmbedder:
    def embed(self, *images: Image) -> Embedding | list[Embedding]:
        vecs = [Embedding(np.array([1.0, 0.0], dtype=np.float32)) for _ in images]
        return vecs[0] if len(vecs) == 1 else vecs

    def embed_text(self, *texts: str) -> Embedding | list[Embedding]:
        vecs = [Embedding(np.array([1.0, 0.0], dtype=np.float32)) for _ in texts]
        return vecs[0] if len(vecs) == 1 else vecs

    def stop(self) -> None:
        pass


class _BoxDetector:
    """Finds the box in every frame it is shown, and remembers when each frame was taken."""

    def __init__(self) -> None:
        self.seen: list[float] = []

    def query_score_rows(
        self, image: Image, queries: list[str], threshold: float
    ) -> tuple[np.ndarray, np.ndarray]:
        self.seen.append(image.ts)
        boxes = np.array([[10.0, 10.0, 30.0, 30.0]], dtype=np.float32)
        return boxes, np.full((1, len(queries)), 0.6, dtype=np.float32)

    def stop(self) -> None:
        pass


def test_localize_answers_from_a_recording_window(mocker, monkeypatch, tmp_path):
    # six frames, 1 s apart, of a box 0.45 m from a camera sliding 2 cm per frame
    path = tmp_path / "recording.db"
    with SqliteStore(path=str(path)) as store:
        info = CameraInfo(
            frame_id="cam", height=40, width=40, K=[40.0, 0.0, 20.0, 0.0, 40.0, 20.0, 0.0, 0.0, 1.0]
        )
        store.stream("camera_info", CameraInfo).append(info, ts=1.0)
        color = store.stream("color_image", Image)
        depth = store.stream("depth_image", Image, codec="lz4+lcm")
        tf = store.stream("tf", TFMessage)
        for k in range(6):
            ts = 1.0 + k
            rgb = np.full((40, 40, 3), 120 + k, dtype=np.uint8)
            rgb[10:30, 10:30] = 220
            color.append(
                Image.from_numpy(rgb, format=ImageFormat.RGB, frame_id="cam", ts=ts), ts=ts
            )
            depth_mm = np.full((40, 40), 500, dtype=np.uint16)
            depth_mm[10:30, 10:30] = 450
            depth.append(
                Image.from_numpy(depth_mm, format=ImageFormat.DEPTH16, frame_id="cam", ts=ts), ts=ts
            )
            pose = Transform(
                translation=Vector3(0.02 * k, 0.0, 0.0),
                frame_id="world",
                child_frame_id="cam",
                ts=ts,
            )
            tf.append(TFMessage(pose), ts=ts)

    detector = _BoxDetector()

    def fake_build(option: Option) -> Any:
        if option is dandetect.EMBEDDERS["siglip"]:
            return _SameEmbedder()
        if option is dandetect.SEGMENTERS["none"]:
            return NoSegmenter()
        return detector

    monkeypatch.setattr(dandetect, "_build", fake_build)
    module = PerceptionLocalize(segmenter="none")
    for name in ("tf", "color_image", "depth_image", "lidar", "camera_info"):
        mocker.patch.object(getattr(module, name), "subscribe", return_value=mocker.Mock())
    module.start()
    try:
        wait_until(module._loaded.is_set, timeout=10.0)
        answer = module.localize("box", start=-2.0, duration=2.0, recording=str(path))
    finally:
        module.stop()

    lines = answer.splitlines()
    assert lines[0] == "window 3.0s to 5.0s of 5.0s of feed, 3 frames"
    assert lines[1].startswith("'box' at (")
    assert detector.seen and min(detector.seen) >= 4.0


class _TwoDepthCameras(PerceptionLocalize):
    left_image: In[Image]
    left_info: In[CameraInfo]
    left_depth: In[Image]
    right_image: In[Image]
    right_info: In[CameraInfo]
    right_depth: In[Image]


def test_each_camera_of_a_rig_is_embedded_and_paired_with_its_own_depth(mocker, monkeypatch):
    def fake_build(option: Option) -> Any:
        if option is dandetect.EMBEDDERS["siglip"]:
            return _SameEmbedder()
        if option is dandetect.SEGMENTERS["none"]:
            return NoSegmenter()
        return _BoxDetector()

    monkeypatch.setattr(dandetect, "_build", fake_build)
    # Each camera's embedding and the depth pairing drain on threads of their own.
    scheduler = ThreadPoolScheduler(max_workers=4)
    monkeypatch.setattr("dimos.utils.threadpool.get_scheduler", lambda: scheduler)
    module = _TwoDepthCameras(
        segmenter="none",
        cameras=[
            LocalizeCamera(color=f"{side}_image", info=f"{side}_info", depth=f"{side}_depth")
            for side in ("left", "right")
        ],
    )
    for name in module.inputs:
        mocker.patch.object(getattr(module, name), "subscribe", return_value=mocker.Mock())
    module.start()
    try:
        module.color_image.subscribe.assert_not_called()
        deliver = {
            (side, kind): getattr(module, f"{side}_{kind}").subscribe.call_args.args[0]
            for side in ("left", "right")
            for kind in ("image", "info", "depth")
        }
        for side in ("left", "right"):
            deliver[(side, "info")](
                CameraInfo(
                    frame_id=f"{side}_cam", height=40, width=40, K=[40.0, 0, 20, 0, 40, 20, 0, 0, 1]
                )
            )
        # The feeds are tailed once every camera's calibration is in; a live feed keeps coming.
        wait_until(lambda: module._stage.startswith("waiting for the first"), timeout=10.0)

        def paired_both() -> bool:
            return all(memory.count() >= 2 for memory in module._geometry_memories)

        for step in range(40):
            if module._ready.is_set() and paired_both():
                break
            ts = 1.0 + step
            for k, side in enumerate(("left", "right")):
                frame = f"{side}_cam"
                module._tf_buffer.receive_transform(
                    Transform(
                        translation=Vector3(0.1 * k, 0.0, 0.0),
                        frame_id="world",
                        child_frame_id=frame,
                        ts=ts,
                    )
                )
                depth_mm = np.full((40, 40), 400 + 100 * k, dtype=np.uint16)
                deliver[(side, "depth")](Image.from_numpy(depth_mm, ImageFormat.DEPTH16, frame, ts))
                rgb = np.full((40, 40, 3), 150, dtype=np.uint8)
                deliver[(side, "image")](Image.from_numpy(rgb, ImageFormat.RGB, frame, ts))
            time.sleep(0.1)
        assert module._ready.is_set() and paired_both()
        cameras = {obs.tags["camera"] for obs in module.index}
        depths = [{int(obs.data.as_numpy()[0, 0]) for obs in m} for m in module._geometry_memories]
        assert set(module.rig.cameras) == {"left_cam", "right_cam"}
        # The rig joins each camera to its own depth.
        for frame, memory, mm in (("left_cam", 0, 400), ("right_cam", 1, 500)):
            ts = max(obs.ts for obs in module._geometry_memories[memory])
            depth = module.rig.depth_at(ts, frame)
            assert depth is not None and depth.as_numpy()[0, 0] == mm
    finally:
        module.stop()
        scheduler.executor.shutdown(wait=True)

    assert cameras == {"left_cam", "right_cam"}
    assert depths == [{400}, {500}]
