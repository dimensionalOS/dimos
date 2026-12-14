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

"""Localize on an RGB-only rig: two synthetic cameras photograph a magenta block on a table."""

from collections.abc import Iterator
import math
from typing import Any

import cv2
import numpy as np
import pytest

from dimos.core.stream import In
from dimos.memory.store.memory import MemoryStore
from dimos.models.segmentation.fake_sam3 import FakeSam3Segmentation
from dimos.models.segmentation.sam3_detector import Sam3Detector
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.perception.camera_view import CameraView
from dimos.perception.detection.type.detection2d.bbox import Detection2DBBox
from dimos.perception.localize.dandetect import DanDetector
from dimos.perception.localize.module import LocalizeCamera, PerceptionLocalize
from dimos.perception.localize.rgb import (
    PosedPicture,
    RgbLocalizeConfig,
    RgbLocalizer,
    detect_views,
    detection_mask,
    lift_views,
    synced_frames,
)
from dimos.perception.localize.rig import Rig, RigCamera
from dimos.perception.localize.self_mask import LinkHulls
from dimos.perception.localize.testing import (
    HEAD_FOCAL,
    HEAD_POSE,
    TABLE_Z,
    WRIST_FOCAL,
    WRIST_POSE,
    box_corners,
    pinhole,
)
from dimos.perception.localize.types import LocalizeParams
from dimos.protocol.tf.tf import MultiTBuffer
from dimos.utils.testing.waiting import wait_until

MAGENTA = (255, 0, 255)
CAMERAS = {"cam_head": (HEAD_FOCAL, HEAD_POSE), "cam_left_wrist": (WRIST_FOCAL, WRIST_POSE)}
BLOCK_CENTER = [0.05, 0.10, TABLE_Z + 0.03]
BLOCK = box_corners(BLOCK_CENTER, [0.08, 0.05, 0.06], 20.0)


def camera(frame: str) -> CameraView:
    focal, pose = CAMERAS[frame]
    return CameraView(pinhole(frame, focal), pose)


def photo(frame: str, ts: float) -> Image:
    """The camera's picture of the magenta block on a grey table."""
    rgb = np.full((480, 640, 3), 90, np.uint8)
    uv, _ = camera(frame).project(BLOCK)
    cv2.fillConvexPoly(rgb, cv2.convexHull(np.round(uv).astype(np.int32)), MAGENTA)
    return Image.from_numpy(rgb, format=ImageFormat.RGB, frame_id=frame, ts=ts)


def mounts(ts: float) -> list[Transform]:
    return [
        Transform.from_matrix(pose, ts=ts, frame_id="world", child_frame_id=frame)
        for frame, (_, pose) in CAMERAS.items()
    ]


@pytest.fixture
def fake() -> Iterator[FakeSam3Segmentation]:
    module = FakeSam3Segmentation(colors={"magenta": MAGENTA})
    try:
        yield module
    finally:
        module.stop()


@pytest.fixture
def rig() -> Iterator[Rig]:
    store = MemoryStore()
    tf = MultiTBuffer(buffer_size=math.inf)
    cameras = {}
    for frame, (focal, _) in CAMERAS.items():
        color = store.stream(f"{frame}_image", Image)
        for ts in (1.0, 1.04):
            color.append(photo(frame, ts), ts=ts)
        cameras[frame] = RigCamera(pinhole(frame, focal), color, None)
    # The wrist's newest picture is a step behind the head's.
    store.stream("cam_head_image", Image).append(photo("cam_head", 1.08), ts=1.08)
    for ts in (1.0, 1.04, 1.08):
        tf.receive_transform(*mounts(ts))
    try:
        yield Rig(cameras=cameras, tf=tf)
    finally:
        store.stop()


def test_one_moment_is_the_newest_every_camera_saw(rig: Rig) -> None:
    frames = synced_frames(rig)
    assert {frame: image.ts for frame, image in frames.items()} == {
        "cam_head": 1.04,
        "cam_left_wrist": 1.04,
    }
    assert set(synced_frames(rig, 1.08)) == {"cam_head"}


def test_the_rig_poses_a_camera_from_tf_at_a_moment() -> None:
    tf = MultiTBuffer(buffer_size=math.inf)
    for ts, x in ((1.0, 0.0), (1.04, 0.1)):
        moved = HEAD_POSE.copy()
        moved[0, 3] = x
        tf.receive_transform(
            Transform.from_matrix(moved, ts=ts, frame_id="world", child_frame_id="cam_head")
        )
    rig = Rig(cameras={"cam_head": RigCamera(pinhole("cam_head", HEAD_FOCAL), None, None)}, tf=tf)

    view = rig.view("cam_head", 1.04, tolerance=0.02)

    assert view is not None and view.name == "cam_head"
    np.testing.assert_allclose(view.position, [0.1, HEAD_POSE[1, 3], HEAD_POSE[2, 3]], atol=1e-9)
    np.testing.assert_allclose(view.rotation, HEAD_POSE[:3, :3], atol=1e-9)
    # Within half a step only: a pose from another step never stands in.
    assert rig.view("cam_head", 1.10, tolerance=0.02) is None


def test_the_block_is_found_in_both_cameras_and_measured(fake: FakeSam3Segmentation) -> None:
    pictures = [PosedPicture(photo(frame, 1.04), camera(frame)) for frame in CAMERAS]

    outlines = detect_views(
        pictures, ["magenta block", "cyan ball"], detector=Sam3Detector(fake), threshold=0.4
    )
    block, nothing = lift_views(
        outlines, ["magenta block", "cyan ball"], support_z=TABLE_Z, first="cam_head"
    )

    assert [(o.label, o.query, o.score) for o in outlines] == [("magenta block", 0, 0.9)] * 2
    assert nothing == []
    (found,) = block
    m = found.measurement
    assert m.views_used == ["cam_head", "cam_left_wrist"] and not m.single_view
    assert np.linalg.norm(m.center - BLOCK_CENTER) < 0.005
    assert sorted(m.size[:2]) == pytest.approx([0.05, 0.08], abs=0.006)
    assert m.top_z == pytest.approx(TABLE_Z + 0.06, abs=0.005)
    assert (found.label, found.score, found.ts) == ("magenta block", 0.9, 1.04)
    assert [o.view.camera.name for o in found.outlines] == ["cam_head", "cam_left_wrist"]
    thing = found.as_dict()
    assert thing["id"] == found.instance_id and thing["shape"] == "box"
    assert abs(abs(thing["yaw_deg"]) - 20.0) < 3.0 or abs(abs(thing["yaw_deg"]) - 70.0) < 3.0


def test_an_outline_mostly_blind_is_the_robot(fake: FakeSam3Segmentation) -> None:
    head = PosedPicture(photo("cam_head", 1.04), camera("cam_head"), np.ones((480, 640), bool))
    wrist = PosedPicture(photo("cam_left_wrist", 1.04), camera("cam_left_wrist"))

    outlines = detect_views([head, wrist], ["magenta"], detector=Sam3Detector(fake), threshold=0.4)
    ((found,),) = lift_views(outlines, ["magenta"], support_z=TABLE_Z)

    assert [o.view.camera.name for o in outlines] == ["cam_left_wrist"]
    assert found.measurement.single_view


def test_a_detection_without_a_mask_is_its_box() -> None:
    box = Detection2DBBox(
        bbox=(300.0, 200.0, 340.0, 230.0),
        track_id=0,
        class_id=0,
        confidence=0.9,
        name="block",
        ts=1.0,
        image=photo("cam_head", 1.0),
    )

    rows, cols = np.nonzero(detection_mask(box))

    assert (cols.min(), rows.min(), cols.max(), rows.max()) == (300, 200, 340, 230)


def test_each_picture_is_posed_and_blinded_where_tf_put_the_robot_when_it_was_taken() -> None:
    info = CameraInfo.from_intrinsics(100.0, 100.0, 50.0, 50.0, 100, 100, frame_id="cam")
    down = np.diag([1.0, -1.0, -1.0, 1.0])  # 1 m above the origin, looking straight down
    down[2, 3] = 1.0
    hand = np.eye(4)
    tf = MultiTBuffer(buffer_size=math.inf)
    for ts, x in ((1.0, 0.0), (2.0, 0.3)):
        hand[0, 3] = x
        tf.receive_transform(
            Transform.from_matrix(down, frame_id="world", child_frame_id="cam", ts=ts),
            Transform.from_matrix(hand, frame_id="world", child_frame_id="hand", ts=ts),
        )
    rig = Rig(cameras={"cam": RigCamera(info, None, None)}, tf=tf)
    cube = np.array([[x, y, z] for x in (-0.1, 0.1) for y in (-0.1, 0.1) for z in (-0.1, 0.1)])
    frames = {
        "cam": Image.from_numpy(np.zeros((100, 100, 3), np.uint8), ImageFormat.RGB, "cam", 1.0)
    }
    config = RgbLocalizeConfig(support_z=0.0)
    models = DanDetector("none", "owlv2", "none")

    (unmasked,) = RgbLocalizer(config, rig, models, LocalizeParams()).pictures(frames)
    (masked,) = RgbLocalizer(
        config, rig, models, LocalizeParams(), LinkHulls({"hand": cube}, pad_px=0)
    ).pictures(frames)

    assert unmasked.blind is None
    np.testing.assert_allclose(masked.camera.world_from_optical, down, atol=1e-12)
    # The hand stood under the camera for this picture, not where it went at 2.0.
    assert masked.blind is not None and masked.blind[50, 50] and not masked.blind[50, 90]


class _TwoCameraLocalize(PerceptionLocalize):
    head_image: In[Image]
    head_info: In[CameraInfo]
    wrist_image: In[Image]
    wrist_info: In[CameraInfo]


def test_an_rgb_rig_module_answers_from_its_cameras_newest_moment(
    mocker: Any, fake: FakeSam3Segmentation
) -> None:
    module = _TwoCameraLocalize(
        geometry=RgbLocalizeConfig(
            support_z=TABLE_Z, tf_tolerance_s=0.02, overview_camera="cam_head"
        ),
        cameras=[
            LocalizeCamera(color="head_image", info="head_info"),
            LocalizeCamera(color="wrist_image", info="wrist_info"),
        ],
        embedder="none",
        detector="sam3",
        segmenter="none",
    )
    module._segmentation = fake
    for name in module.inputs:
        mocker.patch.object(getattr(module, name), "subscribe", return_value=mocker.Mock())
    module.detections = mocker.Mock()
    module.start()
    try:
        # Neither the default camera's ports nor depth are listened to.
        module.color_image.subscribe.assert_not_called()  # type: ignore[attr-defined]
        module.depth_image.subscribe.assert_not_called()  # type: ignore[attr-defined]
        for port, frame in (("head", "cam_head"), ("wrist", "cam_left_wrist")):
            deliver_info = getattr(module, f"{port}_info").subscribe.call_args.args[0]
            deliver_image = getattr(module, f"{port}_image").subscribe.call_args.args[0]
            deliver_info(pinhole(frame, CAMERAS[frame][0]))
            deliver_image(photo(frame, 2.0))
        module._tf_buffer.receive_transform(*mounts(2.0))
        wait_until(module._ready.is_set, timeout=10.0)
        state = module.state()

        answer = module.localize("magenta block")
        ((thing,), ()) = module.locate_things(["magenta block", "cyan ball"])
        measured = module.measured(thing["id"])
    finally:
        module.stop()

    assert state.startswith("ready: 2 RGB cameras")
    lines = answer.splitlines()
    assert len(lines) == 2 and lines[1].startswith("'magenta block' at (")
    assert "views=2" in lines[1] and f"id={thing['id']}" in lines[1]
    assert thing["views"] == ["cam_head", "cam_left_wrist"]
    assert thing["top_z"] == pytest.approx(TABLE_Z + 0.06, abs=0.005)
    assert measured is not None and measured.as_dict() == thing


def plane_depths(view: CameraView, z: float) -> np.ndarray:
    """Each pixel's depth (m, along the optical axis) to the level plane at height ``z``."""
    rows, cols = np.mgrid[0:480, 0:640]
    origin, rays = view.pixel_rays(np.column_stack([cols.ravel(), rows.ravel()]).astype(float))
    along = (z - origin[2]) / rays[:, 2]
    return (along * (rays @ view.forward)).reshape(480, 640)


def block_depth(view: CameraView, scale: float = 1.0) -> Image:
    """The block on the table as a depth source sees it: the table, and the block's top plane
    where the block is. ``scale`` 1: a RealSense (``DEPTH16``, mm); else a depth model's
    metres, off by that factor."""
    uv, _ = view.project(BLOCK)
    block = np.zeros((480, 640), np.uint8)
    cv2.fillConvexPoly(block, cv2.convexHull(np.round(uv).astype(np.int32)), 1)
    metres = np.where(block > 0, plane_depths(view, TABLE_Z + 0.06), plane_depths(view, TABLE_Z))
    if scale == 1.0:
        mm = np.rint(1000 * metres).astype(np.uint16)
        return Image.from_numpy(mm, format=ImageFormat.DEPTH16, ts=1.04)
    return Image.from_numpy((scale * metres).astype(np.float32), format=ImageFormat.DEPTH, ts=1.04)


@pytest.mark.parametrize(
    "scale",
    [1.0, 0.9, 1.12, 2.0, 3.8],
    ids=["camera", "model-near", "model-far", "model-2x", "model-wide-lens"],
)
def test_one_camera_s_depth_settles_its_height(fake: FakeSam3Segmentation, scale: float) -> None:
    # A depth model's scale error (2x on the head, 3.8x through a wide lens) is taken out by
    # the table around the object.
    head = camera("cam_head")
    with_depth = PosedPicture(photo("cam_head", 1.04), head, depth=block_depth(head, scale))
    outlines = detect_views([with_depth], ["magenta"], detector=Sam3Detector(fake), threshold=0.4)

    ((found,),) = lift_views(outlines, ["magenta"], support_z=TABLE_Z)
    m = found.measurement
    assert m.single_view and m.height_from == "depth"
    assert m.top_z == pytest.approx(TABLE_Z + 0.06, abs=0.004)
    assert np.linalg.norm(m.center[:2] - np.array(BLOCK_CENTER[:2])) < 0.012
    # A height the caller gives wins over depth; without either, a flagged guess.
    ((given,),) = lift_views(outlines, ["magenta"], support_z=TABLE_Z, height=0.05)
    assert given.measurement.height_from == "given"
    bare = detect_views(
        [PosedPicture(photo("cam_head", 1.04), head)],
        ["magenta"],
        detector=Sam3Detector(fake),
        threshold=0.4,
    )
    ((guessed,),) = lift_views(bare, ["magenta"], support_z=TABLE_Z)
    assert guessed.measurement.height_from == "guess" and guessed.as_dict()["warnings"]


@pytest.mark.parametrize("hidden", [0.0, 0.6], ids=["whole", "mostly-hidden"])
def test_a_view_cut_short_by_something_in_front_is_not_carved_with(
    fake: FakeSam3Segmentation, hidden: float
) -> None:
    # Something nearer the wrist camera (its own finger) hides part of the block: carving
    # with that outline would shave the block thin and raise its top. The head's depth
    # contradicts that top, and measures the block alone. A whole view still carves.
    head, wrist = camera("cam_head"), camera("cam_left_wrist")
    picture = photo("cam_left_wrist", 1.04)
    if hidden:
        rgb = picture.as_numpy().copy()
        uv, _ = wrist.project(BLOCK)
        left, right = uv[:, 0].min(), uv[:, 0].max()
        cv2.rectangle(
            rgb, (int(left + (1 - hidden) * (right - left)), 0), (639, 479), (0, 0, 0), -1
        )
        picture = Image.from_numpy(rgb, format=ImageFormat.RGB, frame_id=picture.frame_id, ts=1.04)
    pictures = [
        PosedPicture(photo("cam_head", 1.04), head, depth=block_depth(head)),
        PosedPicture(picture, wrist),
    ]
    outlines = detect_views(pictures, ["magenta"], detector=Sam3Detector(fake), threshold=0.4)

    ((found,),) = lift_views(outlines, ["magenta"], support_z=TABLE_Z, first="cam_head")

    m = found.measurement
    assert m.top_z == pytest.approx(TABLE_Z + 0.06, abs=0.005)
    assert np.linalg.norm(m.center[:2] - np.array(BLOCK_CENTER[:2])) < 0.012
    if hidden:
        assert m.views_used == ["cam_head"] and m.height_from == "depth"
        assert any("partly hidden" in warning for warning in m.warnings)
    else:
        assert m.views_used == ["cam_head", "cam_left_wrist"] and not m.single_view
