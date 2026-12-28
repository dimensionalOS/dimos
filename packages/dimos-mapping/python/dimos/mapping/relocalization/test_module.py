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

import asyncio
import math
import threading
from types import SimpleNamespace

import numpy as np
import pytest
import reactivex as rx
from reactivex import Subject
from reactivex.testing import TestScheduler
from scipy.spatial.transform import Rotation

from dimos.core.module import Module
from dimos.mapping.relocalization import utils
from dimos.mapping.relocalization.fusion import (
    MapFix,
    RelocalizationEstimate,
    pose_message,
    read_pose,
)
from dimos.mapping.relocalization.module import PremapModule
from dimos.mapping.relocalization.utils import ask_for_map_source, load_premap
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.String import String


@pytest.fixture
def module():
    """Build a real module (and dispose it); `cls, **config` picks the class."""
    built = []

    def build(cls=PremapModule, **config):
        m = cls(**config)
        built.append(m)
        return m

    yield build
    for m in built:
        m.dispose()


def fixes(m):
    """Collect the transforms a module accepts."""
    got = []
    m.fixes.subscribe(got.append)
    return got


def test_submit_publishes_and_checks_frames(module):
    """submit does not second-guess the fix; the implementation already decided."""
    m = module()
    got = fixes(m)
    tf = Transform.from_matrix(np.eye(4), frame_id="world", child_frame_id="map")
    m.submit(tf, "x")
    m.submit(tf, "x")
    assert got == [tf, tf]
    # A strategy handing over the placement instead of the frame transform is
    # caught here rather than publishing a backwards TF.
    with pytest.raises(AssertionError):
        m.submit(Transform.from_matrix(np.eye(4), frame_id="map", child_frame_id="world"))


def test_premap_defines_the_map_frame_and_waits_for_a_fix(module, tmp_path):
    """The base loads the premap and publishes it once placed."""
    path = tmp_path / "somewhere.db"
    with SqliteStore(path=str(path)) as store:
        store.stream("map_v1_cloud", PointCloud2).append(
            PointCloud2.from_numpy(np.zeros((5, 3), dtype=np.float32), timestamp=0.0), ts=0.0
        )
    m = module()
    published, disposables = [], []
    # Capture publishes without a bus.
    m.loaded_map = SimpleNamespace(publish=published.append)
    m.register_disposable = disposables.append

    m._resolve_map(str(path))
    m._load_premap(str(path))
    assert m.premap is not None and len(m.premap) == 5
    assert m.premap.frame_id == "map/v1"
    assert len(disposables) == 1  # the gated publish
    assert published == []  # ... which stays silent until a fix lands
    m.submit(Transform.from_matrix(np.eye(4), frame_id="world", child_frame_id="map/v1"))
    assert published == [m.premap]  # ... once, on that fix
    m.submit(Transform.from_matrix(np.eye(4), frame_id="world", child_frame_id="map/v1"))
    assert published == [m.premap]  # ... and never again
    disposables[0].dispose()


def test_saved_premap_flags_survive_loading(module, tmp_path):
    """A saved cloud's per-point flags (premap bit) reach the bus, so the raytracer seeds only those."""
    flags = np.array([0, 1, 0, 1, 1], dtype=np.uint32)
    path = tmp_path / "flagged.db"
    with SqliteStore(path=str(path)) as store:
        store.stream("map_v1_cloud", PointCloud2).append(
            PointCloud2.from_numpy(np.zeros((5, 3), dtype=np.float32), timestamp=0.0, flags=flags),
            ts=0.0,
        )
    m = module()
    m.register_disposable = lambda _: None

    m._resolve_map(str(path))
    m._load_premap(str(path))
    on_the_bus = PointCloud2.lcm_decode(m.premap.lcm_encode())
    np.testing.assert_array_equal(on_the_bus.flags_u32(), flags)


def test_a_map_file_that_is_not_a_recording_is_refused():
    with pytest.raises(ValueError, match="recording"):
        load_premap("office.pc2.lcm")


def test_a_premap_mcap_decodes_its_cloud_past_unrelated_name_clashes(tmp_path):
    mcap_writer = pytest.importorskip("mcap.writer", reason="mcap not installed")
    path = tmp_path / "premap.mcap"
    cloud = PointCloud2.from_numpy(np.eye(3, dtype=np.float32), frame_id="map/v1", timestamp=1.0)
    with path.open("wb") as output:
        writer = mcap_writer.Writer(output)
        writer.start()
        payload_type = {"dimos.payload_type": "dimos.msgs.sensor_msgs.PointCloud2.PointCloud2"}
        channel = writer.register_channel("/map/v1/cloud", "lcm", 0, payload_type)
        writer.add_message(channel, 1_000_000_000, cloud.lcm_encode(), 1_000_000_000)
        # Two camera topics that fold to one stream name
        for topic in ("rt/camera_info", "camera_info"):
            clash = writer.register_channel(topic, "cdr", 0)
            writer.add_message(clash, 1_000_000_000, b"\0", 1_000_000_000)
        writer.finish()

    loaded = load_premap(str(path))
    assert isinstance(loaded, PointCloud2)
    assert np.allclose(loaded.as_numpy()[0], np.eye(3))


def test_world_to_map_waits_for_the_first_fix(module):
    m = module()
    sent = []
    m.tf = SimpleNamespace(publish=sent.append)
    m.publish_tf()
    assert sent == []
    m.submit(Transform.from_matrix(np.eye(4), frame_id="world", child_frame_id="map"))
    m.publish_tf()
    (fix,) = sent[-1].transforms
    assert (fix.frame_id, fix.child_frame_id) == ("world", "map")


def test_tf_goes_out_at_start_with_every_scan_at_its_stamp_and_on_every_fix(module):
    """world -> map is on tf from the start; each scan carries it stamped like the scan, for stamped lookups."""
    m = module(map_frame="premap", live_frame="map")
    sent, scans = [], Subject()
    m.tf = SimpleNamespace(publish=sent.append)
    m.lidar = SimpleNamespace(observable=lambda: scans)
    m._start_tf()

    def edges():
        return [(t.frame_id, t.child_frame_id) for t in sent[-1].transforms]

    assert len(sent) == 1 and edges() == [("world", "map")]
    scans.on_next(PointCloud2.from_numpy(np.zeros((1, 3), dtype=np.float32), timestamp=5.0))
    assert len(sent) == 2 and edges() == [("world", "map")]
    assert sent[-1].transforms[0].ts == 5.0
    m.submit(_fix(2.0))
    assert len(sent) == 3 and edges() == [("world", "map"), ("world", "premap")]
    scans.on_next(PointCloud2.from_numpy(np.zeros((1, 3), dtype=np.float32), timestamp=6.0))
    assert [t.ts for t in sent[-1].transforms] == [6.0, 6.0]


def _fix(x, yaw_deg=0.0, frame_id="world", child_frame_id="premap"):
    return Transform(
        translation=Vector3(x, 0.0, 0.0),
        rotation=Quaternion.from_euler(Vector3(0.0, 0.0, np.radians(yaw_deg))),
        frame_id=frame_id,
        child_frame_id=child_frame_id,
    )


def test_the_premap_is_placed_once_and_later_fixes_move_world_to_map(module):
    m = module(map_frame="premap", live_frame="map")
    sent = []
    m.tf = SimpleNamespace(publish=sent.append)

    def edges():
        m.publish_tf()
        return {(t.frame_id, t.child_frame_id): t for t in sent[-1].transforms}

    assert list(edges()) == [("world", "map")]
    m.submit(_fix(2.0, 90.0))
    placed = edges()
    np.testing.assert_allclose(placed[("world", "map")].to_matrix(), np.eye(4), atol=1e-9)
    np.testing.assert_allclose(placed[("world", "premap")].to_matrix(), _fix(2.0, 90.0).to_matrix())
    # A refinement (map -> premap, world -> map still identity) moves world -> map only
    m.submit(_fix(2.1, 91.0))
    refined = edges()
    np.testing.assert_allclose(
        refined[("world", "premap")].to_matrix(), _fix(2.0, 90.0).to_matrix()
    )
    chain = refined[("world", "map")] + _fix(2.1, 91.0, "map")
    np.testing.assert_allclose(chain.to_matrix(), _fix(2.0, 90.0).to_matrix(), atol=1e-9)


def _estimate(x, sigma_m, ts, frame_id="map", sigma_deg=1.0):
    """The premap *x* along *frame_id*, as a relocalization source publishes it."""
    covariance = np.diag([sigma_m**2] * 3 + [math.radians(sigma_deg) ** 2] * 3)
    map_in_frame = _fix(x, frame_id=frame_id)
    map_in_frame.ts = ts
    return RelocalizationEstimate(
        pose_message(MapFix(map_in_frame, covariance)), wrong_place_chance=0.1
    )


def _without_a_bus(m, tf=lambda parent, child: None):
    """Capture what *m* publishes, and answer its tf lookups with *tf*."""
    fixes = []
    m.tf = SimpleNamespace(publish=lambda _: None)
    m.relocalization_fix = SimpleNamespace(publish=fixes.append)
    m._tf = SimpleNamespace(
        get=lambda parent, child, *_, **__: tf(parent, child), dispose=lambda: None
    )
    return fixes


def test_estimates_are_fused_into_the_fix_and_a_far_one_is_rejected(module):
    m = module(map_frame="premap", live_frame="map", fix_smoothing_s=2.0)
    published = _without_a_bus(m)

    # The first estimate is the fix, whole
    m._on_estimate(_estimate(2.0, sigma_m=0.5, ts=100.0))
    np.testing.assert_allclose(m._map_fix.translation.x, 2.0, atol=1e-9)
    # A far tighter one, a time constant later, is taken over the loose fix and eased in 1 - 1/e of the way
    m._on_estimate(_estimate(3.0, sigma_m=0.05, ts=102.0))
    eased = 3.0 - math.exp(-1.0)
    np.testing.assert_allclose(m._map_fix.translation.x, eased, atol=1e-3)
    # One far outside what the fix allows changes nothing
    m._on_estimate(_estimate(10.0, sigma_m=0.05, ts=103.0))
    np.testing.assert_allclose(m._map_fix.translation.x, eased, atol=1e-3)

    # The fused fix goes back after every estimate, the rejected one too: where fusion puts the map and how
    # sure it is as of the last estimate fused, not the eased pose on tf
    assert len(published) == 3
    live_to_map, covariance = read_pose(published[-1], "premap")
    assert (live_to_map.frame_id, live_to_map.ts) == ("map", 102.0)
    np.testing.assert_allclose(live_to_map.translation.x, 3.0, atol=0.02)
    np.testing.assert_allclose(math.sqrt(covariance[0, 0]), 0.05, atol=1e-3)


def test_an_estimates_roll_and_pitch_reach_the_fix(module):
    m = module(map_frame="premap", live_frame="map")
    _without_a_bus(m)
    tilted = np.eye(4)
    tilted[:3, :3] = Rotation.from_euler("xyz", [1.0, -2.0, 30.0], degrees=True).as_matrix()
    tilted[:3, 3] = [2.0, 0.0, 0.5]
    map_to_premap = Transform.from_matrix(tilted, frame_id="map", child_frame_id="premap", ts=100.0)
    m._on_estimate(
        RelocalizationEstimate(
            pose_message(MapFix(map_to_premap, np.eye(6) * 1e-4)), wrong_place_chance=0.1
        )
    )
    np.testing.assert_allclose(m._map_fix.to_matrix(), tilted, atol=1e-9)


def test_an_estimate_fusion_cannot_weigh_is_dropped_and_the_next_is_still_fused(module):
    m = module(map_frame="premap", live_frame="map")
    published = _without_a_bus(m)
    unweighable = RelocalizationEstimate(
        pose_message(MapFix(_fix(9.0, frame_id="map"), np.zeros((6, 6)))), wrong_place_chance=0.1
    )
    m._fuse_or_drop(unweighable)
    assert m.fix is None and published == []
    m._fuse_or_drop(_estimate(2.0, sigma_m=0.05, ts=100.0))
    np.testing.assert_allclose(m._map_fix.translation.x, 2.0, atol=1e-9)


def test_estimates_given_in_the_odometry_frame_do_not_walk_the_fix(module):
    """world_frame is the odometry frame here, as on a robot with no frame between odometry and the world."""
    m = module(world_frame="odom", map_frame="map/v1", fix_smoothing_s=0.0)
    published = _without_a_bus(m)
    m._on_estimate(_estimate(2.3, sigma_m=0.5, ts=100.0, frame_id="odom"))
    for i in range(10):
        m._on_estimate(_estimate(2.0, sigma_m=0.05, ts=101.0 + i, frame_id="odom"))
    for sent in published[1:]:
        np.testing.assert_allclose(read_pose(sent, "map/v1")[0].translation.x, 2.0, atol=1e-3)
    np.testing.assert_allclose(m.fix.translation.x, 2.0, atol=1e-3)


def test_estimates_that_arrive_together_are_all_fused_in_order(module):
    m = module()
    _without_a_bus(m)
    arriving = Subject()
    m.relocalization_estimate = SimpleNamespace(pure_observable=lambda: arriving)
    fused, release, all_fused = [], threading.Event(), threading.Event()
    add = m.fusion.add

    def slow(estimate, robot_xy):
        fused.append(estimate.stamp)
        release.wait(5.0)
        if len(fused) == 3:
            all_fused.set()
        return add(estimate, robot_xy)

    m.fusion.add = slow
    m._start_fusing()
    for ts in (100.0, 100.5, 100.6):
        arriving.on_next(_estimate(2.0, sigma_m=0.5, ts=ts, frame_id="world"))
    release.set()
    assert all_fused.wait(5.0)
    assert fused == [100.0, 100.5, 100.6]


def test_an_estimate_in_the_robot_frame_is_placed_by_tf_at_its_stamp(module):
    robot = Transform(
        translation=Vector3(4.0, 0.0, 0.0), frame_id="world", child_frame_id="base_link"
    )
    known = {}
    m = module()
    _without_a_bus(m, tf=lambda parent, child: known.get((parent, child)))

    # The map 4 m behind the robot, sure to 1 cm there and 1 deg in yaw
    from_robot = _estimate(-4.0, sigma_m=0.01, ts=50.0, frame_id="base_link")
    m._on_estimate(from_robot)
    assert m.fix is None
    known["world", "base_link"] = robot
    m._on_estimate(from_robot)
    np.testing.assert_allclose(m.fix.translation.to_numpy(), 0.0, atol=1e-9)
    # At the world origin that yaw is 4 m away, so the fix is looser sideways
    sideways = math.sqrt(m.fusion.fix.covariance[1, 1])
    np.testing.assert_allclose(sideways, math.hypot(0.01, 4.0 * math.radians(1.0)))


def test_the_map_source_is_resent_when_asked(module, tmp_path, monkeypatch):
    path = tmp_path / "somewhere.db"
    with SqliteStore(path=str(path)) as store:
        store.stream("map_v1_cloud", PointCloud2).append(
            PointCloud2.from_numpy(np.zeros((5, 3), dtype=np.float32), timestamp=0.0), ts=0.0
        )
    m = module(live_frame="map")
    sent = []
    m.map_source = SimpleNamespace(publish=sent.append)
    asyncio.run(m.handle_map_source_request(String("")))
    # Asked before the map file is read: no answer yet, so the askers keep asking
    assert sent == []
    # A map file named relative to the working directory goes out as a path any process can open
    monkeypatch.chdir(tmp_path)
    m._resolve_map(path.name)
    asyncio.run(m.handle_map_source_request(String("")))
    assert [source.data for source in sent] == [str(path.resolve())]


def test_the_map_source_is_asked_for_until_it_arrives(monkeypatch):
    scheduler = TestScheduler()
    timer = rx.timer
    monkeypatch.setattr(
        utils.rx, "timer", lambda due, period: timer(due, period, scheduler=scheduler)
    )
    asked, arrived = [], []
    asking = ask_for_map_source(SimpleNamespace(publish=asked.append), lambda: bool(arrived))
    scheduler.advance_by(2.5 * utils.MAP_SOURCE_ASK_S)
    assert len(asked) == 3
    arrived.append(True)
    scheduler.advance_by(5 * utils.MAP_SOURCE_ASK_S)
    asking.dispose()
    assert len(asked) == 3


def test_a_premap_frame_that_is_also_the_odometry_frame_is_refused(module, tmp_path, mocker):
    # No streams are bound outside a blueprint
    mocker.patch.object(Module, "start")
    path = tmp_path / "premap.db"
    with SqliteStore(path=str(path)) as store:
        store.stream("map_v1_cloud", PointCloud2).append(
            PointCloud2.from_numpy(np.zeros((3, 3), dtype=np.float32), timestamp=0.0), ts=0.0
        )
    m = module(map_file=str(path), map_frame="map", live_frame="map")
    with pytest.raises(ValueError, match="also live_frame"):
        m.start()
