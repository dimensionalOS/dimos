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
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest
from reactivex import Subject
from reactivex.scheduler import ImmediateScheduler

from dimos.mapping.relocalization.cloud_relocalizer import MID360, RelocAttempt
from dimos.mapping.relocalization.fusion import MapFix, pose_message, read_pose
from dimos.mapping.relocalization.modules import lidar_relocalization
from dimos.mapping.relocalization.modules.lidar_relocalization import LidarRelocalization
from dimos.mapping.relocalization.utils import LiveMap, window
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.String import String
from dimos.utils import reactive


@pytest.fixture
def module():
    """Build a real module (and dispose it)."""
    built = []

    def build(live_frame="world", **config):
        m = LidarRelocalization(live_frame=live_frame, **config)
        built.append(m)
        return m

    yield build
    for m in built:
        m.dispose()


def answer_tf(m, edges):
    """Answer *m*'s tf lookups from *edges*, (parent, child) to transform, and a frame to itself."""

    def get(parent, child, *_):
        if parent == child:
            return Transform(frame_id=parent, child_frame_id=child)
        return edges.get((parent, child))

    m._tf = SimpleNamespace(get=get, dispose=lambda: None)


def estimates(m):
    """Collect the estimates a module publishes."""
    got = []
    m.relocalization_estimate = SimpleNamespace(publish=got.append)
    m.relocalization_strength = SimpleNamespace(publish=lambda _: None)
    return got


def _fix(x, frame_id="world", child_frame_id="premap"):
    return Transform(
        translation=Vector3(x, 0.0, 0.0), frame_id=frame_id, child_frame_id=child_frame_id
    )


def test_relocalize_once_stops_after_the_first_fix(module, monkeypatch, tmp_path):
    """With it on, nothing is attempted after a fix, and with it off the fix is refined from."""
    attempts, strengths = [], []

    class FakeRelocalizer:
        def __init__(self, *_):
            pass

        def attempt(self, cloud, cloud_frame, map_frame, initial=None):
            initial_fix = None if initial is None else initial.transform
            attempts.append(initial_fix)
            return RelocAttempt(None, SimpleNamespace(fitness=0.5))

    monkeypatch.setattr(lidar_relocalization, "CloudRelocalizer", FakeRelocalizer)
    path = tmp_path / "somewhere.db"
    with SqliteStore(path=str(path)) as store:
        store.stream("map_v1_cloud", PointCloud2).append(
            PointCloud2.from_numpy(np.zeros((5, 3), dtype=np.float32), timestamp=0.0), ts=0.0
        )
    tf = Transform.from_matrix(np.eye(4), frame_id="world", child_frame_id="map")
    cloud = PointCloud2.from_numpy(np.zeros((1, 3), dtype=np.float32))
    for once in (True, False):
        m = module(live_cloud="lidar", relocalize_once=once)
        m.relocalization_strength = SimpleNamespace(publish=strengths.append)
        answer_tf(m, {})
        # Synchronous, so the attempts land before the assert and no worker thread is left behind
        clouds = Subject()
        m._clouds = lambda clouds=clouds: clouds
        asyncio.run(m.handle_map_source(String(str(path))))
        asyncio.run(m.handle_relocalization_fix(pose_message(MapFix(tf, np.eye(6)))))
        clouds.on_next(cloud)
    assert attempts == [tf]
    # Refused or not, every attempt's fitness goes out
    assert [s.data for s in strengths] == [0.5]


def test_with_no_map_in_use_nothing_is_matched_and_the_asking_stops(module):
    m = module()
    asyncio.run(m.handle_map_source(String("")))
    assert m._has_map_source and m._relocalizer is None


@pytest.mark.parametrize(
    ("once", "fix_wait_s", "matched"),
    [(True, 5.0, 1), (False, 5.0, 1), (True, 0.0, 2)],
    ids=["once", "continuous", "the fix never comes"],
)
def test_after_an_accepted_estimate_matching_waits_for_the_fused_fix_but_not_forever(
    module, once, fix_wait_s, matched
):
    m = module(
        live_cloud="lidar", relocalize_once=once, match_interval_s=0.0, fix_wait_s=fix_wait_s
    )
    published = estimates(m)
    m.relocalization_strength = SimpleNamespace(publish=lambda _: None)
    attempts = []

    class FakeRelocalizer:
        def attempt(self, cloud, cloud_frame, map_frame, initial=None):
            initial_fix = None if initial is None else initial.transform
            attempts.append(initial_fix)
            return RelocAttempt(MapFix(_fix(2.0), np.eye(6)), SimpleNamespace(fitness=0.9))

    m._relocalizer, m._map_frame = FakeRelocalizer(), "premap"
    clouds = Subject()
    m._clouds = lambda: clouds
    m._start_matching()
    cloud = PointCloud2.from_numpy(np.zeros((1, 3), dtype=np.float32))
    clouds.on_next(cloud)
    clouds.on_next(cloud)
    # Each match searches the whole premap, having no fix to start from
    assert attempts == [None] * matched
    assert len(published) == matched


@pytest.fixture
def immediate_handoff(monkeypatch):
    """Inputs reach a busy worker's pending slot on the sending thread, so a test knows when one is waiting."""
    monkeypatch.setattr(reactive, "get_scheduler", ImmediateScheduler)


def wait_for(condition, timeout=5.0):
    deadline = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < deadline, "timed out"
        time.sleep(0.001)


def test_the_match_runs_on_the_latest_window_of_scans_once_the_last_match_ends(immediate_handoff):
    """A match sees the last `max_frames` scans, and of the windows that land while it runs only the latest is kept."""
    cfg = MID360.model_copy(update={"min_frames": 2, "max_frames": 3})
    scans = Subject()
    matched, busy, release = [], threading.Event(), threading.Event()

    def match(cloud):
        busy.set()
        release.wait()
        matched.append(cloud)

    disposable = window(scans, cfg).subscribe(match)

    def scan(i):
        scans.on_next(PointCloud2.from_numpy(np.full((4, 3), i, dtype=np.float32), timestamp=0.0))

    scan(0)  # below min_frames
    scan(1)
    busy.wait(5.0)
    for i in range(2, 5):
        scan(i)
    release.set()
    wait_for(lambda: len(matched) == 2)
    disposable.dispose()
    # The second match holds the last three scans, and the windows at 2 and 3 never ran.
    assert [sorted(set(c.points_f32()[:, 0])) for c in matched] == [[0.0, 1.0], [2.0, 3.0, 4.0]]


PREMAP = 1


def local_map(points, flags=None):
    points = np.asarray(points, dtype=np.float32)
    flags = (
        np.zeros(len(points), dtype=np.uint32)
        if flags is None
        else np.asarray(flags, dtype=np.uint32)
    )
    return PointCloud2.from_numpy(points, frame_id="world", flags=flags)


def held(live):
    return sorted(map(tuple, live.cloud("world", None, 0).points_f32().round(2).tolist()))


def test_continuous_matching_starts_on_the_latest_live_map_as_the_last_attempt_ends(
    module, immediate_handoff
):
    seen, busy, release = [], threading.Event(), threading.Event()

    class FakeRelocalizer:
        def attempt(self, cloud, cloud_frame, map_frame, initial=None):
            seen.append(len(cloud.points))
            busy.set()
            release.wait()
            return RelocAttempt(None, SimpleNamespace(fitness=0.1))

    m = module(
        live_cloud="local_map", relocalize_once=False, min_local_points=0, match_interval_s=0.0
    )
    m.relocalization_strength = SimpleNamespace(publish=lambda _: None)
    answer_tf(m, {})
    local_maps = Subject()
    m.local_map = SimpleNamespace(observable=lambda: local_maps)
    m.lidar = SimpleNamespace(observable=Subject)
    m._relocalizer, m._map_frame = FakeRelocalizer(), "premap"
    m._start_matching()

    # Each local map holds the ones before it, as the ray tracer's window does
    def send(n):
        local_maps.on_next(local_map([[i, 0, 0] for i in range(1, n + 1)]))

    # Subscribed after the worker, so a change seen here has reached the worker first
    sizes_told = []
    m._live_changed.subscribe(lambda _: sizes_told.append(len(m.live)))
    try:
        send(1)
        busy.wait(5.0)
        for n in (2, 3, 4):
            send(n)
        wait_for(lambda: sizes_told and sizes_told[-1] == 4)
    finally:
        release.set()
    wait_for(lambda: len(seen) == 2)
    # One attempt on the first map, then one on the latest, none for those between
    assert seen == [1, 4]


def test_continuous_lidar_matches_the_latest_window_of_placed_scans(module, immediate_handoff):
    seen, busy, release = [], threading.Event(), threading.Event()

    class FakeRelocalizer:
        def attempt(self, cloud, cloud_frame, map_frame, initial=None):
            seen.append(sorted(np.asarray(cloud.points)[:, 0].round(2).tolist()))
            busy.set()
            release.wait()
            return RelocAttempt(None, SimpleNamespace(fitness=0.1))

    m = module(
        live_frame="map",
        relocalize_once=False,
        live_cloud="lidar",
        match_interval_s=0.0,
        relocalize=MID360.model_copy(update={"min_frames": 2, "max_frames": 2}),
    )
    m.relocalization_strength = SimpleNamespace(publish=lambda _: None)
    odom = Transform(translation=Vector3(1.0, 0.0, 0.0), frame_id="map", child_frame_id="base_link")
    answer_tf(m, {("map", "base_link"): odom})
    scans = Subject()
    m.lidar = SimpleNamespace(observable=lambda: scans)
    m.local_map = SimpleNamespace(observable=Subject)
    m._relocalizer, m._map_frame = FakeRelocalizer(), "premap"
    m._start_matching()

    def send(x):
        points = np.asarray([[x, 0, 0]], dtype=np.float32)
        scans.on_next(PointCloud2.from_numpy(points, frame_id="base_link", timestamp=float(x)))

    send(1)
    send(2)
    busy.wait(5.0)
    for x in (3, 4, 5):
        send(x)
    release.set()
    wait_for(lambda: len(seen) == 2)
    # Scans placed 1 m along by odometry, and the second match takes only the latest window
    assert seen == [[2.0, 3.0], [5.0, 6.0]]


def test_sparse_clouds_are_logged_once_per_change_and_warn_once_past_the_grace(module, mocker):
    m = module(live_cloud="local_map", min_local_points=3, sparse_cloud_grace_s=10.0)
    logger = mocker.patch.object(lidar_relocalization, "logger")
    clock = mocker.patch.object(lidar_relocalization, "time").monotonic
    sparse = PointCloud2.from_numpy(np.zeros((2, 3), dtype=np.float32))
    ready = PointCloud2.from_numpy(np.zeros((3, 3), dtype=np.float32))

    for now, cloud in [
        (100.0, ready),
        (101.0, sparse),
        (105.0, sparse),
        (111.0, sparse),
        (120.0, sparse),
        (121.0, ready),
        (122.0, ready),
        (123.0, sparse),
        (130.0, sparse),
    ]:
        clock.return_value = now
        m._log_point_count_change(cloud)

    sparse_fields = {"n_pts": 2, "min_local_points": 3}
    skipped = mocker.call.info(
        "relocalize skipped until there are enough local points", **sparse_fields
    )
    still = mocker.call.warning(
        "relocalize still skipped after 10s: not enough local points", **sparse_fields
    )
    resumed = mocker.call.info(
        "relocalize resumed: enough local points", n_pts=3, min_local_points=3
    )
    # A new sparse spell gets its own grace: 130 is only 7 s into it
    assert logger.method_calls == [skipped, still, resumed, skipped]


def test_live_map_keeps_only_live_voxels():
    live = LiveMap(0.1)
    live.fold(local_map([[1, 0, 0], [2, 0, 0], [3, 0, 0]], [0, PREMAP, 0]))
    assert held(live) == [(1, 0, 0), (3, 0, 0)]


def test_a_local_map_without_the_premap_bit_is_an_error():
    cloud = PointCloud2.from_numpy(np.asarray([[1, 0, 0]], dtype=np.float32), frame_id="world")
    with pytest.raises(ValueError, match="premap"):
        LiveMap(0.1).fold(cloud)


def test_one_point_per_voxel():
    live = LiveMap(1.0)
    live.fold(local_map([[1.2, 0.2, 0.2], [1.4, 0.4, 0.4]]))
    assert len(live) == 1


def test_the_match_cloud_keeps_near_the_robot():
    live = LiveMap(0.1)
    live.fold(local_map([[1, 0, 0], [50, 0, 0]]))
    near = live.cloud("world", (0.0, 0.0), 10.0).points_f32().tolist()
    assert near == [[1, 0, 0]]


def test_local_map_is_kept_in_map(module):
    """The ray tracer maps in world, and its voxels are kept in map, the odometry frame no fix moves."""
    m = module(live_frame="map", relocalize_once=False)
    answer_tf(m, {("map", "world"): _fix(0.5, "map", "world")})
    m._on_local_map(local_map([[1, 0, 0]]))
    assert held(m.live) == [(1.5, 0, 0)]


def test_a_cloud_in_the_map_frame_is_refined_into_an_estimate_in_that_frame(module):
    """The kept live map is in map, so ICP starts from the fix as seen from map and the estimate is map -> premap."""
    m = module(live_frame="map", relocalize_once=False)
    published = estimates(m)
    answer_tf(m, {("map", "world"): _fix(0.5, "map", "world")})
    asyncio.run(m.handle_relocalization_fix(pose_message(MapFix(_fix(2.0), np.eye(6)))))
    seen = []
    covariance = np.diag([0.1, 0.2, 0.3, 0.4, 0.5, 0.6])

    class FakeRelocalizer:
        def attempt(self, cloud, cloud_frame, map_frame, initial=None):
            initial_fix = None if initial is None else initial.transform
            seen.append((cloud_frame, initial_fix))
            found = Transform(
                translation=Vector3(2.4, 0.0, 0.0), frame_id=cloud_frame, child_frame_id=map_frame
            )
            return RelocAttempt(MapFix(found, covariance), SimpleNamespace(fitness=0.9))

    m._relocalizer, m._map_frame = FakeRelocalizer(), "premap"
    points = np.zeros((3, 3), dtype=np.float32)
    m._relocalize(PointCloud2.from_numpy(points, frame_id="map", timestamp=7.0))
    ((cloud_frame, initial_fix),) = seen
    # ICP starts from the world -> premap fix (2.0) moved into map (0.5 from world)
    assert cloud_frame == "map"
    np.testing.assert_allclose(initial_fix.translation.x, 2.5)
    (estimate,) = published
    map_to_premap, published_covariance = read_pose(estimate.pose, "premap")
    assert (map_to_premap.frame_id, map_to_premap.ts) == ("map", 7.0)
    np.testing.assert_allclose(map_to_premap.translation.x, 2.4)
    np.testing.assert_allclose(published_covariance, covariance)


def test_refused_refinements_fall_back_to_a_global_search(module):
    """An error ICP cannot reach (a bad first fix, a jump) is found again by searching the whole premap."""
    m = module(live_frame="map", relocalize_once=False, global_after_refusals=2)
    published = estimates(m)
    answer_tf(m, {})
    asyncio.run(m.handle_relocalization_fix(pose_message(MapFix(_fix(2.0, "map"), np.eye(6)))))
    seen = []
    right = _fix(5.0, "map")

    class FakeRelocalizer:
        def attempt(self, cloud, cloud_frame, map_frame, initial=None):
            initial_fix = None if initial is None else initial.transform
            seen.append(initial_fix is None)
            found = MapFix(right, np.eye(6)) if initial_fix is None else None
            return RelocAttempt(found, SimpleNamespace(fitness=0.1))

    m._relocalizer, m._map_frame = FakeRelocalizer(), "premap"
    cloud = PointCloud2.from_numpy(np.zeros((3, 3), dtype=np.float32), frame_id="map")
    for _ in range(5):
        m._relocalize(cloud)
    # Two refused refinements, then a global search that is accepted. The fix has not taken it, so the
    # next refinement is refused and the search runs again
    assert seen == [False, False, True, False, True]
    assert [read_pose(estimate.pose, "premap")[0].translation.x for estimate in published] == [
        5.0,
        5.0,
    ]


def robot_moving_along_map(m, stamp):
    """Answer *m*'s map -> base_link lookups: 1 m along at *stamp*, 9 m along at any other time."""

    def get(parent, child, ts=None, *_):
        if (parent, child) != ("map", "base_link"):
            return None
        return _fix(1.0 if ts == stamp else 9.0, "map", "base_link")

    m._tf = SimpleNamespace(get=get, dispose=lambda: None)


def test_scans_are_placed_in_the_live_frame_by_tf_at_their_stamp(module):
    """A body scan is placed by map -> base_link at its stamp, wherever the robot is by now."""
    m = module(live_frame="map", relocalize_once=False, live_cloud="lidar")
    robot_moving_along_map(m, stamp=5.0)
    scan = PointCloud2.from_numpy(
        np.asarray([[2, 0, 0]], dtype=np.float32), frame_id="base_link", timestamp=5.0
    )
    placed = m._place_scan(scan)
    assert placed.frame_id == "map"
    assert placed.points_f32().tolist() == [[3, 0, 0]]


def test_clouds_without_a_transform_are_skipped(module):
    m = module(live_frame="map", relocalize_once=False, live_cloud="lidar")
    m._tf = SimpleNamespace(get=lambda *_: None, dispose=lambda: None)
    scan = PointCloud2.from_numpy(np.zeros((1, 3), dtype=np.float32), frame_id="base_link")
    assert m._place_scan(scan) is None
    attempts = []
    m._relocalizer = SimpleNamespace(attempt=lambda *args: attempts.append(args))
    m._map_frame = "premap"
    m._fix = pose_message(MapFix(Transform(frame_id="map", child_frame_id="premap"), np.eye(6)))
    m._relocalize(PointCloud2.from_numpy(np.zeros((3, 3), dtype=np.float32), frame_id="nowhere"))
    assert attempts == []
    assert m._refusals == 0


def test_folded_scans_are_placed_in_the_live_frame_by_tf_at_their_stamp(module):
    """lidar_live_map: a body scan folds into the live map placed by map -> base_link at its stamp."""
    m = module(live_frame="map", relocalize_once=False, live_cloud="lidar", lidar_live_map=True)
    robot_moving_along_map(m, stamp=5.0)
    scan = PointCloud2.from_numpy(
        np.asarray([[2, 0, 0]], dtype=np.float32), frame_id="base_link", timestamp=5.0
    )
    m._on_scan(scan)
    m._keep_scans()
    assert held(m.live) == [(3, 0, 0)]
    assert m._center == (1.0, 0.0)
    # A later scan that has not joined the live map yet moves neither its stamp nor its middle
    m._on_scan(
        PointCloud2.from_numpy(
            np.asarray([[2, 0, 0]], dtype=np.float32), frame_id="base_link", timestamp=6.0
        )
    )
    assert (m._live_cloud().ts, m._center) == (5.0, (1.0, 0.0))


def _scan_from(frame: str) -> PointCloud2:
    return PointCloud2.from_numpy(
        np.asarray([[2, 0, 0]], dtype=np.float32), frame_id=frame, timestamp=1.0
    )


@pytest.mark.parametrize(
    ("attempt_after_frames", "frames", "attempts"),
    [
        # every scan starts an attempt by default
        ([], ["front", "rear", "front"], 3),
        # one attempt per sweep of both lidars, whichever lands first, and a lidar seen twice still waits for the other
        (["front", "rear"], ["front", "rear", "rear", "front", "front"], 2),
    ],
)
def test_an_attempt_waits_for_a_scan_from_every_configured_frame(
    module, attempt_after_frames, frames, attempts
):
    m = module(
        live_frame="map",
        relocalize_once=False,
        live_cloud="lidar",
        lidar_live_map=True,
        attempt_after_frames=attempt_after_frames,
    )
    m._tf = SimpleNamespace(
        get=lambda *_: Transform(frame_id="map", child_frame_id="x"), dispose=lambda: None
    )
    changes = []
    m._live_changed.subscribe(changes.append)
    for frame in frames:
        m._on_scan(_scan_from(frame))
        m._keep_scans()
    assert len(changes) == attempts
    # every scan still joins the live map
    assert len(held(m.live)) == 1


def test_an_attempt_comes_on_every_nth_complete_sweep(module):
    m = module(
        live_frame="map",
        relocalize_once=False,
        live_cloud="lidar",
        lidar_live_map=True,
        attempt_after_frames=["front", "rear"],
        attempt_every_sweeps=3,
    )
    m._tf = SimpleNamespace(
        get=lambda *_: Transform(frame_id="map", child_frame_id="x"), dispose=lambda: None
    )
    changes = []
    m._live_changed.subscribe(changes.append)
    for _ in range(7):
        for frame in ("front", "rear"):
            m._on_scan(_scan_from(frame))
            m._keep_scans()
    # sweeps 3 and 6 of 7
    assert len(changes) == 2


def test_a_silent_lidar_does_not_stop_the_attempts(module):
    m = module(
        live_frame="map",
        relocalize_once=False,
        live_cloud="lidar",
        lidar_live_map=True,
        attempt_after_frames=["front", "rear"],
        silent_frame_after_s=3.0,
    )
    m._tf = SimpleNamespace(
        get=lambda *_: Transform(frame_id="map", child_frame_id="x"), dispose=lambda: None
    )
    changes = []
    m._live_changed.subscribe(changes.append)
    # the rear lidar is just as quiet as one that never lased: front alone does not attempt before the grace ends
    m._on_scan(_scan_from("front"))
    m._keep_scans()
    assert changes == []
    # past the grace, the front lidar alone paces the attempts, one per sweep
    m._started_s -= 10.0
    m._frame_seen_s["front"] = time.monotonic()
    for _ in range(3):
        m._on_scan(_scan_from("front"))
        m._keep_scans()
    assert len(changes) == 3
