# Copyright 2025-2026 Dimensional Inc.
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

from threading import Event

import numpy as np
import pytest

from dimos.core.clock import Clock
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.nav_msgs.OccupancyGrid import OccupancyGrid
from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.navigation.go2.replanning_a_star import position_tracker
from dimos.navigation.go2.replanning_a_star.global_planner import GlobalPlanner

ORIGIN_NS = 1_750_000_000_000_000_000
TIMEOUT = 3.0


def tick(ms):
    return SampleHeader(clock_id="test", source_id="fixture", time_ns=ms * 1_000_000, sequence=ms)


@pytest.mark.parametrize("rate", [1.0, 0.5, 0.35])
@pytest.mark.parametrize("speed", [0.4, 0.0], ids=["moving", "stationary"])
def test_go2_stuck_classification(rate, speed, mocker):
    # Both planners receive identical, correctly sim-stamped poses. Only the time
    # source used for elapsed-time decisions differs. Model the default host clock.
    wall = mocker.patch.object(position_tracker, "time")
    clock = Clock(True)
    clock.advance(tick(0))
    options = dict(robot_width=0.3, robot_rotation_diameter=0.6, simulation=True)
    normal = GlobalPlanner(**options)
    scoped = GlobalPlanner(clock=clock, **options)
    try:
        for i in range(501):
            ms = i * 20
            clock.advance(tick(ms))
            wall.time.return_value = ORIGIN_NS / 1e9 + ms / (1000 * rate)
            pose = PoseStamped(ts=ms / 1000, position=[speed * ms / 1000, 0, 0])
            normal.handle_odom(pose)
            scoped.handle_odom(pose)
        assert normal._position_tracker.is_stuck() == (speed == 0 or rate < 1)
        assert scoped._position_tracker.is_stuck() == (speed == 0)
    finally:
        normal.stop()
        scoped.stop()


def test_go2_watchdog_independent_of_odometry():
    clock = Clock(True)
    clock.advance(tick(0))
    planner = GlobalPlanner(
        robot_width=0.3, robot_rotation_diameter=0.6, simulation=True, clock=clock
    )
    planner.handle_odom(PoseStamped(ts=0.0, position=[1.0, 1.0, 0.0]))
    try:
        clock.advance(tick(20))
        assert not planner._local_planner._odometry_lost()
        clock.advance(tick(1020))
        assert planner._local_planner._odometry_lost()
    finally:
        planner.stop()


@pytest.mark.parametrize("lose_odom", [True, False], ids=["odom-loss", "stop-during-pause"])
def test_running_planner_stops_if_odom_is_lost_or_shutdown_requested(lose_odom):
    clock = Clock(True)
    clock.advance(tick(0))
    planner = GlobalPlanner(
        robot_width=0.3, robot_rotation_diameter=0.6, simulation=True, clock=clock
    )
    planner.handle_global_costmap(
        OccupancyGrid(
            grid=np.zeros((50, 50), dtype=np.int8), resolution=0.1, origin=Pose(), frame_id="world"
        )
    )
    drove, stopped, failed = Event(), Event(), Event()

    def record(twist):
        if not twist.is_zero():
            drove.set()
        elif drove.is_set():
            stopped.set()

    with (
        planner.cmd_vel.subscribe(record),
        planner.goal_reached.subscribe(lambda msg: failed.set() if not msg.data else None),
    ):
        planner.start()
        try:
            planner.handle_odom(PoseStamped(ts=0.0, position=[1.0, 1.0, 0.3]))
            planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
            assert drove.wait(timeout=TIMEOUT)
            clock.advance(tick(20))
            assert not stopped.is_set()
            if lose_odom:
                clock.advance(tick(1020))
                assert stopped.wait(timeout=TIMEOUT)
                assert failed.wait(timeout=TIMEOUT)
                assert (
                    planner.get_goal_cancel_reason() == "GlobalPlanner: odometry stopped arriving"
                )
        finally:
            planner.stop()
        assert stopped.is_set()


def test_new_episode_accepts_its_first_pose_at_zero():
    clock = Clock(True)
    planner = GlobalPlanner(
        robot_width=0.3, robot_rotation_diameter=0.6, simulation=True, clock=clock
    )
    clock.on_reset(planner.reset_episode)
    try:
        clock.advance(tick(20_000))
        planner.handle_odom(PoseStamped(ts=20, position=[2, 0, 0]))
        first = tick(0)
        first.epoch = 1
        clock.advance(first)
        assert planner._current_odom is None
        assert planner._local_planner._odom_received is None
        new = PoseStamped(ts=0, position=[10, 0, 0])
        planner.handle_odom(new)
        assert planner._current_odom is new
        assert planner._local_planner._current_odom is new
    finally:
        planner.stop()
