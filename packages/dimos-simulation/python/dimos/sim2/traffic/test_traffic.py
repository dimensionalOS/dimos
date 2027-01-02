# Copyright 2026-2027 Dimensional Inc.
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

import math
from pathlib import Path

import numpy as np
import pytest

from dimos.sim2.traffic.agents import (
    Agent,
    Path as TrafficPath,
    Traffic,
    _avoid_velocity,
    _inside_many,
)
from dimos.sim2.traffic.map import (
    Attractor,
    Crosswalk,
    Flow,
    Junction,
    Lane,
    ParkingSpot,
    TrafficMap,
    WalkArea,
    Walkway,
)
from dimos.sim2.traffic.tuning import TrafficTuning

# A mid-range driver's car-following (v0, T, s0, a, b), for cars a test places itself.
IDM = (11.0, 1.5, 2.0, 1.5, 2.5)


def _line(a: tuple[float, float], b: tuple[float, float], n: int = 41) -> np.ndarray:
    t = np.linspace(0, 1, n)[:, None]
    return np.c_[(1 - t) * np.array(a) + t * np.array(b), np.zeros(n)]


def _street(free_spot: bool = True, people: float = 6.0, park_share: float = 0.0) -> TrafficMap:
    """A 100 m straight street: a 4 m sidewalk (walkway along y=6), a lane each way (y=-2, y=-5.5), a free kerb spot."""
    east = _line((0, -2), (100, -2))
    west = _line((100, -5.5), (0, -5.5))
    lanes = [
        Lane("east", east, np.full(41, 3.4), 8.0, 0.4, ["west_turn"], "west"),
        Lane("west_turn", _line((100, -2), (100, -5.5), 5), np.full(5, 3.4), 3.0, 0.0, ["west"]),
        Lane("west", west, np.full(41, 3.4), 8.0, 0.4, ["east_turn"], "east"),
        Lane("east_turn", _line((0, -5.5), (0, -2), 5), np.full(5, 3.4), 3.0, 0.0, ["east"]),
    ]
    walk = Walkway("walk", _line((0, 6), (100, 6)), np.full(41, 4.0), 1.2)
    spots = (
        [ParkingSpot("free", np.array([60.0, 1.2, 0.0]), 0.0, (6.0, 2.4), "parallel", "east")]
        if free_spot
        else []
    )
    cross = [
        Crosswalk(
            "cw", np.array([[48, 4, 0], [52, 4, 0], [52, -8, 0], [48, -8, 0.0]]), ["east", "west"]
        )
    ]
    area = [
        WalkArea(
            "sidewalk_000",
            np.array([[0, 4, 0], [100, 4, 0], [100, 8, 0], [0, 8, 0.0]]),
            "sidewalk",
            {"pedestrian": 1.0, "vehicle": math.inf},
        )
    ]
    bench = [Attractor("bench", np.array([30.0, 7.5, 0.0]), -math.pi / 2, "sit", (5.0, 10.0), 8.0)]
    flow = Flow(
        people_per_100m=people,
        cars_per_km=30.0,
        park_share=park_share,
        stop_every=(5.0, 15.0),
        stop_for=(2.0, 4.0),
    )
    return TrafficMap(lanes, [walk], area, cross, spots, bench, np.array([[20.0, 6.0, 0.3]]), flow)


def test_map_round_trips_through_usd(tmp_path: Path) -> None:
    tmap = _street()
    tmap.write_usd(tmp_path / "traffic.usda")
    back = TrafficMap.from_usd(tmp_path / "traffic.usda")
    assert [lane.name for lane in back.lanes] == [lane.name for lane in tmap.lanes]
    assert back.lane("east").next == ["west_turn"] and back.lane("east").opposite == "west"
    assert np.allclose(back.walkways[0].centerline, tmap.walkways[0].centerline)
    assert back.spots[0].lane == "east" and back.spots[0].occupant is None
    assert math.isclose(back.spots[0].heading, 0.0, abs_tol=1e-6)
    assert back.crosswalks[0].lanes == ["east", "west"]
    assert back.areas[0].cost["vehicle"] == math.inf
    assert back.attractors[0].action == "sit"
    assert back.obstacles.shape == (1, 3)
    assert back.flow.park_share == tmap.flow.park_share


def test_people_stay_on_the_sidewalk_apart_and_spread_across_it() -> None:
    traffic = Traffic(_street(people=8.0), seed=1, cars=0)
    offsets, closest = [], math.inf
    for _ in range(600):
        traffic.step(0.1)
        xy = np.array([a.xy for a in traffic.agents])
        assert np.all((xy[:, 1] > 4.0) & (xy[:, 1] < 8.0)), "a person left the sidewalk"
        d = np.linalg.norm(xy[:, None] - xy[None], axis=2) + np.eye(len(xy)) * 1e9
        closest = min(closest, float(d.min()))
        offsets += list(xy[:, 1] - 6.0)
    assert closest >= 0.6 - 1e-6
    # soft rails: people use the band, not one line
    assert np.std(offsets) > 0.25
    # nobody walks through the obstacle at (20, 6)
    assert all(np.linalg.norm(a.xy - [20, 6]) > 0.3 for a in traffic.agents)


def test_behaviours_stop_group_and_jog() -> None:
    flow_map = _street(people=20.0)
    flow_map.flow.jog_share, flow_map.flow.group_share = 0.5, 0.4
    traffic = Traffic(flow_map, seed=3, cars=0)
    modes = set()
    for _ in range(400):
        traffic.step(0.1)
        modes |= {a.mode for a in traffic.agents}
    assert {"walk", "stop"} <= modes
    assert any(a.group >= 0 for a in traffic.agents)
    assert any(a.mode == "jog" for a in traffic.agents)
    # a follower stays near its leader
    for a in traffic.agents:
        if a.leader >= 0:
            assert np.linalg.norm(a.xy - traffic.agents[a.leader].xy) < 3.0


def test_cars_keep_their_gap_and_vary_their_line() -> None:
    traffic = Traffic(_street(free_spot=False, people=0.0), seed=2, people=0, cars=4)
    lateral = []
    for _ in range(600):
        traffic.step(0.1)
        cars = traffic.agents
        for i, a in enumerate(cars):
            for b in cars[i + 1 :]:
                if a.path == b.path:  # one behind the other: bumpers apart
                    assert np.linalg.norm(a.xy - b.xy) > 4.6 + 0.5, "two cars met"
        # past 50 m: the street's ends turn round in 3.5 m, far tighter than a car can, so it comes out wide and settles
        lateral += [a.xy[1] + 2.0 for a in cars if a.path == "east" and 50 < a.xy[0] < 90]
    assert 0.05 < np.std(lateral) < 0.5


def test_a_car_parks_in_the_free_spot_and_leaves() -> None:
    tmap = _street(people=0.0, park_share=60.0)  # parks at the first chance
    tmap.flow.park_for = (5.0, 5.0)
    traffic = Traffic(tmap, seed=0, people=0, cars=1)
    car = traffic.agents[0]
    car.path, car.s = "east", 5.0
    parked_at = None
    left = False
    for _ in range(1200):
        traffic.step(0.1)
        if car.mode == "parked" and parked_at is None:
            parked_at = car.xy.copy(), car.heading
        if parked_at is not None and car.mode == "drive":
            left = True
            break
    assert parked_at is not None, "the car never parked"
    xy, heading = parked_at
    assert np.linalg.norm(xy - [60.0, 1.2]) < 0.3
    assert abs(math.atan2(math.sin(heading), math.cos(heading))) < math.radians(5)
    assert left, "the car never pulled out"


def test_cars_wait_for_someone_on_the_crosswalk() -> None:
    tmap = _street(free_spot=False, people=0.0)
    traffic = Traffic(tmap, seed=0, people=0, cars=1)
    car = traffic.agents[0]
    car.path, car.s = "east", 20.0
    traffic.step(0.1)
    person = traffic.agents[0].__class__(
        "p",
        "pedestrian",
        np.array([50.0, -2.0]),
        0.0,
        0.0,
        0.3,
        path="walk",
        s=50.0,
        mode="stop",
        until=1e9,
    )
    traffic.agents.append(person)
    for _ in range(300):
        traffic.step(0.1)
        person.xy = np.array([50.0, -2.0])
    assert car.xy[0] < 50.0 - 2.3 - 0.5


def test_same_seed_same_run() -> None:
    def run() -> np.ndarray:
        traffic = Traffic(_street(), seed=7, cars=2)
        for _ in range(100):
            traffic.step(0.1)
        return traffic.states()

    assert np.array_equal(run(), run())


@pytest.mark.parametrize("seed", [0, 1])
def test_robots_are_kept_clear_of(seed: int) -> None:
    traffic = Traffic(_street(people=10.0), seed=seed, cars=0)
    robot = np.array([[40.0, 6.0, 0.0, 0.0, 0.6]])
    for _ in range(300):
        traffic.step(0.1, robot)
        for a in traffic.agents:
            assert np.linalg.norm(a.xy - robot[0, :2]) > 0.6 + 0.3 - 0.05


def test_a_scene_referencing_the_layer_keeps_its_parked_cars(tmp_path: Path) -> None:
    """A spot's occupant is a prim of the scene outside the traffic layer, and it survives the reference."""
    tmap = _street()
    tmap.spots.append(
        ParkingSpot(
            "taken",
            np.array([30.0, 1.2, 0.0]),
            0.0,
            (6.0, 2.4),
            "parallel",
            "east",
            "/street/things/car_7",
        )
    )
    (tmp_path / "traffic").mkdir()
    tmap.write_usd(tmp_path / "traffic" / "traffic.usda")
    (tmp_path / "scene.usda").write_text(
        '#usda 1.0\n(\n    defaultPrim = "street"\n)\n\ndef Xform "street"\n{\n'
        '    def Scope "traffic" (\n        prepend references = @traffic/traffic.usda@\n    )\n    {\n    }\n}\n'
    )
    back = TrafficMap.from_usd(tmp_path / "scene.usda")
    assert {s.name: s.occupant for s in back.spots} == {
        "free": None,
        "taken": "/street/things/car_7",
    }
    assert back.lane("east").next == ["west_turn"]


def test_someone_touching_an_obstacle_walks_on() -> None:
    """A walker already overlapping an obstacle (a tree beside the walk) steps clear and walks on, rather than freezing: every move from contact used to time out at zero."""
    traffic = Traffic(_street(people=0.0), seed=0, people=0, cars=0)
    walker = Agent(
        "p",
        "pedestrian",
        np.array([19.8, 6.3]),
        0.0,
        0.0,
        0.3,
        path="walk",
        s=19.8,
        speed=1.3,
        next_stop=math.inf,
    )
    traffic.agents.append(walker)
    for _ in range(100):
        traffic.step(0.1)
    assert np.linalg.norm(walker.xy - [19.8, 6.3]) > 5.0


def test_walkers_go_round_planters_and_a_bench_too_close_together_to_pass_between() -> None:
    """The dimpi5 loop's courtyard walk: a planter, a bench and a planter staggered across a 7.4 m walkway, too close
    together to walk between (0.65 m gaps). A pair walking at them picks a side early and gets past, rather than
    settling in the pocket between them, which local avoidance alone never leaves."""
    walk = Walkway("walk", _line((0, 0), (60, 0)), np.full(41, 7.4), 1.5)
    obstacles = np.array(
        [
            [30.48, -0.87, 0.8],
            [31.64, 1.17, 0.9],
            [32.97, -0.94, 0.8],
            [28.08, -3.2, 0.25],
            [27.17, 1.33, 0.2],
        ]
    )
    traffic = Traffic(
        TrafficMap([], [walk], obstacles=obstacles, flow=Flow()), seed=0, people=0, cars=0
    )
    leader = Agent(
        "a",
        "pedestrian",
        np.array([24.0, 0.4]),
        0.0,
        0.0,
        0.3,
        path="walk",
        s=24.0,
        direction=1,
        offset=0.4,
        home_offset=0.4,
        speed=1.3,
        next_stop=math.inf,
        drift_until=math.inf,
    )
    follower = Agent(
        "b",
        "pedestrian",
        np.array([24.0, -0.4]),
        0.0,
        0.0,
        0.3,
        path="walk",
        s=24.0,
        direction=1,
        offset=-0.4,
        speed=1.3,
        group=0,
        slot=-0.75,
        leader=0,
        next_stop=math.inf,
    )
    traffic.agents += [leader, follower]
    for _ in range(200):
        traffic.step(0.1)
        for walker in (leader, follower):
            assert np.all(
                np.linalg.norm(obstacles[:, :2] - walker.xy, axis=1)
                > obstacles[:, 2] + walker.radius - 0.05
            )
    assert leader.xy[0] > 40.0 and follower.xy[0] > 38.0, (leader.xy, follower.xy)


def test_a_car_behind_a_parking_car_leaves_it_room_and_both_go_on() -> None:
    """A car following one that pulls up to back into a spot waits far enough back for it to reverse in (it used to
    stop in its way, and the two waited on each other for good), and someone standing on the sidewalk beside the spot
    does not stop it either; bumpers never get closer than the follower's minimum gap."""
    tmap = _street(people=0.0, park_share=60.0)
    tmap.flow.park_for = (1000.0, 1000.0)
    traffic = Traffic(tmap, seed=0, people=0, cars=2)
    parker, follower = traffic.agents
    parker.path, parker.s, follower.path, follower.s = "east", 30.0, "east", 18.0
    by_spot = Agent(
        "p",
        "pedestrian",
        np.array([60.0, 4.5]),
        0.0,
        0.0,
        0.3,
        path="walk",
        s=60.0,
        mode="stop",
        until=1e9,
    )
    traffic.agents.append(by_spot)
    closest = math.inf
    for _ in range(900):
        traffic.step(0.1)
        by_spot.xy = np.array([60.0, 4.5])
        if (
            parker.mode in ("drive", "approach")
            and follower.path == parker.path
            and follower.s < parker.s
        ):
            closest = min(closest, parker.s - follower.s - 4.6)
    assert parker.mode == "parked", parker.mode
    assert follower.s > 70.0 or follower.path != "east", (follower.path, follower.s)
    assert closest > 1.0


def test_someone_standing_steps_aside_for_a_robot_coming_at_them() -> None:
    """A person stopped on the sidewalk (looking at a phone, waiting) steps out of the way of a robot driving straight
    at them, rather than being run over: standing still used to be the only move they had."""
    traffic = Traffic(_street(people=0.0), seed=0, people=0, cars=0)
    standing = Agent(
        "p",
        "pedestrian",
        np.array([40.0, 6.0]),
        0.0,
        0.0,
        0.3,
        path="walk",
        s=40.0,
        mode="stop",
        until=1e9,
    )
    traffic.agents.append(standing)
    closest = math.inf
    for k in range(120):
        robot = np.array([[32.0 + 0.1 * k, 6.0, 1.0, 0.0, 0.6]])
        traffic.step(0.1, robot)
        closest = min(closest, float(np.linalg.norm(standing.xy - robot[0, :2])) - 0.9)
    assert closest > -0.05, closest


def test_cars_round_a_u_turn_do_not_wait_on_cars_across_the_road() -> None:
    """At a dead end cars turn round onto the other lane. A car's way ahead is its own path (round the U-turn), so
    a car in the lane across the road, which lies straight ahead of it as it turns, never holds it up; only what is
    on its path does. Four cars keep circling for a minute, none stops for good."""
    east, west = _line((0, -2), (60, -2)), _line((60, -5.5), (0, -5.5))
    t = np.linspace(0, math.pi, 9)[:, None]
    u_east = np.c_[60 + 1.75 * np.sin(t), -2 - 1.75 * (1 - np.cos(t)), np.zeros(9)]
    u_west = np.c_[-1.75 * np.sin(t), -5.5 + 1.75 * (1 - np.cos(t)), np.zeros(9)]
    lanes = [
        Lane("east", east, np.full(41, 3.4), 8.0, 0.3, ["u_east"], "west"),
        Lane("u_east", u_east, np.full(9, 3.4), 3.0, 0.0, ["west"]),
        Lane("west", west, np.full(41, 3.4), 8.0, 0.3, ["u_west"], "east"),
        Lane("u_west", u_west, np.full(9, 3.4), 3.0, 0.0, ["east"]),
    ]
    traffic = Traffic(TrafficMap(lanes, [], flow=Flow(park_share=0.0)), seed=3, people=0, cars=4)
    moved = {a.name: [] for a in traffic.agents}
    for _ in range(600):
        traffic.step(0.1)
        for a in traffic.agents:
            moved[a.name].append(a.xy.copy())
    for name, track in moved.items():
        track = np.array(track)
        assert np.linalg.norm(np.diff(track[-200:], axis=0), axis=1).sum() > 20.0, name


def _crossing(signalled: bool) -> TrafficMap:
    """Two streets crossing at a 16 m box, one lane each way round a loop (a lane's end wraps to its start): the
    lanes stop at the box and a connector crosses it each way."""
    lanes = [
        Lane("e_in", _line((-60, -1.75), (-8, -1.75)), np.full(41, 3.4), 8.0, 0.2, ["c_e"]),
        Lane("c_e", _line((-8, -1.75), (8, -1.75), 17), np.full(17, 3.4), 6.0, 0.0, ["e_out"]),
        Lane("e_out", _line((8, -1.75), (60, -1.75)), np.full(41, 3.4), 8.0, 0.2, ["e_in"]),
        Lane("n_in", _line((1.75, -60), (1.75, -8)), np.full(41, 3.4), 8.0, 0.2, ["c_n"]),
        Lane("c_n", _line((1.75, -8), (1.75, 8), 17), np.full(17, 3.4), 6.0, 0.0, ["n_out"]),
        Lane("n_out", _line((1.75, 8), (1.75, 60)), np.full(41, 3.4), 8.0, 0.2, ["n_in"]),
    ]
    box = np.array([[-8, -8, 0], [8, -8, 0], [8, 8, 0], [-8, 8, 0.0]])
    junction = Junction("j", box, ["c_e", "c_n"], [["c_e"], ["c_n"]] if signalled else [])
    return TrafficMap(lanes, flow=Flow(park_share=0.0), junctions=[junction])


@pytest.mark.parametrize("signalled", [True, False])
def test_cars_take_turns_through_a_junction_and_never_lock_it(signalled: bool) -> None:
    traffic = Traffic(_crossing(signalled), seed=3, cars=8)
    cars = [a for a in traffic.agents if a.kind == "car"]
    granted = {a.name: a.granted for a in cars}
    for _ in range(3000):
        traffic.step(0.1)
        on = {a.path for a in cars}
        assert not {"c_e", "c_n"} <= on, "two cars in the box on crossing ways"
        for a in cars:
            if a.granted and not granted[a.name] and signalled:
                assert traffic._phase(0) == ["c_e", "c_n"].index(traffic._turn(a)), "let in on red"
            granted[a.name] = a.granted
        xy = np.array([a.xy for a in cars])
        d = np.linalg.norm(xy[:, None] - xy[None], axis=2) + np.eye(len(cars)) * 99
        assert d.min() > 2.0, "two cars ran into each other"
    # both streets keep flowing: dozens of cars through in 5 minutes
    assert traffic.passes[0] >= 20


def test_crowds_meeting_face_to_face_on_a_narrow_sidewalk_pass_each_other() -> None:
    """Three people walking east meet three walking west on a 2.4 m sidewalk: each keeps right and they pass, where
    each side used to stand waiting for the other to move."""
    walk = Walkway("walk", _line((0, 0), (40, 0)), np.full(41, 2.4), 0.9)
    traffic = Traffic(TrafficMap([], [walk]), seed=0, people=0, cars=0)
    for k, (x, y, direction) in enumerate(
        [(12, -0.6, 1), (12, 0.0, 1), (12, 0.6, 1), (18, -0.6, -1), (18, 0.0, -1), (18, 0.6, -1)]
    ):
        traffic.agents.append(
            Agent(
                f"p{k}",
                "pedestrian",
                np.array([x, y], float),
                0.0,
                0.0 if direction > 0 else math.pi,
                0.3,
                path="walk",
                s=float(x),
                direction=direction,
                offset=y,
                home_offset=y,
                speed=1.3,
                next_stop=1e9,
                drift_until=1e9,
            )
        )
    east = {a.name: a.direction > 0 for a in traffic.agents}
    furthest = {a.name: a.xy[0] for a in traffic.agents}
    for _ in range(400):
        traffic.step(0.1)
        for a in traffic.agents:
            furthest[a.name] = (
                max(furthest[a.name], a.xy[0]) if east[a.name] else min(furthest[a.name], a.xy[0])
            )
    for name, x in furthest.items():
        assert (x > 24) if east[name] else (x < 6), (name, x)


def test_an_all_way_stop_forgets_a_car_that_left_without_going_through() -> None:
    """A car that stopped at an all-way stop and then left another way (re-entered elsewhere) kept its place in the
    stop's queue: every car after it waited for good."""
    traffic = Traffic(_crossing(signalled=False), seed=3, cars=0)
    gone = Agent(
        "gone",
        "car",
        np.array([-30.0, -1.75]),
        0.0,
        0.0,
        2.3,
        path="e_in",
        s=30.0,
        mode="drive",
        turn="c_e",
        idm=IDM,
    )
    here = Agent(
        "here",
        "car",
        np.array([1.75, -12.0]),
        0.0,
        math.pi / 2,
        2.3,
        path="n_in",
        s=48.0,
        mode="drive",
        turn="c_n",
        idm=IDM,
    )
    traffic.agents += [gone, here]
    traffic.arrived[0] = -100.0  # "gone" stopped at the line long ago, then drove off
    for _ in range(300):
        traffic.step(0.1)
        gone.s, gone.v, gone.xy = (
            30.0,
            0.0,
            np.array([-30.0, -1.75]),
        )  # it stays 20 m back, never at the line
    assert traffic.passes[0] >= 1, "the car at the line waited for one that is not there"


def test_cars_move_like_cars() -> None:
    """A car goes the way it faces (no sliding sideways), never backs up in a lane, keeps to the street's speed,
    brakes no harder than a car can and turns no tighter than its steering lock allows, through a crossing's queues."""
    tmap = _crossing(signalled=True)
    traffic = Traffic(tmap, seed=3, cars=8)
    flow = tmap.flow
    limit = {lane.name: lane.speed for lane in tmap.lanes}
    steer = math.tan(math.radians(flow.max_steer)) / (flow.wheelbase_share * 4.6)
    before = {a.name: (a.heading, a.v) for a in traffic.agents}
    for _ in range(1500):
        traffic.step(0.1)
        for a in traffic.agents:
            heading, v = before[a.name]
            speed = float(np.linalg.norm(a.velocity))
            facing = np.array([math.cos(a.heading), math.sin(a.heading)])
            assert abs(float(a.velocity @ np.array([-facing[1], facing[0]]))) < 1e-6, (
                "slid sideways"
            )
            assert float(a.velocity @ facing) >= -1e-9, "backed up in a lane"
            assert speed <= limit[a.path] + 1e-6, (a.path, speed)
            assert (a.v - v) / 0.1 >= -flow.car_brake - 1e-6, "braked harder than a car can"
            turn = math.atan2(math.sin(a.heading - heading), math.cos(a.heading - heading))
            if not a.jumped and speed > 0.5:
                lock = min(steer, flow.car_lateral_accel / speed**2)
                assert abs(turn) <= lock * speed * 0.1 + 1e-6, (
                    "turned tighter than its lock or its grip"
                )
            before[a.name] = (a.heading, a.v)
    assert traffic.passes[0] >= 20


def test_a_car_coming_back_on_is_put_there_at_once() -> None:
    """A car at the edge of the mapped streets comes back on where a street enters: the step it does, it is there,
    standing and facing along its lane, and the runtime says it jumped (so a body goes there at once, not driven)."""
    east = _line((0, 0), (40, 0))
    lanes = [Lane("east", east, np.full(41, 3.4), 8.0, 0.0, [])]
    traffic = Traffic(TrafficMap(lanes, [], flow=Flow(park_share=0.0)), seed=0, people=0, cars=1)
    car = traffic.agents[0]
    car.s, car.v = 35.0, 8.0
    car.xy = np.array([35.0, 0.0])
    for _ in range(30):
        traffic.step(0.1)
        if car.jumped:
            break
    assert car.jumped
    assert np.linalg.norm(car.xy - [0.0, 0.0]) < 1e-6
    assert np.linalg.norm(car.velocity) == 0.0
    assert abs(math.atan2(math.sin(car.heading), math.cos(car.heading))) < 1e-6


def test_walkers_walk_and_never_turn_round_at_once() -> None:
    """No one goes faster than a walk (bar a follower closing on its group) or changes its velocity faster than a
    person can: turning round takes a step or two, never one tick."""
    flow_map = _street(people=20.0)
    flow_map.flow.group_share = 0.0
    traffic = Traffic(flow_map, seed=3, cars=0)
    flow = flow_map.flow
    before = {a.name: a.velocity.copy() for a in traffic.agents}
    for _ in range(600):
        traffic.step(0.1)
        for a in traffic.agents:
            assert float(np.linalg.norm(a.velocity)) <= flow.walk_speed[1] + 1e-6
            assert (
                float(np.linalg.norm(a.velocity - before[a.name])) <= flow.walk_accel * 0.1 + 1e-6
            )
            before[a.name] = a.velocity.copy()


def test_walkers_face_their_way_steadily() -> None:
    """A crowd on a sidewalk passing each other: someone walking turns about as a person does (it used to swing
    to every sidestep at its full turn rate each tick, so bodies twisted at ~550 deg/s live); 90% of its turning is
    under 60 deg/s and 99% under 150 deg/s (a turn round at a walkway's end), short of its 172 deg/s cap."""
    traffic = Traffic(_street(people=20.0), seed=3, cars=0)
    rates = []
    before = {a.name: a.heading for a in traffic.agents}
    for _ in range(600):
        traffic.step(0.1)
        for a in traffic.agents:
            if float(np.linalg.norm(a.velocity)) > 0.5:
                turn = math.atan2(
                    math.sin(a.heading - before[a.name]), math.cos(a.heading - before[a.name])
                )
                rates.append(abs(math.degrees(turn)) / 0.1)
            before[a.name] = a.heading
    assert np.percentile(rates, 90) < 60.0, np.percentile(rates, 90)
    assert np.percentile(rates, 99) < 150.0, np.percentile(rates, 99)


@pytest.mark.parametrize("robot_at", [(40.0, 3.0), (0.0, 3.0)])
def test_a_car_leaves_and_comes_back_only_out_of_a_robots_sensors(
    robot_at: tuple[float, float],
) -> None:
    """With unseen_beyond, a car at a dead end within that of a robot waits there, and one never comes back on where a robot would see it appear."""
    lanes = [Lane("east", _line((0, 0), (40, 0)), np.full(41, 3.4), 8.0, 0.0, [])]
    traffic = Traffic(
        TrafficMap(lanes, [], flow=Flow(park_share=0.0)),
        seed=0,
        people=0,
        cars=1,
        unseen_beyond=10.0,
    )
    car = traffic.agents[0]
    car.s, car.v, car.xy = 35.0, 8.0, np.array([35.0, 0.0])
    for _ in range(30):
        traffic.step(0.1, np.array([[*robot_at, 0.0, 0.0, 0.6]]))
        assert not car.jumped
    traffic.step(0.1, np.array([[200.0, 200.0, 0.0, 0.0, 0.6]]))
    assert car.jumped


def test_crosswalk_occupancy_batches_points_and_handles_horizontal_edges() -> None:
    polygon = np.array([[0.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]])
    points = np.array([[1.0, 1.0], [-1.0, 1.0], [3.0, 1.0], [1.0, 0.0], [1.0, 2.0]])
    assert _inside_many(points, polygon).tolist() == [True, False, False, True, False]
    assert _inside_many(np.empty((0, 2)), polygon).tolist() == []


@pytest.mark.parametrize("closed", [False, True])
def test_scalar_path_interpolation_matches_sampled_path(closed: bool) -> None:
    points = np.array([[0.0, 0.0, 0.0], [2.0, 0.0, 1.0], [2.0, 2.0, 2.0], [0.0, 0.0, 0.0]])
    tuning = TrafficTuning()
    path = TrafficPath(
        "test", points, np.ones(4), 0.0, closed, tuning.path_spacing, tuning.project_window
    )
    for distance in (
        -1.0,
        0.0,
        0.23,
        0.5,
        1.01,
        path.length - 0.01,
        path.length,
        path.length + 1.0,
    ):
        xy, z, heading = path.at(distance, 0.3)
        at = distance % path.length if closed else np.clip(distance, 0, path.length)
        expected = np.array([np.interp(at, path.s, path.xyz[:, i]) for i in range(3)])
        index = path._i(at)
        assert xy == pytest.approx(expected[:2] + 0.3 * path.n[index])
        assert z == pytest.approx(expected[2])
        assert heading == pytest.approx(math.atan2(path.t[index, 1], path.t[index, 0]))


@pytest.mark.parametrize(
    ("want", "others", "impatience", "expected"),
    [
        ([1.0, 0.0], [], 0.0, [1.0, 0.0]),
        ([1.0, 0.0], [[0.8, 0.0, 0.0, 0.0, 0.3]], 2.0, [0.0, 1.0]),
        ([0.0, 0.0], [[0.2, 0.0, 0.0, 0.0, 0.3]], 2.0, [-1.0, 0.0]),
    ],
)
def test_velocity_cost_avoids_contact_and_separates_when_touching(
    want: list[float], others: list[list[float]], impatience: float, expected: list[float]
) -> None:
    candidates = np.array([[0.0, 0.0], [1.0, 0.0], [-1.0, 0.0], [0.0, 1.0]])
    tuning = TrafficTuning()
    actual = _avoid_velocity(
        candidates,
        np.array(want),
        np.array(others).reshape(-1, 5),
        np.zeros(2),
        0.3,
        tuning.avoid_horizon,
        impatience,
        tuning.stand_cost,
        tuning.stand_cost_cap,
        tuning.avoid_margin,
        tuning.overlap_cost,
        tuning.collision_cost,
        tuning.collision_time_floor,
    )
    assert actual == pytest.approx(expected)


def test_late_observation_keeps_a_walkers_return_leg() -> None:
    """An avoidance sidestep must not snap a returning walker onto the outbound leg."""
    points = np.array([[0, 0, 0], [40, 0, 0], [40, 1, 0], [0, 1, 0]], dtype=float)
    walk = Walkway("return", points, np.full(4, 2.0), 0.0)
    traffic = Traffic(TrafficMap([], [walk]), people=0, cars=0)
    walker = Agent(
        "returning",
        "pedestrian",
        np.array([20.0, 1.0]),
        0.0,
        math.pi,
        0.3,
        path="return",
        s=61.0,
        speed=1.3,
        next_stop=math.inf,
    )
    traffic.agents.append(walker)
    observed = traffic.states()
    observed[0, 1] = 0.4  # physically closer to the earlier, opposite-going leg
    traffic.observe(observed)
    traffic.step(0.1)
    assert 60.0 < walker.s < 62.0
    assert walker.velocity[0] < 0.0
