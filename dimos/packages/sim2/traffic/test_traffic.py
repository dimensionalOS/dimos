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

import math
from pathlib import Path

import numpy as np
import pytest

from dimos.packages.sim2.traffic.agents import Agent, Traffic
from dimos.packages.sim2.traffic.map import (
    Attractor,
    Crosswalk,
    Flow,
    Lane,
    ParkingSpot,
    TrafficMap,
    WalkArea,
    Walkway,
)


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
        lateral += [a.xy[1] + 2.0 for a in cars if a.path == "east" and 10 < a.xy[0] < 90]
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
