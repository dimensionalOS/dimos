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

"""The traffic a map's flow asks for (people on walkways, cars in lanes), stepped deterministically with no simulator."""

from __future__ import annotations

from dataclasses import dataclass, field
import math

from numba import njit  # type: ignore[import-untyped]
import numpy as np
from numpy.typing import NDArray

from dimos.sim2.traffic.constants import (
    ARC_CHORD,
    BODY_COLUMNS,
    CIRCLE_COLUMNS,
    CURVATURE_FLOOR,
    GAP_FLOOR,
    IDM_EXPONENT,
    LENGTH_FLOOR,
    SECONDS_PER_MINUTE,
    SPEED_FLOOR,
    SQUARED_LENGTH_FLOOR,
    STATE_COLUMNS,
    WANTED_SPEED_FLOOR,
    WAY_COLUMNS,
    XYZ,
)
from dimos.sim2.traffic.map import TrafficMap, polyline_arclength
from dimos.sim2.traffic.tuning import TrafficTuning


class Path:
    """A polyline resampled every ``spacing`` m, with its arclength, tangents, normals (left) and curvature."""

    def __init__(
        self,
        name: str,
        points: NDArray[np.float64],
        width: NDArray[np.float64],
        wander: float,
        closed: bool,
        spacing: float,
        window: float,
    ) -> None:
        s = polyline_arclength(points)
        keep = np.r_[True, np.diff(s) > SPEED_FLOOR]
        points, width, s = points[keep], width[keep], s[keep]
        self.name, self.wander, self.closed, self.spacing = name, wander, closed, spacing
        # Samples either side of a late pose's last place it may match (project's window).
        self.window = round(window / spacing)
        self.length = float(s[-1])
        self.s = np.arange(0.0, self.length + LENGTH_FLOOR, spacing)
        self.xyz = np.stack([np.interp(self.s, s, points[:, k]) for k in range(XYZ)], 1)
        self.width = np.interp(self.s, s, width)
        d = np.gradient(self.xyz[:, :2], axis=0)
        self.t = d / np.maximum(np.linalg.norm(d, axis=1, keepdims=True), LENGTH_FLOOR)
        self.n = np.c_[-self.t[:, 1], self.t[:, 0]]
        heading = np.unwrap(np.arctan2(self.t[:, 1], self.t[:, 0]))
        self.curvature = np.gradient(heading, self.s) if len(self.s) > 2 else np.zeros(len(self.s))
        # Plain lists, as scalar path queries dominate each walker's tick and three tiny NumPy interpolations per query cost more.
        self._samples = self.xyz.tolist()
        self._normals = self.n.tolist()
        self._headings = np.arctan2(self.t[:, 1], self.t[:, 0]).tolist()

    def _i(self, s: float) -> int:
        return min(max(round(s / self.spacing), 0), len(self.s) - 1)

    def at(self, s: float, offset: float = 0.0) -> tuple[NDArray[np.float64], float, float]:
        """xy, z and heading at ``s`` (m along) and ``offset`` (m left of the centre)."""
        if self.closed:
            s %= self.length
        s = min(max(float(s), 0.0), self.length)
        lower = min(int(s / self.spacing), len(self._samples) - 1)
        upper = min(lower + 1, len(self._samples) - 1)
        fraction = min(s / self.spacing - lower, 1.0)
        a, b = self._samples[lower], self._samples[upper]
        i = self._i(s)
        nx, ny = self._normals[i]
        return (
            np.array(
                [
                    a[0] + fraction * (b[0] - a[0]) + offset * nx,
                    a[1] + fraction * (b[1] - a[1]) + offset * ny,
                ]
            ),
            a[2] + fraction * (b[2] - a[2]),
            self._headings[i],
        )

    def points(self, s: NDArray[np.float64], offsets: NDArray[np.float64]) -> NDArray[np.float64]:
        """xy at each ``s`` (m along) and each of ``offsets`` (m left of the centre): (len(offsets), len(s), 2)."""
        s = np.asarray(s, dtype=float)
        s = s % self.length if self.closed else np.clip(s, 0.0, self.length)
        centre = np.stack(
            [np.interp(s, self.s, self.xyz[:, 0]), np.interp(s, self.s, self.xyz[:, 1])], 1
        )
        normal = self.n[np.clip(np.round(s / self.spacing).astype(int), 0, len(self.s) - 1)]
        points: NDArray[np.float64] = (
            centre[None] + np.asarray(offsets, dtype=float)[:, None, None] * normal[None]
        )
        return points

    def half_width(self, s: float) -> float:
        return float(self.width[self._i(s % self.length if self.closed else s)]) / 2

    def project(self, xy: NDArray[np.float64], near: float | None = None) -> tuple[float, float]:
        """(s, offset) of the path point nearest ``xy`` (only within its window of ``near`` along it, if given: a path that passes the same place twice)."""
        if near is None:
            i = int(np.argmin(np.sum((self.xyz[:, :2] - xy) ** 2, 1)))
        else:
            lo, hi = self._i(near) - self.window, self._i(near) + self.window + 1
            idx = (
                np.arange(lo, hi) % len(self.s)
                if self.closed
                else np.arange(max(lo, 0), min(hi, len(self.s)))
            )
            i = int(idx[np.argmin(np.sum((self.xyz[idx, :2] - xy) ** 2, 1))])
        return float(self.s[i]), float((xy - self.xyz[i, :2]) @ self.n[i])


@dataclass
class Agent:
    name: str
    kind: str  # "pedestrian" or "car"
    xy: NDArray[np.float64]
    z: float
    heading: float
    radius: float
    velocity: NDArray[np.float64] = field(default_factory=lambda: np.zeros(2))
    # where it is on its path: which, how far along, which way (+1/-1 for walkways), its offset, its preferred offset
    path: str = ""
    s: float = 0.0
    direction: int = 1
    offset: float = 0.0
    home_offset: float = 0.0
    speed: float = 0.0  # wanted pace (m/s)
    mode: str = "walk"  # walk, jog, stop, dwell, drive, approach, reverse_in, parked, pull_out
    until: float = 0.0  # end of a stop, dwell or parked spell (sim time)
    next_stop: float = 0.0
    v: float = 0.0  # a car's speed along its lane (m/s)
    drift_until: float = 0.0  # when it next picks a new preferred offset
    group: int = -1
    slot: float = 0.0  # a follower's side offset beside its group's leader (m), 0 for a leader
    leader: int = -1
    spot: int = -1
    manoeuvre: NDArray[np.float64] | None = None  # (n, 2) xy path of a parking manoeuvre
    manoeuvre_s: float = 0.0
    idm: tuple[float, ...] = ()  # a car's v0, T, s0, a, b
    goal: NDArray[np.float64] | None = None  # an attractor it walks to
    turn: str = ""  # the lane a car takes on from this one, picked once per lane
    granted: bool = False  # a car may take its junction connector (it holds it until it is through)
    held: float = 0.0  # how long a walker has stood wanting to walk (s)
    jumped: bool = False  # the runtime put it somewhere new this step (a car coming back on), not moved it there


class Traffic:
    """The agents ``tmap.flow`` asks for (or ``people``/``cars`` of them), placed on its walkways and lanes, optionally only within ``near`` m of ``center``."""

    def __init__(
        self,
        tmap: TrafficMap,
        seed: int = 0,
        people: int | None = None,
        cars: int | None = None,
        center: tuple[float, float] | None = None,
        near: float | None = None,
        keep_clear: NDArray[np.float64] | None = None,
        unseen_beyond: float | None = None,
        even: bool = False,
        tuning: TrafficTuning | None = None,
    ) -> None:
        self.tuning = tune = tuning or TrafficTuning()
        # People spread evenly over the sidewalk: placed by area (each walkway metre weighted by its width), wandering across its whole width (its half-width less a person's radius, not the walkway's wander), and never drawn to stop at an attractor (benches, doors), where crowds gather.
        self.even = even
        # A car leaves and comes back only this far (m) from every robot (its sensors' range), at the mapped streets' outer ends; None: at any entry within reach.
        self.unseen_beyond = unseen_beyond
        self._robots_xy = np.zeros((0, 2))
        self.map, self.flow = tmap, tmap.flow
        # (x, y, radius) circles no one is placed in: the scene's spawn points, where robots land at start.
        self.keep_clear = (
            np.zeros((0, CIRCLE_COLUMNS))
            if keep_clear is None
            else np.asarray(keep_clear, float).reshape(-1, CIRCLE_COLUMNS)
        )
        self.rng = np.random.default_rng(seed)
        self.time = 0.0
        self.walkways = {
            w.name: Path(
                w.name,
                w.centerline,
                w.width,
                w.wander,
                w.closed,
                tune.path_spacing,
                tune.project_window,
            )
            for w in tmap.walkways
        }
        self.walk_next = {w.name: w.next for w in tmap.walkways}
        self.lanes = {
            lane.name: Path(
                lane.name,
                lane.centerline,
                lane.width,
                lane.wander,
                False,
                tune.path_spacing,
                tune.project_window,
            )
            for lane in tmap.lanes
        }
        self.lane_next = {lane.name: lane.next for lane in tmap.lanes}
        self.speed_limit = {lane.name: lane.speed for lane in tmap.lanes}
        self.free_spots = [
            i
            for i, spot in enumerate(tmap.spots)
            if spot.occupant is None and spot.lane in self.lanes
        ]
        self.reserved: set[int] = set()
        self.obstacles = (
            tmap.obstacles[:, :CIRCLE_COLUMNS]
            if len(tmap.obstacles)
            else np.zeros((0, CIRCLE_COLUMNS))
        )
        self.crosswalks = [(cw.outline[:, :2], set(cw.lanes)) for cw in tmap.crosswalks]
        self.attractors = (
            np.array([a.position[:2] for a in tmap.attractors])
            if tmap.attractors
            else np.zeros((0, 2))
        )
        self.center = np.array(center) if center is not None else None
        self.near = near
        self._init_junctions(tmap)
        self.agents: list[Agent] = []
        # Compile/load the scoring kernel during setup, never in the first control tick.
        self._avoid_costs = (
            tune.stand_cost,
            tune.stand_cost_cap,
            tune.avoid_margin,
            tune.overlap_cost,
            tune.collision_cost,
            tune.collision_time_floor,
        )
        _avoid_velocity(
            np.zeros((1, 2)),
            np.zeros(2),
            np.empty((0, BODY_COLUMNS)),
            np.zeros(2),
            0.0,
            tune.avoid_horizon,
            0.0,
            *self._avoid_costs,
        )
        self._place_people(people)
        self._place_cars(cars)
        for i, agent in enumerate(self.agents):
            j = self.junction_of.get(agent.path, -1)
            if j >= 0:  # placed inside a box: it holds its connector
                agent.granted = True
                self.holders[j][i] = agent.path

    def _init_junctions(self, tmap: TrafficMap) -> None:
        """Each junction's connectors, phases, random start in its cycle, and which connectors cross (within a car's width)."""
        self.junctions = tmap.junctions
        self.junction_of = {
            c: j for j, jn in enumerate(tmap.junctions) for c in jn.lanes if c in self.lanes
        }
        self.phase_of = [
            {c: k for k, phase in enumerate(jn.phases) for c in phase} for jn in tmap.junctions
        ]
        self.cycle_start = [
            float(self.rng.uniform(0, len(jn.phases) * (jn.green + jn.clearance)))
            for jn in tmap.junctions
        ]
        self.crossing: dict[str, set[str]] = {c: set() for c in self.junction_of}
        for c, j in self.junction_of.items():
            for d, k in self.junction_of.items():
                if k == j and d != c:
                    a, b = self.lanes[c].xyz[:, :2], self.lanes[d].xyz[:, :2]
                    gap = np.min(np.linalg.norm(a[:, None] - b[None], axis=2))
                    if gap < self.tuning.car_width + self.tuning.crossing_margin:
                        self.crossing[c].add(d)
        self.holders: list[dict[int, str]] = [{} for _ in tmap.junctions]
        self.arrived: dict[int, float] = {}  # cars stopped at an all-way stop's line: since when
        self.passes = [0] * len(tmap.junctions)  # cars through each junction

    def _in_reach(self, xy: NDArray[np.float64]) -> bool:
        return (
            self.center is None
            or self.near is None
            or float(np.linalg.norm(xy - self.center)) <= self.near
        )

    def _stretches(self, paths: dict[str, Path]) -> list[tuple[str, float]]:
        """Every (path, s) every placement step within reach."""
        out = []
        for name, path in paths.items():
            for s in np.arange(0.0, path.length, self.tuning.placement_step):
                if self._in_reach(path.at(float(s))[0]):
                    out.append((name, float(s)))
        return out

    @staticmethod
    def _placed_in(circles: NDArray[np.float64], xy: NDArray[np.float64], margin: float) -> bool:
        """Whether ``xy`` is within ``margin`` of any (x, y, radius) circle."""
        return bool(len(circles)) and bool(
            np.any(np.linalg.norm(circles[:, :2] - xy, axis=1) < circles[:, 2] + margin)
        )

    def _place_people(self, count: int | None) -> None:
        spots = self._stretches(self.walkways)
        if not spots:
            return
        tune = self.tuning
        if count is None:
            metres = len(spots) * tune.placement_step
            count = round(self.flow.people_per_100m * metres / 100)
        flow, rng = self.flow, self.rng
        widths = np.array([self.walkways[name].half_width(s) for name, s in spots])
        weights = widths / widths.sum()
        group_id = 0
        placed = 0
        tries = 0
        while placed < count and tries < tune.placement_tries * count:
            tries += 1
            name, s = spots[
                rng.choice(len(spots), p=weights) if self.even else rng.integers(len(spots))
            ]
            path = self.walkways[name]
            room = path.half_width(s) - tune.person_radius
            band = max(0.0, room if self.even else min(path.wander, room))
            size = 1
            if rng.random() < flow.group_share and count - placed >= flow.group_size[0]:
                size = int(rng.integers(flow.group_size[0], flow.group_size[1] + 1))
                size = min(size, count - placed)
            home = float(rng.uniform(-band, band) * (1.0 if self.even else tune.home_band_share))
            direction = 1 if rng.random() < 0.5 else -1
            jog = size == 1 and rng.random() < flow.jog_share
            speed = float(rng.uniform(*(flow.jog_speed if jog else flow.walk_speed)))
            # the leader in the middle, its followers alternately left and right of it
            slots = [
                tune.group_spacing * ((k + 1) // 2) * (1 if k % 2 else -1) for k in range(size)
            ]
            members = []
            reach = band + tune.group_overhang
            for slot in slots:
                xy, z, heading = path.at(s, float(np.clip(home + slot, -reach, reach)))
                crowded = any(
                    np.linalg.norm(a.xy - xy) < 2 * tune.person_radius + tune.person_clearance
                    for a in self.agents
                )
                blocked = self._placed_in(
                    self.obstacles, xy, tune.person_radius + tune.obstacle_margin
                ) or self._placed_in(self.keep_clear, xy, tune.person_radius)
                if crowded or blocked:
                    break
                members.append((xy, z, heading, slot))
            if len(members) < size:
                continue
            leader = len(self.agents)
            for k, (xy, z, heading, slot) in enumerate(members):
                agent = Agent(
                    f"person_{len(self.agents):02d}",
                    "pedestrian",
                    xy,
                    z,
                    heading + (0 if direction > 0 else math.pi),
                    tune.person_radius,
                    path=name,
                    s=s,
                    direction=direction,
                    offset=home + slot,
                    home_offset=home,
                    speed=speed,
                    mode="jog" if jog else "walk",
                    group=group_id if size > 1 else -1,
                    slot=slot,
                    leader=leader if k else -1,
                )
                agent.next_stop = float(rng.uniform(*flow.stop_every)) if not jog else math.inf
                self.agents.append(agent)
                placed += 1
            group_id += size > 1

    def _place_cars(self, count: int | None) -> None:
        spots = [(n, s) for n, s in self._stretches(self.lanes) if n not in self.junction_of]
        if not spots:
            return
        tune = self.tuning
        if count is None:
            metres = len(spots) * tune.placement_step
            count = round(self.flow.cars_per_km * metres / 1000)
        rng = self.rng
        tries = 0
        cars = 0
        while cars < count and tries < tune.placement_tries * count:
            tries += 1
            name, s = spots[rng.integers(len(spots))]
            path = self.lanes[name]
            xy, z, heading = path.at(s)
            if any(
                a.kind == "car" and np.linalg.norm(a.xy - xy) < tune.car_spacing
                for a in self.agents
            ):
                continue
            home = float(rng.uniform(-path.wander, path.wander))
            v0 = float(rng.uniform(*tune.cruise_share)) * tune.cruise_speed
            agent = Agent(
                f"car_{cars:02d}",
                "car",
                xy + home * path.n[path._i(s)],
                z,
                heading,
                tune.car_length / 2,
                path=name,
                s=s,
                offset=home,
                home_offset=home,
                speed=v0,
                mode="drive",
                idm=(
                    v0,
                    float(rng.uniform(*tune.idm_headway)),
                    float(rng.uniform(*tune.idm_min_gap)),
                    tune.idm_accel,
                    tune.idm_brake,
                ),
            )
            agent.velocity = np.zeros(2)
            self.agents.append(agent)
            cars += 1

    def step(self, dt: float, others: NDArray[np.float64] | None = None) -> None:
        """Advance every agent ``dt`` s; ``others`` (n, 5: x, y, vx, vy, radius) are bodies to keep clear of (robots)."""
        others = (
            np.zeros((0, BODY_COLUMNS))
            if others is None
            else np.asarray(others, float).reshape(-1, BODY_COLUMNS)
        )
        self._robots_xy = others[:, :2]
        self.time += dt
        for agent in self.agents:
            agent.jumped = False
        bodies = np.array(
            [
                [
                    *a.xy,
                    *a.velocity,
                    a.radius if a.kind == "pedestrian" else self.tuning.car_width / 2,
                ]
                for a in self.agents
            ]
        ).reshape(-1, BODY_COLUMNS)
        everyone = np.vstack([bodies, others])
        people = np.array([a.xy for a in self.agents if a.kind == "pedestrian"]).reshape(-1, 2)
        self._occupied_crosswalks = {
            k
            for k, (outline, _) in enumerate(self.crosswalks)
            if _inside_many(people, outline).any()
        }
        for i, agent in enumerate(self.agents):
            if agent.kind == "pedestrian":
                self._step_person(i, agent, dt, everyone)
            else:
                self._step_car(i, agent, dt, everyone)
        self._separate()

    def observe(self, states: NDArray[np.float64]) -> None:
        """Resume planning from observed bodies after missed updates (same columns as states())."""
        for agent, state in zip(self.agents, states, strict=True):
            agent.xy = state[:2].copy()
            # Height stays the map's: a body's servo sag fed back would lower a parked one again on every late tick.
            agent.heading = float(state[3])
            agent.velocity = state[4:6].copy()
            path = (self.walkways if agent.kind == "pedestrian" else self.lanes)[agent.path]
            # A sidewalk may double back or cross itself, so a late pose stays on this leg rather than the globally nearest point.
            near = agent.s if agent.kind == "pedestrian" else None
            agent.s, agent.offset = path.project(agent.xy, near)
            if agent.kind == "car":
                agent.v = float(np.linalg.norm(agent.velocity))
            if agent.manoeuvre is not None:
                points = agent.manoeuvre
                delta = np.diff(points, axis=0)
                length = np.linalg.norm(delta, axis=1)
                along = np.clip(
                    np.sum((agent.xy - points[:-1]) * delta, axis=1)
                    / np.maximum(length**2, SQUARED_LENGTH_FLOOR),
                    0.0,
                    1.0,
                )
                nearest = points[:-1] + along[:, None] * delta
                k = int(np.argmin(np.sum((nearest - agent.xy) ** 2, axis=1)))
                agent.manoeuvre_s = float(length[:k].sum() + along[k] * length[k])

    def _step_person(self, i: int, agent: Agent, dt: float, everyone: NDArray[np.float64]) -> None:
        flow, rng, tune = self.flow, self.rng, self.tuning
        path = self.walkways[agent.path]
        leader = self.agents[agent.leader] if agent.leader >= 0 else None
        # behaviour: stops (some at an attractor), a group following its leader
        if leader is None and agent.mode in ("walk",) and self.time >= agent.next_stop:
            agent.until = self.time + float(rng.uniform(*flow.stop_for))
            agent.mode = "stop"
            if not self.even and len(self.attractors) and rng.random() < flow.attractor_share:
                d = np.linalg.norm(self.attractors - agent.xy, axis=1)
                k = int(np.argmin(d))
                if d[k] < self.map.attractors[k].radius:
                    agent.goal = self.attractors[k]
                    agent.mode = "dwell"
                    agent.until = (
                        self.time
                        + d[k] / agent.speed
                        + float(rng.uniform(*self.map.attractors[k].dwell))
                    )
        if agent.mode in ("stop", "dwell") and self.time >= agent.until:
            agent.mode, agent.goal = "walk", None
            agent.next_stop = self.time + float(rng.uniform(*flow.stop_every))
            agent.s, agent.offset = path.project(agent.xy, agent.s)
        # the soft rail: its offset drifts inside the band, pulled back toward its own preferred offset
        room = path.half_width(agent.s) - agent.radius
        band = max(0.0, room if self.even else min(path.wander, room))
        self._drift(agent, band, dt, hold=tune.walker_drift_hold, settle=tune.walker_drift_settle)
        catch_up = np.zeros(2)  # how fast a follower is closing on its place beside its leader
        if leader is not None:
            if leader.mode in ("stop", "dwell"):
                want = np.zeros(2)
            else:
                # its slot beside the leader, a little behind when the path is crowded
                side = np.array([-math.sin(leader.heading), math.cos(leader.heading)])
                target = (
                    leader.xy
                    + agent.slot * side
                    - tune.follower_lag
                    * np.array([math.cos(leader.heading), math.sin(leader.heading)])
                )
                gap = target - agent.xy
                catch_up = tune.follower_catch_up * gap
                want = leader.velocity + catch_up
                agent.s, agent.direction = leader.s, leader.direction
        elif agent.mode in ("stop",):
            want = np.zeros(2)
        elif agent.mode == "dwell" and agent.goal is not None:
            gap = agent.goal - agent.xy
            dist = float(np.linalg.norm(gap))
            want = gap / dist * min(agent.speed, dist) if dist > tune.dwell_arrive else np.zeros(2)
        else:
            if not path.closed and (
                (agent.direction > 0 and agent.s > path.length - tune.walkway_end)
                or (agent.direction < 0 and agent.s < tune.walkway_end)
            ):
                nxt = self.walk_next.get(agent.path) or []
                if nxt and agent.direction > 0:
                    agent.path, agent.s = nxt[int(rng.integers(len(nxt)))], 0.0
                    path = self.walkways[agent.path]
                else:
                    agent.direction = -agent.direction  # turns round at the end of its walkway
            ahead = agent.s + agent.direction * tune.aim_ahead
            agent.offset = self._clear_offset(agent, path)
            target, _, _ = path.at(ahead, agent.offset)
            gap = target - agent.xy
            want = gap / max(float(np.linalg.norm(gap)), SPEED_FLOOR) * agent.speed
        velocity = self._avoid(i, agent, want, everyone, impatience=agent.held)
        # a walker walks (no faster than the brisk end of walking) and changes pace or way over a step or two
        change = velocity - agent.velocity
        most = self.flow.walk_accel * dt
        if float(np.linalg.norm(change)) > most:
            velocity = agent.velocity + change * most / float(np.linalg.norm(change))
        pace_cap = self.flow.walk_speed[1] + float(np.linalg.norm(catch_up))
        if float(np.linalg.norm(velocity)) > pace_cap:
            velocity = velocity * pace_cap / float(np.linalg.norm(velocity))
        # held up face to face: keep right, and the longer it is stuck the readier to step aside, so both sides pass
        pace = float(np.linalg.norm(want))
        if (
            agent.mode == "walk"
            and pace > tune.held_pace
            and float(velocity @ want) / pace < tune.held_progress
        ):
            agent.held += dt
            if leader is None and agent.held >= tune.held_sidestep > agent.held - dt:
                agent.home_offset = -agent.direction * band
                agent.drift_until = self.time + tune.sidestep_for
        else:
            agent.held = 0.0
        agent.velocity = velocity
        agent.xy = agent.xy + velocity * dt
        if agent.mode != "dwell":
            agent.s, offset = path.project(agent.xy, agent.s)
            # The walkway's edge is a wall: pushed past it (by someone passing, or round an obstacle), it steps back on.
            edge = max(0.0, path.half_width(agent.s) - agent.radius)
            if abs(offset) > edge:
                agent.xy = (
                    agent.xy - (offset - math.copysign(edge, offset)) * path.n[path._i(agent.s)]
                )
        agent.z = path.at(agent.s)[1]
        speed = float(np.linalg.norm(velocity))
        # it faces the way it means to go (a sidestep round someone does not turn the body), else the way it moves
        aim = (
            want
            if float(np.linalg.norm(want)) > tune.facing_speed and float(velocity @ want) > 0
            else velocity
        )
        if speed > tune.facing_speed:
            turn = math.atan2(aim[1], aim[0]) - agent.heading
            turn = math.atan2(math.sin(turn), math.cos(turn)) * min(
                1.0, dt / self.flow.walk_turn_time
            )
            most_turn = tune.max_turn_rate * dt
            agent.heading += float(np.clip(turn, -most_turn, most_turn))

    def _clear_offset(self, agent: Agent, path: Path) -> float:
        """The offset nearest its own whose way ahead (clear_look m) misses every obstacle; its own when every side is blocked."""
        tune = self.tuning
        look = tune.clear_look
        if not len(self.obstacles):
            return agent.offset
        near = self.obstacles[
            np.sum((self.obstacles[:, :2] - agent.xy) ** 2, 1) < (look + tune.clear_reach) ** 2
        ]
        if not len(near):
            return agent.offset
        room = path.half_width(agent.s) - agent.radius
        band = max(0.0, room if self.even else min(path.wander + tune.clear_widen, room))
        offsets = np.r_[agent.offset, np.linspace(-band, band, tune.clear_offsets)]
        # every metre out to the look distance, and the look distance itself
        steps = np.r_[np.arange(1.0, look), look]
        ahead = path.points(agent.s + agent.direction * steps, offsets)
        ways = np.concatenate([np.broadcast_to(agent.xy, (len(offsets), 1, 2)), ahead], 1)
        # the closest each stretch of each way comes to each obstacle's centre: (offsets, stretches, obstacles)
        a, ab = ways[:, :-1], np.diff(ways, axis=1)
        rel = near[None, None, :, :2] - a[:, :, None]
        t = np.clip(
            np.einsum("osj,osnj->osn", ab, rel)
            / np.maximum(np.sum(ab**2, 2), SQUARED_LENGTH_FLOOR)[..., None],
            0,
            1,
        )
        closest = np.linalg.norm(
            a[:, :, None] + t[..., None] * ab[:, :, None] - near[None, None, :, :2], axis=-1
        )
        clearance = (closest.min(1) - near[None, :, 2] - agent.radius).min(1)
        # clear ways by how far they move it; when none is clear, the one that passes furthest from everything
        cost = np.where(
            clearance > tune.clear_margin,
            np.abs(offsets - agent.offset),
            tune.blocked_cost - clearance,
        )
        best = float(offsets[int(np.argmin(cost))])
        return best

    def _drift(
        self, agent: Agent, band: float, dt: float, hold: tuple[float, float], settle: float
    ) -> None:
        """The soft rail: now and then a new preferred offset inside the band, eased toward over ``settle`` s, so an agent drifts closer to one edge or the other and keeps there a while."""
        if self.time >= agent.drift_until:
            agent.home_offset = float(self.rng.uniform(-band, band))
            agent.drift_until = self.time + float(self.rng.uniform(*hold))
        target = float(np.clip(agent.home_offset + agent.slot, -band, band))
        agent.offset += (target - agent.offset) * min(1.0, dt / settle)
        agent.offset = float(np.clip(agent.offset, -band, band))

    def _avoid(
        self,
        i: int,
        agent: Agent,
        want: NDArray[np.float64],
        everyone: NDArray[np.float64],
        impatience: float = 0.0,
    ) -> NDArray[np.float64]:
        """The sampled velocity nearest ``want`` that hits nothing within the avoid horizon; standing costs more the longer it is stuck."""
        tune = self.tuning
        pace = float(np.linalg.norm(want))
        # a step aside in any direction, always on offer, so someone standing still gets out of the way
        around = np.arange(0.0, 2 * math.pi, np.radians(tune.escape_step))
        escapes = tune.escape_speed * np.stack([np.cos(around), np.sin(around)], 1)
        if pace < tune.still_pace:
            candidates = np.vstack([np.zeros((1, 2)), escapes])
        else:
            base = math.atan2(want[1], want[0])
            spread = np.arange(
                -tune.avoid_spread, tune.avoid_spread + tune.avoid_step / 2, tune.avoid_step
            )
            angles = base + np.radians(spread)
            speeds = pace * np.array(tune.avoid_speeds)
            candidates = np.vstack(
                [
                    np.zeros((1, 2)),
                    (
                        speeds[:, None, None] * np.stack([np.cos(angles), np.sin(angles)], 1)[None]
                    ).reshape(-1, 2),
                    escapes,
                ]
            )
        mask = np.ones(len(everyone), bool)
        mask[i] = False
        near = mask & (np.sum((everyone[:, :2] - agent.xy) ** 2, 1) < tune.avoid_radius**2)
        others = everyone[near]
        if len(self.obstacles):
            close = np.sum((self.obstacles[:, :2] - agent.xy) ** 2, 1) < tune.avoid_radius**2
            obstacles = np.c_[
                self.obstacles[close, :2], np.zeros((close.sum(), 2)), self.obstacles[close, 2]
            ]
            others = np.vstack([others, obstacles])
        chosen: NDArray[np.float64] = _avoid_velocity(
            candidates,
            want,
            others,
            agent.xy,
            agent.radius,
            tune.avoid_horizon,
            impatience,
            *self._avoid_costs,
        )
        return chosen

    def _gap_ahead(
        self, i: int, agent: Agent, everyone: NDArray[np.float64]
    ) -> tuple[float, float]:
        """Distance (bumper to edge) to and speed of the nearest body in its way along its path ahead, into the next lane too."""
        tune = self.tuning
        forward = np.array([math.cos(agent.heading), math.sin(agent.heading)])
        ahead = self._path_ahead(agent, tune.gap_look)
        gap, speed = math.inf, 0.0
        near = np.nonzero(np.sum((everyone[:, :2] - agent.xy) ** 2, 1) < tune.gap_search**2)[0]
        near = near[near != i]
        if len(near):
            # how far each body reaches back toward it: half its width, a car half its length plus room to back into a spot
            reach = everyone[near, 4].copy()
            for n, k in enumerate(near):
                if k < len(self.agents) and self.agents[k].kind == "car":
                    other = self.agents[k]
                    reach[n] = tune.car_length / 2
                    if other.mode in ("approach", "reverse_in") and other.spot >= 0:
                        reach[n] += self.map.spots[other.spot].size[0] + tune.park_back_room
            d = np.linalg.norm(
                everyone[near, None, :2] - ahead[None, :, :2], axis=2
            )  # (bodies, path points)
            hit = d < (tune.car_width / 2 + everyone[near, 4] + tune.gap_margin)[:, None]
            for n in np.nonzero(hit.any(1))[0]:
                along = float(ahead[np.argmax(hit[n]), 2])
                edge = along - tune.car_length / 2 - reach[n]
                if edge < gap:
                    gap, speed = edge, float(everyone[near[n], 2:4] @ forward)
        # people on a crosswalk across its lane: stop short of it
        for k in self._occupied_crosswalks:
            outline, lanes = self.crosswalks[k]
            if agent.path not in lanes:
                continue
            centre = outline.mean(0)
            d = float((centre - agent.xy) @ forward)
            side = abs(float((centre - agent.xy) @ np.array([-forward[1], forward[0]])))
            if 0 < d < tune.crosswalk_look and side < tune.crosswalk_side:
                gap = min(gap, d - tune.car_length / 2 - tune.crosswalk_stop)
        return max(gap, GAP_FLOOR), speed

    def _path_ahead(self, agent: Agent, distance: float) -> NDArray[np.float64]:
        """(n, 3) x, y and distance along, every metre of the way it will drive out to ``distance`` m, across lanes."""
        points, lane_name, s, travelled = [], agent.path, agent.s, 0.0
        for _ in range(self.tuning.gap_lanes):
            lane = self.lanes[lane_name]
            for u in map(float, np.arange(s + 1.0, lane.length, 1.0)):
                travelled += 1.0
                points.append((*lane.at(u, agent.offset)[0], travelled))
                if travelled >= distance:
                    return np.array(points)
            nxt = self.lane_next.get(lane_name) or []
            if not nxt:
                break
            following = self._turn(agent) if lane_name == agent.path else nxt[0]
            # not let into the junction yet: its way ends at the stop line (who is inside is the gate's business)
            if following in self.junction_of and not (lane_name == agent.path and agent.granted):
                break
            travelled += max(lane.length - s - 1.0, 0.0) % 1.0
            lane_name, s = following, -1.0
        return np.array(points).reshape(-1, WAY_COLUMNS)

    def _step_car(self, i: int, agent: Agent, dt: float, everyone: NDArray[np.float64]) -> None:
        rng, tune = self.rng, self.tuning
        if agent.mode == "parked":
            agent.velocity, agent.v = np.zeros(2), 0.0
            if self.time >= agent.until:
                self._pull_out(agent)
            return
        if agent.mode in ("reverse_in", "pull_out"):
            self._follow_manoeuvre(agent, dt, everyone, i)
            return
        path = self.lanes[agent.path]
        # parking: pick a free spot ahead on this lane now and then
        if (
            agent.mode == "drive"
            and agent.spot < 0
            and not agent.granted
            and self.free_spots
            and rng.random() < self.flow.park_share * dt / SECONDS_PER_MINUTE
        ):
            for k in rng.permutation(self.free_spots):
                spot = self.map.spots[int(k)]
                if k in self.reserved or spot.lane != agent.path:
                    continue
                s_spot, _ = path.project(spot.center[:2])
                if s_spot - agent.s > tune.park_ahead:
                    agent.spot, agent.mode = int(k), "approach"
                    self.reserved.add(int(k))
                    break
        v0, T, s0, a_max, b = agent.idm
        v = agent.v
        # slow for curves ahead (lateral acceleration under curve_accel)
        ahead = path.curvature[path._i(agent.s) : path._i(agent.s + tune.curve_look) + 1]
        kappa = float(np.max(np.abs(ahead))) if len(ahead) else 0.0
        v0 = min(
            v0,
            math.sqrt(tune.curve_accel / max(kappa, CURVATURE_FLOOR)),
            self.speed_limit[agent.path],
        )
        # a slower street or a tighter curve next: no faster than it could still brake (comfortably) to that by its start
        left = max(path.length - agent.s, 0.0)
        for n in self.lane_next.get(agent.path) or []:
            if n not in self.lanes:
                continue
            upcoming = self.lanes[n]
            bend = upcoming.curvature[: upcoming._i(max(tune.curve_look - left, 0.0)) + 1]
            sharpest = float(np.max(np.abs(bend))) if len(bend) else 0.0
            slower = min(
                self.speed_limit[n], math.sqrt(tune.curve_accel / max(sharpest, CURVATURE_FLOOR))
            )
            v0 = min(v0, math.sqrt(slower**2 + 2 * b * left))
        gap, lead_v = self._gap_ahead(i, agent, everyone)
        # a junction ahead: stop at the line (the lane's end) until it may take its connector
        turn = self._turn(agent)
        j = self.junction_of.get(turn, -1) if turn else -1
        if j >= 0 and not agent.granted:
            to_line = path.length - agent.s - tune.car_length / 2
            stop_gap = to_line + s0 - tune.stop_line_slack
            # nothing between it and its stop line: first in the queue
            first = gap >= stop_gap
            braking = v * v / (2 * b)
            if (
                first
                and to_line < braking + tune.grant_look
                and self._may_enter(i, agent, j, turn, to_line)
            ):
                agent.granted = True
                self.holders[j][i] = turn
                self.arrived.pop(i, None)
            elif stop_gap < gap:
                gap = max(stop_gap, GAP_FLOOR)
        if agent.mode == "approach":
            spot = self.map.spots[agent.spot]
            s_spot, _ = path.project(spot.center[:2])
            stop_at = (
                s_spot + spot.size[0] / 2 + tune.pull_past
            )  # pull up past the spot, then back in
            gap = min(gap, max(stop_at - agent.s, GAP_FLOOR) + s0)
            if stop_at - agent.s < tune.reverse_at and v < tune.reverse_speed:
                self._reverse_in(agent)
                return
        s_star = s0 + max(0.0, v * T + v * (v - lead_v) / (2 * math.sqrt(a_max * b)))
        accel = a_max * (
            1 - (v / max(v0, WANTED_SPEED_FLOOR)) ** IDM_EXPONENT - (s_star / gap) ** 2
        )
        v = float(np.clip(v + max(accel, -self.flow.car_brake) * dt, 0.0, max(v0, 0.0)))
        # its own line in the lane: an offset that drifts in the band toward its preferred one
        if v > tune.drift_speed:
            self._drift(
                agent, path.wander, dt, hold=tune.car_drift_hold, settle=tune.car_drift_settle
            )
        agent.v = v
        agent.s += v * dt
        while agent.s > path.length:
            nxt = self._turn(agent)
            if not nxt:  # the edge of the mapped streets: it drives off, and comes back on where a street enters
                agent.s = path.length
                v = 0.0
                if self._unseen(path.at(path.length)[0]) and self._reenter(i, agent):
                    path = self.lanes[agent.path]
                    agent.jumped = True
                break
            agent.s -= path.length
            j = self.junction_of.get(agent.path, -1)
            if j >= 0:  # through the junction: its connector is free again
                self.holders[j].pop(i, None)
                self.passes[j] += 1
                agent.granted = False
            agent.path, agent.turn = nxt, ""
            path = self.lanes[agent.path]
            if agent.spot >= 0 and self.map.spots[agent.spot].lane != agent.path:  # missed it
                self.reserved.discard(agent.spot)
                agent.spot, agent.mode = -1, "drive"
        # on a slower street now (the last of its braking, under a step's worth): within its limit from here
        v = agent.v = min(v, self.speed_limit[agent.path])
        xy, z, heading = path.at(agent.s, agent.offset)
        reach = max(tune.car_length, v * T)
        # farther from its line than it could steer back to over its reach: it was put there, so it is there at once
        agent.jumped = (
            agent.jumped or float(np.linalg.norm(xy - agent.xy)) > tune.jump_reaches * reach
        )
        if agent.jumped or dt <= 0:
            agent.velocity = np.zeros(2)
            agent.xy, agent.z, agent.heading = xy, z, heading
            return
        # a bicycle: it goes the way it faces, steering within its lock at a point ahead on its line (pure pursuit)
        wheelbase = self.flow.wheelbase_share * tune.car_length
        here, _ = path.project(agent.xy, agent.s)
        target, _, _ = path.at(here + reach, agent.offset)
        aim = target - agent.xy
        off = math.atan2(aim[1], aim[0]) - agent.heading
        off = math.atan2(math.sin(off), math.cos(off))
        lock = min(
            math.tan(math.radians(self.flow.max_steer)) / wheelbase,
            self.flow.car_lateral_accel / max(v * v, SPEED_FLOOR),
        )
        curvature = float(
            np.clip(
                ARC_CHORD * math.sin(off) / max(float(np.linalg.norm(aim)), SPEED_FLOOR),
                -lock,
                lock,
            )
        )
        travel = v * dt
        mid = agent.heading + curvature * travel / 2
        agent.xy = agent.xy + travel * np.array([math.cos(mid), math.sin(mid)])
        agent.heading = agent.heading + curvature * travel
        agent.velocity = v * np.array([math.cos(agent.heading), math.sin(agent.heading)])
        agent.z = z

    def _reenter(self, i: int, agent: Agent) -> bool:
        """A car at a dead end reenters at a clear entry lane within reach, else waits at the end."""
        led = {n for nxt in self.lane_next.values() for n in nxt}
        entries = [
            n
            for n in self.lanes
            if n not in led
            and n not in self.junction_of
            and (
                self._unseen(self.lanes[n].at(0.0)[0])
                if self.unseen_beyond is not None
                else self._in_reach(self.lanes[n].at(0.0)[0])
            )
        ]
        for name in self.rng.permutation(entries) if entries else []:
            xy, z, heading = self.lanes[str(name)].at(0.0)
            if all(
                k == i
                or b.kind != "car"
                or np.linalg.norm(b.xy - xy) > self.tuning.car_length + agent.idm[2]
                for k, b in enumerate(self.agents)
            ):
                agent.path, agent.s, agent.turn, agent.v = str(name), 0.0, "", 0.0
                agent.xy, agent.z, agent.heading = xy, z, heading
                agent.velocity = np.zeros(2)
                return True
        return False

    def _unseen(self, xy: NDArray[np.float64]) -> bool:
        """Whether ``xy`` is out of every robot's sensors (farther than unseen_beyond), where a car may appear or vanish."""
        return self.unseen_beyond is None or bool(
            np.all(np.linalg.norm(self._robots_xy - xy, axis=1) > self.unseen_beyond)
        )

    def _turn(self, agent: Agent) -> str:
        """The lane a car takes on from its lane (picked at random among the next ones, once per lane); "" at a dead end."""
        nxt = self.lane_next.get(agent.path) or []
        if not nxt:
            return ""
        if agent.turn not in nxt:
            agent.turn = nxt[int(self.rng.integers(len(nxt)))]
        return agent.turn

    def _phase(self, j: int) -> int:
        """The signal phase green at junction ``j`` now, -1 while all are red (or it has no signals)."""
        jn = self.junctions[j]
        if not jn.phases:
            return -1
        t = (self.time + self.cycle_start[j]) % (len(jn.phases) * (jn.green + jn.clearance))
        k = int(t // (jn.green + jn.clearance))
        return k if t - k * (jn.green + jn.clearance) < jn.green else -1

    def _may_enter(self, i: int, agent: Agent, j: int, connector: str, to_line: float) -> bool:
        """Whether car ``i`` may take ``connector`` into junction ``j`` now: its turn, no crossing way held, room past it."""
        tune = self.tuning
        if self.junctions[j].phases:
            if self.phase_of[j].get(connector, -2) != self._phase(j):
                return False
        else:
            if to_line > tune.at_line or agent.v > tune.stopped_speed:
                return False
            since = self.arrived.setdefault(i, self.time)
            for k, t in list(self.arrived.items()):
                other = self.agents[k]
                # only a car still stopped at this junction's line counts, else one gone elsewhere holds everyone for good
                waiting = (
                    not other.granted
                    and self.junction_of.get(other.turn, -1) == j
                    and self.lanes[other.path].length - other.s - tune.car_length / 2
                    < tune.waiting_line
                    and other.v < tune.waiting_speed
                )
                if not waiting:
                    if k != i:
                        del self.arrived[k]
                    continue
                if (
                    k != i
                    and t < since
                    and (other.turn == connector or other.turn in self.crossing[connector])
                ):
                    return False
        if any(k != i and held in self.crossing[connector] for k, held in self.holders[j].items()):
            return False
        after = (self.lane_next.get(connector) or [""])[0]
        for k, other in enumerate(self.agents):
            if k == i or other.kind != "car" or other.v > tune.queued_speed:
                continue
            if other.path == connector or (
                other.path == after and other.s < tune.car_length + tune.room_after
            ):
                return False
        return True

    def _reverse_in(self, agent: Agent) -> None:
        spot = self.map.spots[agent.spot]
        h = np.array([math.cos(spot.heading), math.sin(spot.heading)])
        if h @ np.array([math.cos(agent.heading), math.sin(agent.heading)]) < 0:
            h = -h
        agent.manoeuvre = self._s_curve(agent.xy, spot.center[:2], h, reverse=True)
        agent.manoeuvre_s, agent.mode = 0.0, "reverse_in"

    def _pull_out(self, agent: Agent) -> None:
        path = self.lanes[agent.path]
        s_spot, _ = path.project(agent.xy)
        length = self.tuning.pull_out_length
        end, _, heading = path.at(s_spot + length, agent.home_offset)
        h = np.array([math.cos(heading), math.sin(heading)])
        agent.manoeuvre = self._s_curve(agent.xy, end, h, reverse=False)
        agent.manoeuvre_s, agent.mode = 0.0, "pull_out"
        agent.s = s_spot + length

    def _follow_manoeuvre(
        self, agent: Agent, dt: float, everyone: NDArray[np.float64], i: int
    ) -> None:
        assert agent.manoeuvre is not None
        tune = self.tuning
        pts = agent.manoeuvre
        s = polyline_arclength(np.c_[pts, np.zeros(len(pts))])
        moving = tune.creep_speed
        reverse = agent.mode == "reverse_in"
        # blocked only by a body in the way of its leading end over the next stretch of the manoeuvre, not one merely near
        others = np.delete(everyone, i, axis=0)
        blocked = False
        for ahead in tune.manoeuvre_checks:
            u = min(agent.manoeuvre_s + ahead, s[-1])
            p = np.array([np.interp(u, s, pts[:, 0]), np.interp(u, s, pts[:, 1])])
            j = min(max(int(np.searchsorted(s, u)), 1), len(pts) - 1)
            d = pts[j] - pts[j - 1]
            d = d / max(float(np.linalg.norm(d)), LENGTH_FLOOR)
            lead = p + d * tune.car_length / 2
            clear = tune.car_width / 2 + others[:, 4] + tune.manoeuvre_margin
            if np.any(np.linalg.norm(others[:, :2] - lead, axis=1) < clear):
                blocked = True
                break
        if not blocked:
            agent.manoeuvre_s = min(agent.manoeuvre_s + moving * dt, s[-1])
        j = int(np.searchsorted(s, agent.manoeuvre_s))
        j = min(max(j, 1), len(pts) - 1)
        xy = np.array(
            [np.interp(agent.manoeuvre_s, s, pts[:, 0]), np.interp(agent.manoeuvre_s, s, pts[:, 1])]
        )
        d = pts[j] - pts[j - 1]
        heading = math.atan2(d[1], d[0]) + (math.pi if reverse else 0.0)
        agent.velocity = (xy - agent.xy) / dt if dt > 0 else np.zeros(2)
        agent.xy, agent.heading = xy, heading
        if agent.manoeuvre_s >= s[-1] - SPEED_FLOOR:
            agent.manoeuvre = None
            if reverse:
                spot = self.map.spots[agent.spot]
                agent.mode = "parked"
                agent.until = self.time + float(self.rng.uniform(*self.flow.park_for))
                agent.heading = math.atan2(math.sin(agent.heading), math.cos(agent.heading))
                agent.z = float(spot.center[2])
            else:
                self.reserved.discard(agent.spot)
                agent.spot, agent.mode = -1, "drive"
                path = self.lanes[agent.path]
                agent.s, agent.offset = path.project(agent.xy)
                agent.v = tune.creep_speed

    def _separate(self) -> None:
        """People never overlap: any pair closer than their radii is pushed apart half each (cars are not pushed)."""
        people = [a for a in self.agents if a.kind == "pedestrian"]
        if len(people) < 2:
            return
        xy = np.array([a.xy for a in people])
        r = np.array([a.radius for a in people])
        d = xy[:, None] - xy[None]
        dist = np.linalg.norm(d, axis=2)
        # no one overlaps themself
        np.fill_diagonal(dist, np.inf)
        overlap = (r[:, None] + r[None]) - dist
        for i, j in zip(*np.nonzero(np.triu(overlap > 0)), strict=True):
            push = d[i, j] / max(dist[i, j], SPEED_FLOOR) * overlap[i, j] / 2
            people[i].xy = people[i].xy + push
            people[j].xy = people[j].xy - push

    def states(self) -> NDArray[np.float64]:
        """(n, 6): x, y, z, heading, vx, vy per agent, in ``agents`` order."""
        return np.array([[*a.xy, a.z, a.heading, *a.velocity] for a in self.agents]).reshape(
            -1, STATE_COLUMNS
        )

    def _s_curve(
        self,
        start: NDArray[np.float64],
        end: NDArray[np.float64],
        heading: NDArray[np.float64],
        reverse: bool,
    ) -> NDArray[np.float64]:
        """A smooth S from ``start`` to ``end``, both facing ``heading``, driven backward (``reverse``) or forward: a cubic Bezier with its handles along the heading."""
        tune = self.tuning
        travel = -heading if reverse else heading
        length = max(float(np.linalg.norm(end - start)), tune.curve_min_length)
        handle = length * tune.curve_handle
        c0, c1 = start + travel * handle, end - travel * handle
        t = np.linspace(0, 1, tune.curve_points)[:, None]
        # the cubic Bezier's Bernstein weights
        return (
            (1 - t) ** 3 * start + 3 * (1 - t) ** 2 * t * c0 + 3 * (1 - t) * t**2 * c1 + t**3 * end
        )


@njit(cache=True, nogil=True)  # type: ignore[untyped-decorator]
def _avoid_velocity(
    candidates: NDArray[np.float64],
    want: NDArray[np.float64],
    others: NDArray[np.float64],
    xy: NDArray[np.float64],
    radius: float,
    horizon: float,
    impatience: float,
    stand_cost: float,
    stand_cost_cap: float,
    margin: float,
    overlap_cost: float,
    collision_cost: float,
    collision_time_floor: float,
) -> NDArray[np.float64]:
    """Score candidate velocities (the first is standing) without allocating candidate-by-neighbour tensors; the costs are TrafficTuning's."""
    best, best_cost = 0, math.inf
    for k in range(len(candidates)):
        vx, vy = candidates[k, 0], candidates[k, 1]
        cost = (vx - want[0]) ** 2 + (vy - want[1]) ** 2
        if k == 0:
            cost += stand_cost * min(impatience, stand_cost_cap)
        earliest = math.inf
        for j in range(len(others)):
            px, py = others[j, 0] - xy[0], others[j, 1] - xy[1]
            dx, dy = vx - others[j, 2], vy - others[j, 3]
            r = others[j, 4] + radius + margin
            a, b, c = dx * dx + dy * dy, dx * px + dy * py, px * px + py * py - r * r
            discriminant = b * b - a * c
            if c < 0.0:
                cost += overlap_cost * max(vx * px + vy * py, 0.0)
            elif discriminant > 0.0 and a > SQUARED_LENGTH_FLOOR:
                t = (b - math.sqrt(discriminant)) / a
                if t >= 0.0:
                    earliest = min(earliest, t)
        if earliest < horizon:
            cost += collision_cost * (horizon - earliest) / (earliest + collision_time_floor)
        if cost < best_cost:
            best, best_cost = k, cost
    chosen: NDArray[np.float64] = candidates[best].copy()
    return chosen


def _inside_many(xy: NDArray[np.float64], poly: NDArray[np.float64]) -> NDArray[np.bool_]:
    """Ray crossings for all points together, with the scalar test's boundary convention."""
    a, b = poly, np.roll(poly, -1, 0)
    x, y = xy[:, 0, None], xy[:, 1, None]
    crosses = (a[None, :, 1] > y) != (b[None, :, 1] > y)
    dy = b[:, 1] - a[:, 1]
    slope = np.divide(b[:, 0] - a[:, 0], dy, out=np.zeros_like(dy, dtype=float), where=dy != 0)
    hits = crosses & (x < a[None, :, 0] + (y - a[None, :, 1]) * slope)
    inside: NDArray[np.bool_] = np.logical_xor.reduce(hits, axis=1)
    return inside


def _inside(xy: NDArray[np.float64], poly: NDArray[np.float64]) -> bool:
    x, y = xy
    inside = False
    for (x0, y0), (x1, y1) in zip(poly, np.roll(poly, -1, 0), strict=True):
        if (y0 > y) != (y1 > y) and x < x0 + (y - y0) * (x1 - x0) / (y1 - y0):
            inside = not inside
    return inside
