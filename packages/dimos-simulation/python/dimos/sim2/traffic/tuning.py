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

"""How the traffic runtime behaves where the traffic map's flow says nothing: body sizes, how people avoid each other and keep to their walkway, how cars follow, queue, turn and park."""

from pydantic import BaseModel, ConfigDict, Field


class TrafficTuning(BaseModel):
    """Every behaviour setting of the runtime (m, s, m/s unless said); the defaults are the ones its tests and the AIC scene were tuned with."""

    # Frozen, so a TrafficSim config holding it stays hashable (its runtime is built once per setting).
    model_config = ConfigDict(frozen=True)

    # Bodies: a person's radius and a car's footprint, which everyone keeps clear of; raise them for a roomier crowd or bigger vehicles.
    person_radius: float = Field(default=0.3, gt=0)
    car_length: float = Field(default=4.6, gt=0)
    car_width: float = Field(default=1.85, gt=0)

    # Paths: how finely walkways and lanes are resampled (finer follows their bends closer, at more memory and time).
    path_spacing: float = Field(default=0.5, gt=0)
    # How far along its path a late pose is matched, either way of where it was (a path passing the same place twice needs it shorter than the loop).
    project_window: float = Field(default=10.0, gt=0)

    # Placing: how far apart the candidate places are along each path, and how many tries an agent gets before the count is short.
    placement_step: float = Field(default=1.0, gt=0)
    placement_tries: int = Field(default=50, gt=0)
    # A group's followers walk this far to each side of its leader.
    group_spacing: float = Field(default=0.75, gt=0)
    # How far past its walkway's band a follower may be placed.
    group_overhang: float = Field(default=0.4, ge=0)
    # A walker's preferred offset as a share of its band (below 1 keeps most people off the very edge).
    home_band_share: float = Field(default=0.8, gt=0, le=1)
    # The room placed people keep from each other and from obstacles, beyond their radii.
    person_clearance: float = Field(default=0.2, ge=0)
    obstacle_margin: float = Field(default=0.1, ge=0)
    # Placed cars start at least this far apart.
    car_spacing: float = Field(default=14.0, gt=0)
    # A car's wanted speed: cruise_speed times a share drawn from this range (below the lane's limit where that is lower).
    cruise_speed: float = Field(default=11.0, gt=0)
    cruise_share: tuple[float, float] = (0.75, 1.1)
    # The car-following model (IDM): time headway (s) and standstill gap drawn from ranges, acceleration and comfortable braking (m/s^2).
    idm_headway: tuple[float, float] = (1.0, 2.0)
    idm_min_gap: tuple[float, float] = (1.5, 3.0)
    idm_accel: float = Field(default=1.5, gt=0)
    idm_brake: float = Field(default=2.5, gt=0)

    # Walking: how long a walker keeps a preferred offset (s, drawn from a range) and how quickly it eases to a new one.
    walker_drift_hold: tuple[float, float] = (4.0, 15.0)
    walker_drift_settle: float = Field(default=2.0, gt=0)
    # A follower aims this far behind its place beside the leader, closing on it at this rate (1/s).
    follower_lag: float = Field(default=0.2, ge=0)
    follower_catch_up: float = Field(default=1.2, gt=0)
    # A walker going to an attractor stops this close to it.
    dwell_arrive: float = Field(default=0.6, gt=0)
    # A walker turns round (or takes the next walkway) this close to its walkway's end.
    walkway_end: float = Field(default=1.0, gt=0)
    # A walker aims at its line this far ahead.
    aim_ahead: float = Field(default=2.0, gt=0)
    # Stuck face to face: a walker wanting at least held_pace but making under held_progress of it for held_sidestep s keeps to its right for sidestep_for s.
    held_pace: float = Field(default=0.3, gt=0)
    held_progress: float = Field(default=0.1, gt=0)
    held_sidestep: float = Field(default=1.5, gt=0)
    sidestep_for: float = Field(default=10.0, gt=0)
    # A walker turns to face its way only above this speed, and no faster than max_turn_rate (rad/s).
    facing_speed: float = Field(default=0.2, gt=0)
    max_turn_rate: float = Field(default=3.0, gt=0)
    # Round obstacles: a walker looks clear_look ahead over clear_offsets offsets (its band widened by clear_widen), for a way clear by clear_margin; obstacles farther than clear_look + clear_reach are ignored.
    clear_look: float = Field(default=4.0, gt=0)
    clear_widen: float = Field(default=1.0, ge=0)
    clear_offsets: int = Field(default=15, gt=1)
    clear_margin: float = Field(default=0.1, ge=0)
    clear_reach: float = Field(default=2.0, ge=0)
    # With no clear way, a way's cost is this less its clearance (above any clear way's cost, the offset it moves).
    blocked_cost: float = Field(default=100.0, gt=0)

    # Avoiding: the sampled velocities look this far ahead (s) for a collision.
    avoid_horizon: float = Field(default=2.5, gt=0)
    # Candidate ways: a step aside every escape_step deg at escape_speed, and within avoid_spread deg of the wanted way every avoid_step deg at these shares of the wanted pace.
    escape_step: float = Field(default=30.0, gt=0)
    escape_speed: float = Field(default=1.0, gt=0)
    avoid_spread: float = Field(default=75.0, gt=0)
    avoid_step: float = Field(default=15.0, gt=0)
    avoid_speeds: tuple[float, ...] = (1.0, 0.6, 0.3)
    # Only bodies and obstacles this close are avoided.
    avoid_radius: float = Field(default=8.0, gt=0)
    # Under this wanted pace a walker counts as standing.
    still_pace: float = Field(default=1e-3, gt=0)
    # Standing costs stand_cost per s stuck, up to stand_cost_cap s; bodies are missed by avoid_margin.
    stand_cost: float = Field(default=1.5, ge=0)
    stand_cost_cap: float = Field(default=5.0, ge=0)
    avoid_margin: float = Field(default=0.1, ge=0)
    # Moving further into a body it overlaps costs overlap_cost per m/s; a collision within the horizon costs collision_cost over the time to it (floored by collision_time_floor s).
    overlap_cost: float = Field(default=10.0, ge=0)
    collision_cost: float = Field(default=4.0, ge=0)
    collision_time_floor: float = Field(default=0.05, gt=0)

    # Following: a car looks gap_look along its way ahead (across at most gap_lanes lanes) for bodies within gap_search, in its way by gap_margin beyond their widths.
    gap_look: float = Field(default=50.0, gt=0)
    gap_lanes: int = Field(default=4, gt=0)
    gap_search: float = Field(default=55.0, gt=0)
    gap_margin: float = Field(default=0.3, ge=0)
    # Room behind a car backing into a spot that a following car leaves it.
    park_back_room: float = Field(default=1.0, ge=0)
    # A crosswalk with people on it stops a car crosswalk_stop short, if it is within crosswalk_look ahead and crosswalk_side to the side.
    crosswalk_look: float = Field(default=30.0, gt=0)
    crosswalk_side: float = Field(default=6.0, gt=0)
    crosswalk_stop: float = Field(default=2.5, ge=0)
    # A car slows for curves within curve_look ahead, to a lateral acceleration of curve_accel (m/s^2).
    curve_look: float = Field(default=25.0, gt=0)
    curve_accel: float = Field(default=2.0, gt=0)
    # A car drifts in its lane only above drift_speed, keeping a line for car_drift_hold s and easing to it over car_drift_settle s.
    drift_speed: float = Field(default=0.5, ge=0)
    car_drift_hold: tuple[float, float] = (8.0, 25.0)
    car_drift_settle: float = Field(default=4.0, gt=0)
    # Farther from its line than jump_reaches times its reach, a car was put there (it lands at once).
    jump_reaches: float = Field(default=2.0, gt=0)

    # Junctions: connectors closer than a car's width and crossing_margin cross; a car asks to enter within grant_look beyond its braking distance, stopping short of its line by stop_line_slack.
    crossing_margin: float = Field(default=0.5, ge=0)
    grant_look: float = Field(default=15.0, ge=0)
    stop_line_slack: float = Field(default=0.5, ge=0)
    # At an all-way stop a car goes only within at_line of its line below stopped_speed; a car counts as waiting within waiting_line below waiting_speed.
    at_line: float = Field(default=1.5, gt=0)
    stopped_speed: float = Field(default=0.3, gt=0)
    waiting_line: float = Field(default=3.0, gt=0)
    waiting_speed: float = Field(default=0.5, gt=0)
    # A car slower than queued_speed on the connector, or within a car and room_after onto the lane after it, keeps others out.
    queued_speed: float = Field(default=1.0, gt=0)
    room_after: float = Field(default=2.0, ge=0)

    # Parking: a car picks a spot at least park_ahead ahead, pulls up pull_past beyond it and backs in once within reverse_at below reverse_speed.
    park_ahead: float = Field(default=15.0, gt=0)
    pull_past: float = Field(default=1.5, ge=0)
    reverse_at: float = Field(default=0.3, gt=0)
    reverse_speed: float = Field(default=0.2, gt=0)
    # Manoeuvres creep at creep_speed, checking these distances ahead for bodies in the way (by manoeuvre_margin); pulling out ends pull_out_length along the lane.
    creep_speed: float = Field(default=1.2, gt=0)
    manoeuvre_checks: tuple[float, ...] = (0.5, 1.5, 2.5)
    manoeuvre_margin: float = Field(default=0.2, ge=0)
    pull_out_length: float = Field(default=9.0, gt=0)
    # A manoeuvre's S curve: its handles' share of its length, how many points it has and its shortest length.
    curve_handle: float = Field(default=0.45, gt=0)
    curve_points: int = Field(default=40, gt=1)
    curve_min_length: float = Field(default=1.0, gt=0)
