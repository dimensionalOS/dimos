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

"""The Unitree G1 under its stock walking controller, provisional: the gait is fitted on two robot runs, the rest is guessed."""

from __future__ import annotations

from dimos.navigation.embodiment.base import ControllerConfig, Embodiment

G1 = Embodiment(
    # Vendor spec is 0.45 m across the shoulders and 0.2 m deep. The stride and arm swing are guessed.
    length=0.5,
    width=0.6,
    center_off=0,  # body center relative to the pose point
    comfort=0.4,  # obstacles-we-care-about radius (m)
    precision=0.05,  # local control tracking accuracy, the clearance floor (m)
    max_speed=0.55,  # cruise (m/s), commanded at 0.71, the fastest driven on the robot
    min_speed=0.2,  # creep at the precision floor (m/s)
    speed_clearance=0.35,  # room at which full speed is granted (m)
    max_yaw_rate=0.5,  # prices a rotation in place (rad/s)
    # Fitted on runs 20261212-050941 and 20261212-064459: a lag, with no slew limit up to the
    # largest fitted, 3 per s.
    command_slew=(3.0, 3.0, 3.0),
    walk_dead_time=(0.40, 0.35, 0.20),
    walk_time_constant=(0.40, 0.30, 0.30),
    gait_band=(0.0, 0.5),  # assumed to hold any commanded speed up to cruise (m/s)
    # Fitted on run 20261212-050941 for commands of 0.2 to 0.7 m/s. A 0.1 command marches in place.
    walk_gain=0.92,
    walk_slip=0.10,
    walk_slip_ramp=0.08,
    # Fitted by replaying run 20261212-050941's local plans: paths face along travel and still arc.
    strafe=2.0,
    reverse=1.8,  # planner cost of walking backwards, forward = 1
    yaw_w=0.15,  # planner cost per rad of rotation
    steppable=0.10,  # the MLS planner's step threshold (m)
    height=1.4,  # vendor standing height 1.32 plus margin (m)
    base_height=0.81,  # pelvis above the floor while walking, read off g1_sf_office.db (m)
    # Gains low enough for the walker's 0.5 to 0.8 s lag, fitted in closed loop against its
    # response on run 20261212-050941.
    control=ControllerConfig(
        lookahead=0.5,  # carrot distance along the path (m)
        k_pos=1.0,  # body-frame position error gain (1/s)
        k_yaw=1.0,  # yaw error gain (1/s)
        fan_yaw_per_m=3.0,  # yaw-per-meter above this is a rotation in place, not a curve
        fan_yaw_done=0.25,  # a fan holds position until the yaw error is under this (rad)
        speed_lookahead=2.0,  # the governor reads room over this much path ahead (m)
    ),
)
