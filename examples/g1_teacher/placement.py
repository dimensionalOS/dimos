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

"""Move an object upright using its measured grasp, independently of pickup.

All poses are in a shared gravity-aligned frame. In particular, the approach
ends with a measured transform between grip and load. A new placement request
starts IK at that measured posture. Let the body controller resolve balance.
"""

from __future__ import annotations

from dataclasses import dataclass, replace

from delivery_motion import PIVOT, Array, Follower, Reach, Segment, View, ease
from insertion import Insertion, Lower
import numpy as np
from scipy.spatial.transform import Rotation

from dimos.robot.unitree.g1.body_reference import BodyTarget


@dataclass(frozen=True)
class InHand(View):
    grip_from_pelvis: Array
    wrist: Array
    up: Array


@dataclass(frozen=True)
class Seat:
    """Target for the bottle base in metres, with tilt and opening control."""

    pocket: tuple[float, float, float]
    gain: float = 0.155
    axis_gain: float = 0.06
    turn_deg: float = 0.0
    pitch_rad: float = 0.12
    rate: float = 0.13
    travel_ticks: int = 116
    sink_ticks: int = 148
    opening: float = 1.0
    sink_start: int = 144
    open_lead: int = 0
    lift_start: int = 33
    lift_m: float = 0.052


def seats(k: int) -> tuple[Seat, Seat]:
    """Two experimentally compared alternatives. Mirror the turn for the opposite wrist."""
    base = (
        (0.075, 0.042, 0.034),
        (-0.075, 0.042, 0.033),
        (0.0, 0.041, 0.070),
        (0.0, -0.041, 0.061),
        (0.075, -0.043, 0.061),
        (-0.075, -0.043, 0.061),
    )[k]
    return Seat(base), Seat(
        (*base[:2], 0.078),
        gain=0.21,
        axis_gain=0.10,
        turn_deg=9.0 if k % 2 == 0 else -9.0,
        pitch_rad=0.06,
        rate=0.18,
        travel_ticks=97,
        sink_ticks=122,
        opening=0.75,
    )


def upright(axis: Array) -> Array:
    """Shortest rotation vector that raises a carried bottle's axis toward the tote normal."""
    cross = np.cross(axis, np.array([0.0, 0.0, 1.0]))
    length = np.linalg.norm(cross)
    return cross * np.arctan2(length, axis[2]) / length if length else cross


def interpolate(a: Rotation, b: Rotation, alpha: float) -> Rotation:
    return Rotation.from_rotvec(alpha * (b * a.inv()).as_rotvec()) * a


class Place(Follower):
    """Align the grasped base, descend, then open and withdraw about the grip pivot."""

    def __init__(
        self, segment: Segment, targets: list[BodyTarget | None], style: Reach, motion: Seat
    ) -> None:
        super().__init__(segment, targets, style)
        self.begin = segment.ticks["move"] + 65
        self.motion = motion
        self.bias = np.zeros(3)
        self.spin = np.zeros(3)

    def path(self, t: float) -> Array:
        """Travel above the existing pumps before entering the tote."""
        m = self.motion
        blend = ease((t - 8) / m.travel_ticks)
        p = self.start + (np.array(m.pocket) - self.start) * blend
        p[2] = (
            self.start[2]
            + (0.223 - self.start[2]) * ease(t / 80)
            + (m.pocket[2] - 0.223) * ease((t - m.sink_start) / m.sink_ticks)
        )
        return p

    def track(self, tick: int, state: InHand, hand: int) -> None:
        m = self.motion
        elapsed = tick - self.begin
        P, A, W = state.pelvis, state.tote_rotation, state.wrist
        grip = state.grip_from_pelvis
        bottle = grip - state.wrists_from_load[hand]
        tote = bottle - state.bottle_from_tote
        up = state.up / np.linalg.norm(state.up)
        if elapsed == 0:
            self.grip = P.T @ grip
            self.rotation = Rotation.from_matrix(P.T @ W)
            self.start = A.T @ state.bottle_from_tote
            self.lever = W.T @ (bottle - grip)
            self.relative = A.T @ W
            self.table = P.T @ tote
            self.tilt = upright(self.relative @ (W.T @ up))
        self.lever += 0.02 * (W.T @ (bottle - grip) - self.lever)
        if tick % 5 == 0:
            weight = ease((elapsed - 17) / 78)
            self.bias += m.gain * weight * (self.path(elapsed) - A.T @ state.bottle_from_tote)
            self.spin += weight * m.axis_gain * upright(A.T @ up)
            # Residual action ranges used in the insertion experiment.
            np.clip(self.bias, -0.075, 0.075, out=self.bias)
            np.clip(self.spin, -0.30, 0.30, out=self.spin)
        ramp = ease(elapsed / 86)
        angle = 0.96 * self.tilt + np.array([0.0, 0.0, np.deg2rad(m.turn_deg)])
        wrist = Rotation.from_rotvec(self.spin + ramp * angle).as_matrix() @ self.relative
        self.table += 0.13 * (P.T @ tote - self.table)
        # Lead by 15 control ticks to account for the response to a moving reference.
        origin = self.path(elapsed + 15.0 * ramp) + self.bias - wrist @ self.lever
        self.grip += m.rate * (self.table + P.T @ A @ origin - self.grip)
        self.rotation = interpolate(self.rotation, Rotation.from_matrix(P.T @ A @ wrist), m.rate)

    def command(self, i: int, nominal: BodyTarget, view: View) -> BodyTarget:
        target = super().command(i, nominal, view)
        if i < self.begin:
            return target
        hand = self.segment.hand
        assert hand is not None
        e = self.segment.ticks
        target = replace(target, execution_id=nominal.execution_id + "-seat")
        if i >= e["retract"]:
            return target
        dt = i - e["release"]
        if dt < -8:
            assert isinstance(view, InHand)
            self.track(i, view, hand)
        blend = ease((e["retract"] - i) / 105)
        assert target.wrists is not None and target.wrist_quat is not None
        p, q = target.wrists.copy(), target.wrist_quat.copy()
        old = Rotation.from_quat(q[hand], scalar_first=True)
        desired = interpolate(old, self.rotation, blend)
        origin = p[hand] + old.apply(PIVOT)
        aim = self.grip.copy()
        aim[2] += self.motion.lift_m * ease((dt - self.motion.lift_start) / 56)
        p[hand] = origin + blend * (aim - origin) - desired.apply(PIVOT)
        q[hand] = desired.as_quat(scalar_first=True)
        openings = list(target.openings)
        if self.motion.open_lead and -self.motion.open_lead <= dt < 147:
            # Release the chamber, then spread the fingers above the neighbouring pumps.
            gap = self.motion.opening
            openings[hand] = gap + (1 - gap) * ease((dt - 121) / 26)
        elif dt >= 0 and i < e["clear"]:
            openings[hand] = self.motion.opening
        pitch = target.pitch + self.motion.pitch_rad * blend * ease((i - self.begin) / 63)
        return replace(
            target, wrists=p, wrist_quat=q, pitch=pitch, openings=(openings[0], openings[1])
        )


def place_from(
    pickup: Follower,
    targets: list[BodyTarget | None],
    motion: Seat | Insertion | None,
    *,
    reference: Reach | None = None,
) -> Follower:
    """Hand off the existing servo correction at the top of the lift."""
    if motion is None:
        return pickup
    assert isinstance(pickup.style, Reach)
    style = reference or pickup.style
    action: Follower
    if isinstance(motion, Seat):
        action = Place(pickup.segment, targets, style, motion)
    else:
        action = Lower(pickup.segment, targets, style, motion)
    action.correction = pickup.correction.copy()
    action.aim = pickup.aim.copy()
    return action
