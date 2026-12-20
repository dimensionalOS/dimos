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

"""Object-relative wrist references for the six-bottle delivery example.

The recorded motion supplies timing and feed-forward body commands. This
module only consumes relative pose observations. It has no simulator access.
All distances are metres. Rotations map local column vectors into a common
gravity-aligned frame. Hands are in left, right order.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import overload

import numpy as np
from numpy.typing import NDArray
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation

from dimos.robot.unitree.g1.body_reference import BodyTarget
from dimos.robot.unitree.g1.carry import ACTION_STRIDE, GRIP_PIVOT_M

Array = NDArray[np.float64]
# Local XY aim and height at which to open. The two rows share a narrow lip.
POCKETS = np.array(
    [
        [0.085, 0.039, 0.028],
        [-0.085, 0.039, 0.030],
        [0, 0.038, 0.095],
        [-0.011, -0.039, 0.078],
        [0.082, -0.036, 0.090],
        [-0.088, -0.036, 0.084],
    ]
)
PIVOT = [GRIP_PIVOT_M, 0.0, 0.0]


@dataclass(frozen=True)
class View:
    """A reach needs one wrist-to-base vector. A lift needs both rim vectors.

    During placement use the carried base relative to the tote instead.
    Absolute map coordinates are unnecessary. The robot's orientation maps
    wrist corrections back into the pelvis frame used by BodyTarget.
    """

    pelvis: Array
    wrists_from_load: Array
    bottle_from_tote: Array
    tote_rotation: Array


@dataclass(frozen=True)
class Segment:
    """One part of the teaching motion, indexed at the controller rate."""

    index: int
    start: int
    stop: int
    hand: int | None
    ticks: dict[str, int]
    grips: Array
    placed: Array


@dataclass(frozen=True)
class Reach:
    """Parameters varied during rehearsal of a pick and placement."""

    forward_m: float | None = None
    depth_m: float | None = None
    smooth_ticks: float = 0.0
    pitch_deg: float = 0.0
    lean_rad: float = 0.0
    gain: float = 0.45
    vertical: float = 0.0
    pocket: float = 0.0
    insertion: float = 0.0
    close_lead: int = 22
    step_mps: float = 0.0
    step_ticks: int = 0
    lateral_shift_m: float = 0.0
    height_shift_m: float = 0.0


@dataclass(frozen=True)
class Pinch:
    """Two-handed rim alignment before switching to the carry reference."""

    vertical: float = 0.25
    gain: float = 0.45


@overload
def ease(value: Array) -> Array: ...


@overload
def ease(value: float) -> float: ...


def ease(value: Array | float) -> Array | float:
    x: Array | float = np.clip(value, 0.0, 1.0)
    return x * x * (3 - 2 * x)


class Follower:
    """Replay one segment with a 10 Hz outer loop and a 50 Hz command filter."""

    def __init__(
        self, segment: Segment, targets: list[BodyTarget | None], style: Reach | Pinch
    ) -> None:
        self.segment = segment
        self.style = style
        self.correction = np.zeros((2, 3))
        self.aim = np.zeros_like(self.correction)
        self.grips = segment.grips
        self.placed = segment.placed
        if isinstance(style, Reach):
            self._prepare_reach(targets, style)

    def _prepare_reach(self, targets: list[BodyTarget | None], style: Reach) -> None:
        segment = self.segment
        hand = segment.hand
        assert hand is not None
        e = segment.ticks
        self.first = e["over"]
        self.last = e["done"]
        rows = targets[self.first : self.last]
        p = np.array(
            [row.wrists[hand] for row in rows if row is not None and row.wrists is not None]
        )
        q = np.array(
            [row.wrist_quat[hand] for row in rows if row is not None and row.wrist_quat is not None]
        )
        t = np.arange(self.first, self.last)
        self.grips = segment.grips.copy()
        self.placed = segment.placed.copy()
        active = slice(self.first - segment.start, self.last - segment.start)
        grip = self.grips[active, hand]
        placement = self.placed[active]
        mix = ease(np.minimum((t - self.first - 30) / 90, (e["move"] + 55 - t) / 110))
        self.finish = e["lower"] + 130
        self.move = e["move"] + 60
        if style.smooth_ticks:
            # Put all nominal quaternions on one hemisphere before filtering.
            def smooth(a: Array) -> Array:
                return np.asarray(
                    gaussian_filter1d(a, style.smooth_ticks, axis=0, mode="nearest"), dtype=float
                )

            p = smooth(p)
            q = smooth(np.where(q[:, :1] < 0, -q, q))
            grip[:] = smooth(grip)
            placement[:] = smooth(placement)
            mix = ease(np.minimum((t - self.first - 25) / 90, (e["move"] + 75 - t) / 130))
            self.finish = e["close"] - style.close_lead
            self.move = e["move"] + 45
        if style.forward_m is not None:
            grip[:, :2] = [style.forward_m, 0.0]
        if style.depth_m is not None:
            grip[:, 2] += ease((t - e["close"] + 100) / 70) * (style.depth_m - grip[:, 2])
        # Fitted transverse and vertical offsets follow the pick ramp.
        grip[:, 1:] += ease((t - (e["lower"] - 155)) / 140)[:, None] * (
            style.lateral_shift_m,
            style.height_shift_m,
        )
        # Blend toward the pocket over the traverse, before entering the tote.
        offset = POCKETS[segment.index] - placement[e["release"] - self.first]
        if not style.smooth_ticks:
            offset[2] = 0.0
        placement += ease((t - e["move"] - 35) / 150)[:, None] * offset * style.pocket
        if style.pitch_deg or style.smooth_ticks:
            wrist = Rotation.from_quat(q, scalar_first=True)
            turned = Rotation.from_euler("y", mix[:, None] * style.pitch_deg, degrees=True) * wrist
            p += wrist.apply(PIVOT) - turned.apply(PIVOT)
            q = turned.as_quat(scalar_first=True)
        self.positions = p
        self.rotations = q
        self.lean = mix * style.lean_rad

    def _correct(self, i: int, view: View) -> None:
        s = self.segment
        e = s.ticks
        a = self.style
        j = i - s.start
        if isinstance(a, Pinch):
            if e["tote_lower"] - 135 <= i < e["tote_close"] - 25:
                error = self.grips[j] @ view.tote_rotation.T - view.wrists_from_load
                self.aim = self.correction + a.gain * error * np.array([1.0, 1.0, a.vertical])
            elif i >= e["tote_lift"] + 20:
                self.aim = self.correction * 0.88
        else:
            h = s.hand
            assert h is not None
            if e["lower"] - 85 <= i < self.finish:
                error = self.grips[j, h] - view.wrists_from_load[h]
                self.aim[h] = self.correction[h] + a.gain * error * np.array([1.0, 1.0, a.vertical])
            elif self.move <= i < e["release"] - 30:
                error = view.tote_rotation @ self.placed[j] - view.bottle_from_tote
                self.aim[h] = self.correction[h] + a.gain * error * np.array(
                    [1.0, 1.0, a.insertion]
                )
            elif i >= e["retract"]:
                self.aim[h] = 0.0
        # Same residual action range as the first-grasp experiment.
        np.clip(self.aim, -0.09, 0.09, out=self.aim)

    def command(self, i: int, nominal: BodyTarget, view: View) -> BodyTarget:
        assert nominal.wrists is not None and nominal.wrist_quat is not None
        if i % ACTION_STRIDE == 0:
            self._correct(i, view)
        self.correction += 0.13 * (self.aim - self.correction)
        p = nominal.wrists.copy()
        q = nominal.wrist_quat
        pitch = nominal.pitch
        drive = nominal.drive
        openings = list(nominal.openings)
        a = self.style
        if isinstance(a, Reach):
            h = self.segment.hand
            assert h is not None
            if self.first <= i < self.last:
                n = i - self.first
                p[h] = self.positions[n]
                q = q.copy()
                q[h] = self.rotations[n]
                pitch += self.lean[n]
                if a.smooth_ticks and i <= self.segment.ticks["close"]:
                    openings[h] = 1.0
            if 115 <= i < 115 + a.step_ticks:
                drive = np.array([a.step_mps, 0.0, 0.0])
        return replace(
            nominal,
            wrists=p + self.correction @ view.pelvis,
            wrist_quat=q,
            pitch=pitch,
            drive=drive,
            openings=(openings[0], openings[1]),
        )
