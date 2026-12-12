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

"""Measured support transitions and slip; no inference from commanded motion."""

from collections.abc import Sequence
from dataclasses import dataclass
from itertools import pairwise
import math

import mujoco
import numpy as np
from numpy.typing import NDArray
from scipy.signal import butter, sosfiltfilt


@dataclass(frozen=True)
class GaitSample:
    time: float
    loaded: bool
    normal_force: tuple[float, float]
    contact_speed: tuple[float, float]
    clearance: tuple[float, float]
    # Force-weighted downward speed of contacting points before integration.
    # Older recordings contain only tangential velocities.
    downward_speed: tuple[float, float] | None = None


@dataclass(frozen=True)
class GaitResult:
    loaded_seconds: float
    loaded_steps: tuple[int, int]
    swing_clearance: tuple[float, float]
    loaded_slip_distance: tuple[float, float]
    peak_loaded_slip_speed: float


def measure_gait(
    samples: Sequence[GaitSample],
    *,
    contact_force: float = 10.0,
    max_gap: float = 0.021,
    minimum_swing_seconds: float = 0.08,
    minimum_clearance: float = 0.015,
) -> GaitResult:
    """Count complete loaded stance/swing/stance transitions for each foot.

    Slip integrates contact-point speed while supported and carrying. Clearance
    belongs to completed loaded swings, so raising a foot once or dropping the
    load cannot count as walking. Thresholds belong to the evaluation protocol.
    """
    previous: GaitSample | None = None
    contact = [False, False]
    swing: list[float | None] = [None, None]
    takeoff = [0.0, 0.0]
    steps = [0, 0]
    clearance = [0.0, 0.0]
    slip = [0.0, 0.0]
    duration = peak = 0.0
    for sample in samples:
        if (
            not all(
                math.isfinite(x)
                for x in (
                    sample.time,
                    *sample.normal_force,
                    *sample.contact_speed,
                    *sample.clearance,
                )
            )
            or min(*sample.normal_force, *sample.contact_speed) < 0
        ):
            raise ValueError("Invalid gait observation")
        dt = 0.0 if previous is None else sample.time - previous.time
        if previous is not None and not 0 < dt <= max_gap + 1e-9:
            raise ValueError("Missing or nonmonotonic gait observations")
        if previous is not None and previous.loaded and sample.loaded:
            duration += dt
        for foot in range(2):
            supported = sample.normal_force[foot] >= contact_force
            if not sample.loaded:
                swing[foot] = None
            elif previous is not None and previous.loaded:
                if contact[foot] and not supported:
                    swing[foot] = sample.clearance[foot]
                    takeoff[foot] = sample.time
                elif swing[foot] is not None:
                    height = swing[foot]
                    assert height is not None
                    height = max(height, sample.clearance[foot])
                    swing[foot] = height
                    if supported:
                        steps[foot] += int(
                            sample.time - takeoff[foot] + 1e-9 >= minimum_swing_seconds
                            and height >= minimum_clearance
                        )
                        clearance[foot] = max(clearance[foot], height)
                        swing[foot] = None
                if supported and contact[foot]:
                    slip[foot] += (
                        dt * (sample.contact_speed[foot] + previous.contact_speed[foot]) / 2
                    )
                    peak = max(peak, sample.contact_speed[foot])
            contact[foot] = supported
        previous = sample
    return GaitResult(
        duration, (steps[0], steps[1]), (clearance[0], clearance[1]), (slip[0], slip[1]), peak
    )


@dataclass(frozen=True)
class PathMetrics:
    """Cartesian motion of one point, in metres and seconds."""

    duration_s: float
    length_m: float
    peak_acceleration_m_s2: float
    peak_jerk_m_s3: float
    peak_jerk_time_s: float
    jerk_rms_m_s3: float
    jerk_rms_lowpass_m_s3: float
    sample_rate_hz: float
    cutoff_hz: float


def measure_path(
    time: NDArray[np.float64], xyz: NDArray[np.float64], *, cutoff_hz: float = 6.0
) -> PathMetrics:
    """Measure raw motion and its slow component at a fixed sampling rate.

    Center derivative times between samples. A third-order Butterworth
    applied both ways is for *offline reporting* only. It never feeds back
    into the policy. Always compare at the same sample rate and bandwidth.
    """
    if (
        time.ndim != 1
        or xyz.shape != (time.size, 3)
        or time.size < 16
        or not np.isfinite(xyz).all()
        or not np.isfinite(time).all()
    ):
        raise ValueError("Expected at least 16 finite time and XYZ samples")
    dt = float((time[-1] - time[0]) / (time.size - 1))
    if dt <= 0 or not np.allclose(np.diff(time), dt, atol=1.0e-7, rtol=1.0e-5):
        raise ValueError("Velocity and jerk require a contiguous uniform clock")
    rate = 1.0 / dt
    if not 0 < cutoff_hz < 0.5 * rate:
        raise ValueError("Cutoff must be below half the sample rate")

    def magnitude(points: NDArray[np.float64], order: int) -> NDArray[np.float64]:
        return np.asarray(
            np.linalg.norm(np.diff(points, n=order, axis=0), axis=1) / dt**order, dtype=np.float64
        )

    def rms(values: NDArray[np.float64]) -> float:
        return float(np.sqrt(np.mean(np.square(values))))

    filtered = sosfiltfilt(butter(3, cutoff_hz, fs=rate, output="sos"), xyz, axis=0)
    jerk = magnitude(xyz, 3)
    peak = int(np.argmax(jerk))
    return PathMetrics(
        duration_s=float(time[-1] - time[0]),
        length_m=float(np.sum(magnitude(xyz, 1)) * dt),
        peak_acceleration_m_s2=float(np.max(magnitude(xyz, 2))),
        peak_jerk_m_s3=float(jerk[peak]),
        peak_jerk_time_s=float((time[peak] + time[peak + 3]) / 2),
        jerk_rms_m_s3=rms(jerk),
        jerk_rms_lowpass_m_s3=rms(magnitude(filtered, 3)),
        sample_rate_hz=rate,
        cutoff_hz=cutoff_hz,
    )


@dataclass(frozen=True)
class FootPlacement:
    """One prescribed swing and its measured outcome for a single foot."""

    target_time_s: float
    target_xy_m: tuple[float, float]
    touchdown_time_s: float | None
    error_xy_m: tuple[float, float] | None
    peak_clearance_m: float
    unloaded_s: float
    extra_touchdowns_s: tuple[float, ...]
    peak_extra_contact_n: float


def measure_foot_placement(
    samples: Sequence[GaitSample],
    foot: int,
    desired: NDArray[np.float64],
    actual: NDArray[np.float64],
    *,
    ankle_height_m: float,
    contact_force_n: float = 10.0,
    clearance_m: float = 0.015,
    minimum_swing_s: float = 0.08,
    max_gap_s: float = 0.021,
) -> list[FootPlacement]:
    """Match planned lifts to measured support changes, never the other foot.

    Partition each foot's signal halfway between successive planned lifts.
    Contact loss must be continuous and followed by a landing. A scuff or
    slide through the target remains a missed step. Keep misses in the list.
    """
    n = len(samples)
    if (
        foot not in (0, 1)
        or not n
        or desired.shape != (n, 3)
        or actual.shape != (n, 3)
        or not np.isfinite(desired).all()
        or not np.isfinite(actual).all()
        or not np.isfinite(
            [ankle_height_m, contact_force_n, clearance_m, minimum_swing_s, max_gap_s]
        ).all()
        or min(contact_force_n, clearance_m, minimum_swing_s, max_gap_s) <= 0
    ):
        raise ValueError("Expected one foot and finite foot poses for every contact sample")
    t = np.array([s.time for s in samples])
    force = np.array([s.normal_force[foot] for s in samples])
    height = np.array([s.clearance[foot] for s in samples])
    if (
        not np.isfinite([t, force, height]).all()
        or np.any(np.diff(t) <= 0)
        or np.any(np.diff(t) > max_gap_s)
    ):
        raise ValueError("Missing or invalid foot measurement")

    def intervals(mask: NDArray[np.bool_]) -> list[tuple[int, int]]:
        boundaries = np.flatnonzero(np.diff(mask.astype(np.int8), prepend=0, append=0))
        return [(int(i), int(j)) for i, j in boundaries.reshape(-1, 2)]

    swings = intervals(desired[:, 2] > ankle_height_m + 0.002)
    steps = []
    for index, (start, end) in enumerate(swings):
        lo = (swings[index - 1][1] + start) // 2 if index else 0
        hi = (end + swings[index + 1][0]) // 2 if index + 1 < len(swings) else n
        k = min(end, n - 1)
        # Compare with the commanded stance point after swing completion.
        goal = min(k + max(0, (hi - k) // 2), n - 1)
        intervals_off = [
            (lo + a, lo + b)
            for a, b in intervals(force[lo:hi] < contact_force_n)
            if lo + a < end and lo + b > start
        ]
        landings: list[int] = []
        peak = seconds = 0.0
        for a, b in intervals_off:
            duration = float(t[min(b, n - 1)] - t[a])
            high = float(np.max(height[a:b]))
            peak = max(peak, high)
            seconds = max(seconds, duration)
            if (
                a > 0
                and b < hi
                and end < n
                and force[a - 1] >= contact_force_n
                and duration + 1e-9 >= minimum_swing_s
                and high >= clearance_m
            ):
                landings.append(b)
        # One planned step can contain two distinct swings. Match the last
        # landing to the footprint but expose every earlier impact too.
        touchdown = landings[-1] if landings else None
        extra = tuple(float(t[j]) for j in landings[:-1])
        peak_extra = max(
            (float(force[i:j].max()) for i, j in pairwise(landings)),
            default=0.0,
        )
        error = actual[touchdown, :2] - desired[goal, :2] if touchdown is not None else None
        steps.append(
            FootPlacement(
                target_time_s=float(t[k]),
                target_xy_m=(float(desired[goal, 0]), float(desired[goal, 1])),
                touchdown_time_s=None if touchdown is None else float(t[touchdown]),
                error_xy_m=None if error is None else (float(error[0]), float(error[1])),
                peak_clearance_m=peak,
                unloaded_s=seconds,
                extra_touchdowns_s=extra,
                peak_extra_contact_n=peak_extra,
            )
        )
    return steps


@dataclass(frozen=True)
class Landing:
    """Observed crossing of the ground force threshold following an unloaded interval."""

    time_s: float
    unloaded_s: float
    clearance_m: float
    downward_m_s: float
    peak_force_n: float
    normal_impulse_ns: float
    slip_m: float
    support_loss_s: float
    observed_s: float


def measure_landings(
    samples: Sequence[GaitSample],
    foot: int,
    *,
    timestep_s: float,
    contact_n: float = 10,
    min_air_s: float = 0.08,
    window_s: float = 0.05,
) -> list[Landing]:
    """Report actual landing transients independently of planned step credit.

    Include low-clearance shuffles and contact loss within the impact window.
    The final window can be shorter when a trial stops. Solved forces apply
    over the interval starting at the timestamp, so integrate with a hold.
    """
    if (
        foot not in (0, 1)
        or not 0 < timestep_s <= 0.005
        or not 0 < window_s <= min_air_s
        or not math.isfinite(min_air_s)
        or not 0 < contact_n < math.inf
    ):
        raise ValueError("Invalid landing limits or foot index")
    window = round(window_s / timestep_s)
    if not window or abs(window * timestep_s - window_s) > 1e-8:
        raise ValueError("Use a whole number of solver intervals per impact window")
    landings = []
    last = -1
    for i, sample in enumerate(samples):
        if i and abs(sample.time - samples[i - 1].time - timestep_s) > 1e-8:
            raise ValueError("A landing requires contiguous physics samples")
        force, slip = sample.normal_force[foot], sample.contact_speed[foot]
        if (
            sample.downward_speed is None
            or not math.isfinite(sample.time)
            or not math.isfinite(sample.clearance[foot])
            or not all(0 <= v < math.inf for v in (force, slip, sample.downward_speed[foot]))
        ):
            raise ValueError("Missing or invalid landing observation")
        if force < contact_n:
            continue
        air = (i - last - 1) * timestep_s
        if last >= 0 and air + 1e-9 >= min_air_s:
            observed = samples[i : i + window]
            forces = [s.normal_force[foot] for s in observed]
            landings.append(
                Landing(
                    time_s=sample.time,
                    unloaded_s=air,
                    clearance_m=max(s.clearance[foot] for s in samples[last + 1 : i]),
                    downward_m_s=sample.downward_speed[foot],
                    peak_force_n=max(forces),
                    normal_impulse_ns=sum(forces) * timestep_s,
                    slip_m=sum(
                        s.contact_speed[foot] for s in observed if s.normal_force[foot] >= contact_n
                    )
                    * timestep_s,
                    support_loss_s=sum(f < contact_n for f in forces) * timestep_s,
                    observed_s=len(observed) * timestep_s,
                )
            )
        last = i
    return landings


class GaitObserver:
    """Solved contacts against static world geometry, with explicit flat floor.

    Foot clearance uses conservative collision-geometry bounding boxes. Slip is
    the tangential speed at each loaded contact point, not ankle-origin speed;
    it therefore does not mislabel rolling about a stationary contact as slip.
    """

    def __init__(self, model: mujoco.MjModel, feet: tuple[str, str], *, floor_z: float) -> None:
        self.model = model
        self.floor_z = floor_z
        self.geoms: list[list[int]] = []
        for name in feet:
            bodies = {model.body(name).id}
            for body in range(model.nbody):
                if int(model.body_parentid[body]) in bodies:
                    bodies.add(body)
            geoms = [
                g
                for g in range(model.ngeom)
                if int(model.geom_bodyid[g]) in bodies
                and (model.geom_contype[g] or model.geom_conaffinity[g])
            ]
            if not geoms:
                raise ValueError(f"No foot collision geometry for {name}")
            self.geoms.append(geoms)

    def sample(
        self, data: mujoco.MjData, *, loaded: bool, solve_start: float | None = None
    ) -> GaitSample:
        forces = [0.0, 0.0]
        downward = [0.0, 0.0]
        speeds = [0.0, 0.0]
        for index, contact in enumerate(data.contact):
            for foot, geoms in enumerate(self.geoms):
                pair = [int(g) for g in contact.geom]
                if not any(g in geoms for g in pair):
                    continue
                own = pair[0] if pair[0] in geoms else pair[1]
                other = pair[1] if own == pair[0] else pair[0]
                if self.model.body_weldid[self.model.geom_bodyid[other]] != 0:
                    continue
                wrench = np.zeros(6)
                mujoco.mj_contactForce(self.model, data, index, wrench)
                force = max(0.0, float(wrench[0]))
                body = int(self.model.geom_bodyid[own])
                velocity = np.zeros(6)
                mujoco.mj_objectVelocity(
                    self.model, data, mujoco.mjtObj.mjOBJ_XBODY, body, velocity, 0
                )
                point_velocity = velocity[3:] + np.cross(
                    velocity[:3], contact.pos - data.xpos[body]
                )
                normal = contact.frame[:3]
                tangent = point_velocity - normal * np.dot(point_velocity, normal)
                forces[foot] += force
                speeds[foot] += force * float(np.linalg.norm(tangent))
                downward[foot] += force * max(0.0, -float(point_velocity[2]))
        clearance = []
        for geoms in self.geoms:
            bottoms = []
            for geom in geoms:
                rotation = data.geom_xmat[geom].reshape(3, 3)
                bounds = self.model.geom_aabb[geom]
                centre = data.geom_xpos[geom] + rotation @ bounds[:3]
                bottoms.append(float(centre[2] - np.abs(rotation[2]) @ bounds[3:]))
            clearance.append(min(bottoms) - self.floor_z)
        return GaitSample(
            float(data.time) if solve_start is None else solve_start,
            loaded,
            (forces[0], forces[1]),
            (
                speeds[0] / forces[0] if forces[0] else 0.0,
                speeds[1] / forces[1] if forces[1] else 0.0,
            ),
            (clearance[0], clearance[1]),
            (
                downward[0] / forces[0] if forces[0] else 0.0,
                downward[1] / forces[1] if forces[1] else 0.0,
            ),
        )
