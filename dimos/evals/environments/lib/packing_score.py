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


"""Independent solve-by-solve audit for loading and transporting an open tote.

Only the evaluator sees body identities, applied forces and simulator geometry.
Use the same audit on the original rollout and on an independent free-running
replay of the actuator tape. There is no pose correction during replay.
"""

from collections.abc import Sequence
from enum import IntEnum
import hashlib
from typing import Any

import mujoco
import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict, Field, model_validator
from scipy.spatial.transform import Rotation
from typing_extensions import Self

from dimos.control.policy_record import PolicyCommandRecord
from dimos.control.sonic.sonic_pipeline import SONIC_KD, SONIC_KP
from dimos.control.tasks.g1_anchor_task.profile import PD_GAINS_SHA256
from dimos.evals.environments.lib.g1_effort import pd_demand
from dimos.evals.environments.lib.g1_plant import DEX1_PADS
from dimos.evals.environments.lib.gait import (
    GaitObserver,
    GaitSample,
    measure_gait,
    measure_landings,
)
from dimos.hardware.end_effectors.unitree.dex1.base import Dex1Config
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.motion_reference import CONTROL_RATE, JOINT_NAMES
from dimos.robot.unitree.g1.packing import PackingSite

Array = NDArray[np.float64]
FEET = ("main/left_ankle_roll_link", "main/right_ankle_roll_link")


class PackingBodies(BaseModel):
    """Names of the free bodies and physical support faces in the reviewed scene."""

    model_config = ConfigDict(frozen=True, extra="forbid")
    tote: str
    bottom: str
    loose: str
    packed: tuple[str, ...] = Field(min_length=5, max_length=5)
    source: str
    destination: str
    floor: str

    @property
    def loads(self) -> tuple[str, ...]:
        return self.tote, self.loose, *self.packed

    @model_validator(mode="after")
    def distinct(self) -> Self:
        if (
            len(set(self.loads)) != 7
            or len({self.bottom, self.source, self.destination, self.floor}) != 4
        ):
            raise ValueError("Grading requires seven distinct bodies and four support faces")
        return self


class _Force(IntEnum):
    LEFT_FOOT = 0
    RIGHT_FOOT = 1
    FIXTURE = 2
    ROBOT_LOAD = 3
    TOTE_SOURCE = 4
    TOTE_DESTINATION = 5
    BOTTLE_SOURCE = 6
    UNEXPECTED_SUPPORT = 7
    PALM = 8
    BOTTLE = 9  # two pads per hand, in DEX1_PADS order
    TOTE = 13  # four pad channels
    BOTTOM = 17  # six bottle channels
    OTHER_BODY = 23
    HAND_BASE_UP = 24
    BOTTLE_OTHER = 25
    COUNT = 26


def _channels(model: mujoco.MjModel, names: PackingBodies) -> NDArray[np.uint8]:
    """Build a symmetric table once. A contact can contribute to several measurements."""
    table = np.zeros((model.ngeom, model.ngeom, int(_Force.COUNT)), dtype=np.uint8)

    def geoms(body: str) -> list[int]:
        return [int(i) for i in np.flatnonzero(model.geom_bodyid == model.body(body).id)]

    def mark(a: Sequence[int], b: Sequence[int], column: int, value: int = 1) -> None:
        table[np.ix_(a, b, [column])] = value
        table[np.ix_(b, a, [column])] = value

    root = model.body("main/pelvis").id
    robot = np.flatnonzero(model.body_rootid[model.geom_bodyid] == root).tolist()
    world = np.flatnonzero(model.body_weldid[model.geom_bodyid] == 0).tolist()
    tote, loose, *others = [geoms(body) for body in names.loads]
    bottles = [loose, *others]
    load = tote + [geom for bottle in bottles for geom in bottle]
    floor, source, receiver, base = (
        [model.geom(g).id] for g in (names.floor, names.source, names.destination, names.bottom)
    )
    if base[0] not in tote or not set(floor + source + receiver).issubset(world):
        raise ValueError("Support faces do not belong to the declared bodies")
    mark(robot, world, _Force.FIXTURE)
    for i, foot in enumerate(FEET):
        mark(geoms(foot), floor, i)
        mark(geoms(foot), floor, _Force.FIXTURE, 0)
    mark(load, robot, _Force.ROBOT_LOAD)
    mark(robot, loose, _Force.BOTTLE_OTHER)
    mark(load, robot, _Force.OTHER_BODY)
    mark(world, load, _Force.UNEXPECTED_SUPPORT)
    mark(source, loose, _Force.BOTTLE_SOURCE)
    mark(source, loose, _Force.UNEXPECTED_SUPPORT, 0)
    for support, index in ((source, _Force.TOTE_SOURCE), (receiver, _Force.TOTE_DESTINATION)):
        mark(support, tote, index)
        mark(support, tote, _Force.UNEXPECTED_SUPPORT, 0)
    for i, body in enumerate(DEX1_PADS):
        fingers = geoms(body)
        mark(fingers, tote, _Force.TOTE + i)
        mark(fingers, tote, _Force.OTHER_BODY, 0)
        mark(fingers, loose, _Force.BOTTLE + i)
        mark(fingers, loose, _Force.BOTTLE_OTHER, 0)
    for side in ("left", "right"):
        palm = geoms(f"main/{side}_hand/base")
        mark(palm, tote, _Force.PALM)
        mark(palm, tote, _Force.OTHER_BODY, 0)
    for i, bottle in enumerate(bottles):
        mark(bottle, base, _Force.BOTTOM + i)
    return table


def _pickup_forces(
    pads: Array, other: Array, airborne: NDArray[np.bool_]
) -> tuple[Array, Array, str | None]:
    """Lock the first airborne pinch using solver contacts alone.

    Never pool two hands, switch the credited pair mid-flight or hide help
    from the other hand. Without two pads on one hand there is no pickup.
    """
    pairs = pads.reshape(-1, 2, 2)
    forces = pairs.min(axis=2)
    pinch = np.flatnonzero(airborne & (forces.max(axis=1) >= 1.0))
    if not len(pinch):
        return np.zeros_like(other), other + pads.sum(axis=1), None
    hand = int(forces[pinch[0]].argmax())
    assistance = other + pairs[:, 1 - hand].sum(axis=1)
    return forces[:, hand], assistance, ("left", "right")[hand]


def _withdrawal(
    phases: list[str], xy: Array, goal: Array, supported: NDArray[np.bool_], dt: float
) -> dict[str, Any] | None:
    """Measure the effect of removing the open fingers independently of the landing."""
    indices = np.flatnonzero(np.asarray(phases) == "withdraw")
    if not len(indices):
        return None
    start, end = xy[indices[0]], xy[indices[-1]]
    return {
        "supported_at_start": bool(supported[indices[0]]),
        "start_error_m": float(np.linalg.norm(start - goal)),
        "end_error_m": float(np.linalg.norm(end - goal)),
        "displacement_m": (end - start).tolist(),
        "unsupported_s": float(np.count_nonzero(~supported[indices]) * dt),
    }


def _tilt(poses: Array) -> Array:
    cosine = 1 - 2 * (poses[..., 4] ** 2 + poses[..., 5] ** 2)
    return np.asarray(np.rad2deg(np.arccos(np.clip(cosine, -1, 1))), dtype=np.float64)


def _longest(mask: NDArray[np.bool_]) -> int:
    borders = np.flatnonzero(np.diff(np.r_[False, mask, False].astype(int)))
    return int(np.diff(borders)[::2].max(initial=0))


def finger_actuators(model: mujoco.MjModel, side: str) -> NDArray[np.intp]:
    """Ordered, independently force-limited slides on one coupled Dex1."""
    ids = []
    for number in (1, 2):
        joint = model.joint(f"main/{side}_hand/finger_{number}_joint").id
        matches = np.flatnonzero(
            (model.actuator_trntype == 0) & (model.actuator_trnid[:, 0] == joint)
        )
        if len(matches) != 1 or model.jnt_actfrclimited[joint]:
            raise ValueError(f"Need one force-limited drive on each {side} finger")
        ids.append(matches[0])
    actuators = np.array(ids, dtype=np.intp)
    lo, hi = model.actuator_forcerange[actuators].T
    if not (
        np.all(model.actuator_forcelimited[actuators])
        and np.all(model.actuator_gear[actuators, 0] == 1)
        and np.all(model.actuator_gaintype[actuators] == 0)
        and np.all(model.actuator_biastype[actuators] == 1)
        and np.all(model.actuator_dyntype[actuators] == 0)
        and np.all(hi > 0)
        and np.isfinite(hi).all()
        and np.array_equal(lo, -hi)
    ):
        raise ValueError(f"Check the {side} Dex1 drive law and symmetric finger limits")
    return actuators


class _FingerAudit:
    """Measure finger saturation at the actuator. Pad contact loads are separate."""

    def __init__(self, model: mujoco.MjModel) -> None:
        self.ids = np.concatenate([finger_actuators(model, s) for s in ("left", "right")])
        self.cap = model.actuator_forcerange[self.ids, 1]
        # Sim2 installs gains at command time. Retain views, not values
        # gathered before the first motor command.
        self._gain = model.actuator_gainprm
        self._bias = model.actuator_biasprm
        limited = model.actuator_ctrllimited[self.ids].astype(bool)
        bounds = model.actuator_ctrlrange[self.ids]
        self.low = np.where(limited, bounds[:, 0], -np.inf)
        self.high = np.where(limited, bounds[:, 1], np.inf)
        self.peak = np.zeros(4)
        self.saturated = np.zeros(4, dtype=np.int64)

    def observe(self, data: mujoco.MjData) -> None:
        target = np.clip(data.ctrl[self.ids], self.low, self.high)
        gain = self._gain[self.ids, 0]
        offset, kp, kd = self._bias[self.ids, :3].T
        force = (
            gain * target
            + offset
            + kp * data.actuator_length[self.ids]
            + kd * data.actuator_velocity[self.ids]
        )
        actual = data.actuator_force[self.ids]
        if not np.max(np.abs(actual - np.clip(force, -self.cap, self.cap))) < 1e-7:
            raise ValueError("Unexpected Dex1 actuator effort")
        self.saturated += np.abs(force) > self.cap + 1e-5
        self.peak = np.maximum(self.peak, np.abs(actual))

    def report(self) -> dict[str, Any]:
        return {
            f"{side}_{i + 1}": dict(
                limit_n=float(self.cap[k]),
                peak_n=float(self.peak[k]),
                limited_solves=int(self.saturated[k]),
            )
            for k, (side, i) in enumerate((("left", 0), ("left", 1), ("right", 0), ("right", 1)))
        }


class _DriveAudit:
    """Compare issued targets with feedback and the unclipped body load at every solve.

    Finger shaft limits belong to the Dex1 drive, outside this body-only check.
    A clean result cannot establish anything about transport or activation.
    """

    def __init__(self, model: mujoco.MjModel) -> None:
        self.body = np.array([model.actuator(f"main/{name}").id for name in JOINT_NAMES])
        joints = np.array([model.joint(f"main/{name}").id for name in JOINT_NAMES])
        # Only for direct unit-gear drives with the force limit on the joint.
        # actuator_force is then the requested force before joint clipping.
        if (
            not np.all(model.actuator_trntype[self.body] == 0)
            or not np.array_equal(model.actuator_trnid[self.body, 0], joints)
            or not np.all(model.actuator_gear[self.body, 0] == 1)
            or model.actuator_forcelimited[self.body].any()
            or model.actuator_ctrllimited[self.body].any()
            or not model.jnt_actfrclimited[joints].all()
        ):
            raise ValueError("Body drive audit needs direct actuators with joint force limits")
        lo, hi = model.jnt_actfrcrange[joints].T
        if not (np.all(hi > 0) and np.isfinite(hi).all() and np.array_equal(lo, -hi)):
            raise ValueError("Missing or asymmetric G1 body effort limits")
        self.limits = hi
        self.dofs = model.jnt_dofadr[joints]
        self.commands = 0
        self.outside = 0
        self.peak_error = 0.0
        self.peak_preview = 0.0
        self.solves = 0
        self.clipped = 0
        self.peak = 0.0
        self.worst: str | None = None
        self.second: float | None = None
        self._max_diff = 0.0

    def preview(self, state: JointState, command: MotorCommandArray) -> None:
        if (
            list(state.name) != list(G1_JOINT_NAMES)
            or not abs(state.ts - command.timestamp) <= 1e-6
        ):
            raise ValueError("Body drive preview needs matching feedback at issue time")
        fields = np.asarray(
            (
                command.q,
                command.dq,
                command.kp,
                command.kd,
                command.tau,
                state.position,
                state.velocity,
            ),
            dtype=np.float64,
        )
        if fields.shape != (7, len(self.body)) or not np.isfinite(fields).all():
            raise ValueError("Invalid motor feedback or command")
        delta = fields[0] - fields[5]
        fraction = float(np.max(np.abs(pd_demand(*fields)) / self.limits))
        self.commands += 1
        self.outside += int(fraction > 1.0)
        self.peak_error = max(self.peak_error, float(np.max(np.abs(delta))))
        self.peak_preview = max(self.peak_preview, fraction)

    def observe(self, start: float, data: mujoco.MjData) -> None:
        if start < 2.0 - 1e-8:
            return
        force = data.actuator_force[self.body]
        actual = data.qfrc_actuator[self.dofs]
        difference = float(np.max(np.abs(np.clip(force, -self.limits, self.limits) - actual)))
        if not difference < 1e-7:
            raise ValueError("Body effort is not explained by joint-limited actuator demand")
        self._max_diff = max(self._max_diff, difference)
        self.solves += 1
        demand = np.abs(force)
        self.clipped += int(np.any(demand > self.limits + 1e-5))
        fraction = demand / self.limits
        index = int(np.argmax(fraction))
        if fraction[index] > self.peak:
            self.peak = float(fraction[index])
            self.worst = JOINT_NAMES[index]
            self.second = start

    def report(self) -> dict[str, Any]:
        return {
            "commands": self.commands,
            "preview_violations": self.outside,
            "peak_tracking_rad": self.peak_error,
            "peak_preview_fraction": self.peak_preview,
            "active_solves": self.solves,
            "limited_solves": self.clipped,
            "peak_demand_fraction": self.peak,
            "peak_joint": self.worst,
            "peak_time_s": self.second,
            "unexplained_nm": self._max_diff,
            "passed": bool(self.commands and self.solves and not (self.outside or self.clipped)),
        }


class PackingAudit:
    """Observe solved contacts before mj_forward replaces them at the next boundary."""

    def __init__(self, model: mujoco.MjModel, names: PackingBodies) -> None:
        self.model = model
        self.drives = _DriveAudit(model)
        self.fingers = _FingerAudit(model)
        self.dt = float(model.opt.timestep)
        self._indices = np.array([model.body(name).id for name in names.loads])
        self._root = model.body("main/pelvis").id
        self._mapping = _channels(model, names)
        self._feet = GaitObserver(model, FEET, floor_z=0)
        self._joint = np.array([model.joint(f"main/{name}").id for name in JOINT_NAMES])
        self._dof = model.jnt_dofadr[self._joint]
        self._q = model.jnt_qposadr[self._joint]
        self._torque = model.jnt_actfrcrange[self._joint]
        if not (
            model.jnt_actfrclimited[self._joint].all() and model.jnt_limited[self._joint].all()
        ):
            raise ValueError("Missing G1 joint or effort limits")
        self._velocity = np.zeros(len(self._joint))
        self._effort = np.zeros(len(self._joint))
        self._excess = np.zeros(len(self._joint))
        self._forces: list[Array] = []
        self._bottle_friction: set[float] = set()
        self._rim_friction: set[float] = set()
        self._loads: list[Array] = []
        self._root_z: list[float] = []
        self._gait: list[GaitSample] = []
        self._phases: list[str] = []
        self._time: list[float] = []
        self.phase = "settle"

    def observe(self, start: float, data: mujoco.MjData) -> None:
        """Observe only. The callback has no communication path back to a controller."""
        self.drives.observe(start, data)
        self.fingers.observe(data)
        self._time.append(start)
        self._root_z.append(float(data.xpos[self._root, 2]))
        self._loads.append(np.column_stack((data.xpos[self._indices], data.xquat[self._indices])))
        self._phases.append(self.phase)
        if self.phase == "carry":
            self._gait.append(self._feet.sample(data, loaded=True, solve_start=start))
        contacts = data.contact
        ids = contacts.efc_address
        valid = ids >= 0
        # The first row is the normal only with the elliptic constraint cone.
        if self.model.opt.cone == mujoco.mjtCone.mjCONE_ELLIPTIC:  # type: ignore[attr-defined]
            forces = np.maximum(0, data.efc_force[ids[valid]])
        else:
            wrench = np.empty(6)
            forces = np.empty(int(valid.sum()))
            for i, k in enumerate(np.flatnonzero(valid)):
                mujoco.mj_contactForce(self.model, data, int(k), wrench)
                forces[i] = max(0, wrench[0])
        a, b = contacts.geom[valid].T
        assignment = self._mapping[a, b]
        sample = forces @ assignment
        # Report actual contact coefficients even on a failed grasp. These
        # come from the solved pairs, independent of the requested scaling.
        if sample[_Force.BOTTLE : _Force.BOTTOM].any():
            friction = contacts.friction[valid, 0]
            for first, last, observed in (
                (_Force.BOTTLE, _Force.TOTE, self._bottle_friction),
                (_Force.TOTE, _Force.BOTTOM, self._rim_friction),
            ):
                loaded = assignment[:, first:last].any(axis=1) & (forces >= 0.05)
                observed.update(friction[loaded].tolist())
        # The Dex1 housing can press down against the lip during a pinch.
        # Count each upward contribution without allowing downward load on a
        # different contact or the opposite hand to conceal it.
        if sample[_Force.PALM] > 0:
            wrench = np.empty(6)
            for k in np.flatnonzero(valid)[assignment[:, _Force.PALM] != 0]:
                mujoco.mj_contactForce(self.model, data, int(k), wrench)
                second = self.model.geom_bodyid[contacts.geom[k, 1]]
                sign = 1 if second == self._indices[0] else -1
                vertical = float(wrench[:3] @ contacts.frame[k].reshape(3, 3)[:, 2])
                sample[_Force.HAND_BASE_UP] += max(0, sign * vertical)
        self._forces.append(sample)
        q = data.qpos[self._q]
        limits = self.model.jnt_range[self._joint]
        self._excess = np.maximum(self._excess, np.maximum(q - limits[:, 1], limits[:, 0] - q))
        self._effort = np.maximum(self._effort, np.abs(data.qfrc_actuator[self._dof]))
        self._velocity = np.maximum(self._velocity, np.abs(data.qvel[self._dof]))

    def metrics(self, site: PackingSite, velocity_bounds: Array) -> dict[str, Any]:
        """Reconstruct pickup, insertion, a supported walk and the final settled delivery."""
        if len(self._time) < 2:
            return {"issues": ["No actuation interval"], "solves": len(self._time)}
        t = np.asarray(self._time)
        force = np.array(self._forces)
        loads = np.array(self._loads)
        if (
            not all(
                np.isfinite(a).all()
                for a in (loads, force, t, self._root_z, self._effort, self._velocity)
            )
            or abs(t[0]) > 1e-8
            or not np.allclose(np.diff(t), self.dt, rtol=0, atol=1e-8)
        ):
            raise ValueError("Invalid or incomplete solver history")
        active = t >= 2.0
        crossing = np.asarray(self._phases) == "carry"
        bin_pose, bottles = loads[:, 0], loads[:, 1:]
        bottle = bottles[:, 0]
        relative = (bottles[:, :, :3] - bin_pose[:, None, :3]) @ Rotation.from_quat(
            bin_pose[:, 3:], scalar_first=True
        ).as_matrix()
        # The base center must remain inside the walls, even when the pump projects above them.
        half = np.array(site.tote_m[:2]) / 2 - 0.005
        inside = (
            (np.abs(relative[:, :, :2]) < half).all(axis=2)
            & (relative[:, :, 2] > -0.003)
            & (relative[:, :, 2] < site.tote_m[2])
        )
        tilt = _tilt(bottles)
        loaded = inside.all(axis=1)
        bottom = force[:, _Force.BOTTOM : _Force.OTHER_BODY] >= 0.5
        full = loaded & bottom.all(axis=1)
        source = force[:, _Force.TOTE_SOURCE] >= 1.0
        target = force[:, _Force.TOTE_DESTINATION] >= 1.0
        single = force[:, _Force.BOTTLE_SOURCE] >= 0.5
        pads = force[:, _Force.TOTE : _Force.BOTTOM]
        grip = pads.min(axis=1)
        height = bin_pose[:, 2] - site.source.height
        initial = active & (t < 2.5)
        first_rise = np.flatnonzero(active & (height > 0.015))
        raised_at = t[first_rise[0]] if len(first_rise) else t[-1] + self.dt
        before = active & (t < raised_at)
        fingers, assistance, pickup_hand = _pickup_forces(
            force[:, _Force.BOTTLE : _Force.TOTE], force[:, _Force.BOTTLE_OTHER], before & ~single
        )
        # An airborne bottle in a lifted tote can never earn pickup credit.
        held = before & (fingers >= 1) & (tilt[:, 0] <= 20) & ~single
        outside = (np.abs(relative[:, 0, :2]) >= half).any(axis=1)
        lift = float((bottle[:, 2] - site.source.height)[held & outside].max(initial=0))
        inserted = held & inside[:, 0] & (relative[:, 0, 2] > 0.020)
        raised_bottle = held & outside & (bottle[:, 2] >= site.source.height + 0.120)
        insertion_ticks = np.flatnonzero(inserted)
        lift_ticks = np.flatnonzero(raised_bottle)
        continuous_insertion = bool(
            len(insertion_ticks)
            and len(lift_ticks)
            and lift_ticks[0] < insertion_ticks[0]
            and held[lift_ticks[0] : insertion_ticks[0] + 1].all()
        )
        # Observe both the commanded pinch and any other robot contact on
        # the loose bottle, including the housing and opposite hand.
        insertion = slice(
            int(lift_ticks[0]) if continuous_insertion else 0,
            int(insertion_ticks[0]) + 1 if continuous_insertion else 0,
        )
        other_pick = float(assistance[insertion].max(initial=0))
        after_pick = t > (t[np.flatnonzero(held)[0]] if held.any() else t[-1])
        seating = (
            after_pick
            & before
            & full
            & source
            & (force[:, _Force.ROBOT_LOAD] <= 0.5)
            & (tilt.max(axis=1) <= 20)
        )
        seated_s = _longest(seating) * self.dt
        receiving = np.flatnonzero(target & (t >= raised_at))
        touchdown = t[receiving[0]] if len(receiving) else t[-1] + self.dt
        flight = (t >= raised_at) & (t < touchdown)
        carry = crossing | flight
        first = np.flatnonzero(crossing)
        over_source = flight & (bin_pose[:, 0] <= site.source.x[1])
        if len(first):
            over_source[first[0] :] = False
        pickup_height = float(height[over_source].max(initial=0))
        other = float(force[carry, _Force.OTHER_BODY].max(initial=0))
        hand_base_up = float(force[carry, _Force.HAND_BASE_UP].max(initial=0))
        last = t >= (t[-1] - 5 + 0.5 * self.dt)
        end = bin_pose[-1]
        xy_error = float(np.linalg.norm(end[:2] - site.goal_xy_m))
        plane_error = float(abs(end[2] - site.destination.height))
        angle = float(Rotation.from_quat(end[3:], scalar_first=True).as_euler("xyz")[2])
        length, width, height_m = site.tote_m
        margin = length + 0.02, width + 0.02, height_m
        yaw = Rotation.from_quat(bin_pose[last, 3:], scalar_first=True).as_euler("xyz")[:, 2]
        supported = all(
            site.destination.fits(tuple(p), margin, float(a))
            for p, a in zip(bin_pose[last, :3], yaw, strict=True)
        )
        drift = float(np.linalg.norm(bin_pose[last, :3] - end[:3], axis=1).max())
        speed = float(np.linalg.norm(end[:3] - bin_pose[-2, :3]) / self.dt)
        final_clear = float(force[last, _Force.ROBOT_LOAD].max())
        loaded_min_n = float(grip[carry].min()) if carry.any() else 0.0
        feet = force[active, :2]
        peak = float(feet.max(initial=0))
        unsupported = int((feet.max(axis=1) < 10).sum())
        gait = measure_gait(self._gait, max_gap=self.dt + 1e-8)
        landings = [
            len(measure_landings(self._gait, i, timestep_s=self.dt)) if self._gait else 0
            for i in (0, 1)
        ]
        slipped = float(sum(gait.loaded_slip_distance))
        slip_rate = slipped / max(gait.loaded_seconds, self.dt)
        root_min = float(np.asarray(self._root_z)[active].min(initial=1))
        fixture = float(force[active, _Force.FIXTURE].max(initial=0))
        extra = float(force[active, _Force.UNEXPECTED_SUPPORT].max(initial=0))
        airborne_support = float(
            force[carry, _Force.TOTE_SOURCE : _Force.BOTTLE_SOURCE].max(initial=0)
        )
        effort_ratio = float((self._effort / np.abs(self._torque).min(axis=1)).max())
        velocity_ratio = float((self._velocity / np.abs(velocity_bounds).min(axis=1)).max())
        landed = bool(
            len(receiving)
            and supported
            and xy_error <= 0.025
            and plane_error <= 0.005
            and target[last].all()
            and full[last].all()
            and final_clear <= 0.5
            and tilt[last].max() <= 20
            and _tilt(bin_pose[last]).max() <= 5
            and speed <= 0.02
            and drift <= 0.005
            and last.sum() * self.dt >= 5 - 1e-7
        )
        aisle = (bin_pose[:, 0] > site.source.x[1] + 0.12) & (
            bin_pose[:, 0] < site.destination.x[0] - 0.12
        )
        issues: list[str] = []
        checks = (
            (
                initial.any()
                and source[initial].all()
                and single[initial].all()
                and not inside[initial, 0].any()
                and bottom[initial, 1:].all()
                and inside[initial, 1:].all(),
                "Invalid five plus one reset",
            ),
            ((held & ~inside[:, 0]).any() and lift >= 0.120, "Missing upright two-pad bottle lift"),
            (other_pick <= 0.5, "Unexpected robot assistance on the loose bottle"),
            (
                continuous_insertion and seated_s >= 0.50,
                "Bottle not released and seated before pickup",
            ),
            (
                pickup_height >= 0.080 and len(first),
                "Insufficient tote lift or missing crossing",
            ),
            (aisle.any() and crossing[aisle].all() and flight.any(), "Unobserved aisle crossing"),
            (loaded[t >= raised_at].all(), "Bottle outside the tote during transfer"),
            (
                loaded_min_n >= 1.0 and airborne_support <= 0.5,
                "Lost continuous four-pad carry or external support",
            ),
            (
                other <= 0.5 and hand_base_up <= 0.5,
                "Non-pad assistance during loaded carry",
            ),
            (
                min(gait.loaded_steps) >= 2 and sum(gait.loaded_steps) >= 0.8 * sum(landings),
                "Incomplete clear steps",
            ),
            (slip_rate <= 0.025, "Loaded stance slipped too far"),
            (
                peak <= 850 and not unsupported and root_min >= 0.68,
                "Foot support, load or pelvis limit",
            ),
            (fixture <= 0.5 and extra <= 0.5, "Unexpected fixture or prop contact"),
            (
                effort_ratio <= 1 + 1e-6
                and velocity_ratio <= 1 + 1e-6
                and self._excess.max() <= 1e-5,
                "G1 joint position, velocity or applied effort limit",
            ),
            (landed, "Unsettled, incomplete or off-target delivery"),
        )
        issues.extend(issue for ok, issue in checks if not ok)
        return {
            "issues": issues,
            "solves": len(t),
            "seconds": float(t[-1] + self.dt),
            "bottle_pad_friction": sorted(self._bottle_friction),
            "rim_pad_friction": sorted(self._rim_friction),
            "bottle_lift_m": lift,
            "bottle_hand": pickup_hand,
            "bottle_retained_to_insertion": continuous_insertion,
            "bottle_pickup_other_n": other_pick,
            "bottle_two_pad_min_n": (
                float(fingers[insertion].min()) if continuous_insertion else None
            ),
            "bottle_above_120_s": float(t[lift_ticks[0]]) if len(lift_ticks) else None,
            "bottle_inserted_s": float(t[insertion_ticks[0]]) if continuous_insertion else None,
            "carried_solves": int(carry.sum()),
            "tote_pickup_m": pickup_height,
            "hand_base_up_n": hand_base_up,
            "extra_robot_load_n": other,
            "first_airborne_s": float(raised_at) if len(first_rise) else None,
            "touchdown_s": float(touchdown) if len(receiving) else None,
            "pad_minima_n": pads[carry].min(axis=0).tolist() if carry.any() else [],
            "seated_s": seated_s,
            "tote_lift_m": float(height.max()),
            "bottle_count": int(inside[-1].sum()),
            "delivered": landed,
            "bottle_tilt_deg": float(tilt[-1].max()),
            "peak_bottle_tilt_deg": float(tilt.max()),
            "peak_tote_tilt_deg": float(_tilt(bin_pose).max()),
            "pad_min_n": loaded_min_n,
            "pad_loss_s": float((carry & (grip < 1)).sum() * self.dt),
            "hand_base_peak_n": float(force[carry, _Force.PALM].max(initial=0)),
            "unexpected_support_n": extra,
            "fixture_peak_n": fixture,
            "crossing_support_n": airborne_support,
            "withdrawal": _withdrawal(
                self._phases, bin_pose[:, :2], np.asarray(site.goal_xy_m), target, self.dt
            ),
            "placement_xy_m": end[:2].tolist(),
            "placement_error_m": xy_error,
            "placement_yaw_rad": angle,
            "height_error_m": plane_error,
            "drift_m": drift,
            "speed_m_s": speed,
            "final_robot_contact_n": final_clear,
            "final_window_s": float(last.sum() * self.dt),
            "gait": {
                "slip_distance_m": slipped,
                "slip_m_s": slip_rate,
                "steps": list(gait.loaded_steps),
                "landings": landings,
                "crossing_s": float(gait.loaded_seconds),
                "foot_peak_n": peak,
                "unsupported_solves": unsupported,
                "minimum_pelvis_m": root_min,
            },
            "effort_fraction": effort_ratio,
            "body_drive": self.drives.report(),
            "finger_drives": self.fingers.report(),
            "velocity_fraction": velocity_ratio,
            "joint_limit_excess_rad": float(self._excess.max()),
        }


def verify_drives(
    model: mujoco.MjModel,
    frames: Sequence[dict[str, Any]],
    commands: Sequence[MotorCommandArray],
    records: Sequence[PolicyCommandRecord],
    *,
    anchor: bool = False,
) -> None:
    """Bind the executed drives to the named policy and the issued finger targets.

    A position set point is upstream of the Dex1 shaft slew limit. Reconstruct
    each limited drive from the recorded request and starting joint positions.
    A silent gripper holds its last drive, as it does on the simulated bus.
    """
    if not frames or len(frames) != len(commands) or len(frames) != len(records):
        raise ValueError("Incomplete motor command and policy attribution")
    if anchor:
        kp, kd = commands[0].kp, commands[0].kd
        gains = np.asarray([kp, kd], dtype="<f4")
        if gains.shape != (2, 29) or hashlib.sha256(gains.tobytes()).hexdigest() != PD_GAINS_SHA256:
            raise ValueError("Anchor command gains differ from the release")
    else:
        kp, kd = SONIC_KP, SONIC_KD
    for number, (cmd, provenance) in enumerate(zip(commands, records, strict=True), 1):
        if (
            abs(cmd.timestamp - provenance.ts) > 1e-6
            or provenance.command_sha256 != hashlib.sha256(cmd.lcm_encode()).hexdigest()
            or provenance.sequence != number
            or provenance.session != records[0].session
            or provenance.epoch != records[0].epoch
            or provenance.robot != "g1"
            or provenance.policy_type != ("g1_anchor_dex1" if anchor else "g1_sonic_wbc_dex1")
            or provenance.variant != ("anchor_1_release_v0" if anchor else None)
            or provenance.task != ("anchor" if anchor else "sonic")
            or not np.allclose(cmd.kp, kp, rtol=1e-6, atol=1e-6)
            or not np.allclose(cmd.kd, kd, rtol=1e-6, atol=1e-6)
        ):
            raise ValueError(f"Unattributed or replaced motor command at tick {number - 1}")
    keys = {"left_dex1/finger_1/position", "right_dex1/finger_1/position"}
    for side in ("left", "right"):
        config = Dex1Config(side=side)
        calibration = config.calibration
        joint = np.array([model.joint(f"main/{side}_hand/finger_{i}_joint").id for i in (1, 2)])
        actuator = finger_actuators(model, side)
        scale = 2 * calibration.meters_per_radian**2
        if not np.allclose(
            model.actuator_gainprm[actuator, 0], config.kp / scale
        ) or not np.allclose(model.actuator_biasprm[actuator, 2], -config.kd / scale):
            raise ValueError(f"Changed {side} drive calibration")
        command_key = f"{side}_dex1/finger_1/position"
        shaft: float | None = None
        last = 0.0
        for n, row in enumerate(frames):
            request = row["fingers"]
            if request:
                if set(request) != keys:
                    raise ValueError(f"Incomplete finger commands at tick {n}")
                target = calibration.motor_position(request[command_key])
                if not calibration.command_closed_rad <= target <= calibration.command_open_rad:
                    raise ValueError(f"{side} target outside the calibrated stroke")
                now = float(row["sim_time"])
                if shaft is None:
                    shaft = calibration.motor_position(
                        float(row["qpos"][model.jnt_qposadr[joint]].mean())
                    )
                    elapsed = 1 / CONTROL_RATE
                else:
                    elapsed = min(now - last, config.deadman_timeout_s)
                step = config.motor_velocity_limit * elapsed
                shaft += max(-step, min(step, target - shaft))
                last = now
            if shaft is None or not np.allclose(
                row["applied"][actuator], calibration.finger_position(shaft), atol=1e-8, rtol=0
            ):
                raise ValueError(f"Applied {side} gripper drive differs at tick {n}")


def replay(
    model: mujoco.MjModel,
    names: PackingBodies,
    initial: Array,
    frames: Sequence[dict[str, Any]],
    commands: Sequence[MotorCommandArray],
    site: PackingSite,
    velocity_bounds: Array,
    *,
    feedback: Sequence[JointState],
    delay_steps: int = 0,
) -> dict[str, Any]:
    """Recreate all solves from one state and issued drives. Never assign recorded poses."""
    data = mujoco.MjData(model)
    flag = mujoco.mjtState.mjSTATE_INTEGRATION  # type: ignore[attr-defined]
    if initial.shape != (mujoco.mj_stateSize(model, flag),) or not np.isfinite(initial).all():  # type: ignore[attr-defined]
        raise ValueError("Invalid initial integration state")
    mujoco.mj_setState(model, data, initial, flag)  # type: ignore[attr-defined]
    if len(frames) != len(commands) or len(feedback) != len(commands) or not frames:
        raise ValueError("Need one command and one observation per tick")
    audit = PackingAudit(model, names)
    body = np.array([model.actuator(f"main/{name}").id for name in JOINT_NAMES])
    limits = model.jnt_range[model.actuator_trnid[body, 0]]
    kp = model.actuator_gainprm[body, 0]
    kd = -model.actuator_biasprm[body, 2]
    steps = round(1 / (CONTROL_RATE * model.opt.timestep))
    if not 0 <= delay_steps < steps or abs(steps * model.opt.timestep * CONTROL_RATE - 1) > 1e-8:
        raise ValueError("Invalid actuator timing")
    error = 0.0
    for tick, (row, command) in enumerate(zip(frames, commands, strict=True)):
        if (
            row["frame"] != tick
            or abs(row["sim_time"] - data.time) > 1e-7
            or not np.isfinite([row["sim_time"], command.timestamp]).all()
            or abs(command.timestamp - commands[0].timestamp - data.time) > 1e-5
        ):
            raise ValueError("Out-of-order actuation or observation")
        for actual, recorded in ((data.qpos, row["qpos"]), (data.qvel, row["qvel"])):
            if actual.shape != recorded.shape or not np.isfinite(recorded).all():
                raise ValueError("Malformed replay sample")
            error = max(error, float(np.max(abs(actual - recorded))))
        if error > 1e-8:
            raise ValueError(f"Uncorrected physics replay diverged at tick {tick}")
        drive = np.asarray(row["applied"])
        q, dq, feed = np.array(command.q), np.array(command.dq), np.array(command.tau)
        if (
            drive.shape != (model.nu,)
            or not np.isfinite(drive).all()
            or q.shape != kp.shape
            or not np.isfinite([q, dq, feed]).all()
            or not np.allclose(command.kp, kp, rtol=1e-6, atol=1e-7)
            or not np.allclose(command.kd, kd, rtol=1e-6, atol=1e-7)
            or np.any(q < limits[:, 0] - 1e-6)
            or np.any(q > limits[:, 1] + 1e-6)
            or np.any(dq < velocity_bounds[:, 0])
            or np.any(dq > velocity_bounds[:, 1])
            or not np.allclose(drive[body], (kp * q + kd * dq + feed) / kp, rtol=2e-6, atol=2e-6)
        ):
            raise ValueError(f"Applied drive and issued G1 command disagree at tick {tick}")
        audit.drives.preview(feedback[tick], command)
        audit.phase = row["phase"]
        for substep in range(steps):
            if substep == (delay_steps if tick else 0):
                if substep:
                    mujoco.mj_forward(model, data)
                data.ctrl[:] = drive
            start = float(data.time)
            mujoco.mj_step(model, data)
            audit.observe(start, data)
        mujoco.mj_forward(model, data)
    result = audit.metrics(site, velocity_bounds)
    result["replay_max_error"] = error
    return result
