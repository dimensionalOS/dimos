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


"""Load a square pump bottle, then transfer a loaded open tote between opposing benches.

The station is surveyed in a level frame with +X across the aisle, +Y along
the long rims. Only the two worktops, the landing patch and the floor mark
are fixed. Measure the bottle and tote at execution. The references drive
the active whole-body controller through the 50 Hz control task.
"""

from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Literal

import numpy as np
from pydantic import BaseModel, ConfigDict, Field, model_validator
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation
from typing_extensions import Self

from dimos.hardware.end_effectors.unitree.dex1.kinematics import Dex1Calibration
from dimos.manipulation.grasping.tote import TransferRoles
from dimos.manipulation.surfaces import WorkSurface
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.perception.fiducial.registration import CameraIntrinsics
from dimos.perception.localize.pump_bottles import (
    MAX_BOTTLE_WIDTH_M,
    MIN_BOTTLE_WIDTH_M,
    XY,
    PumpInventory,
    RimClearance,
    SideGrasp,
    blue_rim_clearance,
    filter_depth,
    inventory,
)
from dimos.perception.localize.rim import RimTracker
from dimos.perception.localize.scene_centers import SceneCenters, associate_centers, fuse_centers
from dimos.perception.localize.support_plane import refine_level_support
from dimos.robot.unitree.g1.carry import GRIP_PIVOT_M, CarryActor, CarryPitch, pitch_about_grip
from dimos.robot.unitree.g1.kitchen_workspace import Station, TaskFrame
from dimos.robot.unitree.g1.manipulation import (
    COUNTER_DURATION,
    ObjectObservation,
    PoseProgram,
    PoseStage,
    ReferenceUpdate,
)
from dimos.robot.unitree.g1.motion_reference import CONTROL_RATE, FloatArray, KeypointPoses
from dimos.robot.unitree.g1.motion_trajectory import (
    WorldTrajectory,
    refine_wrist_poses,
    refine_wrist_positions,
)
from dimos.robot.unitree.g1.reach import ReachActor
from dimos.robot.unitree.g1.tote_walk import (
    MAX_ARRIVAL_RISE_M,
    OpposingTables,
    PickupSteps,
    PlantedFeet,
)
from dimos.robot.unitree.g1.visual_motion import MotionSettings

# The insertion point, relative to the measured tote base, leaves room for
# the jaw to open. Only use this layout with an observed vacant pocket.
_INSERT = np.array([0.015, -0.076, 0.007])
HAND_SKEW_S = 0.005
HAND_MAX_AGE_S = 0.08
_CROSS_INSERT = np.array([-0.025, -0.080, 0.007])
# Physical pocket centers in the rim frame. The two wrist references
# above were fitted at the near and far ends of the same negative-Y row.
_TOTE_BASE_M = (0.261, 0.1585)  # reviewed six-pocket tote floor, inset from the lip
_COLUMN_M = 0.0387
_ROW_M = 0.084
_POCKETS = tuple((y, -x) for x in (-_COLUMN_M, _COLUMN_M) for y in (-_ROW_M, 0.0, _ROW_M))
_TRACKING_S = 0.43
# Outer edge of the Dex1-1 collision mesh in finger coordinates. Include
# both prismatic travel and finger thickness when clearing a rim.
_DEX = Dex1Calibration()
# Inner gripping face in finger coordinates, used for approach clearance.
_PAD_INNER_M = 0.0229
_PAD_OUTER_M = 0.03894
_BOTTLE_SHAFT_MAX = _DEX.motor_position(MAX_BOTTLE_WIDTH_M / 2 - _PAD_INNER_M)
_OPEN_PAD_M = _PAD_OUTER_M + _DEX.finger_position(_DEX.command_open_rad)
# Wrist to fingertip along the Dex1-1 axis, mount plus collision mesh.
_HAND_LENGTH_M = 0.0415 + 0.14326


class PackingSite(BaseModel):
    """Reviewed worktop patches, container geometry and nominal starting stance."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    roles: TransferRoles
    source: WorkSurface
    destination: WorkSurface
    mark_xy_m: XY
    goal_xy_m: XY
    tote_m: tuple[float, float, float]
    scene_sha256: str = Field(pattern=r"^[a-f0-9]{64}$")
    survey_sha256: str = Field(pattern=r"^[a-f0-9]{64}$")

    @property
    def frame(self) -> TaskFrame:
        return TaskFrame(np.array([*self.mark_xy_m, 0.0]), Rotation.from_euler("z", np.pi))

    def clear_worktops(self, wrists: FloatArray) -> None:
        """Keep low, free wrist targets inside the registered aisle in odometry.

        A pivot swings the outside hand into a bench even when the feet
        stay clear. Only constrain the outgoing wrist preview, never the
        operator's calibration, ankle targets or a programmed grasp.
        """
        for bench, sign, edge in (
            (self.source, 1, self.source.x[1]),
            (self.destination, -1, self.destination.x[0]),
        ):
            y = self.mark_xy_m[1] - wrists[..., 1]
            dy = np.maximum(0, np.maximum(bench.y[0] - y, y - bench.y[1]))
            dz = np.maximum(0, wrists[..., 2] - bench.height)
            gap = _HAND_LENGTH_M**2 - dy**2 - dz**2
            limit = sign * (self.mark_xy_m[0] - edge) - np.sqrt(np.maximum(gap, 0))
            wrists[..., 0] -= sign * np.where(
                gap > 0, np.maximum(0, sign * wrists[..., 0] - limit), 0
            )

    @property
    def landing_size(self) -> tuple[float, float, float]:
        """Receiver footprint including the reviewed 30 mm clearance on each side."""
        length, width, height = self.tote_m
        return width + 0.06, length + 0.06, height

    def nearest_landing(self, center: FloatArray, inset_m: float = 0.0) -> FloatArray:
        """Project onto the receiver and allow for measured rollback on opening."""
        half = np.array(self.landing_size[:2]) / 2
        lower, upper = np.array([self.destination.x, self.destination.y]).T
        goal = np.clip(center, lower + half, upper - half)
        goal[0] = min(goal[0] + inset_m, upper[0] - half[0])
        return goal

    @model_validator(mode="after")
    def check_fit(self) -> Self:
        length, width, height = self.tote_m
        if not length > width > 0 or height <= 0:
            raise ValueError("Provide the dimensions of the open tote, long side first")
        if (
            "+x" not in self.source.access
            or "-x" not in self.destination.access
            or not self.source.x[1] < self.mark_xy_m[0] < self.destination.x[0]
            or not self.destination.fits(
                (*self.goal_xy_m, self.destination.height), self.landing_size, 0
            )
        ):
            raise ValueError("Check opposing edges, floor mark and clear landing on both worktops")
        return self


class PackingSurvey:
    """Confirm both supports from two disjoint scan windows before seeing any inventory.

    The reviewed edges and floor mark define the footprints. The pickup strip
    is excluded, so bottle caps and the tote floor cannot define the worktop.
    Never change either vertical datum once the action menu has been enabled.
    """

    _WINDOW = 12

    def __init__(self, site: PackingSite) -> None:
        self.prior = site
        self.windows: list[XY] = []
        self.failure: str | None = None
        self.result: PackingSite | None = None
        self._scans: list[FloatArray] = []
        self._last: float | None = None

    @property
    def pending(self) -> bool:
        return self.result is None and self.failure is None

    def _height(self, points: FloatArray, bench: WorkSurface, *, pickup: bool) -> float:
        x, y, z = points.T
        mask = (
            (x > bench.x[0] + 0.03)
            & (x < bench.x[1] - 0.03)
            & (y > bench.y[0] + 0.03)
            & (y < bench.y[1] - 0.03)
            & (np.abs(z - bench.height) <= 0.04)
        )
        if pickup:
            mask &= np.abs(y - self.prior.mark_xy_m[1]) > 0.33
        patch = points[mask]
        if len(patch) < 80:
            raise ValueError("Too little registered depth on both worktops")
        # A coarse mode from the bare patch seeds the existing planar fit.
        # Check the result against the independent survey, not just that seed.
        seed = float(np.median(patch[:, 2]))
        measured = -refine_level_support(patch, seed).coefficients[3]
        if abs(measured - bench.height) > 0.02:
            raise ValueError("Worktop differs from the survey by over 20 mm")
        return measured

    def observe(self, stamp: float, points: FloatArray) -> None:
        if not self.pending:
            raise ValueError("Initial worktop registration already closed")
        try:
            if not np.isfinite(stamp) or (
                self._last is not None and not 0.03 <= stamp - self._last <= 0.09
            ):
                raise ValueError("Repeated or discontinuous worktop scan")
            self._last = stamp
            if points.ndim != 2 or points.shape[1] != 3 or not len(points):
                raise ValueError("Missing registered XYZ data")
            self._scans.append(points.copy())
            if len(self._scans) < self._WINDOW:
                return
            cloud = np.concatenate(self._scans)
            self._scans.clear()
            first, second = self.prior.source, self.prior.destination
            self.windows.append(
                (
                    self._height(cloud, first, pickup=True),
                    self._height(cloud, second, pickup=False),
                )
            )
            if len(self.windows) == 1:
                return
            if np.ptp(self.windows, axis=0).max() > 0.003:
                raise ValueError("Worktop measurements disagree between scans")
            start, end = np.mean(self.windows, axis=0)
            self.result = PackingSite.model_validate(
                {
                    **self.prior.model_dump(),
                    "source": replace(first, height=float(start)),
                    "destination": replace(second, height=float(end)),
                }
            )
        except ValueError as exc:
            self.failure = str(exc)
            self._scans.clear()


class WristFeedback(BaseModel):
    """Proportional pose feedback at the wrist link or the center of the Dex1 pads."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    gain: float = Field(ge=0)
    smoothing_s: float = Field(ge=0)
    point: Literal["wrist", "pads"] = "wrist"


class CarryAttitude(BaseModel):
    """Preserve the grasp during walking and compensate for wrist tracking bias.

    The pitch is a command in the sagittal plane, not a desired tote angle.
    The grasp pivots around a point on the fingers so that correcting the
    wrist angle does not translate that point.
    """

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    reference: Literal["pelvis", "gravity"] = "pelvis"
    lift_pitch_deg: float = 0.0
    landing_pitch_deg: float = 0.0
    pivot_m: float = Field(default=GRIP_PIVOT_M, ge=0)

    def trim(
        self, phase: str, progress: float, positions: FloatArray, orientations: FloatArray
    ) -> tuple[FloatArray, FloatArray]:
        t = float(np.clip(progress, 0.0, 1.0))
        smooth = t * t * (3 - 2 * t)
        if phase == "tote_lift":
            pitch = self.lift_pitch_deg * smooth
        elif phase in ("hold", "carry"):
            pitch = self.lift_pitch_deg
        elif phase == "center":
            pitch = self.lift_pitch_deg + (self.landing_pitch_deg - self.lift_pitch_deg) * smooth
        else:
            pitch = self.landing_pitch_deg
        return pitch_about_grip(positions, orientations, float(np.deg2rad(pitch)), self.pivot_m)


class WristCorrection:
    """Filter the error in the pelvis frame for a single two-hand action."""

    def __init__(self) -> None:
        self.translation = np.zeros((2, 3))
        self.rotation = np.zeros((2, 3))
        self._level: Rotation | None = None

    def level(
        self,
        measured: KeypointPoses,
        pelvis: Rotation,
        positions: FloatArray,
        orientations: FloatArray,
    ) -> tuple[FloatArray, FloatArray]:
        """Hold the measured pinch relative to gravity while yaw follows the pelvis."""
        tilt = Rotation.from_euler("z", -pelvis.as_euler("xyz")[2]) * pelvis
        if self._level is None:
            self._level = tilt * _rotation(measured.orientations[4:6])
        target = tilt.inv() * self._level
        tool = [GRIP_PIVOT_M, 0.0, 0.0]
        xyz = positions + _rotation(orientations).apply(tool) - target.apply(tool)
        return xyz, target.as_quat(scalar_first=True)

    def apply(
        self,
        config: WristFeedback,
        measured: KeypointPoses,
        positions: FloatArray,
        orientations: FloatArray,
    ) -> tuple[FloatArray, FloatArray]:
        actual = _rotation(measured.orientations[4:6])
        target = _rotation(orientations)
        error = positions - measured.positions[4:6]
        tool = [GRIP_PIVOT_M, 0.0, 0.0]
        if config.point == "pads":
            error = error + target.apply(tool) - actual.apply(tool)
        angle = (target * actual.inv()).as_rotvec()
        dt = 1.0 / CONTROL_RATE
        alpha = dt / (dt + config.smoothing_s)
        self.translation = (1 - alpha) * self.translation + alpha * error
        self.rotation = (1 - alpha) * self.rotation + alpha * angle
        corrected = Rotation.from_rotvec(config.gain * self.rotation) * target
        xyz = positions + config.gain * self.translation
        if config.point == "pads":
            xyz = xyz + target.apply(tool) - corrected.apply(tool)
        return xyz, corrected.as_quat(scalar_first=True)


class PivotApproach(BaseModel):
    """Time the heading and translation of a loaded turn.

    By default the robot pivots, waits for the turn to settle, then advances.
    Giving an advance start relative to turn onset overlaps the two motions.
    A lateral offset bends the path toward the left of the direction of travel.
    """

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    turn_rate_rad_s: float = Field(gt=0)
    advance_s: float = Field(gt=0)
    initial_hold_s: float = Field(default=0.45, ge=0)
    turn_settle_s: float = Field(default=0.7, ge=0)
    forward_only: bool = True
    advance_start_s: float | None = None
    advance_settle_s: float | None = Field(default=None, ge=0)
    lateral_m: float = 0.0

    def path(
        self, start: FloatArray, end: FloatArray, progress: float
    ) -> tuple[FloatArray, FloatArray]:
        """Desired foot centre and its velocity in the surveyed plane."""
        goal = start + progress * (end - start)
        velocity = (end - start) / self.advance_s
        if self.lateral_m:
            normal = np.array([-velocity[1], velocity[0]]) / np.linalg.norm(velocity)
            goal = goal + normal * self.lateral_m * np.sin(progress * np.pi)
            velocity = velocity + normal * self.lateral_m * np.pi / self.advance_s * np.cos(
                progress * np.pi
            )
        return goal, velocity


class InspectionPose(BaseModel):
    """Where to look after releasing and withdrawing both hands.

    The goal direction is measured in the pelvis frame at the end of the withdrawal.
    Mirror one wrist across the viewing axis so the camera can see into the tote.
    """

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    left_wrist_m: tuple[float, float, float]
    pitch_deg: float
    turn_fraction: float = 1.0
    duration_s: float = Field(default=2.8, gt=0)

    def trajectory(
        self, start: KeypointPoses, direction: FloatArray, duration: float
    ) -> WorldTrajectory:
        yaw = np.arctan2(direction[1], direction[0]) * self.turn_fraction
        aim = Rotation.from_euler("z", yaw)
        x, y, z = self.left_wrist_m
        target = np.vstack([aim.apply([[x, y, z], [x, -y, z]]), start.positions[1]])
        turn = aim * Rotation.from_euler("y", [[20], [20], [self.pitch_deg]], degrees=True)
        return WorldTrajectory(start, target, turn.as_quat(scalar_first=True), duration)


class PackingCandidate(BaseModel):
    """Bounded program parameters. The station, controller, observations and grader are fixed."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    version: Literal[1] = 1
    variant: Literal["sonic_v1_1", "anchor_1_release_v0"] = "sonic_v1_1"
    name: str = Field(min_length=1, max_length=80)
    hypothesis: str = Field(min_length=1, max_length=512)
    walk: OpposingTables
    retry_empty_close: bool = False
    pivot: PivotApproach | None = None
    inspection: InspectionPose | None = None
    support: Literal["tracker", "gravity"] = "tracker"
    bottle_feedback: WristFeedback | None = None
    rim_feedback: WristFeedback | None = None
    carry_feedback: WristFeedback | None = None
    carry_attitude: CarryAttitude | None = None
    carry_actor: CarryActor | None = None
    reach_actor: ReachActor | None = None
    visual_motion: MotionSettings | None = None
    perception_sha256: str | None = None
    # For long reaches past the rim, the head sees the back of the hand.
    # An equipped station can use the active wrist for the whole descent.
    wrist_descent_s: float | None = Field(default=None, gt=0)
    bottle_raise_m: float = 0.15
    bottle_approach_m: float = 0.10
    insertion_bias_m: XY = (0.0, 0.0)
    right_insertion_bias_m: XY | None = None
    bottle_lean_deg: float = 0.0
    bottle_lift_m: float = 0.19
    lower_s: float = Field(default=1.8, gt=0)
    bottle_pitch_deg: float = Field(default=35, ge=28, le=45)
    bottle_offset_m: float = Field(default=0.019, ge=0, le=0.027)
    tote_lean_deg: float = 6.0
    lift_inset_m: float = 0.045
    upright_deg: float = 2.0
    pickup_roll_deg: float = 0.0
    pickup_spread_m: float = 0.0
    drive_feedforward: float = 0.0
    drive_preview_s: float = 0.5
    drive_gain: float = 1.6
    approach_integral_gain: float = Field(default=0.0, ge=0)
    drive_brake_s: float = Field(default=0.0, ge=0)
    planner_height_m: float = -1.0
    drive_smoothing_s: float = Field(default=0.0, ge=0)
    landing_lean_deg: float = 10.0
    level_gain: float = 0.0
    reach_mix: float = 1.0
    continuity_m_per_rad: float = Field(default=0.0, ge=0)
    pinch_yaw_deg: float = Field(default=20, ge=-25, le=30)
    pinch_roll_deg: float = Field(default=20, ge=0, le=45)
    pinch_pitch_deg: float = Field(default=45, ge=35, le=60)
    pinch_along_m: float = Field(default=0, ge=-0.018, le=0.018)
    approach_clearance_m: float = 0.15
    rim_opening: float = Field(default=0.58, ge=0, le=1)
    release_opening: float = Field(default=0.58, ge=0, le=1)
    pinch_height_m: float = Field(default=0.088, ge=0.08, le=0.103)
    lift_m: float = Field(default=0.232, ge=0.18, le=0.255)
    level_deg: float = Field(default=6, ge=0, le=10)
    landing_bias_m: XY = (0.006, -0.002)
    nearest_landing: bool = False
    landing_inset_m: float = Field(default=0.0, ge=0)
    landing_gain: float = Field(default=0.94, ge=0.4, le=1)
    descent_m: float = Field(default=0.12, ge=0.10, le=0.15)

    @model_validator(mode="after")
    def bounded_placement(self) -> Self:
        if np.linalg.norm(self.landing_bias_m) > 0.025:
            raise ValueError("Placement bias exceeds the local correction bound")
        return self


@dataclass(frozen=True)
class Stock:
    tote: FloatArray
    bottle: FloatArray | None
    yaw_rad: float = 0.0
    pickup_opening: float = 1.0
    packed_count: int = 0
    loose_count: int = 0
    bottle_yaw: float = 0.0
    pocket: tuple[float, float, float] | None = None
    row_shift_m: float = 0.0
    paddle_xy_m: XY | None = None
    view: PumpInventory | None = field(default=None, repr=False, compare=False)
    side_grasp: SideGrasp | None = None

    @property
    def hand(self) -> int:
        """Wrist order is left, right. Survey +Y points to the robot's right."""
        return int(self.bottle is not None and self.bottle[1] > self.tote[1])

    @property
    def past_center(self) -> bool:
        return bool(self.bottle is not None and self.bottle[0] <= self.tote[0])

    @property
    def insertion(self) -> FloatArray:
        """Translate the measured pocket to the working wrist's placement reference."""
        if self.side_grasp:
            return self.tote.copy()
        nominal = _CROSS_INSERT if self.hand else _INSERT
        if self.pocket is None:
            return self.in_survey(nominal)
        anchor = np.array([-_COLUMN_M if self.hand else _COLUMN_M, -_ROW_M, nominal[2]])
        return self.in_survey(nominal + (self.pocket_center - anchor))

    @property
    def pocket_center(self) -> FloatArray:
        """Insertion point in the measured tote, retaining the logical row for the actor."""
        assert self.pocket is not None
        x, y, z = self.pocket
        return np.array([x, y + self.row_shift_m, z])

    def in_survey(self, offsets: FloatArray) -> FloatArray:
        """Offsets are specified for a tote with the long side parallel to the worktop."""
        relative: FloatArray = Rotation.from_euler("z", self.yaw_rad).apply(offsets)
        return self.tote + relative


def _rim_pinches(site: PackingSite, policy: PackingCandidate, stock: Stock) -> FloatArray:
    """Locate each pinch between the observed bottles beside that end of the rim."""
    half = site.tote_m[0] / 2 - 0.002
    grip = np.array([[policy.pinch_along_m, s * half, policy.pinch_height_m] for s in (-1, 1)])
    if stock.view is not None and stock.view.packed:
        basis = Rotation.from_euler("z", stock.yaw_rad).as_matrix()[:2, :2]
        local = (np.asarray(stock.view.packed) - stock.tote[:2]) @ basis
        heel = (
            (_HAND_LENGTH_M - GRIP_PIVOT_M)
            * np.cos(np.deg2rad(policy.pinch_pitch_deg))
            * np.cos(np.deg2rad(policy.pinch_yaw_deg))
        )
        inner = (
            half - _PAD_OUTER_M - _DEX.finger_position(_DEX.opening_position(policy.rim_opening))
        )
        for i, side in enumerate((-1, 1)):
            row = local[side * local[:, 1] > _ROW_M / 2]
            x = row[:, 0]
            rear, front = x[x < 0], x[x > 0]
            if rear.size and front.size:
                center = (rear.max() + front.min()) / 2
                distance = np.hypot(
                    x - policy.pinch_along_m, np.maximum(inner - side * row[:, 1], 0)
                )
                # When a pump intersects the descending jaw, center the heel of
                # the inclined pad in the gap so the outer tip can get under the lip.
                grip[i, 0] = center - heel if distance.min() < MAX_BOTTLE_WIDTH_M / 2 else center
    return stock.in_survey(grip)


def _rim_registration(
    policy: PackingCandidate, site: PackingSite, stock: Stock, measured: KeypointPoses
) -> tuple[FloatArray, tuple[float, float]]:
    """Center each measured inclined jaw at the height where it meets the lip."""
    # The reviewed short flange is 17 mm across. A tip can meet it well
    # before the midpoint of the pads. Intersect each measured finger axis
    # with its elevation, clamping the intersection to the finger length.
    half_lip = 0.017 / 2
    frame = Rotation.from_euler("z", -stock.yaw_rad)
    hands = site.frame.task(measured)
    wrists = frame.apply(hands.positions[4:6] - stock.tote)
    axes = (frame * _rotation(hands.orientations[4:6])).apply([1, 0, 0])
    tips = wrists + _HAND_LENGTH_M * axes
    heel = wrists + (2 * GRIP_PIVOT_M - _HAND_LENGTH_M) * axes
    correction = np.zeros((2, 3))
    openings = []
    for i, side in enumerate((-1, 1)):
        center = np.interp(site.tote_m[2], [tips[i, 2], heel[i, 2]], [tips[i, 1], heel[i, 1]])
        error = side * (site.tote_m[0] / 2 - half_lip) - center
        correction[i, 1] = error
        shaft = _DEX.motor_position(half_lip + abs(error) - _PAD_INNER_M)
        gap = (shaft - _DEX.command_closed_rad) / (_DEX.command_open_rad - _DEX.command_closed_rad)
        openings.append(float(np.clip(gap, policy.rim_opening, 1.0)))
    odom = site.frame.rotation.inv().apply(frame.inv().apply(correction))
    return odom, (openings[0], openings[1])


def _local_centers(view: PumpInventory) -> FloatArray:
    """Express detections in the moving container's frame, resolving the rim's half-turn symmetry."""
    box = view.container.to_matrix()
    axis = box[:2, 0]
    yaw = (np.arctan2(-axis[0], axis[1]) + np.pi / 2) % np.pi - np.pi / 2
    points = np.asarray(view.packed).reshape(-1, 2) - box[:2, 3]
    return np.asarray(points @ Rotation.from_euler("z", yaw).as_matrix()[:2, :2], dtype=np.float64)


def _vacancy(stock: Stock, packed: FloatArray, prior: FloatArray | None = None) -> Stock:
    """Keep each wrist on its own side, then fit the final bottle into the widest gap."""
    side = _ROW_M if stock.hand else -_ROW_M
    # A front bottle can obstruct the wrist on its way to a deeper one.
    # On the last load there is no later reach to keep clear.
    first_x = _COLUMN_M if stock.loose_count == 1 and not stock.hand else -_COLUMN_M
    cells = [(x, y) for x in (first_x, -first_x) for y in (side, -side, 0.0)]
    local = (packed.reshape(-1, 2) - stock.tote[:2]) @ Rotation.from_euler(
        "z", stock.yaw_rad
    ).as_matrix()[:2, :2]
    cost = np.sum((local[:, None] - np.asarray(cells)) ** 2, axis=2)
    if stock.view is not None and stock.view.learned:
        # Distinct tracks can share the same nearest nominal slot.
        occupied = np.full(len(local), -1)
        rows, cols = linear_sum_assignment(cost)
        occupied[rows] = cols
    else:
        occupied = cost.argmin(axis=1)
    if prior is not None:
        # A matched track has a newer location. Only unseen tracks
        # contribute a second clearance estimate.
        matches = associate_centers(local, prior, MIN_BOTTLE_WIDTH_M)
        prior = np.delete(prior, matches[matches >= 0], axis=0)
    best: Stock | None = None
    best_gap = -np.inf
    for index, (x, y) in enumerate(cells):
        if index in occupied:
            continue
        center = y
        if y and stock.loose_count == 1:
            # A neighboring bottle can settle toward this end of the tote.
            # Move only as far as needed to clear it, leaving half a bottle
            # inside the end of the reviewed 261 mm usable floor.
            middle = local[occupied == cells.index((x, 0.0)), 1]
            if middle.size:
                outer = float(np.max(np.sign(y) * middle)) + MAX_BOTTLE_WIDTH_M
                limit = (_TOTE_BASE_M[0] - MAX_BOTTLE_WIDTH_M) / 2
                center = float(np.copysign(np.clip(outer, _ROW_M, limit), y))
        elif not y:
            left = local[occupied == cells.index((x, -_ROW_M)), 1]
            right = local[occupied == cells.index((x, _ROW_M)), 1]
            if left.size and right.size:
                center = float(np.clip((left.max() + right.min()) / 2, -_ROW_M / 2, _ROW_M / 2))
        # Two crowns can map to the same middle cell. Compare the actual
        # space at both ends rather than accepting the first unassigned cell.
        distances = np.linalg.norm(local - [x, center], axis=1)
        gap = float(np.min(distances, initial=MAX_BOTTLE_WIDTH_M))
        # A previously visible object may now be occluded. Use its last
        # location to rank free space, never to declare a slot occupied.
        score = gap
        if prior is not None:
            remembered = np.linalg.norm(prior - [x, center], axis=1)
            score = min(gap, float(remembered.min(initial=gap)))
        if gap >= 0.045 and score > best_gap:
            best_gap = score
            best = replace(stock, pocket=(x, y, 0.007), row_shift_m=center - y)
            # With more bottles waiting, crossing the tote trades a short
            # transfer for two long reaches with opposing wrists.
            if stock.loose_count != 1 and score == gap:
                return best
    if best is None:
        raise ValueError("No visible vacant insertion pocket")
    return best


class InventoryOccludedError(ValueError):
    """No complete count yet. Do not treat a failed fit or occupied pocket as occlusion."""


@dataclass(frozen=True)
class _Shaft:
    captured: float
    motor: JointState
    open_since: float | None


class PackingFeedback:
    """Short, episode-local history of measured hand states and independent camera captures.

    Times supplied to the program are capture times on the control clock.
    No successful receipt can be issued from reference completion alone.
    """

    @staticmethod
    def receiving_view(phase: str | None) -> bool:
        """A receiving-bench capture ties the tote to the second surveyed table."""
        return phase in ("carry", "center", "place", "rest")

    def __init__(
        self,
        site: PackingSite,
        *,
        register_heights: bool = False,
        bottle_only: bool = False,
        scene_model: Path | None = None,
    ) -> None:
        self.site = site
        self.bottle_only = bottle_only
        self.scene_model = SceneCenters(scene_model) if scene_model is not None else None
        self.survey = PackingSurvey(site) if register_heights else None
        self.shafts: list[_Shaft | None] = [None, None]
        # The stepped pickup experiment records each synchronized input pair.
        self._hands: tuple[float, JointState, JointState] | None = None
        self._before_final: PumpInventory | None = None
        self._prior_centers: FloatArray | None = None
        self._source_loose: tuple[XY, ...] = ()
        self._counts: deque[tuple[float, PumpInventory]] = deque(maxlen=8)
        self._rims: deque[tuple[float, RimClearance]] = deque(maxlen=8)

    def scan(self, captured: float, points: FloatArray) -> None:
        if self.survey is None or self._counts or self._rims:
            raise ValueError("Worktop registration must precede all camera observations")
        self.survey.observe(captured, points)
        if self.survey.result is not None:
            self.site = self.survey.result

    def _require_supports(self) -> None:
        if self.survey is not None and self.survey.result is None:
            raise ValueError(self.survey.failure or "Waiting for both registered worktops")

    def _sample(self, hand: int, captured: float, motor: JointState) -> _Shaft:
        previous = self.shafts[hand]
        if not np.isfinite([captured, motor.ts]).all() or (
            previous and (captured <= previous.captured or motor.ts <= previous.motor.ts)
        ):
            raise ValueError("Missing or repeated Dex1 observation")
        side = ("left", "right")[hand]
        if (
            list(motor.name) != [f"{side}_dex1/motor"]
            or any(len(field) != 1 for field in (motor.position, motor.velocity, motor.effort))
            or not np.isfinite([motor.position[0], motor.velocity[0], motor.effort[0]]).all()
        ):
            raise ValueError(f"Invalid {side} Dex1 feedback")
        # A jaw can cross the opening threshold at speed and rebound. Measure
        # settling in distinct captures of this motor, never policy ticks.
        since = None
        if self._open(motor) and abs(motor.velocity[0]) <= 0.25:
            since = captured
            if (
                previous
                and captured - previous.captured <= HAND_MAX_AGE_S
                and previous.open_since is not None
            ):
                since = previous.open_since
        return _Shaft(captured, motor, since)

    def hand(self, hand: int, captured: float, motor: JointState) -> None:
        """A bottle grasp uses the selected driver's own acquisition clock."""
        self.shafts[hand] = self._sample(hand, captured, motor)

    def hands(self, captured: float, left: JointState, right: JointState) -> None:
        """For bimanual manipulation accept both shafts together at the older timestamp."""
        if abs(left.ts - right.ts) > HAND_SKEW_S:
            raise ValueError("Missing or repeated Dex1 observation")
        self.shafts = [self._sample(0, captured, left), self._sample(1, captured, right)]
        self._hands = captured, left, right

    def _fresh_shaft(self, now: float, hand: int) -> _Shaft:
        sample = self.shafts[hand]
        if sample is None or not 0 <= now - sample.captured <= HAND_MAX_AGE_S:
            raise ValueError("Dex1 motor evidence expired")
        return sample

    def _fresh_hands(self, now: float, *, hand: int | None = None) -> tuple[JointState, ...]:
        required = (0, 1) if hand is None else (hand,)
        return tuple(self._fresh_shaft(now, index).motor for index in required)

    @staticmethod
    def _open(motor: JointState) -> bool:
        return motor.position[0] >= 4.8 and abs(motor.effort[0]) <= 0.08

    def both_open(self, now: float, *, after: float, settling: bool) -> bool:
        shafts = self._fresh_shaft(now, 0), self._fresh_shaft(now, 1)
        if settling:
            return all(
                s.open_since is not None and s.captured - max(after, s.open_since) >= 0.04
                for s in shafts
            )
        return all(s.captured > after and self._open(s.motor) for s in shafts)

    def wedged_open(self, now: float, hand: int) -> bool:
        """A tilted object can spread the jaws beyond the commanded aperture."""
        motors = self._fresh_hands(now)
        return motors[hand].position[0] >= _DEX.command_open_rad and self._open(motors[1 - hand])

    def require_empty(self, now: float) -> None:
        left, right = self._fresh_hands(now)
        # At open stroke the drive can still exert positive opening
        # effort. Home preserves the aperture. A pinch loads it in closing.
        for hand in left, right:
            if hand.position[0] >= 4.8 and hand.effort[0] > 0:
                continue
            if abs(hand.effort[0]) > 0.08:
                raise ValueError("Gripper under load. Check both hands before returning home")

    def check_pickup_return(self, now: float, phase: str, hand: int = 0) -> None:
        hands = self._fresh_hands(now)
        if not self._open(hands[1 - hand]) or not (
            self._open(hands[hand]) or (phase == "close" and self.held(now, bottle=True, hand=hand))
        ):
            raise ValueError("Check both grippers before returning to ready")

    def grasp_observed_at(self, hand: int) -> float:
        """Acquisition time of the selected shaft or the synchronized pair."""
        sample = self.shafts[hand]
        assert sample is not None
        return sample.captured

    def held(self, now: float, *, bottle: bool, released: bool = False, hand: int = 0) -> bool:
        for motor in self._fresh_hands(now, hand=hand if bottle else None):
            shaft, effort = motor.position[0], motor.effort[0]
            if released:
                if shaft < (4.8 if bottle else 2.65) or abs(effort) > 0.08:
                    return False
            # A lip or neck can slide toward the calibrated closed command.
            # Both grasps require measured opposition above that same command.
            elif not (
                _DEX.command_closed_rad < shaft <= (_BOTTLE_SHAFT_MAX if bottle else 2.28)
                and effort <= -0.08
            ):
                return False
        return True

    def camera(
        self,
        captured: float,
        phase: str,
        lens: CameraIntrinsics,
        camera: Transform,
        rgb: Image,
        depth: Image,
        *,
        depth_bias_m: float = 0.0,
    ) -> PumpInventory | RimClearance:
        """Register each stopped view independently against the observed worktop."""
        self._require_supports()
        if camera.frame_id != "survey":
            raise ValueError("Camera is not registered to the worktops")
        bench = (
            self.site.destination
            if phase in ("carry", "center", "place", "rest")
            else self.site.source
        )
        depth = filter_depth(depth)
        tracker = RimTracker(lens, self.site.tote_m, [bench], depth_bias_m=depth_bias_m)
        if phase in ("hold", "carry", "center", "place"):
            clearance = blue_rim_clearance(tracker, bench, rgb, depth, camera, base_m=_TOTE_BASE_M)
            self.gap(captured, clearance)
            return clearance
        # The receiver sees the same blue lip through set-down and release.
        # Bottle shoulders can lie in the same plane as the seated lip.
        observed = inventory(
            tracker,
            bench,
            depth,
            camera,
            floor_m=_TOTE_BASE_M,
            blue_rim_rgb=rgb if self.scene_model is not None or phase == "rest" else None,
            model=self.scene_model,
        )
        self.count(captured, observed)
        return observed

    def count(self, captured: float, view: PumpInventory) -> None:
        if (
            not np.isfinite([captured, view.container.ts, view.surface_z]).all()
            or view.container.frame_id != "survey"
            or (
                self._counts
                and (
                    captured <= self._counts[-1][0]
                    or view.container.ts <= self._counts[-1][1].container.ts
                )
            )
        ):
            raise ValueError("Inventory requires a new registered camera capture")
        self._counts.append((captured, view))

    def gap(self, captured: float, view: RimClearance) -> None:
        if not np.isfinite(
            [
                captured,
                view.ts,
                *view.center,
                *view.rim_to_base_m,
                view.gap_m,
                view.spread_m,
                view.base_drop_m,
            ]
        ).all() or (
            self._rims and (captured <= self._rims[-1][0] or view.ts <= self._rims[-1][1].ts)
        ):
            raise ValueError("Invalid or repeated visual clearance measurement")
        self._rims.append((captured, view))

    def clearance(
        self, now: float, *, at_grip: bool = False, landing: bool = False
    ) -> tuple[FloatArray, float]:
        recent = [r for t, r in self._rims if 0 <= now - t <= 0.36 and 0 <= r.spread_m <= 0.023]
        if len(recent) < 2:
            raise ValueError("Need two fresh depths on the rim and worktop")
        # Turn around the measured grip and land on the footprint center.
        # At both contacts the lowest corner determines whether we are clear.
        centers = [r.center if at_grip else r.base_center for r in recent]
        gaps = [r.gap_m - r.base_drop_m if landing or at_grip else r.gap_m for r in recent]
        return np.median(centers, axis=0), float(np.median(gaps))

    def source_loaded(self, now: float) -> bool:
        """A new session may start with a loaded tote."""
        if not self._counts:
            return False
        try:
            view = self.stock(now, "loaded").view
        except ValueError:
            return False
        return view is not None and view.load_complete

    def stock(
        self,
        now: float,
        stage: Literal["ready", "loaded", "delivered"],
        *,
        after: float = -np.inf,
        before: Stock | None = None,
        nearest_landing: bool = False,
    ) -> Stock:
        """Acquire the current targets and the measured worktop pose."""
        stock = self._measure(now, stage, after=after, before=before)
        if stage == "loaded" and before is not None and before.bottle is not None and stock.view:
            if stock.view.learned and before.view is not None:
                # Carry only observations from the previous pick across the
                # manipulation. Never copy a predicted position back as evidence.
                self._prior_centers = _local_centers(before.view)
                self._source_loose = stock.view.loose
            else:
                self._before_final = before.view if before.loose_count == 1 else None
        if stage == "delivered" and not nearest_landing:
            if np.linalg.norm(stock.tote[:2] - self.site.goal_xy_m) > 0.025:
                raise ValueError("Observed delivery is outside the landing tolerance")
        if stage == "delivered":
            self._prior_centers = None
            self._source_loose = ()
        return stock

    def source_rim(self, now: float, *, after: float = -np.inf) -> FloatArray:
        """Return a viewpoint cue even when turning has just put the rim out of view.

        Only use it to line up empty-handed. An expired observation cannot
        reach the wrist planner, which requires a new inventory after landing.
        """
        # A turn can clip the last visible rim at the image boundary.
        # Search only this episode's short capture buffer for the latest
        # consistent window. Do not relax the current-frame test for a grasp.
        for captured, _ in reversed(self._counts):
            if after < captured <= now:
                try:
                    return self._measure(captured, "rim", after=after).tote
                except ValueError:
                    continue
        raise ValueError("Bring the tote rim into view")

    def _legacy_counts(
        self, stage: str, before: Stock | None
    ) -> tuple[int, int, Callable[[PumpInventory], bool]]:
        """Exact visible-pump contract for existing geometric candidates."""
        expected = 5 if stage == "ready" else 6
        loose = 1 if stage == "ready" else 0
        if stage == "ready" and self._counts and not self.bottle_only:
            # The full manifest is six. Before each reach, reconcile the
            # loose and packed counts from two views, independent of order.
            loose = max(1, len(self._counts[-1][1].loose))
            expected = 6 - loose
        elif self.bottle_only and stage == "ready":
            # Use the latest count only if a second independent view agrees below.
            if not self._counts:
                raise InventoryOccludedError(
                    "Need two recent views of the tote and one loose bottle"
                )
            expected = len(self._counts[-1][1].packed)
        elif stage == "loaded" and before is not None and before.bottle is not None:
            expected = before.packed_count + 1
            loose = max(0, before.loose_count - 1)

        def matches_view(v: PumpInventory) -> bool:
            if len(v.loose) != loose:
                return False
            if len(v.packed) == expected:
                return True
            # Complete coverage can corroborate the last release. It cannot
            # locate a vacant pocket for another insertion: one tilted bottle
            # can project into two adjacent pockets.
            if self.bottle_only or loose or expected != len(_POCKETS) or len(v.packed) > expected:
                return False
            if len(v.occupied(_POCKETS)) != expected:
                return False
            if stage == "delivered":
                return before is not None and before.packed_count == expected
            prior = before.view if before is not None else self._before_final
            return prior is not None and len(prior.loose) == 1 and v.added_body(prior)

        return expected, loose, matches_view

    def _measure(
        self,
        now: float,
        stage: Literal["ready", "loaded", "delivered", "rim"],
        *,
        after: float = -np.inf,
        before: Stock | None = None,
    ) -> Stock:
        self._require_supports()
        bench = self.site.destination if stage == "delivered" else self.site.source
        learned = self.scene_model is not None or bool(self._counts and self._counts[-1][1].learned)
        matches_view: Callable[[PumpInventory], bool]
        if learned:
            # A grasp needs an observed target. The number of visible objects
            # is an estimate, never a prerequisite for observing the next one.
            def target_visible(v: PumpInventory) -> bool:
                return stage != "ready" or bool(v.loose)

            matches_view = target_visible
        else:
            expected, loose, matches_view = self._legacy_counts(stage, before)
        recent = [
            v
            for t, v in self._counts
            if t > after
            and 0 <= now - t <= 0.55
            and (stage == "rim" or matches_view(v))
            and abs(v.surface_z - bench.height) < 0.009
        ]
        if (
            len(recent) < 2
            or (stage != "rim" and recent[-1] is not self._counts[-1][1])
            or recent[-1].container.ts - recent[0].container.ts < 0.08
        ):
            if stage == "rim":
                raise ValueError("Bring the tote rim into view")
            if learned:
                raise InventoryOccludedError(
                    "No current pickup target"
                    if stage == "ready"
                    else "Need a current view of the tote"
                )
            raise InventoryOccludedError(
                f"Need two recent views of {expected} packed and {loose} loose bottles"
            )
        xyz = np.array([tuple(v.container.translation) for v in recent])
        center = np.median(xyz, axis=0)
        # One weak scan can move *all* registrations for a capture together.
        # Reject a discordant latest capture and require stable majority support.
        agree = np.max(abs(xyz - center), axis=1) <= 0.005
        if not agree[-1] or int(agree.sum()) <= len(recent) // 2:
            raise ValueError("Waiting for consistent registered tote measurements")
        recent = [row for row, valid in zip(recent, agree, strict=True) if valid]
        xyz = xyz[agree]
        center = np.median(xyz, axis=0)
        if not np.isfinite(xyz).all() or np.ptp(xyz, axis=0).max() > 0.008:
            raise ValueError("Tote measurements changed during observation")
        center[2] = np.median([v.surface_z for v in recent])
        # Rim yaw is only defined modulo pi. Measure its departure from the
        # reviewed edge, so either sign of the detected long axis yields the
        # same opposing pinches. Suppress sub-millimetre endpoint jitter.
        axes = np.stack([view.container.to_matrix()[:2, 0] for view in recent])
        yaw = np.arctan2(-axes[:, 0], axes[:, 1])
        offsets = (yaw + np.pi / 2) % np.pi - np.pi / 2
        if not np.isfinite(offsets).all() or np.ptp(offsets) > 0.045:
            raise ValueError("Inconsistent observed tote heading")
        angle = float(np.median(offsets))
        if not bench.fits(tuple(center), self.site.tote_m, np.pi / 2 + angle):
            raise ValueError("Measured tote extends beyond the worktop")
        view = recent[-1]
        if view.completion_logit is not None:
            scores = [v.completion_logit for v in recent if v.completion_logit is not None]
            view = replace(view, completion_logit=float(np.mean(scores)))
        packed = view.packed
        if learned:
            local_centers = fuse_centers([_local_centers(v) for v in recent], MIN_BOTTLE_WIDTH_M)
            basis = Rotation.from_euler("z", angle).as_matrix()[:2, :2]
            packed = tuple((float(x), float(y)) for x, y in local_centers @ basis.T + center[:2])
            view = replace(view, packed=packed)
            loose = len(recent[-1].loose)
        elif stage != "rim" and len(packed) < expected:
            packed = recent[-1].occupied(_POCKETS)
        stock = Stock(
            center,
            None,
            angle if abs(angle) * self.site.tote_m[0] / 2 >= 0.001 else 0.0,
            packed_count=len(packed),
            loose_count=loose,
            view=view,
        )
        if stage != "ready":
            return stock
        # A nearby object can hide this target in a prior exposure. Never
        # average coordinates from different objects across that occlusion.
        latest = np.asarray(recent[-1].loose)
        # A viewpoint change can split a packed crown into a second,
        # loose detection. Prefer targets confirmed on the source bench
        # before the step, using only live positions to reach.
        rank = latest[:, 0] + 0.06 * latest[:, 1]
        previous = np.zeros(len(latest), dtype=bool)
        if learned and self._source_loose:
            previous = (
                associate_centers(latest, np.asarray(self._source_loose), MIN_BOTTLE_WIDTH_M) >= 0
            )
        # Upright bottles can be seated in a pocket. A horizontal recovery
        # spans multiple pockets and belongs above those already seated.
        sides = view.side_grasps or (None,) * len(latest)
        upright = np.array([side is None for side in sides])
        chosen = np.lexsort((rank, previous, upright))[-1]
        target = latest[chosen]
        side = sides[chosen]
        matches = [
            (view, int(np.linalg.norm(np.asarray(view.loose) - target, axis=1).argmin()))
            for view in recent
        ]
        if learned:
            matches = [
                (view, i)
                for view, i in matches
                if not view.loose_widths
                or np.linalg.norm(np.asarray(view.loose[i]) - target) <= view.loose_widths[i] / 2
            ]
        if side:
            # Base and barrel observations have different origins. Fuse
            # only the barrel estimates, including across the angle wrap.
            grasps = [
                (v, i, v.side_grasps[i])
                for v, i in matches
                if v.side_grasps and v.side_grasps[i] is not None
            ]
            matches = [(v, i) for v, i, _ in grasps]
            axis = [g.yaw for _, _, g in grasps if g is not None]
            height = [g.height_m for _, _, g in grasps if g is not None]
            side = SideGrasp(
                float(np.angle(np.exp(2j * np.asarray(axis)).mean()) / 2), float(np.median(height))
            )
        xy = np.array([view.loose[i] for view, i in matches])
        bottle = np.array([*np.median(xy, axis=0), center[2]])
        if side:
            return replace(stock, bottle=bottle, side_grasp=side)
        # Square faces repeat every quarter turn. Average in that frame
        # so a 45-degree face does not flip the wrist between captures.
        angles = [view.loose_yaws[i] for view, i in matches if view.loose_yaws]
        turn = float(np.angle(np.exp(4j * np.asarray(angles)).mean()) / 4) if angles else 0.0
        # Keep the existing square approach within its trained alignment
        # range. Outside it, follow the face through lift and unwind in air.
        stock = replace(stock, bottle=bottle, bottle_yaw=turn if abs(turn) > np.deg2rad(9) else 0.0)
        # A cropped neck can give a body fit without a visible paddle.
        paddles = [
            top
            for view, i in matches
            if view.loose_pumps and (top := view.loose_pumps[i]) is not None
        ]
        if paddles:
            px, py = np.median(paddles, axis=0)
            stock = replace(stock, paddle_xy_m=(float(px), float(py)))
        # Test occupancy at the physical bottle center, including for the
        # last loose bottle. The wrist offset is not a second occupancy test.
        if not self.bottle_only:
            stock = _vacancy(stock, np.asarray(packed), self._prior_centers if learned else None)
        elif any(np.linalg.norm(p - stock.insertion[:2]) < 0.045 for p in packed):
            raise ValueError("Check bottle pickup and vacant insertion pocket")
        if (
            not np.isfinite(xy).all()
            or (not learned and np.ptp(xy, axis=0).max() > 0.008)
            or not bench.contains(tuple(bottle), margin=0.045)
        ):
            raise ValueError("Check bottle pickup and vacant insertion pocket")
        local = Rotation.from_euler("z", -angle).apply(bottle - center)
        half = np.array([self.site.tote_m[1], self.site.tote_m[0]]) / 2
        space = np.abs(local[:2]) - half
        gap = float(max(space))
        if gap >= _OPEN_PAD_M:
            return stock
        # The finger has two faces. Place the inside clear of the bottle
        # and the outside clear of the lip with equal approach margins.
        widths = [view.loose_widths[i] for view, i in matches if view.loose_widths]
        width = float(np.median(widths)) if widths else MAX_BOTTLE_WIDTH_M
        inner = width / 2 - _PAD_INNER_M
        outer = gap - _PAD_OUTER_M
        if outer <= inner:
            raise ValueError(
                f"Open fingers would hit the rim. Move the bottle {np.ceil((inner - outer) * 100):.0f} cm farther out"
            )
        shaft = _DEX.motor_position((inner + outer) / 2)
        opening = (shaft - _DEX.command_closed_rad) / (
            _DEX.command_open_rad - _DEX.command_closed_rad
        )
        return replace(stock, pickup_opening=opening)


def _rotation(q: FloatArray) -> Rotation:
    return Rotation.from_quat(q, scalar_first=True)


def _poses(positions: FloatArray, turns: Rotation) -> KeypointPoses:
    return KeypointPoses(positions, turns.as_quat(scalar_first=True))


_APPROACH = PickupSteps(reach=0.45, sway=0.055, height=0.135)


def _work_pose(site: PackingSite, stock: Stock) -> FloatArray:
    """Choose one table-facing stance in reach of the grip and the open pocket.

    Distances here describe the G1 and the edge, never a scene placement.
    Project the comfortable two-hand stance onto the reachable interval for
    the active shoulder. Deeper bottles can pull that stance toward the edge.
    """
    tote, bottle = stock.tote, stock.bottle
    edge = site.source.x[1]
    depth = edge - tote[0]
    x = tote[0] + _APPROACH.reach_at(depth)
    y = tote[1]
    if bottle is not None:
        # Keep the working shoulder between the two ends of the loaded move.
        side = 1 if stock.hand else -1
        slot = stock.insertion
        # Put a cross-body insertion on the midline so the loaded wrist
        # stays clear of the opposite shoulder and the packed pumps.
        if side * (slot[1] - y) < 0:
            y = slot[1]
        shoulder_y = y + side * _APPROACH.stance_width / 2
        near = max(edge + _APPROACH.hip_clearance, tote[0] + site.tote_m[1] / 2 + GRIP_PIVOT_M)
        for point in (bottle, slot):
            reach = _APPROACH.max_reach
            remaining = reach**2 - (point[1] - shoulder_y) ** 2
            if remaining <= 0 or point[0] + np.sqrt(remaining) < near:
                raise ValueError("Move the bottle closer to the tote or the front edge")
            x = min(x, point[0] + np.sqrt(remaining))
    return np.array([x, y, 0.815])


def _within_reach(
    site: PackingSite, stock: Stock, actual: KeypointPoses, policy: PackingCandidate | None = None
) -> bool:
    """Check both ends of a loaded reach from the measured stance in the survey."""
    body = site.frame.task(actual)
    base = body.positions[0]
    if base[0] - site.source.x[1] < _APPROACH.hip_clearance:
        return False
    # Keep the same shoulder spacing and maximum reach as _work_pose.
    half = _APPROACH.stance_width / 2
    offsets = _rotation(body.orientations[0]).apply([[0, half, 0], [0, -half, 0]])
    shoulders = base[:2] + offsets[:, :2]
    if stock.bottle is not None:
        goals = np.stack((stock.bottle[:2], stock.insertion[:2]))
        delta = goals - shoulders[stock.hand]
        if policy and policy.reach_actor and stock.past_center:
            # At full extension the pads, not the wrist link, meet the bottle.
            # Compare the two observed approach outcomes when the wrists can
            # reach both endpoints. Heading, support and hip clearance still apply.
            wrist = delta.copy()
            wrist[:, 0] += GRIP_PIVOT_M * np.cos(np.deg2rad(policy.bottle_pitch_deg))
            if np.all(np.linalg.norm(wrist, axis=1) <= _APPROACH.max_reach):
                lengths = np.linalg.norm(
                    goals - (base[:2] + np.array([0, (stock.hand * 2 - 1) * half])), axis=1
                )
                return policy.reach_actor.prefer_direct(float(lengths[0]), float(lengths[1]))
    else:
        rim = site.tote_m[0] / 2 - 0.002
        goals = stock.in_survey(np.array([[0, -rim, 0], [0, rim, 0]]))
        delta = goals[:, :2] - shoulders
    return bool(np.all(np.linalg.norm(delta, axis=1) <= _APPROACH.max_reach))


@dataclass(frozen=True)
class PackingApproach:
    """A view may guide footsteps. Only a fresh full inventory can guide the wrists."""

    loading: bool
    tote: FloatArray
    stock: Stock | None
    stages: tuple[PoseStage, ...]

    @classmethod
    def plan(
        cls,
        feedback: PackingFeedback,
        now: float,
        loading: bool,
        actual: KeypointPoses | None,
        *,
        after: float = -np.inf,
        require_inventory: bool = False,
        policy: PackingCandidate | None = None,
    ) -> "PackingApproach":
        site = feedback.site
        occlusion = None
        try:
            stock = feedback.stock(now, "ready" if loading else "loaded", after=after)
            tote = stock.tote
        except InventoryOccludedError as exc:
            if require_inventory or actual is None:
                raise
            try:
                tote = feedback.source_rim(now, after=after)
            except ValueError:
                raise exc from None
            stock = None
            occlusion = exc
        torso = _work_pose(site, stock or Stock(tote, None))
        if actual is None:
            return cls(loading, tote, stock, ())
        pelvis, q = actual.positions[0], actual.orientations[0]
        if not 0.70 < pelvis[2] < 0.84 or _rotation(q).as_matrix()[2, 2] < 0.94:
            raise ValueError("Stand upright before approaching the bench")
        goal = site.frame.rotation.inv().apply(torso - site.frame.origin)
        station = Station(goal, 0.0)
        aligned = not station.alignment(pelvis, q)
        # A single shoulder can exploit an offset stance. Recenter both
        # shoulders on the rim after the last one-handed reach.
        center_on_rim = not loading and policy is not None and policy.reach_actor is not None
        if stock is not None and not center_on_rim and _within_reach(site, stock, actual, policy):
            aligned = not Station(np.array([*pelvis[:2], goal[2]]), 0.0).alignment(pelvis, q)
        if aligned:
            if occlusion is not None:
                raise occlusion
            return cls(loading, tote, stock, ())

        # Carry the empty wrists around with the body. The last three-point
        # target is the start of the existing five-point pickup gait.
        measured = KeypointPoses(actual.positions[[4, 5, 1]], actual.orientations[[4, 5, 1]])
        turn = Rotation.from_euler("z", station.turn(q))
        upright = Rotation.identity()
        target = _poses(
            np.vstack([turn.apply(measured.positions[:2] - measured.positions[2]) + goal, goal]),
            Rotation.concatenate([turn * _rotation(measured.orientations[:2]), upright]),
        )
        site.clear_worktops(target.positions[:2])
        try:
            _APPROACH.stance(target).approach_distance(actual.positions[2:4])
        except ValueError as exc:
            shift = _rotation(q).inv().apply(goal - pelvis)
            raise ValueError(
                f"{exc}. Face the bench. Stance is {abs(shift[0]) * 100:.0f} cm "
                f"{'ahead' if shift[0] > 0 else 'back'}, {abs(shift[1]) * 100:.0f} cm "
                f"{'left' if shift[1] > 0 else 'right'}"
            ) from None
        stages = (
            PoseStage("steady", measured, 1.3, 1.0),
            PoseStage("align", target, 2.8, 1.0).from_pose(actual, 0.25, 1.0),
        )
        return cls(loading, tote, stock, stages)


def _stages(
    site: PackingSite, policy: PackingCandidate, stock: Stock, actual: KeypointPoses
) -> tuple[PoseStage, ...]:
    frame = site.frame
    stages = []
    torso = _work_pose(site, stock)
    lean = Rotation.from_euler(
        "ZY", [180, 6 if stock.bottle is not None else policy.tote_lean_deg], degrees=True
    )
    ready = Rotation.from_euler("ZY", [180, 20], degrees=True)

    def add(
        name: str,
        hands: FloatArray,
        turns: Rotation,
        duration: float,
        opened: bool,
        body: FloatArray = torso,
        attitude: Rotation = lean,
    ) -> None:
        goals = _poses(np.vstack([hands, body]), Rotation.concatenate([turns, attitude]))
        stages.append(PoseStage(name, frame.odom(goals), duration, float(opened)))

    start = frame.task(actual)
    # After Home either hand can be below the tote rim. Raise beside the body
    # before reaching across the bench, as for the original bottle approach.
    rim_height = site.source.height + site.tote_m[2]
    # A second outward sweep from raised wrists folds the shoulders
    # past the elbow-up solution. Travel directly from the parked pose.
    low = np.min(start.positions[4:6, 2])
    if stock.bottle is None:
        raise_hands = low < rim_height + 0.10
    else:
        span = start.positions[5, 1] - start.positions[4, 1]
        raise_hands = low < rim_height or span < site.tote_m[0] + 2 * _OPEN_PAD_M
    if raise_hands:
        # Fold out to the sides until the tips clear the worktop. A
        # straight lift folds the elbow at the shoulder and a forward
        # sweep clips the leading edge before the hands reach the rim.
        height = policy.bottle_raise_m if stock.bottle is not None else 0.15
        raised = start.positions[0] + np.array([[-0.05, -0.30, height], [-0.05, 0.30, height]])
        facing = Rotation.from_euler("ZY", [[225, 28], [135, 28]], degrees=True)
        add(
            "raise",
            raised,
            facing,
            3.65,
            True,
            start.positions[1],
            _rotation(start.orientations[1]),
        )
    if stock.bottle is not None and stock.side_grasp:
        # Keep the fingers across the barrel through lift and transport.
        # Turning a loaded wrist sideways at full extension displaces the
        # grip. Lay the bottle down over the center of the seated load.
        pose = stock.side_grasp
        wrist = Rotation.from_euler("ZY", [np.pi + pose.yaw, np.deg2rad(policy.pinch_pitch_deg)])
        pick = stock.bottle + np.array([0.0, 0.0, pose.height_m])
        release = stock.tote + np.array([0.0, 0.0, site.tote_m[2] + MAX_BOTTLE_WIDTH_M])
        high = max(pick[2], release[2]) + site.tote_m[2]
        spare = torso + np.array([-0.224, -0.245 if stock.hand else 0.245, 0.163])
        order = [stock.hand, 1 - stock.hand]
        for key, base, height, duration, opened in (
            ("over", pick, max(release[2], pick[2] + MAX_BOTTLE_WIDTH_M), 2.4, True),
            ("lower", pick, pick[2], policy.lower_s, True),
            ("close", pick, pick[2], 1.95, False),
            ("lift", pick, high, 2.0, False),
            ("move", release, high, 2.2, False),
            ("set", release, release[2], 1.9, False),
            ("release", release, release[2], 1.5, True),
            ("clear", release, high, 1.6, True),
        ):
            point = np.array([*base[:2], height]) - wrist.apply([GRIP_PIVOT_M, 0, 0])
            hands = np.array([point, spare])
            add(key, hands[order], Rotation.concatenate([wrist, ready])[order], duration, opened)
        parked = torso + np.array([[-0.202, -0.293, 0.159], [-0.202, 0.293, 0.159]])
        add("retract", parked, Rotation.concatenate([ready, ready]), 2.8, True)
    elif stock.bottle is not None:
        # Keep the second hand clear. Grasp the square body below the collar.
        spare = torso + np.array([-0.224, -0.245 if stock.hand else 0.245, 0.163])
        wrist = Rotation.from_euler("ZY", [180, policy.bottle_pitch_deg], degrees=True)
        reach = np.array([policy.bottle_offset_m, 0, 0.093]) - wrist.apply([GRIP_PIVOT_M, 0, 0])
        pick = stock.bottle
        bias = policy.insertion_bias_m
        if stock.hand and policy.right_insertion_bias_m is not None:
            bias = policy.right_insertion_bias_m
        slot = stock.insertion + np.array([*bias, 0.0])
        # When crossing the packed row, clear the pump tops with the whole
        # bottle. On the near side the hand can approach along the open pocket.
        height_m = 0.27 if stock.hand else policy.bottle_lift_m
        seat_m = 0.027
        front = stock.pocket is not None and stock.pocket[0] > 0
        if stock.pocket:
            # Offsets are relative to the measured pocket, in the surveyed
            # approach frame. On the near column the wrist pitches the base
            # towards the packed row. Leave space for both opening fingers.
            _, y, _ = stock.pocket
            if y:
                # Rear targets already include the wrist-to-bottle bias.
                # Preserve the trained outer offset for the front row.
                if front or policy.reach_actor is None:
                    slot[1] += np.sign(y) * 0.018
                if front:
                    seat_m = 0.078 if stock.hand else 0.070
                    slot[:2] += [0.021, -0.004] if stock.hand else [-0.002, -0.015]
            else:
                # The center pocket sits between two pump shoulders.
                # A shorter transfer also avoids folding the right elbow.
                if front:
                    slot[:2] += [0.021, 0.014] if stock.hand else [0.039, -0.030]
                else:
                    slot[:2] += [0.004, 0.022 if stock.hand else -0.022]
                height_m = 0.24
                seat_m = 0.093
        if stock.pocket and policy.reach_actor and stock.past_center:
            # The near pickups use the existing depth servo. Their grip
            # height, release and approach were trained together.
            slot += policy.reach_actor.insertion(stock.hand, stock.pocket, stock.yaw_rad)
            if front and stock.pocket[1]:
                # The outer finger can pull on the wall as the jaws open.
                # Lift the release and leave clearance on the outside.
                seat_m += 0.016
                slot[:2] += [0.003, -0.012 if stock.hand else 0.012]
            elif front:
                # The center has two neighbours. Keep the jaws above their
                # shoulders as they open.
                seat_m += 0.019
        # Beyond the rim, the G1 reaches the pump collar before its
        # barrel. Lower the pinch into the wall band and use a flatter
        # transfer from the rear edge so the loaded elbow stays unfolded.
        descent = policy.wrist_descent_s if stock.past_center else None
        rear = stock.tote[0] - pick[0] > site.tote_m[1] / 2
        grip_height = 0.0
        clearance = height_m
        if descent:
            grip_height = -0.012 if rear else -0.016
            if rear:
                height_m = 0.229
        for key, base, height, duration, opened in (
            ("over", pick, policy.bottle_approach_m, 2.4, True),
            ("lower", pick, grip_height, descent or policy.lower_s, True),
            ("close", pick, grip_height, 1.95, False),
            ("lift", pick, height_m, 2, False),
            ("move", slot, height_m, 2.2, False),
            ("set", slot, seat_m, 1.9, False),
            ("release", slot, seat_m, 1.5, True),
            ("clear", slot, clearance, 1.6, True),
        ):
            attitude, tool = wrist, reach
            if base is pick and stock.bottle_yaw:
                face = Rotation.from_euler("z", stock.bottle_yaw)
                attitude, tool = face * wrist, face.apply(reach)
            hands = np.array([base + tool + np.array([0, 0, height]), spare])
            if policy.reach_actor and front and stock.past_center and key == "move":
                # Keep the base above pumps until the hand is over the slot.
                hands[0, 2] += 0.030
            if rear and front and key == "move":
                # Cross the shoulder of the previous bottle before descending.
                hands[0, 0] += 0.015
            if descent and not stock.hand and key in ("lower", "close") and not policy.reach_actor:
                # The learned reach already accounts for the left finger's
                # sweep. Adding the fixed approach bias pinches the shoulder.
                hands[0, 0] += 0.017
            order = [stock.hand, 1 - stock.hand]
            add(key, hands[order], Rotation.concatenate([attitude, ready])[order], duration, opened)
        # Either wrist can occlude the adjacent pump in the head
        # camera. Park both hands outside the rim before recounting.
        parked = torso + np.array([[-0.202, -0.293, 0.159], [-0.202, 0.293, 0.159]])
        if front:
            parked[:, 2] += 0.024
        add("retract", parked, Rotation.concatenate([ready, ready]), 2.8, True)
    else:
        # Oblique opposing pinches leave room for the narrow lip between the pads.
        wrists = Rotation.from_euler(
            "ZYX",
            [
                [180 - s * policy.pinch_yaw_deg, policy.pinch_pitch_deg, s * policy.pinch_roll_deg]
                for s in (-1, 1)
            ],
            degrees=True,
        )
        wrists = Rotation.from_euler("z", stock.yaw_rad) * wrists
        grip = _rim_pinches(site, policy, stock)
        grip -= wrists.apply([GRIP_PIVOT_M, 0, 0])
        add("tote_over", grip + np.array([0, 0, policy.approach_clearance_m]), wrists, 2.6, True)
        add("tote_lower", grip, wrists, 1.7, True)
        add("tote_close", grip, wrists, 1.35, False)
        high = grip + np.array([0, 0, policy.lift_m])
        level = Rotation.from_euler("y", policy.level_deg, degrees=True) * wrists
        for name, seconds, opened in (
            ("tote_lift", 2.5, False),
            ("hold", 0.6, False),
            ("carry", policy.walk.duration, False),
            ("center", 1.65, False),
            ("place", 2.2, False),
            ("tote_release", 1.8, True),
            ("withdraw", 1.9, True),
            ("rest", policy.inspection.duration_s if policy.inspection else 1.1, True),
        ):
            add(name, high, level, seconds, opened)
    return tuple(stages)


_CORRECTIONS = {
    "over": 1,
    "lower": 3,
    "lift": 1,
    "move": 1,
    "set": 1,
    # Register both wrists *before* a finger can get caught on the lip.
    "tote_over": 2,
    "tote_lower": 1,
}
_PLACING = ("center", "place", "tote_release", "withdraw", "rest")


class PackingProgram(PoseProgram):
    """Finite closed-loop pickup or transfer. Observations gate every change of possession."""

    def __init__(
        self,
        policy: PackingCandidate,
        feedback: PackingFeedback,
        approach: PackingApproach,
        initial: KeypointPoses,
    ) -> None:
        stages = approach.stages
        if not stages:
            assert approach.stock is not None
            stages = _stages(feedback.site, policy, approach.stock, initial)
        super().__init__(stages, settle_seconds=_TRACKING_S)
        self.policy = policy
        self.feedback = feedback
        self.loading = approach.loading
        self.wrist_correction = WristCorrection()
        self._pinch_offset = np.zeros(3)
        self._sweep = np.zeros(3)
        self.carry_pitch = CarryPitch(policy.carry_actor) if policy.carry_actor else None
        self.stock = approach.stock
        self.observed_release: Stock | None = None
        self.hand = approach.stock.hand if approach.stock else 0
        self._pickup_opening = approach.stock.pickup_opening if approach.stock else 1.0
        self.home = KeypointPoses(initial.positions[[4, 5, 1]], initial.orientations[[4, 5, 1]])
        self.last_pose = initial
        self._target = self.stages[0].target
        self._translation = np.zeros((3, 3))
        self._rotation = Rotation.identity(3)
        self._refinements = 0
        self._missing_since: float | None = None
        self._feet: PlantedFeet | None = None
        self._arrival: KeypointPoses | None = None
        self._landing = np.zeros(2)
        self.rim_offset = np.zeros((2, 3))
        self._rim_openings = (policy.rim_opening, policy.rim_opening)
        self.placement_goal = np.array(feedback.site.goal_xy_m)
        self._placement = np.zeros(2)
        self._descent = self.policy.descent_m
        self._gait = policy.walk
        self.verified = False
        # A standalone skill leaves the same reference active at a measured
        # boundary. Continuous load and delivery run these stages uninterrupted.
        self.stop_after: Literal["lift", "hold", "center"] | None = None
        self.picked_at: float | None = None
        self.attempt = 1
        self.recovery: PackingRecovery | None = None
        self._empty_close = False
        self._last_close_command = 1.0

    @property
    def wrist_led(self) -> bool:
        return (
            self.policy.wrist_descent_s is not None
            and self.stock is not None
            and self.stock.past_center
            and self.stock.side_grasp is None
        )

    @property
    def pocket_xy_m(self) -> XY | None:
        """Physical slot center in the same odometry frame as the hand."""
        stock = self.stock
        if stock is None or stock.pocket is None:
            return None
        frame = self.feedback.site.frame
        pocket = stock.pocket_center
        if not stock.pocket[1]:
            # Leave clearance for opening the fingers between the two rows.
            pocket[0] -= 0.006
        target = stock.in_survey(pocket)
        x, y, _ = frame.rotation.inv().apply(target - frame.origin)
        return float(x), float(y)

    @property
    def maximum_duration(self) -> float:
        # A reviewed second reach includes a full withdrawal, reobservation
        # and a new approach. Use the existing multi-stage motion budget.
        if self.loading and self.policy.retry_empty_close:
            return COUNTER_DURATION
        return super().maximum_duration

    @property
    def phase(self) -> str:
        return self.recovery.phase if self.recovery else super().phase

    @property
    def opening(self) -> float:
        return self.recovery.opening if self.recovery else super().opening

    def resume(self, now: float, *, carry: bool) -> None:
        """Continue a held reference. Reobserve its geometry before moving."""
        if not self.waiting:
            raise ValueError("No verified grasp is waiting")
        self.require_grasp(now)
        self.stop_after = "center" if carry else None
        self.waiting = False

    def require_grasp(self, now: float) -> None:
        if not self.feedback.held(now, hand=self.hand, bottle=self.loading):
            raise ValueError("Expected a blocked jaw and closing effort")

    @property
    def openings(self) -> tuple[float, float]:
        if self.loading:
            gap = self._pickup_opening if self.phase in ("over", "lower") else self.opening
            return (1.0, gap) if self.hand else (gap, 1.0)
        # Once the bin rests on a table the pads only need to clear
        # its lip. A wide opening can sweep the adjacent pumps on withdrawal.
        if not self.opening:
            return 0.0, 0.0
        if self.phase == "tote_lower":
            return self._rim_openings
        # The last target remains in force after the action receipt.
        gap = (
            self.policy.release_opening
            if self.done or self.phase in _PLACING
            else self.policy.rim_opening
        )
        return gap, gap

    @property
    def needs_camera(self) -> bool:
        """Request observations near stopped targets, away from the fast servo loop."""
        if self.recovery:
            return self.recovery.needs_camera
        return self.phase in ("align", "retract", "hold", "carry", "center", "place", "rest") and (
            self.reference_end - self._previous_time <= 0.45
        )

    def correct(self, now: float, pose: KeypointPoses) -> None:
        self.last_pose = pose
        if self.phase == "tote_lower":
            assert self.stock is not None
            self.rim_offset, self._rim_openings = _rim_registration(
                self.policy, self.feedback.site, self.stock, pose
            )
        if self.recovery:
            self.recovery.correct(now, pose)

    @property
    def approaching(self) -> bool:
        return self.stages[0].name == "steady"

    @property
    def before_lift(self) -> bool:
        return (
            self.loading
            and not self.approaching
            and self.phase in ("prepare", "raise", "over", "lower", "close")
        )

    def check_release(self, measured: KeypointPoses) -> None:
        if not self.before_lift:
            raise ValueError("Withdrawal requires a pickup stopped before lift")
        if self.phase != "close":
            return
        # The fingers occlude the square shoulder. Compare the measured pad
        # centre with the pickup the registered head camera saw before reaching.
        # This is an in-place release only. No lowering or search with a load.
        contact = np.array([GRIP_PIVOT_M, 0.0, 0.0])
        target = self.stages[self.index].target
        i = self.hand
        expected = target.positions[i] + _rotation(target.orientations[i]).apply(contact)
        actual = measured.positions[4 + i] + _rotation(measured.orientations[4 + i]).apply(contact)
        delta = actual - expected
        if (
            not np.isfinite(delta).all()
            or abs(delta[2]) > 0.012
            or np.linalg.norm(delta[:2]) > 0.018
        ):
            raise ValueError("Grasp left the observed pickup. Use Restart Stack to reset the scene")

    def _set_approach(self, approach: PackingApproach) -> None:
        stock = approach.stock
        assert stock is not None
        self.stock = stock
        self.hand = stock.hand
        self._pickup_opening = stock.pickup_opening
        actual = self.last_pose
        self.home = KeypointPoses(actual.positions[[4, 5, 1]], actual.orientations[[4, 5, 1]])
        self.stages = approach.stages or _stages(self.feedback.site, self.policy, stock, actual)
        self.index = -1

    def _retry(self, approach: PackingApproach) -> None:
        self._set_approach(approach)
        self.recovery = None
        self.attempt += 1
        self._empty_close = False
        self._last_close_command = 1.0
        self._target = self.stages[0].target
        self._sweep.fill(0)
        self._translation[:] = 0
        self._rotation = Rotation.identity(3)
        self.wrist_correction = WristCorrection()

    def _on_target(self, center: FloatArray, tolerance: float) -> bool:
        if self.policy.nearest_landing:
            site = self.feedback.site
            return site.destination.fits(
                (center[0], center[1], site.destination.height), site.tote_m, np.pi / 2
            )
        return bool(np.linalg.norm(center - self.placement_goal) <= tolerance)

    def observe_close(self, opening: float) -> None:
        """Remember a commanded reversal while the gripper is closing on a bottle."""
        sample = self.feedback.shafts[self.hand]
        assert sample is not None
        shaft = sample.motor.position[0]
        # Only a reversal can mark a wide miss. The last descent command
        # is still active until the first closure prediction arrives.
        reopened = opening == 1.0 and self._last_close_command < opening
        self._last_close_command = opening
        if reopened or (shaft <= _BOTTLE_SHAFT_MAX and _DEX.opening_position(opening) > shaft):
            self._empty_close = True

    def _grip(self, now: float) -> None:
        if self.phase not in (
            "lift",
            "move",
            "set",
            "tote_lift",
            "hold",
            "carry",
            "center",
            "place",
        ):
            return
        if self.feedback.held(now, hand=self.hand, bottle=self.loading):
            self._missing_since = None
        elif self._missing_since is None:
            self._missing_since = now
        elif now - self._missing_since >= 0.08:
            # Load can come off a jaw as the worktop takes the weight. Keep
            # requiring fresh motor telemetry and recheck both depths until open.
            if self.phase == "place" and self.reference_end - now <= 0.3:
                center, gap = self.feedback.clearance(now, landing=True)
                if -0.006 <= gap <= 0.016 and self._on_target(center, 0.025):
                    return
            if self.loading:
                motor = self.feedback._fresh_shaft(now, self.hand).motor
                raise ValueError(
                    f"{self.phase}: lost blocked jaw or closing effort "
                    f"(shaft {motor.position[0]:.3f} rad, effort {motor.effort[0]:.3f})"
                )
            left, right = self.feedback._fresh_hands(now)
            raise ValueError(
                f"{self.phase}: tote grip lost "
                f"(left {left.position[0]:.3f} rad, effort {left.effort[0]:.3f}, "
                f"right {right.position[0]:.3f} rad, effort {right.effort[0]:.3f})"
            )

    def _check_effect(self, now: float) -> None:
        if self.phase == "align":
            actual = self.last_pose
            # A rim-only turn can reveal a bottle on the opposite side.
            # Only a full, post-landing inventory can choose the working
            # shoulder. Allow that new information to change the stance once.
            approach = PackingApproach.plan(
                self.feedback,
                now,
                self.loading,
                actual,
                after=self.reference_end,
                require_inventory=True,
                policy=self.policy,
            )
            stock = approach.stock
            assert stock is not None
            if approach.stages:
                if self.stock is not None:
                    station = Station(approach.stages[-1].target.positions[2], 0.0)
                    error = station.alignment(actual.positions[0], actual.orientations[0])
                    raise ValueError(f"Recheck the pickup after stepping. {error}")
            self._set_approach(approach)
        elif self.phase in ("close", "tote_close"):
            if not self.feedback.held(now, hand=self.hand, bottle=self.loading):
                if not self._empty_close:
                    raise ValueError("Closing did not produce the expected width and effort")
                # During reversal the drive can still exert closing effort.
                # Recovery opens in place and measures both open jaws before
                # moving away. Requiring unloaded jaws before opening stalls it.
                self.recovery = PackingRecovery(self, self.last_pose, empty_at=now)
        elif self.phase in ("release", "tote_release", "retract", "rest"):
            if not self.feedback.held(now, hand=self.hand, bottle=self.loading, released=True):
                raise ValueError("Open hand and unloaded motor not confirmed")
            if self.phase in ("retract", "rest"):
                self.observed_release = self.feedback.stock(
                    now,
                    "loaded" if self.loading else "delivered",
                    before=self.stock,
                    nearest_landing=self.policy.nearest_landing,
                )
                self.verified = True
        elif self.phase in ("hold", "carry", "center", "place"):
            if self.phase == "place":
                center, gap = self.feedback.clearance(now, landing=True)
            else:
                center, gap = self.feedback.clearance(now, at_grip=self.phase == "hold")
            site = self.feedback.site
            if self.phase == "hold":
                if gap <= 0:
                    raise ValueError("Tote did not clear the source")
                # Use the observed lever arm of the loaded tote about the
                # stance. After the half turn its horizontal offset reverses.
                feet = site.frame.task(self.last_pose).positions[2:4, :2].mean(axis=0)
                nominal = np.array([-0.47, 0.0])
                self._landing = (
                    site.goal_xy_m + nominal + self.policy.reach_mix * (center - feet - nominal)
                )
                # Preserve the measured clearance over the higher worktop.
                # Apply the correction during the turn, before the final stride.
                gait = self.policy.walk
                rise = site.destination.height - site.source.height + 0.096 - gap - gait.lift_m
                # A shallow lift can request more rise than the gait supports.
                # Use its available stroke and remeasure on arrival.
                rise = min(MAX_ARRIVAL_RISE_M, max(gait.arrival_rise_m, rise))
                self._gait = OpposingTables.model_validate(
                    {**gait.model_dump(), "arrival_rise_m": rise}
                )
                return
            if self.policy.nearest_landing and self.phase in ("carry", "center"):
                # The first stroke requests the rollback allowance once. After
                # lowering, project the observed footprint again. The tote can
                # move along the receiver while both pinches remain loaded.
                inset = self.policy.landing_inset_m if self.phase == "carry" else 0.0
                self.placement_goal = site.nearest_landing(center, inset)
            residual = self.placement_goal - center
            if self.phase == "carry":
                # Center above the table before descending. Use the first
                # stroke to take out excess height and horizontal error,
                # then measure again from the new posture.
                self._placement = self.policy.landing_gain * residual
                self._descent = max(0.0, gap - self.policy.descent_m)
                return
            if self.phase == "center":
                if not 0.025 <= gap <= 0.16 or np.linalg.norm(residual) > 0.095:
                    raise ValueError("Tote is outside the visual set-down range")
                self._placement = self.policy.landing_gain * residual + self.policy.landing_bias_m
                self._descent = gap + self.policy.descent_m - 0.096
            elif not -0.008 <= gap <= 0.023 or not self._on_target(center, 0.036):
                raise ValueError("Tote is not close enough to the observed landing to open")

    def _refine(self, now: float, observed: KeypointPoses) -> ReferenceUpdate:
        goal = self.stages[self.index].target
        if self.loading:
            # Leave the spare wrist parked through each visual servo correction.
            measured = KeypointPoses(goal.positions[:2].copy(), goal.orientations[:2].copy())
            measured.positions[self.hand] = observed.positions[self.hand]
            measured.orientations[self.hand] = observed.orientations[self.hand]
            observed = measured
        # When the wrist camera owns lateral alignment, correct only
        # pinch height. A second XY correction chases the pre-contact
        # bottle position or levers a seated bottle against its neighbours.
        vertical_only = (
            self.phase in ("lower", "set")
            and self.policy.reach_actor is not None
            and self.stock is not None
            and self.stock.pocket is not None
        )
        # A horizontal regrasp is registered at the barrel. Correct the
        # measured pinch position, including wrist tilt, at contact height.
        barrel = (
            self.stock is not None
            and self.stock.side_grasp is not None
            and self.phase in ("lower", "set")
        )
        if vertical_only or barrel or self.phase in ("tote_over", "tote_lower"):
            # Align the distal tips above the lip, then the grasp centers
            # when seated. Include the displacement due to wrist tilt.
            tool = [_HAND_LENGTH_M if self.phase == "tote_over" else GRIP_PIVOT_M, 0.0, 0.0]
            actual = _rotation(observed.orientations).apply(tool)
            desired = _rotation(goal.orientations[:2]).apply(tool)
            measured_tips = observed.positions + actual - desired
            if vertical_only:
                measured_tips[:, :2] = goal.positions[:2, :2]
            xyz = refine_wrist_positions(
                goal.positions,
                self._target.positions,
                measured_tips,
                gain=0.77,
                max_offset=0.12,
            )
            self._target = KeypointPoses(xyz, self._target.orientations)
        else:
            self._target = refine_wrist_poses(
                goal,
                self._target,
                observed,
                gain=0.77,
                max_position_offset=0.12,
                max_orientation_offset=0.4,
                saturate_orientation=self.loading and self.policy.visual_motion is not None,
            )
        self._translation = self._target.positions - goal.positions
        self._rotation = _rotation(self._target.orientations) * _rotation(goal.orientations).inv()
        self._refinements += 1
        self.reference_end = now + 1.05
        return ReferenceUpdate(self._target, 1.05, correction=True)

    def _reach_offset(self, actor: ReachActor | None) -> FloatArray:
        # Measure once after the approach has settled. Hold the correction
        # through closure and let the existing lift spline blend it out.
        assert self.stock is not None and self.stock.bottle is not None
        frame = self.feedback.site.frame
        measured = frame.task(self.last_pose)
        base = measured.positions[0]
        goal = self.stock.bottle
        wrist = 4 + self.hand
        tip = measured.positions[wrist] + _rotation(measured.orientations[wrist]).apply(
            [GRIP_PIVOT_M, 0, 0]
        )
        # Cross the paddle with both jaws clear. The extended reach already
        # compensates for measured drift, so add only the paddle overhang.
        sweep = np.zeros(3)
        if self.stock.paddle_xy_m is not None:
            axis = np.array([-np.sin(self.stock.bottle_yaw), np.cos(self.stock.bottle_yaw)])
            origin = goal if actor else tip
            sweep[:2] = axis * (np.subtract(self.stock.paddle_xy_m, origin[:2]) @ axis)
        if actor is None:
            self._sweep = frame.rotation.inv().apply(sweep)
            return np.zeros(3)
        sweep[1] += actor.sweep(self.hand, tip[1] - goal[1])
        self._sweep = frame.rotation.inv().apply(sweep)
        forward = base[0] - goal[0]
        lateral = (2 * self.hand - 1) * (goal[1] - base[1]) - _APPROACH.stance_width / 2
        return np.asarray(
            frame.rotation.inv().apply(actor.correction(forward, lateral, self.hand, tip - goal)),
            dtype=np.float64,
        )

    def approach_arc(self, progress: float) -> FloatArray:
        """Drift compensation peaks at the pump, and ends before contact with the barrel."""
        return np.asarray(
            self._sweep * np.sin(np.pi * min(progress / 0.85, 1.0)) ** 2, dtype=np.float64
        )

    def _cross(self, previous: KeypointPoses, target: KeypointPoses) -> ReferenceUpdate:
        site = self.feedback.site
        stance = np.array([*self._landing, 0.0])
        landing = site.frame.rotation.inv().apply(stance - site.frame.origin)[:2]
        target.positions[2, :2] = landing
        gait = self._gait
        self._feet = PlantedFeet(landing, -np.pi, gait.stance_width_m)
        pos = previous.positions.copy()
        pos[:, :2] += landing - previous.positions[2, :2]
        pos[:2, :2] = 2 * pos[2, :2] - pos[:2, :2]
        pos[:2, 2] += gait.lift_m + gait.arrival_rise_m
        pos[2, 2] += 0.012
        self._arrival = _poses(
            pos, Rotation.from_euler("z", -np.pi) * _rotation(previous.orientations)
        )
        return ReferenceUpdate(target, gait.duration, walk=gait)

    @property
    def placement_shift(self) -> FloatArray:
        """Increment from the current grasp for this stroke, in odometry."""
        return np.array([-self._placement[0], -self._placement[1], -self._descent])

    def _place(self, stage: PoseStage) -> ReferenceUpdate:
        if self._feet is None or self._arrival is None:
            raise ValueError("No arrival stance for set-down")
        # Match the wrist controller, which starts each measured stroke at
        # the previous grasp. Keep the final pose through opening.
        start = self._arrival if stage.name == "center" else self._target
        pos = start.positions.copy()
        if stage.name in ("center", "place"):
            pos[:2] += self.placement_shift
        elif stage.name == "withdraw":
            pos[:2, 2] += 0.179
        self._target = KeypointPoses(pos, start.orientations.copy())
        return ReferenceUpdate(self._target, stage.duration, walk=self._feet)

    def step(
        self,
        now: float,
        observed_wrists: KeypointPoses,
        *,
        settled: bool,
        observation: ObjectObservation | None = None,
    ) -> ReferenceUpdate | None:
        self._check_tick(now, observed_wrists)
        if self.done:
            return None
        if self.recovery:
            update = self.recovery.step(now, observed_wrists, settled=settled)
            self.wait_reason = self.recovery.wait_reason
            if not self.recovery.done:
                return update
            if self.attempt == 2 or not self.policy.retry_empty_close:
                raise ValueError("Empty bottle grasp. Arms withdrawn. Select Pick to try again")
            # Bind the new reach to the post-withdrawal inventory. A miss can
            # displace the bottle and even change which hand should approach.
            approach = PackingApproach.plan(
                self.feedback,
                now,
                True,
                self.last_pose,
                after=self.recovery.reference_end,
                # The direct extended reach just missed. Reassess the
                # normal stance from the new view before reaching again.
                require_inventory=True,
            )
            self._retry(approach)
        if self.phase == "close":
            # A full empty stroke and a policy-directed reopen are separate
            # ways to miss. observe_close records the latter.
            sample = self.feedback.shafts[self.hand]
            if sample and sample.captured >= self.reference_end - self.stages[self.index].duration:
                motor = sample.motor
                if motor.position[0] <= _DEX.command_closed_rad:
                    self._empty_close = True
        self._grip(now)
        if self.waiting:
            return None
        if self.index >= 0:
            due = self.reference_end + self.settle_seconds
            if now + 1e-6 < due:
                return None
            # The wrist servo already closed the lateral error. Replaying a
            # correction to the original head target here pushes the bottle.
            guided = self.phase == "lower" and self.wrist_led
            if not guided and self._refinements < _CORRECTIONS.get(self.phase, 0):
                return self._refine(now, observed_wrists)
            try:
                if self.phase == "place" and not self._refinements:
                    # The torso settles under load. Close the measured air gap
                    # with both hands still gripping, then reobserve the desk.
                    center, gap = self.feedback.clearance(now, landing=True)
                    if gap > 0 and self._on_target(center, 0.036):
                        self._placement.fill(0)
                        self._descent = gap
                        self._refinements += 1
                        self.wait_reason = None
                        stage = self.stages[self.index]
                        self.reference_end = now + stage.duration
                        return replace(self._place(stage), correction=True)
                self._check_effect(now)
                self.wait_reason = None
                if self.recovery:
                    return None
                if self.phase == self.stop_after:
                    self.require_grasp(now)
                    if self.phase in ("lift", "hold"):
                        self.picked_at = self.feedback.grasp_observed_at(self.hand)
                    self.waiting = True
                    return None
            except ValueError as exc:
                self.wait_reason = str(exc)
                if now > due + 0.70:
                    raise
                return None
        self.index += 1
        self._refinements = 0
        if self.done:
            if not self.verified:
                raise ValueError("Withdrawal did not confirm physical completion")
            return None
        stage = self.stages[self.index]
        self.reference_end = now + stage.duration
        if stage.name in _PLACING:
            return self._place(stage)
        previous = self._target
        if stage.name == "retract" and self.loading:
            self._translation[:] = 0
            self._rotation = Rotation.identity(3)
        self._target = _poses(
            stage.target.positions + self._translation,
            self._rotation * _rotation(stage.target.orientations),
        )
        if stage.name == "lower":
            actor = self.policy.reach_actor if self.wrist_led else None
            self._pinch_offset = self._reach_offset(actor)
        if stage.name in ("lower", "close"):
            self._target.positions[self.hand] += self._pinch_offset
        if stage.name == "align":
            return ReferenceUpdate(self._target, stage.duration, walk=_APPROACH)
        if stage.name == "carry":
            return self._cross(previous, self._target)
        # A longer crossover or an oblique starting pose can require more
        # time than the nominal trajectory, including accumulated corrections.
        if self.index > 0:
            start = KeypointPoses(
                self.last_pose.positions.copy(), self.last_pose.orientations.copy()
            )
            start.positions[[4, 5, 1]] = previous.positions
            start.orientations[[4, 5, 1]] = previous.orientations
            stage = replace(stage, target=self._target).from_pose(start, 0.25, 1.0)
            self.reference_end = now + stage.duration
        return ReferenceUpdate(self._target, stage.duration)


class ArmHome(PoseProgram):
    """Retract empty hands to the policy stance at the current heading."""

    controls_grippers = False

    def __init__(
        self,
        feedback: PackingFeedback,
        measured: KeypointPoses,
        reference: KeypointPoses,
        neutral: KeypointPoses,
        linear: float,
        angular: float,
    ) -> None:
        self.feedback = feedback
        root = measured.positions[0]
        attitude = _rotation(measured.orientations[0])
        if not 0.70 < root[2] < 0.84 or attitude.as_matrix()[2, 2] < 0.94:
            raise ValueError("Stand upright before returning the arms home")
        station = Station(root.copy(), float(attitude.as_euler("ZYX")[0]))
        site = feedback.site
        rim = max(site.source.height, site.destination.height) + site.tote_m[2]
        stages = station.move(reference, neutral, linear, angular, rim_height=rim)
        super().__init__(stages, settle_seconds=_TRACKING_S)

    def step(
        self,
        now: float,
        observed_wrists: KeypointPoses,
        *,
        settled: bool,
        observation: ObjectObservation | None = None,
    ) -> ReferenceUpdate | None:
        self.feedback.require_empty(now)
        if self.index == len(self.stages) - 1 and now >= self.reference_end + self.settle_seconds:
            target = self.stages[-1].target
            error = np.linalg.norm(observed_wrists.positions - target.positions[:2], axis=1)
            angle = (
                _rotation(observed_wrists.orientations) * _rotation(target.orientations[:2]).inv()
            ).magnitude()
            if np.max(error) > 0.075 or np.max(angle) > 0.40:
                if now > self.reference_end + self.settle_seconds + 1.0:
                    raise ValueError("Wrists have not reached home. Check arm clearance")
                self.wait_reason = "Checking wrist position"
                return None
            self.wait_reason = None
        return super().step(now, observed_wrists, settled=settled, observation=observation)


class PackingRecovery(PoseProgram):
    """Back out along an interrupted pickup approach, then reobserve the bench."""

    def __init__(
        self,
        pickup: PackingProgram,
        initial: KeypointPoses,
        *,
        resume: "PackingRecovery | None" = None,
        empty_at: float | None = None,
    ) -> None:
        self.feedback = pickup.feedback
        self._opened_at = empty_at
        self._pickup = pickup
        self.returned = False
        self.verified = False
        # The three-point targets are ordered left wrist, right wrist, torso.
        self.last_pose = initial
        previous = resume.last_pose if resume else pickup.last_pose
        shift = np.linalg.norm(initial.positions - previous.positions, axis=1)
        turn = (
            _rotation(initial.orientations) * _rotation(previous.orientations).inv()
        ).magnitude()
        if np.max(shift) > 0.06 or np.max(turn) > 0.40:
            raise ValueError(
                "Robot moved since cancellation. Check the grasp and restart the stack"
            )
        if resume is not None and (resume.index >= 0 or empty_at is not None):
            # Keep the uncompleted targets. When stopped during opening,
            # recheck both open strokes before the first withdrawal target.
            if resume.index >= 0:
                self._opened_at = resume._opened_at
            super().__init__(resume.stages[max(0, resume.index) :], settle_seconds=_TRACKING_S)
            return
        if empty_at is None:
            pickup.check_release(initial)
        stages = []
        raised = pickup.stages[0]
        if pickup.phase in ("lower", "close"):
            # First move straight up at the observed pickup, keeping the wrist
            # orientation. Never sweep across the bottle with partly closed fingers.
            high = KeypointPoses(initial.positions[[4, 5, 1]], initial.orientations[[4, 5, 1]])
            hand = pickup.hand
            # The optional raise is absent when the wrists start parked.
            over = next(stage for stage in pickup.stages if stage.name == "over")
            # Retreat past the dispenser even with a shallow pregrasp.
            high.positions[hand, 2] = max(
                high.positions[hand, 2] + 0.15, over.target.positions[hand, 2]
            )
            stages.append(PoseStage("clear", high, 1.95, 1.0))
        if raised.name == "raise" and pickup.phase not in ("prepare", "raise"):
            stages.append(PoseStage("withdraw", raised.target, 2.85, 1.0))
        stages.append(PoseStage("return", pickup.home, raised.duration, 1.0))
        super().__init__(tuple(stages), settle_seconds=_TRACKING_S)

    @property
    def needs_camera(self) -> bool:
        return self.phase == "return" and self.reference_end - self._previous_time <= 0.45

    def retry(self, now: float, actual: KeypointPoses) -> "PackingRecovery":
        """Revalidate a stopped withdrawal without losing its original pickup."""
        if self.index < 0:
            if self._pickup.recovery is self:
                self.feedback.require_empty(now)
                return PackingRecovery(self._pickup, actual, resume=self, empty_at=now)
            self.feedback.check_pickup_return(now, self._pickup.phase, self._pickup.hand)
        elif self._opened_at is None or not self.feedback.both_open(
            now, after=self._opened_at, settling=True
        ):
            raise ValueError("Both grippers must be open and unloaded before withdrawal")
        return PackingRecovery(self._pickup, actual, resume=self)

    def correct(self, now: float, pose: KeypointPoses) -> None:
        if self._opened_at is None:
            self._pickup.check_release(pose)
        self.last_pose = pose

    @property
    def phase(self) -> str:
        return "open" if self.index < 0 else super().phase

    def step(
        self,
        now: float,
        observed_wrists: KeypointPoses,
        *,
        settled: bool,
        observation: ObjectObservation | None = None,
    ) -> ReferenceUpdate | None:
        # The coordinator sends both open commands on the first tick. Preserve
        # the held world reference until release is confirmed by both shafts.
        if self._opened_at is None:
            self.feedback.check_pickup_return(now, self._pickup.phase, self._pickup.hand)
            self._opened_at = now
            return None
        if not self.feedback.both_open(now, after=self._opened_at, settling=self.index < 0):
            # Allow the same opening and settling time as the pickup's release.
            if self.index < 0 and now - self._opened_at < 1.5 + self.settle_seconds:
                return None
            # A failed close can wedge a tilted object across both fully
            # open fingers. Disengage only along the vertical pickup path.
            # Both drives must be unloaded before the lateral withdrawal.
            clearing = self.index < 0 or (
                self.phase == "clear" and now < self.reference_end + self.settle_seconds
            )
            if not (
                clearing
                and self._pickup.recovery is self
                and self.feedback.wedged_open(now, self._pickup.hand)
            ):
                raise ValueError("Both grippers must be open and unloaded before withdrawal")
        if self.phase == "return" and now >= self.reference_end + self.settle_seconds:
            target = self.stages[-1].target.positions[:2]
            if np.linalg.norm(observed_wrists.positions - target, axis=1).max() > 0.075:
                raise ValueError("Wrists have not returned to the starting pose")
            self.returned = True
            try:
                self.feedback.stock(now, "ready", after=self.reference_end)
            except ValueError as exc:
                if now > self.reference_end + self.settle_seconds + 1.5:
                    raise
                self.wait_reason = str(exc)
                return None
            self.wait_reason = None
            self.verified = True
        return super().step(now, observed_wrists, settled=settled, observation=observation)
