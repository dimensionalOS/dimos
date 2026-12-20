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

"""Estimate the delivery controller's inputs from a calibrated, planted G1.

Only the demonstration specifies the order of the objects. The head imager
locates them in the current stance. During transfer to the tote, the active
Dex1 camera estimates where the held base actually is relative to the jaws.
There is no access here to a plant, trial configuration or privileged poses.
"""

from __future__ import annotations

from collections import deque
from pathlib import Path
from typing import Literal

import cv2
from delivery_motion import Segment, View
from metric_landmarks import Array, Depth, Pixels, Plane, coordinates, image_input, locate, network
import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation
from scipy.special import logsumexp, softmax

from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.perception.fiducial.registration import Registration
from dimos.robot.unitree.g1.carry import GRIP_PIVOT_M
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.keypoint_kinematics import KeypointKinematics
from dimos.robot.unitree.g1.survey_tracking import _sole_points

GRID = Plane((224, 320), 0.0032, 0.14)
CENTER = np.array([-0.382, 0.0])
# Radius of the G1 sole contact spheres in the manipulation URDF.
SOLE_RADIUS_M = 0.005
Camera = Literal["head", "left", "right"]


def layout(logits: NDArray[np.float32], center: Array) -> tuple[Array, Array, Array]:
    """Return base XY, loose/in-tote/unlocalized probabilities and rim corners.

    The position is conditional on a surface observation. Each pair of
    maps votes for the same object on a different surface.
    """
    count, rows, cols = logits.shape
    votes = logits[:-4].reshape((count - 4) // 2, 2, -1)
    evidence = logsumexp(votes, axis=-1)
    probability = softmax(np.column_stack((evidence, np.zeros(len(votes)))), axis=-1)
    mass = softmax(votes.reshape(len(votes), -1), axis=1).reshape(votes.shape).sum(1)
    v, u = np.mgrid[:rows, :cols]
    bases = GRID.points(mass @ (4 * np.column_stack((u.ravel(), v.ravel()))), center)
    corners = GRID.points(coordinates(logits[-4:], stride=4), center)
    return bases, probability, corners


def rim(corners: Array) -> tuple[Array, Array]:
    """Rigid rectangular rim fit from four ordered corners at the lip."""
    along = corners[1] - corners[0] + corners[2] - corners[3]
    across = corners[2] + corners[3] - corners[0] - corners[1]
    axis = along + np.array([across[1], -across[0]])
    yaw = np.arctan2(axis[1], axis[0])
    return corners.mean(0), Rotation.from_euler("z", yaw).as_matrix()


def stance(positions: Array, rotations: Array, feet: Array) -> Array:
    """Pelvis relative to the two planted feet. Never used for walking odometry."""
    soles = positions[2:4, None, :] + feet @ rotations[2:4].transpose(0, 2, 1)
    root = -soles.mean((0, 1))
    root[2] = SOLE_RADIUS_M - soles[:, :, 2].min()
    return np.asarray(root, dtype=float)


class Body:
    """Encoder FK at exposure time in the stance frame. Align initial heading once."""

    def __init__(self, mount: Registration) -> None:
        self.kinematics = KeypointKinematics()
        self.feet = _sole_points()
        self.offset = np.array(mount.origin_m)
        self.rotation = Rotation.from_quat(mount.rotation_xyzw).as_matrix()
        self.heading: Rotation | None = None

    def read(self, enc: JointState, imu: Imu) -> None:
        raw = Rotation.from_quat(np.array(tuple(imu.orientation)))
        if self.heading is None:
            self.heading = Rotation.from_euler("z", np.pi - raw.as_euler("ZYX")[0])
        rot = self.heading * raw
        joints = dict(zip(enc.name, enc.position, strict=True))
        state = self.kinematics.world(
            np.array([joints[j] for j in G1_JOINT_NAMES]),
            np.zeros(3),
            rot.as_quat(scalar_first=True),
        )
        R = Rotation.from_quat(state.orientations, scalar_first=True).as_matrix()
        pos = state.positions
        self.pelvis = rot.as_matrix()
        self.root = stance(pos, R, self.feet)
        self.grips = pos[4:] + self.root + GRIP_PIVOT_M * R[4:, :, 0]
        self.wrists = R[4:]
        self.origin = self.root + pos[1] + R[1] @ self.offset
        self.axes = R[1] @ self.rotation


def camera(tick: int, s: Segment, stride: int = 15) -> Camera | None:
    """The observation schedule of this recording, in 50 Hz control ticks."""
    e = s.ticks
    if tick in (145, 185, 225, 270, 310):
        return "head"
    if s.hand is None:
        if tick - e["tote_lower"] in (-281, -216, -161, -126, -91, -31, 34):
            return "head"
    else:
        if tick in (
            e["over"] + 15,
            e["lower"] - 100,
            e["lower"] - 35,
            e["move"] + 20,
            e["move"] + 88,
            e["set"] - 24,
            e["set"] + 40,
            e["done"] - 15,
        ):
            return "head"
        if e["move"] + 15 <= tick < e["release"] - 25 and tick % stride == 0:
            return "left" if s.hand == 0 else "right"
    return None


class Tracker:
    """Fuse the observed opening layout, moving lip and held payload over a pick."""

    def __init__(
        self, assets: Path, intrinsics: Array, mount: Registration, support_m: float
    ) -> None:
        self.body = Body(mount)
        self.lens = intrinsics
        self.table = support_m
        self.start = network(assets / "start.onnx")
        self.tray = network(assets / "rim.onnx")
        self.held = network(assets / "wrist.onnx")
        self.positions: list[Array] = []
        self.edges: deque[Array] = deque(maxlen=3)
        self.offset_mm: Array
        self.axis: Array
        self.contact_logit: float

    def head(self, rgb: Pixels, depth: Depth, *, opening: bool) -> None:
        body = self.body
        center = body.root[:2] + CENTER
        img = GRID.project(rgb, depth, body.origin, body.axes, self.lens, center, self.table)
        self.overhead, self.center = img, center
        xy = locate(self.start if opening else self.tray, img, GRID, center)
        if opening:
            self.positions.append(xy[:6])
            x = np.median(np.asarray(self.positions), axis=0)
            self.bottles = np.column_stack([x, np.full(6, self.table)])
        self.edges.append(xy[-4:])
        mid, self.rotation = rim(np.median(np.asarray(self.edges), axis=0))
        self.tote = np.r_[mid, self.table]

    def wrist(self, rgb: Pixels, segment: Segment) -> tuple[Pixels, NDArray[np.float32]]:
        """RGB plus target identity and measured gravity in the active wrist frame."""
        h = segment.hand
        assert h is not None
        image = np.asarray(cv2.resize(rgb, (128, 96), interpolation=cv2.INTER_AREA), dtype=np.uint8)
        state = np.r_[np.eye(6)[segment.index], self.body.wrists[h, 2]].astype("f")
        result = self.held.run(["offset"], {"rgb": image_input(image), "state": state[None]})[0][0]
        self.offset_mm = np.asarray(result[:3], dtype=float)
        self.axis = np.asarray(result[3:6], dtype=float)
        self.contact_logit = float(result[6])
        return image, state

    def view(self, tick: int, segment: Segment) -> View:
        h = segment.hand
        if not self.positions:
            # Before the first exposure the recording only holds the arms.
            return View(self.body.pelvis, np.zeros((2, 3)), np.zeros(3), np.eye(3))
        obj = self.tote if h is None else self.bottles[segment.index]
        if h is not None and segment.ticks["move"] + 45 <= tick < segment.ticks["release"]:
            obj = self.body.grips[h] + self.body.wrists[h] @ self.offset_mm * 0.001
        return View(self.body.pelvis, self.body.grips - obj, obj - self.tote, self.rotation)
