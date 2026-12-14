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

"""An OpenYAM arm's joint error that its encoders cannot see.

A joint's motor encoder sits before the gearbox and the link. A zero set off true, or a
gearbox and link that flex under the arm's own weight, put the joint somewhere other than
where the encoder says. Then everything that trusts the reading is off by the same amount:
tf, the planner, the robot API and the cameras mounted on the arm. Arm 129, for example,
had its grasp point about 3 cm below the model's prediction at home.

The correction per joint is a fixed offset plus a compliance times the joint's gravity
torque (by the URDF's masses)::

    true = encoder + offset + compliance * gravity_torque(encoder)

``experimental/openyam_cell/fit_sag.py`` fits both from wrist-camera pictures of a board
on the table. The file it writes::

    {"joints": ["yam_joint1", ...], "offset_rad": [...], "compliance_rad_per_nm": [...],
     "source": "...", "reprojection_px": 1.8}
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass, field
import json
from pathlib import Path
from threading import Lock
from typing import Any

import numpy as np
from numpy.typing import NDArray
import pinocchio

from dimos.robot.assets.model import RobotModel

FloatArray = NDArray[np.float64]

#: The correction file's name, beside the arm's ``calibration.json``.
JOINT_CORRECTION_FILENAME = "joint_correction.json"
#: Fixed-point steps from a true angle back to the encoder's (the correction changes
#: slowly with the angle, so each step gains about three orders of magnitude).
_INVERSE_STEPS = 3
#: The largest correction a file may hold for one joint (rad): a sanity bound, ~10 deg.
MAX_CORRECTION_RAD = 0.18


@dataclass
class JointCorrection:
    """Maps a 6-joint arm's encoder angles to true angles and back.

    Attributes:
        joints: The arm joints the correction applies to, in order.
        offset_rad: Each joint's fixed error (rad).
        compliance_rad_per_nm: Each joint's deflection per N m of gravity torque.
        model: The robot model whose URDF masses give the gravity torque.
    """

    joints: tuple[str, ...]
    offset_rad: FloatArray
    compliance_rad_per_nm: FloatArray
    model: RobotModel
    source: str = ""
    _pin: Any = field(init=False, repr=False)
    _data: Any = field(init=False, repr=False)
    _q0: FloatArray = field(init=False, repr=False)
    _iq: list[int] = field(init=False, repr=False)
    _iv: list[int] = field(init=False, repr=False)
    _lock: Lock = field(init=False, repr=False, default_factory=Lock)

    def __post_init__(self) -> None:
        n = len(self.joints)
        self.offset_rad = np.asarray(self.offset_rad, dtype=np.float64).reshape(-1)
        self.compliance_rad_per_nm = np.asarray(
            self.compliance_rad_per_nm, dtype=np.float64
        ).reshape(-1)
        if self.offset_rad.shape != (n,) or self.compliance_rad_per_nm.shape != (n,):
            raise ValueError("joint correction needs one offset and one compliance per joint")
        if not (
            np.isfinite(self.offset_rad).all() and np.isfinite(self.compliance_rad_per_nm).all()
        ):
            raise ValueError("joint correction values must be finite")
        self._pin = pinocchio.buildModelFromXML(self.model.load().xml)
        self._data = self._pin.createData()
        self._q0 = pinocchio.neutral(self._pin)
        self._iq, self._iv = [], []
        for name in self.joints:
            if not self._pin.existJointName(name):
                raise ValueError(f"joint correction names a joint the model lacks: {name}")
            joint = self._pin.joints[self._pin.getJointId(name)]
            self._iq.append(joint.idx_q)
            self._iv.append(joint.idx_v)

    def gravity(self, encoder: Sequence[float] | FloatArray) -> FloatArray:
        """Each joint's gravity torque (N m) at these angles, by the URDF's masses."""
        q = self._q0.copy()
        q[self._iq] = np.asarray(encoder, dtype=np.float64)
        with self._lock:
            tau = pinocchio.computeGeneralizedGravity(self._pin, self._data, q)
        return np.asarray(tau, dtype=np.float64)[self._iv]

    def error(self, encoder: Sequence[float] | FloatArray) -> FloatArray:
        """True minus encoder angle per joint (rad) at these encoder angles."""
        return self.offset_rad + self.compliance_rad_per_nm * self.gravity(encoder)

    def true_from_encoder(self, encoder: Sequence[float] | FloatArray) -> FloatArray:
        q: FloatArray = np.asarray(encoder, dtype=np.float64)
        return np.asarray(q + self.error(q), dtype=np.float64)

    def encoder_from_true(self, true: Sequence[float] | FloatArray) -> FloatArray:
        """The encoder angles that put the joints at ``true``."""
        target: FloatArray = np.asarray(true, dtype=np.float64)
        q = target.copy()
        for _ in range(_INVERSE_STEPS):
            q = np.asarray(target - self.error(q), dtype=np.float64)
        return q

    @classmethod
    def load(cls, path: Path, model: RobotModel, joints: Sequence[str]) -> JointCorrection:
        """The correction in ``path``, for ``joints`` of ``model``.

        Raises:
            ValueError: The file is for other joints, or a correction is implausibly large
                over the arm's travel.
        """
        data = json.loads(Path(path).read_text())
        if list(data["joints"]) != list(joints):
            raise ValueError(f"{path} corrects {data['joints']}, not {list(joints)}")
        correction = cls(
            tuple(joints),
            np.asarray(data["offset_rad"], dtype=np.float64),
            np.asarray(data["compliance_rad_per_nm"], dtype=np.float64),
            model,
            source=str(path),
        )
        if np.max(np.abs(correction.offset_rad)) > MAX_CORRECTION_RAD:
            raise ValueError(f"{path}: an offset over {MAX_CORRECTION_RAD} rad; refit it")
        return correction

    def describe(self) -> str:
        parts = []
        for name, c, k in zip(
            self.joints,
            np.degrees(self.offset_rad),
            np.degrees(self.compliance_rad_per_nm),
            strict=True,
        ):
            if c or k:
                parts.append(f"{name} {c:+.2f} deg {k:+.3f} deg/Nm")
        return ", ".join(parts) or "none"
