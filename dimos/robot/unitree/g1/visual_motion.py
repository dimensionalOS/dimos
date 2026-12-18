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


"""Camera-rate motion policy and pivot-preserving tracking for either G1 hand."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
from numpy.typing import NDArray
import onnxruntime as ort
from pydantic import BaseModel, ConfigDict
from scipy.spatial.transform import Rotation

from dimos.autoresearch.artifact import digest
from dimos.robot.unitree.g1.carry import GRIP_PIVOT_M
from dimos.robot.unitree.g1.motion_reference import CONTROL_RATE
from dimos.robot.unitree.g1.pickup_observation import STRIDE, Float, Tensor

PHASES = ("over", "lower", "close", "lift", "move", "set", "release", "clear", "retract")
HISTORY = 3
SHAPE = (30, 40)
# Network units to survey metres, radians about the pinch, waist pitch and jaw fraction.
SCALE = np.array([0.02, 0.02, 0.02, 0.12, 0.12, 0.06, 0.20])


def view(rgb: NDArray[np.uint8]) -> Tensor:
    """One intensity channel from the active wrist. Both paths start with the 80x60 crop."""
    mono = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    return (
        np.asarray(cv2.resize(mono, SHAPE[::-1], interpolation=cv2.INTER_AREA), dtype=np.float32)
        / 127.5
        - 1.0
    )


def context(
    phase: str,
    hand: int,
    base: Float,
    wrist: Float,
    reference: Float,
    source: Float,
    destination: Float,
) -> Tensor:
    """Use only the observation and the current request, all in the survey frame."""
    step = np.zeros(len(PHASES))
    step[PHASES.index(phase)] = 1
    side = hand * 2 - 1
    return np.asarray(
        np.r_[
            step,
            side,
            (source - base) * [5, 5, 5] + [2.3, 0, 0.4],
            (destination - base) * [5, 5, 5] + [2.3, 0, 0.4],
            (wrist - source) * 5,
            (wrist - destination) * 5,
            (reference - wrist) * 15,
        ],
        dtype=np.float32,
    )


class MotionSettings(BaseModel):
    """The exported sensor network and the scale of its learned corrections."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    sha256: str
    gain: float = 1.0


@dataclass(frozen=True)
class MotionObservation:
    sha256: str
    attempt: str
    phase: str
    state: Tensor


@dataclass(frozen=True)
class MotionUpdate:
    capture: float
    action: Float


class VisualMotion:
    """One sensor branch exported from the paired training graph. No solver inputs."""

    def __init__(self, path: Path, options: ort.SessionOptions) -> None:
        self.sha256 = digest(path)
        self.session = ort.InferenceSession(
            str(path), sess_options=options, providers=["CPUExecutionProvider"]
        )
        self.attempt: str | None = None
        self.stamp = -np.inf
        self.history: Tensor
        self.image: Tensor
        self.samples = 0

    def infer(
        self, observation: MotionObservation, stamp: float, rgb: NDArray[np.uint8]
    ) -> MotionUpdate | None:
        if observation.sha256 != self.sha256:
            raise ValueError("Selected motion policy differs from the installed sensor network")
        if self.samples and round((stamp - self.stamp) * CONTROL_RATE) < STRIDE:
            return None
        self.stamp = stamp
        if observation.attempt != self.attempt:
            self.attempt = observation.attempt
            self.history = np.repeat(observation.state[None], HISTORY, axis=0)
        else:
            self.history = np.concatenate((self.history[1:], observation.state[None]))
        self.image = view(rgb)
        raw = self.session.run(
            ["action"], dict(depth=self.image[None], history=self.history[None])
        )[0][0]
        self.samples += 1
        return MotionUpdate(stamp, np.asarray(raw, dtype=np.float64))


def steer(wrists: Float, turns: Float, hand: int, survey_to_pelvis: Rotation, delta: Float) -> None:
    """Change grip orientation about the finger pivot, preserving the requested XYZ."""
    current = Rotation.from_quat(turns[hand], scalar_first=True)
    spin = Rotation.from_rotvec(survey_to_pelvis.apply([*delta[3:5], 0.0]))
    adjusted = spin * current
    pivot = [GRIP_PIVOT_M, 0.0, 0.0]
    wrists[hand] += survey_to_pelvis.apply(delta[:3]) + current.apply(pivot) - adjusted.apply(pivot)
    turns[hand] = adjusted.as_quat(scalar_first=True)
