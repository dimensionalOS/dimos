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

"""Inference for the released Hiking stand and stair-preview checkpoints.

The caller supplies timestamp-aligned observations and owns the control clock,
command validity, actuator limiting and all robot I/O. No model is downloaded.
"""

from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
import hashlib
from importlib import import_module
import os
from pathlib import Path

import numpy as np
from numpy.typing import ArrayLike, NDArray

from dimos.control.components import make_humanoid_joints, split_joint_name

FloatArray = NDArray[np.float64]
Tensor = NDArray[np.float32]
Network = Callable[[Tensor], Tensor]
CONTROL_RATE = 50.0
DEPTH_SHAPE = (18, 32)
JOINT_NAMES = tuple(f"{split_joint_name(name)[1]}_joint" for name in make_humanoid_joints("g1"))

# Haydenil/Hiking_deploy
CHECKPOINT_REVISION = "01d22aa1768d9eba199c7c98f2c818e6c5fa24a1"
# G1_29Dof_TorsoBase, indexed by policy slot, gives the Unitree motor ID.
_MOTORS = np.array(
    [
        15,
        22,
        14,
        16,
        23,
        13,
        17,
        24,
        12,
        18,
        25,
        0,
        6,
        19,
        26,
        1,
        7,
        20,
        27,
        2,
        8,
        21,
        28,
        3,
        9,
        4,
        10,
        5,
        11,
    ]
)
_SIGN = np.ones(29)
_SIGN[12:15] = -1.0  # Torso-rooted training reverses all three waist axes.
_STAND = "stand_onboard"
_WALK = "parkour_onboard_preview_stair"
_ENV = "a024428440bbb4d5324e18fb0b24fbcca743e08210f960657d8f82055103c69e"
CHECKPOINT_HASHES = {
    f"{_STAND}/params/env.yaml": _ENV,
    f"{_WALK}/params/env.yaml": _ENV,
    f"{_STAND}/exported/actor.onnx": "270b1333583acbd8d8009b162d09c17db29dfa7fc8fc91bae9aa076ca5c9f14d",
    f"{_STAND}/exported/0-depth_encoder.onnx": "d0ff357afe47065d9c64e5f465e51ac704a5dccd729890b1eb49fc10887c01d2",
    f"{_WALK}/exported/actor.onnx": "81b1af17d36ac1191e2654c35fb902d89c1efd96eea612c0a27d77c1edb5b61a",
    f"{_WALK}/exported/0-depth_encoder.onnx": "6da9f70e7f1cb3b37f02cac73fa16f6698afd427d9e44d833d345277a33b5b69",
}


def model_directory() -> Path:
    """Resolve the checkpoint location without creating it or using the network."""
    return Path(
        os.getenv("DIMOS_HIKING_CHECKPOINTS") or "~/.cache/dimos/hiking/checkpoints"
    ).expanduser()


def verified_checkpoint(path: Path, expected: str) -> bytes:
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != expected:
        raise ValueError(f"Hiking checkpoint SHA-256 mismatch for {path}")
    return data


def _network(model: bytes, shape: tuple[int, ...], width: int) -> Network:
    ort = import_module("onnxruntime")
    options = ort.SessionOptions()
    options.intra_op_num_threads = options.inter_op_num_threads = 1
    session = ort.InferenceSession(model, options, providers=["CPUExecutionProvider"])
    (source,) = session.get_inputs()
    (target,) = session.get_outputs()
    if (
        tuple(source.shape) != shape
        or tuple(target.shape) != (1, width)
        or source.type != "tensor(float)"
        or target.type != "tensor(float)"
    ):
        raise ValueError(f"Unexpected Hiking ONNX contract for {shape} -> {width}")

    def run(batch: Tensor) -> Tensor:
        result: Tensor = session.run(None, {source.name: batch})[0]
        if result.shape != (1, width) or not np.isfinite(result).all():
            raise ValueError("Invalid Hiking inference result")
        return np.asarray(result[0], dtype=np.float32)

    return run


@dataclass(frozen=True)
class _Networks:
    encoder: Network
    actor: Network


def _motors() -> tuple[FloatArray, FloatArray, FloatArray]:
    # Stiffness, damping and simulated effort limits from both pinned env.yaml
    # files. Avoid deserializing their Python-specific YAML tags.
    pitch_yaw = (40.17923847137318, 2.5578897650279457, 88.0)
    roll_knee = (99.09842777666113, 6.3088018534966395, 139.0)
    ankle = (28.50124619574858, 1.814445686584846, 50.0)
    arm = (14.25062309787429, 0.907222843292423, 25.0)
    wrist = (16.77832748089279, 1.06814150219, 5.0)
    leg = [pitch_yaw, roll_knee, pitch_yaw, roll_knee, ankle, ankle]
    waist = [pitch_yaw, ankle, ankle]
    kp, kd, effort = np.array(leg * 2 + waist + ([arm] * 5 + [wrist] * 2) * 2).T
    return kp, kd, effort


def _input(values: ArrayLike, shape: tuple[int, ...], name: str) -> FloatArray:
    data = np.asarray(values, dtype=np.float64)
    if data.shape != shape or not np.isfinite(data).all():
        raise ValueError(f"{name} must be finite with shape {shape}")
    return data


class HikingPolicy:
    """50 Hz sensor-to-position policy. Use one instance per robot."""

    def __init__(self, stand: _Networks, walk: _Networks) -> None:
        self._stand = stand
        self._walk = walk
        self.kp, self.kd, self.effort = _motors()
        self.default_q = np.zeros(29)
        self.default_q[[0, 6]] = -0.312
        self.default_q[[3, 9]] = 0.669
        self.default_q[[4, 10]] = -0.363
        self.default_q[[15, 16, 22, 23]] = [0.2, 0.2, 0.2, -0.2]
        self.default_q[[18, 25]] = 0.6
        # The pinned action scale is exactly a quarter of effort / stiffness.
        self._scale = 0.25 * self.effort / self.kp
        for array in (self.default_q, self.kp, self.kd, self.effort):
            array.setflags(write=False)
        self.reset()

    @classmethod
    def from_directory(cls, directory: Path) -> "HikingPolicy":
        """Open the checkpoints directory containing both original export trees."""
        files = {
            name: verified_checkpoint(directory / name, digest)
            for name, digest in CHECKPOINT_HASHES.items()
        }

        def load(name: str) -> _Networks:
            return _Networks(
                _network(files[f"{name}/exported/0-depth_encoder.onnx"], (1, 8, *DEPTH_SHAPE), 128),
                _network(files[f"{name}/exported/actor.onnx"], (1, 896), 29),
            )

        return cls(load(_STAND), load(_WALK))

    def reset(self) -> None:
        """Clear the last action and both observation histories."""
        self._active: _Networks | None = None
        self._last = np.zeros(29, dtype=np.float32)
        self._history: deque[FloatArray] = deque(maxlen=8)
        self._frames: deque[Tensor] = deque(maxlen=36)

    def step(
        self,
        joint_positions: ArrayLike,
        joint_velocities: ArrayLike,
        gyro: ArrayLike,
        gravity: ArrayLike,
        command: ArrayLike,
        depth: ArrayLike | None = None,
    ) -> FloatArray:
        """Return absolute position targets in Unitree motor ID order.

        Supply 29 joint positions (rad) and velocities (rad/s), torso angular
        velocity (rad/s), unit down vector in the torso frame, and body-frame
        forward, left and yaw commands (m/s, m/s, rad/s). Depth is the latest
        lower-center 18 by 32 crop normalized to [0, 1] over 2.5 m. An exact
        zero command selects standing with a zero image.
        """
        q = _input(joint_positions, (29,), "joint_positions")
        dq = _input(joint_velocities, (29,), "joint_velocities")
        omega = _input(gyro, (3,), "gyro")
        down = _input(gravity, (3,), "gravity")
        cmd = _input(command, (3,), "command")
        if abs(np.linalg.norm(down) - 1.0) > 1e-3:
            raise ValueError("gravity must be a unit vector in the torso frame")

        moving = bool(np.any(cmd))
        if moving:
            if depth is None:
                raise ValueError("Walking requires normalized depth")
            z = _input(depth, DEPTH_SHAPE, "depth")
            if z.min() < 0 or z.max() > 1:
                raise ValueError("depth must be normalized to [0, 1]")
            image = z.astype(np.float32)
        else:
            image = np.zeros(DEPTH_SHAPE, dtype=np.float32)

        networks = self._walk if moving else self._stand
        if self._active is self._walk and not moving:
            # At release the stand actor needs measured motion to brake. Keep
            # the last seven sensor/command samples, but never transfer the
            # walk actor's actions or visual context into the stand actor.
            self._frames.clear()
            self._last = np.zeros_like(self._last)
            for observation in self._history:
                observation[-29:] = 0
        elif self._active is not networks:
            self.reset()
        self._active = networks
        pos = ((q - self.default_q) * _SIGN)[_MOTORS]
        vel = (dq * _SIGN)[_MOTORS]
        obs = np.concatenate((omega * 0.25, down, cmd, pos, vel * 0.05, self._last))
        if not self._history:
            # At startup repeat the first sample, never fabricate zero poses.
            self._history.extend([obs] * 7)
        if not self._frames:
            self._frames.extend([image] * 35)
        self._history.append(obs)
        self._frames.append(image)
        # 8 frames at 100 ms intervals. Proprioception is grouped by signal,
        # then by time within that signal (oldest first), not by whole ticks.
        frames = np.stack(list(self._frames)[::5])[None]
        latent = networks.encoder(frames)
        signals = np.split(np.stack(self._history), [3, 6, 9, 38, 67], axis=1)
        features = np.concatenate([*(s.ravel() for s in signals), latent])
        self._last = networks.actor(features.astype(np.float32)[None])
        target = self.default_q.copy()
        target[_MOTORS] += self._last * self._scale[_MOTORS] * _SIGN[_MOTORS]
        return target
