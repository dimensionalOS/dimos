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

"""The dimos side of the RoboDojo bridge's wire format (see runner/dimos_agent/bridge.py).

msgpack over zenoh, under one key prefix:
    state   RoboDojo -> dimos, each control step and every 0.2 s while paused: both arms
    camera  RoboDojo -> dimos, with each state: one RGB-D frame, its intrinsics and pose
    status  RoboDojo -> dimos, episode start (with the task's instruction) and end; never
            the task's score
    cmd     dimos -> RoboDojo, {"seq", "left": [6], "right": [6], "left_gripper",
            "right_gripper"} or {"release": true}

The runner keeps its own copy of these names: it runs in RoboDojo's Python, without dimos.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import os
import threading
import time
from typing import Any

import msgpack  # type: ignore[import-untyped]
import numpy as np
from numpy.typing import NDArray
import zenoh

# Where RoboDojo's runner listens; an eval sets ROBODOJO_ENDPOINT per run.
DEFAULT_ENDPOINT = os.environ.get("ROBODOJO_ENDPOINT", "tcp/127.0.0.1:7449")
DEFAULT_PREFIX = "robodojo"
# RoboDojo's name for the fixed camera above the table.
DEFAULT_CAMERA = "cam_head"
SIDES = ("left", "right")
ARM_DOF = 6
# One RoboDojo control step: it takes one joint target each 1/25 s of its own clock.
CONTROL_STEP_S = 1.0 / 25.0


def open_session(
    endpoint: str, timeout_s: float = math.inf, stop: threading.Event | None = None
) -> zenoh.Session | None:
    """A zenoh session to RoboDojo's runner at ``endpoint`` only, or None if it never answered.

    RoboDojo takes minutes to start Isaac, so this keeps trying for ``timeout_s`` or until
    ``stop`` is set.
    """
    deadline = time.monotonic() + timeout_s
    while True:
        config = zenoh.Config()
        config.insert_json5("scouting/multicast/enabled", "false")
        config.insert_json5("mode", json.dumps("client"))
        config.insert_json5("connect/endpoints", json.dumps([endpoint]))
        config.insert_json5("connect/timeout_ms", "2000")
        try:
            return zenoh.open(config)
        except zenoh.ZError:
            if time.monotonic() >= deadline or (stop is not None and stop.is_set()):
                return None
        if stop is not None and stop.wait(1.0):
            return None
        if stop is None:
            time.sleep(1.0)


def unpack(sample: zenoh.Sample) -> dict[str, Any]:
    message: dict[str, Any] = msgpack.unpackb(sample.payload.to_bytes())
    return message


def pack_command(seq: int, arms: list[list[float]], grippers: list[float]) -> bytes:
    """Joint targets (rad) for the left then the right arm, and each gripper's opening
    (0 closed .. 1 open)."""
    message: dict[str, Any] = {"seq": seq}
    for side, arm, gripper in zip(SIDES, arms, grippers, strict=True):
        message[side] = list(arm)
        message[f"{side}_gripper"] = float(gripper)
    payload: bytes = msgpack.packb(message)
    return payload


def pack_release() -> bytes:
    payload: bytes = msgpack.packb({"release": True})
    return payload


@dataclass(frozen=True)
class RobotState:
    step: int
    sim_time: float
    paused: bool
    seq: int
    # The left arm's joints, then the right arm's (rad).
    q: NDArray[np.float64]
    # Each gripper's opening as RoboDojo was last told: 0 closed .. 1 open.
    grippers: tuple[float, float]

    @classmethod
    def decode(cls, message: dict[str, Any]) -> RobotState:
        arms = [np.asarray(message[side], dtype=np.float64)[:ARM_DOF] for side in SIDES]
        return cls(
            step=int(message["step"]),
            sim_time=float(message["sim_time"]),
            paused=bool(message["paused"]),
            seq=int(message["seq"]),
            q=np.concatenate(arms),
            grippers=(float(message["left_gripper"]), float(message["right_gripper"])),
        )


@dataclass(frozen=True)
class CameraFrame:
    step: int
    sim_time: float
    camera: str
    rgb: NDArray[np.uint8]  # H x W x 3
    # H x W, metres, inf where nothing is in range. None when RoboDojo runs without the
    # dimos env_cfg, which switches depth and the camera matrices on.
    depth: NDArray[np.float32] | None
    K: NDArray[np.float64] | None  # 3 x 3
    # Camera to RoboDojo's world, 4 x 4; the camera looks down -z with y up (USD).
    world_from_camera: NDArray[np.float64] | None

    @classmethod
    def decode(cls, message: dict[str, Any]) -> CameraFrame:
        rgb = np.frombuffer(message["rgb"]["data"], np.uint8).reshape(message["rgb"]["shape"])
        depth = None
        if message.get("depth") is not None:
            depth = np.frombuffer(message["depth"]["data"], np.float32).reshape(
                message["depth"]["shape"][:2]
            )
        K = message.get("K")
        extrinsic = message.get("extrinsic")
        return cls(
            step=int(message["step"]),
            sim_time=float(message["sim_time"]),
            camera=str(message["camera"]),
            rgb=rgb,
            depth=depth,
            K=None if K is None else np.asarray(K, dtype=np.float64).reshape(3, 3),
            world_from_camera=(
                None if extrinsic is None else np.asarray(extrinsic, dtype=np.float64).reshape(4, 4)
            ),
        )


@dataclass(frozen=True)
class EpisodeStart:
    """What RoboDojo gives a policy when an episode starts."""

    instruction: str
    # RoboDojo's official task description and public scoring text; "" when it has none.
    detailed_instruction: str
    step_limit: int

    @classmethod
    def decode(cls, message: dict[str, Any]) -> EpisodeStart:
        return cls(
            instruction=str(message.get("instruction") or ""),
            detailed_instruction=str(message.get("detailed_instruction") or ""),
            step_limit=int(message.get("step_limit") or 0),
        )
