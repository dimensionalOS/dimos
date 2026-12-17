# Copyright 2025-2026 Dimensional Inc.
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


"""Archon's CPU reference runtime. No model conversion or device I/O."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
import json
from pathlib import Path
import subprocess
from typing import Any, Self

import numpy as np
from numpy.typing import NDArray


@dataclass(frozen=True)
class SparseMotion:
    """Five frames of (hips, left/right hands, left/right feet) in metres and wxyz."""

    positions: NDArray[np.float64]
    orientations: NDArray[np.float64]

    def packet(self) -> dict[str, Any]:
        if self.positions.shape != (5, 5, 3) or self.orientations.shape != (5, 5, 4):
            raise ValueError("Anchor needs five frames of five 3D points and wxyz rotations")
        return {
            "positions": self.positions.reshape(25, 3).tolist(),
            "orientations": self.orientations.reshape(25, 4).tolist(),
            "reference_state": "human",
        }


# The protocol always reads a five-frame window. In standing mode the
# native runtime constructs its own reference from its canonical FK pose.
_STANDING = {
    "positions": [[0, 0, 0]] * 25,
    "orientations": [[1, 0, 0, 0]] * 25,
    "reference_state": "standing",
}


class _LineProtocol:
    """One native process. The CPU simulator waits for each result before stepping."""

    def __init__(self, argv: list[str]) -> None:
        self.argv = argv
        self._proc: subprocess.Popen[str]

    def __enter__(self) -> Self:
        self._proc = subprocess.Popen(
            self.argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True
        )
        return self

    def __exit__(self, *exc: object) -> None:
        self._proc.__exit__(None, None, None)

    def _read(self) -> dict[str, Any]:
        assert self._proc.stdout is not None
        line = self._proc.stdout.readline()
        if not line:
            raise RuntimeError(f"{self.argv[0]} exited with status {self._proc.wait()}")
        response: dict[str, Any] = json.loads(line)
        return response

    def exchange(self, packet: dict[str, Any]) -> dict[str, Any]:
        assert self._proc.stdin is not None
        print(json.dumps(packet, allow_nan=False), file=self._proc.stdin, flush=True)
        return self._read()


class MotionBricks(_LineProtocol):
    """Archon's native planner, tuning, non-crossing feet and sparse forward kinematics."""

    def __init__(self, runtime: Path) -> None:
        model = runtime / "artifacts/artifacts/planner/motionbricks/mmm_v6_g1_fp32_trt103.onnx"
        super().__init__(
            [str(runtime / "anchor-planner"), str(model), str(_checkpoint(runtime) / _XML)]
        )
        self.replans = 0
        self.command_yaw = 0.0

    def initialize(self, quat: Sequence[float], joints: Sequence[float]) -> None:
        meta = self.exchange({"quat": quat, "q": joints})
        if meta["schema"] != "anchor_motionbricks_1":
            raise ValueError(f"Unknown planner protocol {meta['schema']}")
        self.replans = 0
        self.command_yaw = 0.0

    def step(self, twist: tuple[float, float, float]) -> SparseMotion:
        output = self.exchange({"twist": twist})
        self.replans += int(output["plan"])
        self.command_yaw = output["command_yaw"]
        return SparseMotion(
            np.asarray(output["positions"]).reshape(5, 5, 3),
            np.asarray(output["orientations"]).reshape(5, 5, 4),
        )


_XML = "g1_29dof_validated_v1.xml"


def _checkpoint(runtime: Path) -> Path:
    return runtime / "artifacts/policy/anchor_1_release_v0"


class AnchorPolicy(_LineProtocol):
    """The release decoder in local FK mode, with its own gains and normalization."""

    def __init__(self, runtime: Path) -> None:
        folder = _checkpoint(runtime)
        files = ("encoder.onnx", "decoder.onnx", _XML, "observation_config.yaml")
        super().__init__(
            [
                str(runtime / "anchor-offline-policy"),
                *(str(folder / f) for f in files),
                "relocate",
                "reference",
            ]
        )

    def initialize(self) -> None:
        meta = self._read()
        if meta["schema"] != "anchor_offline_policy_v1":
            raise ValueError(f"Unknown Anchor protocol {meta['schema']}")
        self.kp: list[float] = meta["kp"]
        self.kd: list[float] = meta["kd"]
        self.default_angles: list[float] = meta["default_angles"]

    def step(
        self,
        q: Sequence[float],
        dq: Sequence[float],
        quat: Sequence[float],
        gyro: Sequence[float],
        motion: SparseMotion | None = None,
        *,
        reset: bool = False,
    ) -> list[float]:
        # In relocate mode Archon computes FK about zero. No map, root
        # translation or simulator velocity is observed by the decoder.
        packet = dict(
            _STANDING if motion is None else motion.packet(),
            root_pos=[0, 0, 0],
            root_quat=quat,
            ang_vel=gyro,
            q=q,
            dq=dq,
            reset=reset,
        )
        target: list[float] = self.exchange(packet)["q_target"]
        return target
