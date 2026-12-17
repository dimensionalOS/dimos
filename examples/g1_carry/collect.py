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

"""Collect an excitation episode in the stepped G1 packing simulator."""

from __future__ import annotations

import argparse
from contextlib import ExitStack
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time
from typing import Any

import numpy as np

from dimos.autoresearch.artifact import digest
from dimos.evals.agents.g1_packing import PackingSubject, _Pilot, _Sensors
from dimos.evals.environments.g1_packing import PackingEnvironment
from dimos.robot.unitree.g1.carry import PITCH_RESPONSE, CarryPitch, FloatArray


class Exploration(CarryPitch):
    """Fixed commands or seeded steps to identify the response around a loaded grasp."""

    def __init__(self, index: int) -> None:
        centers = (0.0, 0.07, 0.145, 0.207, -0.05, 0.1)
        center = centers[index % len(centers)]
        rng = np.random.default_rng(6301 + index)
        self.center = center
        self.rng = rng
        self.amplitude = 0.098 if index >= 5 else 0.0
        self.pitch = 0.0
        self.trace: list[tuple[float, float]] = []

    def step(self, measured_wxyz: FloatArray, remaining_s: float) -> float:
        i = len(self.trace)
        # Renew every 600 ms. Round the logged clock to control ticks to make
        # identical input streams reproduce the same commanded pitch.
        if i % 30 == 0:
            self.target = self.center + self.rng.uniform(-self.amplitude, self.amplitude)
        request = self.target
        remaining = round(remaining_s * 50)
        envelope = float(np.clip((remaining - 13) / 95, 0, 1))
        self.pitch += PITCH_RESPONSE * (request * envelope - self.pitch)
        self.pitch *= float(np.clip((remaining + 21) / 8, 0, 1))
        self.trace.append((request, self.pitch))
        return self.pitch


class PracticePilot(_Pilot):
    exploration: Exploration
    records: list[dict[str, Any]]

    def reference(self) -> dict[str, Any]:
        row = super().reference()
        program = self.program
        if program and program.phase == "hold":
            program.carry_pitch = self.exploration
        self.records.append(row)
        return row


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("case", type=Path)
    parser.add_argument("index", type=int)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    sha = digest(args.candidate)
    with TemporaryDirectory() as root, ExitStack() as stack:
        config = json.loads(args.case.read_bytes())
        config.update(record_cameras=False, record_scans=False, output_root=root)
        env = PackingEnvironment(**config)
        stack.callback(env.stop)
        run = env.start([])
        pilot = PracticePilot(
            stack,
            run.settings.observed_site,
            args.candidate,
            sha,
            run.artifacts["metrics"].parent,
            run.plant.control,
            run.plant.backend,
            register_heights=run.settings.register_heights,
        )
        pilot.exploration = Exploration(args.index)
        pilot.records = []
        run.initialize(pilot.task.default_q, sha)
        sensors = _Sensors(stack, run, pilot.feedback)
        result = PackingSubject._trial(run, pilot, sensors, time.monotonic_ns() + int(1.8e12))
        print("Routine outcome", result)
        forces = np.array(run.audit._forces)
        np.savez_compressed(
            args.output,
            phase=np.array([r["phase"] for r in pilot.records]),
            measured_wxyz=np.stack(
                [r.get("measured_wxyz", np.full((6, 4), np.nan)) for r in pilot.records]
            ),
            excitation=np.asarray(pilot.exploration.trace),
            loads=np.asarray(run.audit._loads)[::10],
            contact=forces.reshape(-1, 10, forces.shape[1]).mean(axis=1),
        )


if __name__ == "__main__":
    main()
