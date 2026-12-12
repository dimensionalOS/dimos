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

"""Fixed-arm validation of the shared candidate/session/eval boundaries.

The existing xArm scene, control bridge, recorder and physics own execution.
This task uses privileged body observations; RGB and contact-force grading are
not qualified by this example. The legacy macOS GL path is explicitly disabled.
"""

from collections.abc import Sequence
from dataclasses import replace
import json
from pathlib import Path
import tempfile

import numpy as np

from dimos.constants import STATE_DIR
from dimos.evals.environments.mujoco_sim import MujocoEnvironment, MujocoEnvironmentConfig
from dimos.evals.types import Outcome, RunningEnvironment, recording


class ArmTransferConfig(MujocoEnvironmentConfig):
    body: str = "orange_cylinder"
    target: tuple[float, float, float] = (0.54, 0.24, 0.15)
    agent_artifacts: tuple[str, ...] = ("recording", "task")


class ArmTransferEnvironment(MujocoEnvironment):
    config: ArmTransferConfig

    def start(self, modules: Sequence[str], *, requires_mcp: bool = False) -> RunningEnvironment:
        env = super().start(modules, requires_mcp=requires_mcp)
        root = STATE_DIR / "evals" / "arm-transfer"
        root.mkdir(parents=True, exist_ok=True)
        task = Path(tempfile.mkdtemp(dir=root)) / "task.json"
        task.write_text(
            json.dumps(
                {
                    "body": self.config.body,
                    "target": self.config.target,
                    "observation": "simulator_truth",
                    "qualification": "pose-based physical outcome; no contact-force or vision claim",
                },
                indent=2,
            )
        )
        return replace(env, artifacts={**env.artifacts, "task": task})


def grade_arm_transfer(outcome: Outcome) -> float:
    declaration = json.loads(outcome.artifacts["task"].read_text())
    with recording(outcome) as store:
        poses = [
            t
            for row in store.streams["body_poses"]
            for t in row.data.transforms
            if t.child_frame_id == declaration["body"]
        ]
        if not poses or max(t.translation.z for t in poses) < poses[0].translation.z + 0.05:
            return 0.0
        last = poses[-1].ts
        settled = [t for t in poses if t.ts >= last - 1]
        if len(settled) < 10 or settled[-1].ts - settled[0].ts < 0.85:
            return 0.0
        if any(
            np.linalg.norm(t.translation.to_numpy() - declaration["target"]) > 0.02 for t in settled
        ):
            return 0.0
        if np.max(np.ptp(np.stack([t.translation.to_numpy() for t in settled]), axis=0)) > 0.003:
            return 0.0
        joints = store.streams["coordinator_joint_state"].last().data
        if (
            "arm/drive_joint" not in joints.name
            or joints.position[list(joints.name).index("arm/drive_joint")] > 0.05
        ):
            return 0.0
    return 1.0
