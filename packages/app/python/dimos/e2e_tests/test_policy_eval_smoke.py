# Copyright 2026-2027 Dimensional Inc.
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

"""A real checkpoint, loaded by the real policy module, rolled out in MuJoCo by the eval runner.

The unit tests fake the checkpoint loader and the running stack. This is the one test that
loads a checkpoint through LeRobot and finds the policy module in a live dimos, so it is
the one that notices a Python, LeRobot or driver change that breaks either.
"""

from __future__ import annotations

import json
from pathlib import Path
import subprocess

import pytest

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.evals.agents.policy import STATUS_FILE, PolicySubject
from dimos.evals.runner import EvalRunner
from dimos.evals.suites.xarm_policy import SUITE
from dimos.experimental.isolated_python.module import (
    isolated_python_environment,
    isolated_python_run_command,
)
from dimos.imitation.dataprep.formats.lerobot.adapter import lerobot_dimos_project

pytestmark = pytest.mark.self_hosted_large

LEROBOT_PROJECT = DIMOS_PROJECT_ROOT / "native" / "python" / "lerobot"
JOINTS = (*(f"arm/joint{number}" for number in range(1, 8)), "arm/drive_joint")
CASE_ID = "xarm_policy_pick_cylinder"


@pytest.fixture
def untrained_checkpoint(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    # The e2e job turns syncing off for the root project; the LeRobot project must still install.
    monkeypatch.setenv("UV_NO_SYNC", "0")
    checkpoint = tmp_path / "checkpoint"
    subprocess.run(
        isolated_python_run_command(
            LEROBOT_PROJECT,
            "python",
            "-m",
            "dimos_lerobot.random_checkpoint",
            str(checkpoint),
            dimos_project=lerobot_dimos_project(),
        ),
        cwd=LEROBOT_PROJECT,
        env=isolated_python_environment(LEROBOT_PROJECT),
        check=True,
        # The first run on a machine builds the LeRobot environment.
        timeout=1200,
    )
    return checkpoint


@pytest.mark.timeout(1800)
def test_a_checkpoint_loads_and_rolls_out_in_mujoco(
    untrained_checkpoint: Path, tmp_path: Path
) -> None:
    runner = EvalRunner(out_dir=tmp_path / "runs")

    [result] = runner.run(
        SUITE,
        PolicySubject(
            policy_path=str(untrained_checkpoint),
            joint_names=JOINTS,
            device="cpu",
            rollout_s=10.0,
        ),
        tags=frozenset({"mujoco"}),
    )

    assert result.error == ""
    statuses = [
        json.loads(line)
        for line in (runner.run_dir / CASE_ID / STATUS_FILE).read_text().splitlines()
    ]
    assert statuses[0]["policy_ready"]
    assert max(status["chunks_accepted"] for status in statuses) >= 1
    assert statuses[-1]["active"] is False
    assert not statuses[-1]["stop_error"]
