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

import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
import pytest

from dimos.e2e_tests.dimos_cli_call import DimosCliCall
from dimos.evals.environments.robodojo import RoboDojoEnvironment, task_text
from dimos.memory.store.memory import MemoryStore
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.simulation.robodojo.protocol import EpisodeStart


def environment() -> RoboDojoEnvironment:
    return RoboDojoEnvironment(
        blueprint=["dual-x5-robodojo-sim"], task="stack_bowls", eval_env="sim", policy_env="uv"
    )


def test_launch_flags() -> None:
    proc = DimosCliCall()
    environment().configure_launch(proc)

    assert proc.simulator == "robodojo"
    assert proc.global_args == [
        "--record-topics",
        "color_image,camera_info,coordinator_joint_state,tf",
    ]
    # Both modules that talk to the runner get the case's own endpoint, as module config.
    assert "ROBODOJOCONNECTION__ADDRESS" in proc.extra_env
    assert (
        proc.extra_env["ROBODOJOSIMMODULE__ADDRESS"]
        == proc.extra_env["ROBODOJOCONNECTION__ADDRESS"]
    )


def test_the_eval_command_can_run_through_a_launcher() -> None:
    env = RoboDojoEnvironment(
        blueprint=["dual-x5-robodojo-sim"], task="stack_bowls", launcher="/opt/in_docker.sh -x"
    )

    assert env.runner_command()[:5] == [
        "/opt/in_docker.sh",
        "-x",
        "bash",
        "scripts/robodojo.sh",
        "eval",
    ]


def test_robodojo_runs_one_episode_of_the_task_with_the_dimos_policy() -> None:
    assert environment().runner_command() == [
        "bash",
        "scripts/robodojo.sh",
        "eval",
        "--policy-dir",
        "XPolicyLab/policy/dimos_agent",
        "--task",
        "stack_bowls",
        "--ckpt",
        "none",
        "--policy-env",
        "uv",
        "--eval-env",
        "sim",
        "--env-cfg",
        "dimos_arx_x5",
        "--seed",
        "0",
        "--eval-num",
        "1",
    ]


def test_the_agents_task_is_robodojos_own_text() -> None:
    episode = EpisodeStart(
        instruction="Stack the three bowls together.",
        detailed_instruction="Nest all bowls.\n100: all three bowls are stacked.",
        step_limit=800,
    )

    assert task_text(episode) == (
        "# Task\n\nStack the three bowls together.\n\n"
        "## Description and scoring\n\nNest all bowls.\n100: all three bowls are stacked.\n"
    )
    assert task_text(EpisodeStart("Stack the bowls.", "", 800)) == "# Task\n\nStack the bowls.\n"


def test_ready_needs_fresh_camera_and_joint_state(tmp_path: Path) -> None:
    env = environment()
    with MemoryStore() as store, pytest.raises(TimeoutError, match="color_image"):
        env.prepare_recording(store, tmp_path / "memory.db", time.monotonic() + 0.3)


def test_ready_stops_at_once_when_robodojo_has_exited(tmp_path: Path) -> None:
    env = environment()
    env._runner = subprocess.Popen([sys.executable, "-c", "pass"])
    env._runner.wait(timeout=30.0)
    started = time.monotonic()

    with MemoryStore() as store, pytest.raises(RuntimeError, match="exited early"):
        env.prepare_recording(store, tmp_path / "memory.db", time.monotonic() + 30.0)

    assert time.monotonic() - started < 5.0


def test_the_newest_result_of_this_run_is_the_one_graded(tmp_path: Path) -> None:
    env = RoboDojoEnvironment(
        blueprint=["dual-x5-robodojo-sim"], task="stack_bowls", robodojo_dir=str(tmp_path)
    )
    env._out = tmp_path / "out"
    env._out.mkdir()
    results = tmp_path / "eval_result" / "RoboDojo" / "stack_bowls" / "dimos_agent" / "arx_x5"
    old, new = results / "0_a" / "run1", results / "0_a" / "run2"
    for folder, text in ((old, "old"), (new, "new")):
        folder.mkdir(parents=True)
        (folder / "_result.json").write_text(text)
    # A result from before this run started is another run's.
    env._started = time.time() - 60.0
    stale = time.time() - 3600.0
    os.utime(old / "_result.json", (stale, stale))

    env._collect_results()

    assert (env._out / "_result.json").read_text() == "new"


def test_fresh_streams_alone_are_not_ready_without_the_runner(tmp_path: Path) -> None:
    env = environment()
    env._endpoint = "tcp/127.0.0.1:9"
    with MemoryStore() as store:
        now = time.time()
        store.stream("color_image", Image).append(
            Image(data=np.zeros((1, 1, 3), dtype=np.uint8), format=ImageFormat.RGB, ts=now)
        )
        store.stream("coordinator_joint_state", JointState).append(
            JointState(ts=now, name=["j1"], position=[0.0], velocity=[0.0])
        )

        # The streams are fresh, but no runner answers with the episode's task.
        with pytest.raises(TimeoutError, match="did not answer"):
            env.prepare_recording(store, tmp_path / "memory.db", time.monotonic() + 1.0)


def test_the_runner_port_is_below_the_ports_linux_hands_out() -> None:
    from dimos.evals.environments.robodojo import runner_port

    assert all(14500 <= runner_port() < 17500 for _ in range(50))
