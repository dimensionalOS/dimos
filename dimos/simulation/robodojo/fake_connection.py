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

"""RoboDojoConnection on the fake env: a RoboDojo stack for tests, without the simulator."""

import threading
from typing import Any

from dimos.core.core import rpc
from dimos.simulation.robodojo.connection import RoboDojoConnection, RoboDojoConnectionConfig
from dimos.simulation.robodojo.observation import WAIT_SENTINEL
from dimos.simulation.robodojo.testing import Box, FakeTaskEnv, RoboDojoKinematics


class FakeRoboDojoConnectionConfig(RoboDojoConnectionConfig):
    """The fake env's task: its step limit, instruction and boxes ``(center, size, yaw_deg)``."""

    step_limit: int = 800
    instruction: str = "Test the arms."
    boxes: list[tuple[tuple[float, float, float], tuple[float, float, float], float]] = []


class FakeRoboDojoConnection(RoboDojoConnection):
    """RoboDojoConnection on a :class:`FakeTaskEnv` in its own process, no simulator or socket.

    ``run_episode`` steps the env as the RoboDojo policy's ``deploy.py`` does: each step the
    observation, then the action the coordinator commands for it (asking again while the
    answer is "wait"), until the env's step limit or the agent's TaskDone.
    """

    config: FakeRoboDojoConnectionConfig

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._env: FakeTaskEnv | None = None
        self._driver: threading.Thread | None = None
        self._halted = threading.Event()

    def connect(self) -> None:
        self._env = FakeTaskEnv(
            RoboDojoKinematics(),
            step_lim=self.config.step_limit,
            boxes=[Box(center, size, yaw) for center, size, yaw in self.config.boxes],
            instruction=self.config.instruction,
        )

    @rpc
    def run_episode(self) -> None:
        """Start stepping the env (once the stack is up: a reading published before the
        coordinator listens would be lost)."""
        self._driver = threading.Thread(target=self._drive, name="fake-robodojo", daemon=True)
        self._driver.start()

    @rpc
    def env_state(self) -> dict[str, Any]:
        """The env's steps taken, arm joints and gripper openings."""
        env = self._env
        assert env is not None
        return {
            "steps": int(env.take_action_cnt[0]),
            "q": [float(v) for v in env.q],
            "grippers": dict(env.grippers),
        }

    @rpc
    def stop(self) -> None:
        self._halted.set()
        with self._state:
            self._finished = True
            self._state.notify_all()
        if self._driver is not None:
            self._driver.join(timeout=5.0)
        super().stop()

    def _drive(self) -> None:
        env = self._env
        assert env is not None
        self._on_reset()
        while not env.is_episode_end() and not self._halted.is_set():
            self._on_obs(env.get_obs())
            actions = self._next_action()
            while actions == WAIT_SENTINEL and not self._halted.is_set():
                actions = self._next_action()
            if not actions or self._halted.is_set():
                env.ended = True
                break
            for action in actions:
                env.take_action(action)
        self._on_trial_end({"success": False})
