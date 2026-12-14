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

"""RoboDojo's two ARX X5 arms as a dimOS robot.

RoboDojo's evaluation client steps Isaac Sim and asks a *policy server* for one action per
step over XPolicyLab's websocket protocol. This connection module is that server: RoboDojo
talks to it the way a real robot talks to its driver. Each observation becomes readings (the
joints, the three cameras, the task); each command from the ControlCoordinator becomes the
step's action. When no command comes (nothing is moving: the agent is thinking), the module
answers "wait" and the simulator does not step, so the coordinator runs in lockstep with it.

The server runs on the module's event loop; XPolicyLab's ``client_server`` package (RoboDojo's
``XPolicyLab`` folder, ``xpolicylab_root``) provides it. Each episode logs its events to
``log_root/<time>_<n>_<task>/events.jsonl``.
"""

from __future__ import annotations

import asyncio
from concurrent.futures import Future
from dataclasses import asdict, replace
import json
from pathlib import Path
import sys
import threading
import time
from typing import Any

import numpy as np
from pydantic import Field
from reactivex.disposable import Disposable

from dimos.constants import LOG_DIR
from dimos.control.connection.connection_module import ConnectionConfig, ConnectionModule
from dimos.control.contract.convert import joint_state_to_values
from dimos.control.contract.keys import Interface
from dimos.core.core import rpc
from dimos.core.stream import In, Out
from dimos.msgs.agent_msgs.RobotTask import RobotTask
from dimos.msgs.agent_msgs.TaskDone import TaskDone
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.assets.model import RobotModel
from dimos.robot.manipulators.arx_x5.cameras import x5_cameras
from dimos.robot.manipulators.arx_x5.config import (
    SIDES,
    X5_ARM_JOINTS,
    X5_GRIPPER_JOINT,
    finger_to_opening,
    opening_to_finger,
    x5_connection_model,
    x5_joint_commands,
)
from dimos.simulation.robodojo.observation import CAMERA_NAMES, WAIT_SENTINEL, parse_task
from dimos.simulation.robodojo.rig import CLOCK_START_S, STEP_S
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

#: Longest the policy server takes to start or stop, seconds.
_SERVER_TIMEOUT_S = 30.0


class RoboDojoConnectionConfig(ConnectionConfig):
    """Where RoboDojo's evaluation client finds the robot, and where episodes log.

    Attributes:
        host: The policy server's interface (default ``listen_host``).
        port: The policy server's port (RoboDojo passes it to the policy launcher).
        xpolicylab_root: RoboDojo's XPolicyLab folder (its ``client_server`` package); the
            policy server needs it.
        log_root: Each episode logs to ``log_root/<time>_<n>_<task>``.
        poll_s: Longest an action request waits for a command before answering "wait".
    """

    source: str = "x5"
    model: RobotModel | None = Field(default_factory=x5_connection_model)
    joint_commands: dict[str, tuple[Interface, ...]] = Field(default_factory=x5_joint_commands)
    # The simulator holds still between steps; a silent coordinator is not a fault.
    deadman_timeout_s: float = 3600.0
    host: str = Field(default_factory=lambda m: m["g"].listen_host)
    port: int = 19000
    xpolicylab_root: Path | None = None
    log_root: Path = LOG_DIR / "robodojo"
    poll_s: float = 10.0


class _PolicyEndpoint:
    """The ``Model`` XPolicyLab's policy server calls; each call goes to the connection."""

    def __init__(self, connection: RoboDojoConnection) -> None:
        self._connection = connection

    def reset(self) -> None:
        self._connection._on_reset()

    def update_obs(self, obs: dict[str, Any]) -> None:
        self._connection._on_obs(obs)

    def get_action(self) -> list[dict[str, Any]]:
        return self._connection._next_action()

    def trial_end(self, obs: dict[str, Any] | None = None) -> None:
        self._connection._on_trial_end(obs)

    def on_trial_end(self, result: Any = None) -> None:
        self._connection._on_trial_end({"result": result})

    def update_obs_batch(self, obs_list: list[dict[str, Any]]) -> None:
        raise NotImplementedError("eval_batch: false")

    def get_action_batch(self, env_idx_list: list[int] | None = None) -> None:
        raise NotImplementedError("eval_batch: false")


class RoboDojoConnection(ConnectionModule):
    """RoboDojo's dual-X5 rig behind XPolicyLab's policy-server protocol."""

    config: RoboDojoConnectionConfig
    position_command: In[JointState]
    joint_state: Out[JointState]
    cam_head_image: Out[Image]
    cam_left_wrist_image: Out[Image]
    cam_right_wrist_image: Out[Image]
    cam_head_camera_info: Out[CameraInfo]
    cam_left_wrist_camera_info: Out[CameraInfo]
    cam_right_wrist_camera_info: Out[CameraInfo]
    robot_task: Out[RobotTask]
    task_done: In[TaskDone]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        # Guards everything below; event() writes under it too.
        self._state = threading.Condition()
        self._obs_count = 0
        # (observation count it answers, action) of the newest command.
        self._command: tuple[int, dict[str, Any]] | None = None
        self._finished = False
        self._task: RobotTask | None = None
        self._episodes = 0
        self._actions = 0
        self._events: Any = None
        self._server: Any = None
        self._serving: Future[None] | None = None
        self._cameras = x5_cameras()

    def connect(self) -> None:
        root = self.config.xpolicylab_root
        if root is None:
            raise ValueError(
                "RoboDojoConnection needs xpolicylab_root: RoboDojo's XPolicyLab folder"
            )
        # XPolicyLab is not a package dimOS installs: its server comes from RoboDojo's folder.
        for path in (str(root), str(root.parent)):
            if path not in sys.path:
                sys.path.insert(0, path)
        from client_server.ws.model_server import PolicyServer, PolicyServerConfig

        self._server = PolicyServer(
            _PolicyEndpoint(self), PolicyServerConfig(host=self.config.host, port=self.config.port)
        )
        # The server answers each call on a thread of its own (asyncio.to_thread), so the
        # module's loop stays free while an action request waits for a command.
        assert self._loop is not None
        asyncio.run_coroutine_threadsafe(self._server.start(), self._loop).result(_SERVER_TIMEOUT_S)
        self._serving = asyncio.run_coroutine_threadsafe(self._server.serve_forever(), self._loop)
        logger.info(
            "RoboDojo policy server listening", host=self.config.host, port=self.config.port
        )

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(
            Disposable(
                self.position_command.subscribe(
                    lambda msg: self.command(joint_state_to_values(msg, (Interface.POSITION,)))
                )
            )
        )
        self.register_disposable(Disposable(self.task_done.subscribe(self._on_task_done)))

    @rpc
    def stop(self) -> None:
        if self._serving is not None:
            assert self._loop is not None
            stopped = asyncio.run_coroutine_threadsafe(self._server.stop(), self._loop)
            stopped.result(_SERVER_TIMEOUT_S)
            self._serving.cancel()
            self._serving = None
        super().stop()
        with self._state:
            if self._events is not None:
                self._events.close()
                self._events = None

    def write(self, values: dict[str, float]) -> None:
        action: dict[str, Any] = {}
        prefix = f"{self.config.source}/"
        for side in SIDES:
            arm = [values.get(f"{prefix}{side}_{joint}/position") for joint in X5_ARM_JOINTS]
            finger = values.get(f"{prefix}{side}_{X5_GRIPPER_JOINT}/position")
            if any(v is None for v in arm) or finger is None:
                raise ValueError(f"a command for the {side} arm is incomplete")
            action[f"{side}_arm_joint_state"] = np.asarray(arm, dtype=np.float32)
            action[f"{side}_ee_joint_state"] = np.array(
                [finger_to_opening(float(finger))], dtype=np.float32
            )
        with self._state:
            self._command = (self._obs_count, action)
            self._state.notify_all()

    def halt(self) -> None:
        """The simulator moves only when stepped: holding still is not stepping."""

    def event(self, kind: str, data: dict[str, Any] | None = None) -> None:
        """Append to the episode's ``events.jsonl``."""
        with self._state:
            if self._events is None:
                return
            record = {"t": time.time(), "step": self._actions, "event": kind, **(data or {})}
            self._events.write(json.dumps(record, default=str) + "\n")
            self._events.flush()

    def _on_reset(self) -> None:
        with self._state:
            if self._task is not None:
                self._end_episode()
            self._obs_count = 0
            self._command = None
            self._finished = False
            self._actions = 0

    def _on_obs(self, obs: dict[str, Any]) -> None:
        status = (obs.get("additional_info") or {}).get("dimos") or {}
        step = int(status.get("step") or self._actions)
        stamp = CLOCK_START_S + step * STEP_S
        with self._state:
            self._obs_count += 1
            if self._task is None or self._task.over:
                self._begin(obs)
            task = self._task
            agent_started = self._command is not None
        self._publish_pictures(obs.get("vision") or {}, stamp)
        state = obs["state"]
        names: list[str] = []
        positions: list[float] = []
        for side in SIDES:
            arm = np.asarray(state[f"{side}_arm_joint_state"], dtype=float).reshape(-1)
            opening = float(np.asarray(state[f"{side}_ee_joint_state"], dtype=float).reshape(-1)[0])
            names += [f"{self.config.source}/{side}_{joint}" for joint in X5_ARM_JOINTS]
            positions += [float(v) for v in arm]
            names.append(f"{self.config.source}/{side}_{X5_GRIPPER_JOINT}")
            positions.append(opening_to_finger(opening))
        if task is not None and not agent_started:
            # Until the first command, repeat the task for an agent that started late.
            self.robot_task.publish(task)
        self.joint_state.publish(
            JointState(
                ts=stamp,
                frame_id=self.frame("world"),
                name=names,
                position=positions,
                velocity=[0.0] * len(names),
                effort=[0.0] * len(names),
            )
        )

    def _publish_pictures(self, vision: dict[str, Any], stamp: float) -> None:
        """Each camera's picture, and its CameraInfo, in its optical frame at ``stamp``."""
        for name in CAMERA_NAMES:
            if name not in vision or "color" not in vision[name]:
                continue
            camera = self._cameras[name]
            pixels = np.ascontiguousarray(np.asarray(vision[name]["color"], dtype=np.uint8))
            height, width = pixels.shape[:2]
            info = camera.info(ts=stamp)
            if (info.width, info.height) != (width, height):
                logger.warning(
                    "A picture's size is not the published one",
                    camera=name,
                    size=(width, height),
                    published=(info.width, info.height),
                )
            getattr(self, f"{name}_image").publish(
                Image.from_numpy(pixels, format=ImageFormat.RGB, frame_id=camera.frame, ts=stamp)
            )
            getattr(self, f"{name}_camera_info").publish(info)

    def _begin(self, obs: dict[str, Any]) -> None:
        info = parse_task(obs)
        self._episodes += 1
        name = info.task_name or "task"
        log_dir = (
            self.config.log_root / f"{time.strftime('%Y%m%d-%H%M%S')}_{self._episodes:03d}_{name}"
        )
        log_dir.mkdir(parents=True, exist_ok=True)
        if self._events is not None:
            self._events.close()
        self._events = (log_dir / "events.jsonl").open("a")
        self._task = replace(info, log_dir=str(log_dir), episode=self._episodes)
        self.event("episode_start", {"task": asdict(info), "dimos": "native"})

    def _next_action(self) -> list[dict[str, Any]]:
        deadline = time.monotonic() + self.config.poll_s
        with self._state:
            while True:
                command = self._command
                if command is not None and command[0] == self._obs_count:
                    self._command = (-1, command[1])
                    self._actions += 1
                    return [command[1]]
                if self._finished:
                    return []
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    if command is None and self._task is not None:
                        # No agent has moved yet: tell one that started late what to do.
                        self.robot_task.publish(self._task)
                    return list(WAIT_SENTINEL)
                self._state.wait(remaining)

    def _on_task_done(self, done: TaskDone) -> None:
        with self._state:
            current = self._task.episode if self._task is not None else None
            if done.episode != current:
                # A late one for an episode the benchmark already restarted (e.g. after PhysX
                # broke the scene): it must not end the new attempt.
                stale = True
            else:
                stale = False
                self._finished = True
                self._state.notify_all()
        self.event("agent_done", {"status": done.status, "episode": done.episode, "stale": stale})

    def _on_trial_end(self, verdict: dict[str, Any] | None) -> None:
        self.event("trial_end", {"verdict": dict(verdict or {}), "actions": self._actions})
        with self._state:
            self._end_episode()

    def _end_episode(self) -> None:
        if self._task is not None and not self._task.over:
            self._task = replace(self._task, over=True)
            self.robot_task.publish(self._task)
        self._finished = True
        self._state.notify_all()
