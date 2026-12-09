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

"""RoboLab's side of the dimos bridge: a RoboLab InferenceClient that dimos drives.

Runs in RoboLab's own Python (Isaac Sim), so it imports nothing from dimos. Each step it
publishes one camera's RGB-D frame and the robot's state, and steps with the latest joint
and gripper target dimos sent. The sim only advances while the robot has somewhere to go:
when the arm has reached its target and settled, the client blocks until a new target
arrives, so time spent thinking on the dimos side does not count against the episode.
An arm that carries a load does not reach its target: the joint drive needs the error
to hold the load up. So an arm that has stopped moving has nowhere left to go either.

Wire format: msgpack over zenoh, under ``<prefix>/``:
    state   RoboLab -> dimos, one per step (and repeated while paused): joints, gripper
    camera  RoboLab -> dimos, with each state: one RGB-D frame, its intrinsics and pose
    status  RoboLab -> dimos, episode start and end; never the task's success
    cmd     dimos -> RoboLab, {"seq", "q": [7], "gripper": 0..1} or {"release": true}

On release (dimos is done) the robot holds its last target for ``release_settle_steps`` so
what it let go of comes to rest, then the episode ends through RoboLab's own time limit:
success is checked every step, so it can only have come by then.
"""

from __future__ import annotations

from collections import deque
import json
import threading
import time
from typing import Any

import msgpack  # type: ignore[import-untyped]
import numpy as np
from robolab.eval.base_client import InferenceClient  # type: ignore[import-not-found]
import zenoh

ARM_DOF = 7


def open_session(listen: str | None, connect: str | None) -> zenoh.Session:
    config = zenoh.Config()
    config.insert_json5("scouting/multicast/enabled", "false")
    if listen:
        config.insert_json5("listen/endpoints", json.dumps([listen]))
    if connect:
        config.insert_json5("connect/endpoints", json.dumps([connect]))
    return zenoh.open(config)


def _end_episode_at_next_step() -> None:
    """Run RoboLab's clock to its last step, so its time limit ends the episode.

    RoboLab has no public call for this: it reads the private
    ``world_state._global_world``, as it is in RoboLab v0.3.3 (the version the eval
    image is built on). Check it again when that version changes.
    """
    from robolab.core.world import world_state  # type: ignore[import-not-found]

    world = getattr(world_state, "_global_world", None)
    env = getattr(getattr(world, "env", None), "unwrapped", None)
    if env is None:
        return
    env.episode_length_buf[:] = env.max_episode_length - 1


class DimosClient(InferenceClient):  # type: ignore[misc]
    """Hands each observation to dimos and steps with the target dimos last sent."""

    open_loop_horizon = 1

    def __init__(
        self,
        session: zenoh.Session,
        prefix: str = "robolab",
        camera: str = "over_shoulder_left_camera",
        control_hz: float = 15.0,
        settle_steps: int = 15,
        joint_tolerance: float = 0.01,
        rest_travel: float = 0.002,
        paused_publish_s: float = 0.2,
        release_settle_steps: int = 30,
    ) -> None:
        super().__init__()
        self._camera = camera
        self._period = 1.0 / control_hz
        self._settle_steps = settle_steps
        self._joint_tolerance = joint_tolerance
        self._rest_travel = rest_travel
        self._paused_publish_s = paused_publish_s
        self._release_settle_steps = release_settle_steps
        self._state_pub = session.declare_publisher(f"{prefix}/state")
        self._camera_pub = session.declare_publisher(f"{prefix}/camera")
        self._status_pub = session.declare_publisher(f"{prefix}/status")
        self._cmd_sub = session.declare_subscriber(f"{prefix}/cmd", self._on_cmd)
        self._lock = threading.Lock()
        self._new_cmd = threading.Event()
        self._cmd: dict[str, Any] | None = None
        self._start_episode_state()

    def _start_episode_state(self) -> None:
        self._target: np.ndarray | None = None
        self._gripper = 0.0
        self._seq = -1
        self._step = 0
        self._steps_since_change = 0
        # The arm joints at each of the last settle_steps steps, to see it at rest in.
        self._recent: deque[np.ndarray] = deque(maxlen=self._settle_steps + 1)
        self._released = False
        self._steps_since_release = 0
        self._last_step_wall = 0.0

    def _on_cmd(self, sample: zenoh.Sample) -> None:
        cmd = msgpack.unpackb(sample.payload.to_bytes())
        with self._lock:
            self._cmd = cmd
        self._new_cmd.set()

    def _publish_status(self, **fields: Any) -> None:
        self._status_pub.put(msgpack.packb({"wall_time": time.time(), **fields}))

    def begin_episode(self, episode_idx: int) -> None:
        super().begin_episode(episode_idx)
        self._start_episode_state()
        self._publish_status(event="episode_start", episode=episode_idx)

    def reset(self, *, env_id: int | None = None) -> None:
        self._publish_status(event="episode_end", episode=self._eval_episode_idx, steps=self._step)
        super().reset(env_id=env_id)

    def _extract_observation(self, raw_obs: Any, *, env_id: int = 0) -> dict[str, Any]:
        image = raw_obs["image_obs"]
        proprio = raw_obs["proprio_obs"]
        cam = self._camera
        return {
            "rgb": self._to_numpy(image[cam], env_id).astype(np.uint8),
            "depth": self._to_numpy(image[f"{cam}_depth"], env_id).astype(np.float32),
            "K": self._to_numpy(image[f"{cam}_K"], env_id).astype(np.float64),
            "cam_pos": self._to_numpy(image[f"{cam}_pos"], env_id).astype(np.float64),
            "cam_quat": self._to_numpy(image[f"{cam}_quat"], env_id).astype(np.float64),
            "q": self._to_numpy(proprio["arm_joint_pos"], env_id).astype(np.float64),
            "gripper": float(self._to_numpy(proprio["gripper_pos"], env_id).reshape(-1)[0]),
        }

    def _publish_obs(self, obs: dict[str, Any], paused: bool) -> None:
        stamp = {"step": self._step, "sim_time": self._step * self._period, "paused": paused}
        state = {
            **stamp,
            "seq": self._seq,
            "q": obs["q"].reshape(-1).tolist(),
            "gripper": obs["gripper"],
        }
        # The state goes first: the camera frame is the larger message.
        self._state_pub.put(msgpack.packb(state))
        camera = {
            **stamp,
            "camera": self._camera,
            "rgb": {"shape": obs["rgb"].shape, "data": obs["rgb"].tobytes()},
            "depth": {"shape": obs["depth"].shape, "data": obs["depth"].tobytes()},
            **{k: obs[k].reshape(-1).tolist() for k in ("K", "cam_pos", "cam_quat")},
        }
        self._camera_pub.put(msgpack.packb(camera))

    def _take_cmd(self) -> bool:
        """Apply the newest command; True if it moved the target."""
        with self._lock:
            cmd, self._cmd = self._cmd, None
            self._new_cmd.clear()
        if cmd is None:
            return False
        if cmd.get("release"):
            self._released = True
            return True
        if int(cmd.get("seq", 0)) <= self._seq:
            return False
        self._seq = int(cmd["seq"])
        target = np.asarray(cmd["q"], dtype=np.float64)[:ARM_DOF]
        gripper = float(cmd.get("gripper", self._gripper))
        changed = (
            self._target is None
            or not np.allclose(target, self._target, atol=1e-6)
            or gripper != self._gripper
        )
        self._target, self._gripper = target, gripper
        return changed

    def _settled(self, q: np.ndarray) -> bool:
        assert self._target is not None
        if self._steps_since_change < self._settle_steps:
            return False
        if float(np.max(np.abs(q[:ARM_DOF] - self._target))) < self._joint_tolerance:
            return True
        # Short of its target, and no joint has moved since the target last changed.
        travel = float(np.max(np.abs(q[:ARM_DOF] - self._recent[0])))
        return len(self._recent) == self._recent.maxlen and travel < self._rest_travel

    def infer(self, obs: Any, instruction: Any, *, env_id: int = 0) -> dict[str, Any]:
        extracted = self._extract_observation(obs, env_id=env_id)
        q = extracted["q"].reshape(-1)
        self._recent.append(q[:ARM_DOF].copy())
        if self._target is None:
            self._target = q[:ARM_DOF].copy()
        if self._take_cmd():
            self._steps_since_change = 0
        # Paused: nothing left to move, so wait for dimos, showing it the same frame.
        while not self._released and self._settled(q):
            self._publish_obs(extracted, paused=True)
            if self._new_cmd.wait(self._paused_publish_s) and self._take_cmd():
                self._steps_since_change = 0
        self._publish_obs(extracted, paused=False)
        # Pace the sim to the wall clock, so dimos's trajectory timing holds.
        delay = self._last_step_wall + self._period - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        self._last_step_wall = time.monotonic()
        self._step += 1
        self._steps_since_change += 1
        if self._released:
            self._steps_since_release += 1
            if self._steps_since_release == self._release_settle_steps:
                _end_episode_at_next_step()
        action = np.concatenate([self._target, [1.0 if self._gripper > 0.5 else 0.0]])
        return {"action": action.astype(np.float32), "viz": None}

    # The base's query-then-chunk flow is replaced by infer above.
    def _pack_request(self, extracted_obs: dict[str, Any], instruction: Any) -> Any:
        raise NotImplementedError

    def _query_server(self, request: Any) -> Any:
        raise NotImplementedError

    def _unpack_response(self, response: Any) -> np.ndarray:
        raise NotImplementedError
