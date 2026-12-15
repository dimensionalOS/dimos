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

"""RoboDojo's side of the dimos bridge: one episode, with dimos giving the joint targets.

Runs in RoboDojo's Python, inside its eval client, and imports nothing from dimos or from
RoboDojo: it only calls the eval env it is handed (``get_obs``, ``take_action``,
``is_episode_end``, ``step_lim``), the same calls every XPolicyLab policy makes.

RoboDojo's clock moves only when a policy takes an action: one action is one control step,
1/25 s, and a task allows ``step_lim`` of them. The bridge takes a step while an arm or a
gripper is still moving and waits while both arms are at rest, so the time dimos spends
thinking costs no steps, as for a policy that answers at once.

Messages, msgpack over zenoh under one key prefix:
    state   RoboDojo -> dimos, each step and every 0.2 s while paused: both arms' joints,
            the grippers' last commanded opening (0 closed .. 1 open)
    camera  RoboDojo -> dimos: one frame of each camera in ``cameras``
    status  RoboDojo -> dimos, episode start (the task's instruction) and end; never the
            task's score
    cmd     dimos -> RoboDojo, {"seq", "left": [6], "right": [6], "left_gripper",
            "right_gripper"} or {"release": true}

On release (dimos is done) the robot holds its last target for ``release_settle_steps``
so what it let go of comes to rest, and the episode ends: RoboDojo then scores the scene
as it is.
"""

from __future__ import annotations

from collections import deque
import json
import threading
import time
from typing import Any

import msgpack  # type: ignore[import-untyped]
import numpy as np
import zenoh

SIDES = ("left", "right")
ARM_DOF = 6


def open_session(listen: str | None, connect: str | None = None) -> zenoh.Session:
    config = zenoh.Config()
    config.insert_json5("scouting/multicast/enabled", "false")
    if listen:
        config.insert_json5("listen/endpoints", json.dumps([listen]))
    if connect:
        config.insert_json5("connect/endpoints", json.dumps([connect]))
    return zenoh.open(config)


class DimosBridge:
    """Hands each observation to dimos and steps RoboDojo with the targets dimos last sent."""

    def __init__(
        self,
        session: zenoh.Session,
        prefix: str = "robodojo",
        cameras: tuple[str, ...] = ("cam_head",),
        control_hz: float = 25.0,
        settle_steps: int = 5,
        gripper_steps: int = 15,
        joint_tolerance: float = 0.01,
        rest_travel: float = 0.002,
        paused_publish_s: float = 0.2,
        release_settle_steps: int = 25,
        camera_every: int = 5,
        idle_timeout_s: float = 3600.0,
        pace: bool = True,
    ) -> None:
        self._cameras = cameras
        self._period = 1.0 / control_hz
        self._settle_steps = settle_steps
        self._gripper_steps = gripper_steps
        self._joint_tolerance = joint_tolerance
        self._rest_travel = rest_travel
        self._paused_publish_s = paused_publish_s
        self._release_settle_steps = release_settle_steps
        self._camera_every = max(1, camera_every)
        self._idle_timeout_s = idle_timeout_s
        self._pace = pace
        # Kept: zenoh closes a session nothing holds, and its publishers with it.
        self._session = session
        self._state_pub = session.declare_publisher(f"{prefix}/state")
        self._camera_pub = session.declare_publisher(f"{prefix}/camera")
        self._status_pub = session.declare_publisher(f"{prefix}/status")
        self._cmd_sub = session.declare_subscriber(f"{prefix}/cmd", self._on_cmd)
        self._lock = threading.Lock()
        self._new_cmd = threading.Event()
        self._cmd: dict[str, Any] | None = None
        self._warned_no_depth = False
        self._start_episode_state()

    def _start_episode_state(self) -> None:
        # Both arms' joint targets (rad), the left arm's first.
        self._target: np.ndarray | None = None
        # Each gripper's opening, 0 closed .. 1 open.
        self._grippers = [1.0, 1.0]
        self._seq = -1
        self._step = 0
        # The arms start at rest where they are: no step is taken before the first target.
        self._steps_since_change = self._settle_steps
        # The step by which the fingers count as at rest, whatever the observation says.
        self._gripper_done_step = 0
        # The grippers as observed at each step since they were last given a target.
        self._recent_grippers: deque[tuple[float, ...]] = deque(
            maxlen=max(self._settle_steps, 2) + 1
        )
        # The arm joints at each of the last steps, to see them at rest in.
        self._recent: deque[np.ndarray] = deque(maxlen=max(self._settle_steps, 2) + 1)
        # The step the robot was last seen at rest at.
        self._rest_step = 0
        self._released = False
        self._steps_since_release = 0
        self._last_step_wall = 0.0
        self._episode: dict[str, Any] = {}
        self._last_start_status = 0.0
        with self._lock:
            self._cmd = None
            self._new_cmd.clear()

    def _on_cmd(self, sample: zenoh.Sample) -> None:
        cmd = msgpack.unpackb(sample.payload.to_bytes())
        with self._lock:
            # A release is kept even if a target arrives after it.
            if self._cmd is not None and self._cmd.get("release"):
                return
            self._cmd = cmd
        self._new_cmd.set()

    def _publish_status(self, **fields: Any) -> None:
        self._status_pub.put(msgpack.packb({"wall_time": time.time(), **fields}))

    def _publish_start(self) -> None:
        self._last_start_status = time.monotonic()
        self._publish_status(event="episode_start", **self._episode)

    def _extract(self, obs: dict[str, Any]) -> dict[str, Any]:
        state = obs["state"]
        q = np.concatenate(
            [
                np.asarray(state[f"{side}_arm_joint_state"], dtype=np.float64).reshape(-1)[:ARM_DOF]
                for side in SIDES
            ]
        )
        frames = []
        for name in self._cameras:
            cam = obs.get("vision", {}).get(name)
            if cam is None or cam.get("color") is None:
                continue
            rgb = np.ascontiguousarray(np.asarray(cam["color"])[:, :, :3], dtype=np.uint8)
            frame: dict[str, Any] = {
                "camera": name,
                "rgb": {"shape": list(rgb.shape), "data": rgb.tobytes()},
            }
            depth = cam.get("depth")
            intrinsic = cam.get("intrinsic_matrix")
            extrinsic = cam.get("extrinsic_matrix", cam.get("extrinsics_matrix"))
            if depth is not None and intrinsic is not None and extrinsic is not None:
                depth = np.ascontiguousarray(np.asarray(depth), dtype=np.float32)
                depth = depth.reshape(depth.shape[0], depth.shape[1])
                frame["depth"] = {"shape": list(depth.shape), "data": depth.tobytes()}
                frame["K"] = np.asarray(intrinsic, dtype=np.float64).reshape(-1).tolist()
                frame["extrinsic"] = np.asarray(extrinsic, dtype=np.float64).reshape(-1).tolist()
            elif not self._warned_no_depth:
                self._warned_no_depth = True
                print(
                    f"[dimos-robodojo] {name} has no depth or camera matrices: run RoboDojo "
                    "with the dimos env_cfg (see dimos/simulation/robodojo/README.md)"
                )
            frames.append(frame)
        observed = [state.get(f"{side}_ee_joint_state") for side in SIDES]
        grippers = (
            None
            if any(g is None for g in observed)
            else tuple(float(np.reshape(g, -1)[0]) for g in observed)
        )
        return {"q": q, "grippers": grippers, "frames": frames}

    def _publish_obs(self, extracted: dict[str, Any], paused: bool, camera: bool) -> None:
        stamp = {"step": self._step, "sim_time": self._step * self._period, "paused": paused}
        q = extracted["q"]
        state = {
            **stamp,
            "seq": self._seq,
            "left": q[:ARM_DOF].tolist(),
            "right": q[ARM_DOF:].tolist(),
            "left_gripper": self._grippers[0],
            "right_gripper": self._grippers[1],
        }
        # The state goes first: a camera frame is the larger message.
        self._state_pub.put(msgpack.packb(state))
        if camera:
            for frame in extracted["frames"]:
                self._camera_pub.put(msgpack.packb({**stamp, **frame}))

    def _take_cmd(self) -> bool:
        """Apply the newest command; True if it moved a target."""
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
        assert self._target is not None
        target = np.concatenate(
            [np.asarray(cmd[side], dtype=np.float64).reshape(-1)[:ARM_DOF] for side in SIDES]
        )
        grippers = [
            min(1.0, max(0.0, float(cmd.get(f"{side}_gripper", old))))
            for side, old in zip(SIDES, self._grippers, strict=True)
        ]
        arm_changed = not np.allclose(target, self._target, atol=1e-6)
        gripper_changed = grippers != self._grippers
        self._target, self._grippers = target, grippers
        if gripper_changed:
            # At rest once the observed grippers stop changing, or after this many steps.
            self._gripper_done_step = self._step + self._gripper_steps
            self._recent_grippers.clear()
        return arm_changed or gripper_changed

    def _settled(self, q: np.ndarray) -> bool:
        assert self._target is not None
        if self._steps_since_change < self._settle_steps:
            return False
        if self._step < self._gripper_done_step and not self._grippers_at_rest():
            return False
        if float(np.max(np.abs(q - self._target))) < self._joint_tolerance:
            return True
        # Short of its target, and no joint has moved over the last steps.
        travel = float(np.max(np.abs(q - self._recent[0])))
        return len(self._recent) == self._recent.maxlen and travel < self._rest_travel

    def _grippers_at_rest(self) -> bool:
        """The observed grippers have not changed over the last steps.

        RoboDojo moves a gripper a fifth of its range each step and observes how far it
        has told the fingers to go, so the value stops when the fingers arrive or an
        object holds them.
        """
        recent = self._recent_grippers
        if len(recent) < (recent.maxlen or 0):
            return False
        return float(np.max(np.abs(np.asarray(recent) - np.asarray(recent[0])))) < 1e-3

    def _action(self) -> dict[str, np.ndarray]:
        assert self._target is not None
        action: dict[str, np.ndarray] = {}
        for index, side in enumerate(SIDES):
            arm = self._target[index * ARM_DOF : (index + 1) * ARM_DOF]
            action[f"{side}_arm_joint_state"] = arm.astype(np.float32)
            action[f"{side}_ee_joint_state"] = np.array([self._grippers[index]], dtype=np.float32)
        return action

    def run_episode(self, env: Any) -> None:
        """Run one RoboDojo episode on ``env``, until RoboDojo ends it or dimos releases it."""
        self._start_episode_state()
        obs = env.get_obs()
        extra = obs.get("extra_info") or {}
        self._episode = {
            "instruction": str(obs.get("instruction") or ""),
            "detailed_instruction": str(extra.get("detailed_instruction") or ""),
            "step_limit": int(getattr(env, "step_lim", 0) or 0),
        }
        self._publish_start()
        extracted = self._extract(obs)
        while not env.is_episode_end():
            q = extracted["q"]
            self._recent.append(q.copy())
            if extracted["grippers"] is not None:
                self._recent_grippers.append(extracted["grippers"])
            if self._target is None:
                self._target = q.copy()
                grippers = [obs["state"].get(f"{side}_ee_joint_state") for side in SIDES]
                self._grippers = [
                    1.0 if g is None else float(np.reshape(g, -1)[0]) for g in grippers
                ]
            if self._take_cmd():
                self._steps_since_change = 0
            if self._step > self._rest_step and not self._released and self._settled(q):
                # Where the steps went: one line for each time the robot comes to rest.
                assert self._target is not None
                print(
                    f"[dimos-robodojo] at rest at step {self._step}, "
                    f"{self._step - self._rest_step} steps after the last rest, "
                    f"{float(np.max(np.abs(q - self._target))):.4f} rad from the target",
                    flush=True,
                )
                self._rest_step = self._step
            # Paused: nothing left to move, so wait for dimos, showing it the same frame.
            idle_since = time.monotonic()
            while not self._released and self._settled(q):
                self._publish_obs(extracted, paused=True, camera=True)
                if time.monotonic() - self._last_start_status > 1.0:
                    # Again, for a dimos that connected after the episode started.
                    self._publish_start()
                if self._new_cmd.wait(self._paused_publish_s) and self._take_cmd():
                    self._steps_since_change = 0
                elif time.monotonic() - idle_since > self._idle_timeout_s:
                    print("[dimos-robodojo] no target from dimos: ending the episode")
                    self._released = True
            if self._released:
                if self._steps_since_release >= self._release_settle_steps:
                    break
                self._steps_since_release += 1
            self._publish_obs(extracted, paused=False, camera=self._step % self._camera_every == 0)
            if self._pace:
                # No faster than the wall clock, so dimos's trajectory timing holds.
                delay = self._last_step_wall + self._period - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                self._last_step_wall = time.monotonic()
            env.take_action(self._action())
            self._step += 1
            self._steps_since_change += 1
            obs = env.get_obs()
            extracted = self._extract(obs)
        self._publish_obs(extracted, paused=True, camera=True)
        self._publish_status(event="episode_end", steps=self._step)
