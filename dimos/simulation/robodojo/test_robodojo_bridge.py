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

"""Tests for the RoboDojo bridge, both ends at once: RoboDojo's side (``DimosBridge``, as
it runs in RoboDojo's eval client) steps a fake eval env, and ``RoboDojoConnection`` drives
it over zenoh on a free local port. Every module port gets an in-process transport, and
the robot model is a small URDF written here."""

from __future__ import annotations

from collections.abc import Callable, Iterator
from pathlib import Path
import socket
import threading
import time
from typing import Any

import msgpack  # type: ignore[import-untyped]
import numpy as np
import pytest

from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.assets.model import RobotModel
from dimos.simulation.robodojo import robodojo_connection
from dimos.simulation.robodojo.protocol import (
    CONTROL_STEP_S,
    DEFAULT_CAMERA,
    CameraFrame,
    EpisodeStart,
    RobotState,
    open_session,
    pack_release,
    unpack,
)
from dimos.simulation.robodojo.robodojo_connection import (
    RoboDojoConnection,
    RoboDojoConnectionConfig,
)
from dimos.simulation.robodojo.runner.dimos_agent.bridge import (
    DimosBridge,
    open_session as open_runner_session,
)
from dimos.utils.testing.waiting import wait_until

LEFT_HOME = [0.0, 0.5, 0.4, -0.3, 0.0, 0.1]
RIGHT_HOME = [0.0, 0.6, 0.5, -0.2, 0.0, -0.1]
HOME = [*LEFT_HOME, *RIGHT_HOME]
ARMS = [f"arm/{side}_joint{i}" for side in ("left", "right") for i in range(1, 7)]
GRIPPERS = ["arm/left_gripper", "arm/right_gripper"]
# Long enough that the deadman never halts mid-test, except where a test sets its own.
DEADMAN_S = 5.0


def _free_endpoint() -> str:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return f"tcp/127.0.0.1:{s.getsockname()[1]}"


class FakeEnv:
    """RoboDojo's eval env as far as a policy sees it: observations out, one action for
    each control step in, and the episode's end."""

    def __init__(self, step_lim: int = 100_000) -> None:
        self.step_lim = step_lim
        self.q = np.array(HOME, dtype=np.float64)
        self.actions: list[dict[str, np.ndarray]] = []
        # Wall seconds one control step takes: above 1/25, the sim is slower than the clock.
        self.step_wall_s = 0.0
        # The furthest (rad) a joint moves in one step; None reaches every target at once.
        self.max_step_rad: float | None = None
        # Set, the right arm's last joint stays this far (rad) under its target, as under a load.
        self.sag_rad: float | None = None
        self.depth = True
        # Each gripper's opening as RoboDojo observes it, and where an object stops it.
        self.grippers = [1.0, 1.0]
        self.gripper_stop = 0.0
        self.succeeded = False

    @property
    def steps(self) -> int:
        return len(self.actions)

    def get_obs(self) -> dict[str, Any]:
        state: dict[str, Any] = {
            "left_arm_joint_state": self.q[:6].copy(),
            "right_arm_joint_state": self.q[6:].copy(),
        }
        if self.actions:
            # RoboDojo moves a gripper a fifth of its range each step, no further than
            # ``gripper_stop``, and gives how far it has told the fingers to go.
            state["left_ee_joint_state"] = [self.grippers[0]]
            state["right_ee_joint_state"] = [self.grippers[1]]
        camera: dict[str, Any] = {"color": np.full((4, 6, 3), self.steps % 256, np.uint8)}
        if self.depth:
            camera["depth"] = np.full((4, 6), 1.5, np.float32)
            camera["intrinsic_matrix"] = np.array([[500.0, 0, 3], [0, 500.0, 2], [0, 0, 1]])
            extrinsic = np.eye(4)
            extrinsic[:3, 3] = [0.0, -0.41, 1.308]
            camera["extrinsic_matrix"] = extrinsic
        return {
            "instruction": "Stack the three bowls together.",
            "extra_info": {"detailed_instruction": "Nest all bowls. 100: all three stacked."},
            "state": state,
            "vision": {DEFAULT_CAMERA: camera},
        }

    def take_action(self, action: dict[str, np.ndarray]) -> None:
        self.actions.append({key: np.array(value) for key, value in action.items()})
        # RoboDojo moves a gripper a fifth of its range each step, and observes how far it
        # has told the fingers to go.
        for index, side in enumerate(("left", "right")):
            told = float(action[f"{side}_ee_joint_state"][0])
            at = self.grippers[index] + max(-0.2, min(0.2, told - self.grippers[index]))
            self.grippers[index] = max(at, self.gripper_stop)
        target = np.concatenate([action["left_arm_joint_state"], action["right_arm_joint_state"]])
        target = target.astype(np.float64)
        if self.sag_rad is not None:
            target[11] -= self.sag_rad
        if self.max_step_rad is None:
            self.q = target
        else:
            self.q = self.q + np.clip(target - self.q, -self.max_step_rad, self.max_step_rad)
        if self.step_wall_s:
            time.sleep(self.step_wall_s)

    def is_episode_end(self) -> bool:
        return self.succeeded or self.steps >= self.step_lim


class Sim:
    """RoboDojo's eval client: ``DimosBridge`` running one episode on a ``FakeEnv``."""

    def __init__(self, endpoint: str, env: FakeEnv, **bridge: Any) -> None:
        self.env = env
        self.session = open_runner_session(endpoint)
        self.bridge = DimosBridge(self.session, **bridge)
        self.done = threading.Event()
        # The newest state the bridge sent, to see it wait in.
        self.state: dict[str, Any] = {}
        self._state_sub = self.session.declare_subscriber(
            "robodojo/state", lambda sample: self.state.update(unpack(sample))
        )
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self) -> None:
        self.bridge.run_episode(self.env)
        self.done.set()

    def at_rest(self) -> bool:
        """The bridge waits for dimos: its newest state is a paused one, of the last step."""
        return bool(self.state.get("paused")) and self.state.get("step") == self.env.steps

    def close(self) -> None:
        # Release the episode, so the bridge's thread ends.
        self.bridge._released = True
        self.bridge._new_cmd.set()
        self._thread.join(timeout=5.0)
        self.session.close()


class LocalTransport:
    """An in-process transport: publishing calls every subscriber at once."""

    def __init__(self) -> None:
        self.sent: list[Any] = []
        self.subscribers: list[Callable[[Any], Any]] = []

    def broadcast(self, selfstream: Any, value: Any) -> None:
        self.sent.append(value)
        for cb in list(self.subscribers):
            cb(value)

    def publish(self, value: Any) -> None:
        self.broadcast(None, value)

    def subscribe(self, cb: Callable[[Any], Any], selfstream: Any = None) -> Callable[[], None]:
        self.subscribers.append(cb)
        return lambda: self.subscribers.remove(cb)

    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass


def dual_x5_like_model(tmp_path: Path) -> RobotModel:
    """A stand-in for the dual X5 control model: six joints for each arm, each within
    4 rad of 0, and a gripper joint for each from 0 to 1."""
    limit = '<limit lower="-4" upper="4" velocity="2" effort="80"/>'
    links, joints = ['<link name="base"/>'], []
    for side in ("left", "right"):
        parent = "base"
        for i in range(1, 7):
            child = f"{side}_link{i}"
            links.append(f'<link name="{child}"/>')
            joints.append(
                f'<joint name="{side}_joint{i}" type="revolute"><parent link="{parent}"/>'
                f'<child link="{child}"/>{limit}</joint>'
            )
            parent = child
        links.append(f'<link name="{side}_finger"/>')
        joints.append(
            f'<joint name="{side}_gripper" type="revolute"><parent link="base"/>'
            f'<child link="{side}_finger"/><limit lower="0" upper="1" velocity="1" effort="50"/>'
            "</joint>"
        )
    path = tmp_path / "dual_x5.urdf"
    path.write_text(f'<robot name="dual_x5">{"".join(links)}{"".join(joints)}</robot>')
    return RobotModel.from_file(path)


class Rig:
    """One ``RoboDojoConnection`` on a ``Sim``, with an in-process transport on every port."""

    def __init__(self, module: RoboDojoConnection, sim: Sim) -> None:
        self.module = module
        self.sim = sim
        self.env = sim.env
        self.ports = {name: LocalTransport() for name in {**module.inputs, **module.outputs}}
        for name, transport in self.ports.items():
            module.set_transport(name, transport)  # type: ignore[arg-type]

    def move(self, **positions: float) -> None:
        """Send targets on ``position_command``, e.g. ``move(left_joint6=0.3)``."""
        names = [f"arm/{joint}" for joint in positions]
        self.ports["position_command"].publish(
            JointState(name=names, position=list(positions.values()))
        )

    def wait_for_rest(self, timeout: float = 20.0) -> int:
        """Wait until RoboDojo stops stepping; the steps it has taken by then."""
        wait_until(self.sim.at_rest, timeout=timeout)
        return self.env.steps

    def readings(self) -> list[JointState]:
        return list(self.ports["joint_state"].sent)


@pytest.fixture
def rig(tmp_path: Path) -> Iterator[Callable[..., Rig]]:
    """Build a ``RoboDojoConnection`` on a fake RoboDojo episode and start it; stop both at
    the end of the test. Keywords the connection's config does not have go to the bridge."""
    made: list[Rig] = []

    def build(env: FakeEnv | None = None, **options: Any) -> Rig:
        endpoint = _free_endpoint()
        config = {
            key: options.pop(key)
            for key in list(options)
            if key in RoboDojoConnectionConfig.model_fields
        }
        config.setdefault("deadman_timeout_s", DEADMAN_S)
        sim = Sim(endpoint, env or FakeEnv(), **options)
        module = RoboDojoConnection(address=endpoint, model=dual_x5_like_model(tmp_path), **config)
        made.append(Rig(module, sim))
        module.start()
        return made[-1]

    yield build
    for each in made:
        each.module.stop()
        each.sim.close()


def _arms(action: dict[str, np.ndarray]) -> list[float]:
    return [*action["left_arm_joint_state"].tolist(), *action["right_arm_joint_state"].tolist()]


def test_joint_state_names_both_arms_then_the_grippers(rig: Callable[..., Rig]) -> None:
    r = rig()

    wait_until(lambda: len(r.readings()) >= 2, timeout=5.0)
    msg = r.readings()[-1]

    assert msg.name == [*ARMS, *GRIPPERS]
    # Before RoboDojo was told anything, the grippers read open.
    assert msg.position == pytest.approx([*HOME, 1.0, 1.0])
    assert msg.velocity == pytest.approx([0.0] * 14)
    assert r.module.limits["arm/left_gripper/position"].hi == pytest.approx(1.0)


def test_robodojo_takes_no_step_while_the_arms_are_at_rest(rig: Callable[..., Rig]) -> None:
    r = rig()
    wait_until(lambda: len(r.readings()) >= 3, timeout=5.0)

    # dimos thinks: RoboDojo's clock stands still, and none of its step limit is used.
    time.sleep(0.5)
    assert r.env.steps == 0

    r.move(left_joint6=0.3)
    wait_until(lambda: r.readings()[-1].position[5] == pytest.approx(0.3), timeout=5.0)
    steps = r.wait_for_rest()
    time.sleep(0.5)

    # A few steps to get there and settle, then it waits again.
    assert 0 < steps <= 12
    assert r.env.steps == steps


def test_a_target_reaches_robodojo_as_the_action_it_takes(rig: Callable[..., Rig]) -> None:
    r = rig()
    wait_until(lambda: len(r.readings()) >= 2, timeout=5.0)

    r.move(right_joint1=0.2, left_gripper=0.0)
    wait_until(lambda: r.env.steps >= 1, timeout=5.0)
    wait_until(lambda: r.env.actions[-1]["left_ee_joint_state"][0] == 0.0, timeout=5.0)

    action = r.env.actions[-1]
    assert set(action) == {
        "left_arm_joint_state",
        "left_ee_joint_state",
        "right_arm_joint_state",
        "right_ee_joint_state",
    }
    # A joint left out keeps where it is measured; a gripper left out stays open.
    assert _arms(action) == pytest.approx([*LEFT_HOME, 0.2, *RIGHT_HOME[1:]])
    assert action["left_ee_joint_state"].tolist() == [0.0]
    assert action["right_ee_joint_state"].tolist() == [1.0]
    assert action["left_arm_joint_state"].dtype == np.float32


def test_robodojo_steps_until_a_gripper_stops_closing(rig: Callable[..., Rig]) -> None:
    r = rig(gripper_steps=40)
    wait_until(lambda: len(r.readings()) >= 2, timeout=5.0)

    r.move(left_gripper=0.0)
    wait_until(lambda: r.env.steps >= 1, timeout=20.0)

    # Five steps of travel, then the steps it takes to see the gripper at rest.
    assert 10 <= r.wait_for_rest() <= 13
    assert r.env.grippers[0] == pytest.approx(0.0)
    assert r.readings()[-1].position[12] == pytest.approx(0.0)


def test_a_gripper_stopped_by_an_object_comes_to_rest(rig: Callable[..., Rig]) -> None:
    env = FakeEnv()
    env.gripper_stop = 0.6
    r = rig(env, gripper_steps=40)
    wait_until(lambda: len(r.readings()) >= 2, timeout=5.0)

    r.move(left_gripper=0.0)
    wait_until(lambda: r.env.steps >= 1, timeout=20.0)

    assert r.wait_for_rest() <= 10
    assert r.env.grippers[0] == pytest.approx(0.6)


def test_an_arm_held_short_of_its_target_by_a_load_still_comes_to_rest(
    rig: Callable[..., Rig],
) -> None:
    env = FakeEnv()
    env.sag_rad = 0.05
    r = rig(env)
    wait_until(lambda: len(r.readings()) >= 2, timeout=5.0)

    r.move(right_joint6=0.4)
    wait_until(lambda: r.env.steps >= 5, timeout=20.0)
    steps = r.wait_for_rest()
    time.sleep(0.5)

    assert r.env.steps == steps
    assert r.readings()[-1].position[11] == pytest.approx(0.35)


def test_a_motion_plays_back_on_robodojos_clock(
    rig: Callable[..., Rig], monkeypatch: pytest.MonkeyPatch
) -> None:
    env = FakeEnv()
    # Three wall seconds for each second of sim.
    env.step_wall_s = 3 * CONTROL_STEP_S
    r = rig(env, deadman_timeout_s=120.0)
    wait_until(lambda: len(r.readings()) >= 2, timeout=5.0)
    # The targets' own clock, so the motion is 0.6 s long however slow this machine is.
    now = [time.monotonic()]
    monkeypatch.setattr(robodojo_connection.time, "monotonic", lambda: now[0])

    # A motion of 0.6 s: the joint turns 1 rad/s, so its target in rad is the time in s.
    for i in range(1, 61):
        now[0] += 0.01
        r.move(left_joint6=LEFT_HOME[5] + i * 0.01)
    taken_so_far = r.env.steps
    monkeypatch.undo()
    wait_until(
        lambda: bool(r.env.actions)
        and _arms(r.env.actions[-1])[5] == pytest.approx(LEFT_HOME[5] + 0.6),
        timeout=60.0,
    )

    # Most of the motion was still to play when its last target came in.
    assert taken_so_far <= 6
    targets = [_arms(action)[5] - LEFT_HOME[5] for action in r.env.actions]
    assert targets == sorted(targets)
    # Never further into the motion than RoboDojo's clock (and the steps a target is sent
    # ahead): the arm moves at the speed it was planned at.
    for step, target in enumerate(targets):
        assert target <= (step + 4) * CONTROL_STEP_S + 0.011
    # 0.6 s of motion is 15 steps; the arm is not squeezed through in fewer.
    assert sum(1 for target in targets if target < 0.6 - 1e-6) >= 10


def test_without_playback_a_slow_sim_squeezes_the_motion(rig: Callable[..., Rig]) -> None:
    env = FakeEnv()
    env.step_wall_s = 3 * CONTROL_STEP_S
    r = rig(env, playback_speed=None, deadman_timeout_s=120.0)
    wait_until(lambda: len(r.readings()) >= 2, timeout=5.0)

    # The same 60 targets, as fast as they can be sent: far faster than the sim steps.
    for i in range(1, 61):
        r.move(left_joint6=LEFT_HOME[5] + i * 0.01)
    wait_until(
        lambda: bool(r.env.actions)
        and _arms(r.env.actions[-1])[5] == pytest.approx(LEFT_HOME[5] + 0.6),
        timeout=60.0,
    )

    moving = [a for a in r.env.actions if _arms(a)[5] < LEFT_HOME[5] + 0.6 - 1e-6]
    assert len(moving) < 10


def test_no_command_within_the_deadman_holds_the_arms_and_keeps_the_grip(
    rig: Callable[..., Rig],
) -> None:
    env = FakeEnv()
    env.max_step_rad = 0.01
    r = rig(env, deadman_timeout_s=0.3)
    wait_until(lambda: len(r.readings()) >= 2, timeout=5.0)

    r.move(left_joint6=LEFT_HOME[5] + 1.0, right_gripper=0.0)
    wait_until(lambda: r.module.status().deadman_fired, timeout=20.0)
    steps = r.wait_for_rest()

    # The arm is held where it was measured, well short of the target, and the grip stays.
    held = r.env.actions[-1]
    assert _arms(held)[5] < LEFT_HOME[5] + 0.5
    assert held["right_ee_joint_state"].tolist() == [0.0]
    time.sleep(0.5)
    assert r.env.steps == steps


def test_a_speed_is_refused(rig: Callable[..., Rig]) -> None:
    r = rig()
    wait_until(lambda: len(r.readings()) >= 2, timeout=5.0)

    r.module.command({"arm/left_joint1/velocity": 0.1})
    time.sleep(0.3)

    assert r.env.steps == 0
    assert r.module.status().last_rejection is not None


def test_a_release_ends_the_episode_once_the_scene_has_settled(rig: Callable[..., Rig]) -> None:
    r = rig(release_settle_steps=8)
    wait_until(lambda: len(r.readings()) >= 2, timeout=5.0)
    session = open_session(r.module.config.address, timeout_s=5.0)
    assert session is not None

    session.declare_publisher("robodojo/cmd").put(pack_release())

    assert r.sim.done.wait(timeout=5.0)
    session.close()
    # The robot holds its last target while what it let go of comes to rest.
    assert r.env.steps == 8
    assert all(_arms(action) == pytest.approx(HOME) for action in r.env.actions)
    wait_until(lambda: r.readings()[-1].velocity == [0.0] * 14, timeout=5.0)


def test_the_episode_ends_at_robodojos_step_limit(rig: Callable[..., Rig]) -> None:
    env = FakeEnv(step_lim=20)
    env.max_step_rad = 0.001
    r = rig(env)
    wait_until(lambda: len(r.readings()) >= 2, timeout=5.0)

    r.move(left_joint1=1.0)

    assert r.sim.done.wait(timeout=10.0)
    assert r.env.steps == 20


def test_the_episodes_task_is_sent_again_for_a_dimos_that_connects_late(
    rig: Callable[..., Rig],
) -> None:
    r = rig()
    wait_until(lambda: len(r.readings()) >= 2, timeout=5.0)
    starts: list[EpisodeStart] = []
    session = open_session(r.module.config.address, timeout_s=5.0)
    assert session is not None

    def on_status(sample: Any) -> None:
        message = unpack(sample)
        if message["event"] == "episode_start":
            starts.append(EpisodeStart.decode(message))

    # The episode started before this subscriber came.
    session.declare_subscriber("robodojo/status", on_status)
    wait_until(lambda: len(starts) >= 1, timeout=5.0)
    session.close()

    assert starts[0].instruction == "Stack the three bowls together."
    assert starts[0].detailed_instruction == "Nest all bowls. 100: all three stacked."
    assert starts[0].step_limit == 100_000


def _camera_frames(r: Rig, count: int) -> list[CameraFrame]:
    frames: list[CameraFrame] = []
    session = open_session(r.module.config.address, timeout_s=5.0)
    assert session is not None
    session.declare_subscriber(
        "robodojo/camera", lambda sample: frames.append(CameraFrame.decode(unpack(sample)))
    )
    wait_until(lambda: len(frames) >= count, timeout=5.0)
    session.close()
    return frames


def test_a_camera_frame_carries_depth_and_the_camera_matrices(rig: Callable[..., Rig]) -> None:
    r = rig()

    frame = _camera_frames(r, 1)[0]

    assert frame.camera == DEFAULT_CAMERA
    assert frame.rgb.shape == (4, 6, 3)
    assert frame.depth is not None and frame.depth.shape == (4, 6)
    assert float(frame.depth[0, 0]) == pytest.approx(1.5)
    assert frame.K is not None and frame.K[0, 2] == 3.0
    assert frame.world_from_camera is not None
    assert frame.world_from_camera[:3, 3].tolist() == pytest.approx([0.0, -0.41, 1.308])


def test_without_robodojos_depth_config_a_frame_is_colour_only(rig: Callable[..., Rig]) -> None:
    env = FakeEnv()
    env.depth = False
    r = rig(env)

    frame = _camera_frames(r, 1)[0]

    assert frame.rgb.shape == (4, 6, 3)
    assert (frame.depth, frame.K, frame.world_from_camera) == (None, None, None)


def test_state_decodes_the_left_arm_first() -> None:
    state = RobotState.decode(
        msgpack.unpackb(
            msgpack.packb(
                {
                    "step": 3,
                    "sim_time": 0.12,
                    "paused": True,
                    "seq": 7,
                    "left": LEFT_HOME,
                    "right": RIGHT_HOME,
                    "left_gripper": 0.0,
                    "right_gripper": 1.0,
                }
            )
        )
    )

    assert (state.paused, state.seq, state.q.tolist()) == (True, 7, HOME)
    assert state.grippers == (0.0, 1.0)
