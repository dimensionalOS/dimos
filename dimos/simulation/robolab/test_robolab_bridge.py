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

"""Tests for the RoboLab bridge: ``RoboLabConnection`` against a fake runner, and the
wire format. The runner is a zenoh session on a free local port, every module port gets
an in-process transport, and the robot model is a small URDF written here."""

from __future__ import annotations

from collections.abc import Callable, Iterator
import json
import math
from pathlib import Path
import socket
import threading
import time
from typing import Any

import msgpack  # type: ignore[import-untyped]
import numpy as np
import pytest
import zenoh

from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.assets.model import RobotModel
from dimos.simulation.robolab.protocol import DEFAULT_CAMERA, CameraFrame, RobotState
from dimos.simulation.robolab.robolab_connection import RoboLabConnection
from dimos.utils.testing.waiting import wait_until

HOME = [0.0, -0.628, 0.0, -2.513, 0.0, 1.885, 0.0]
ARM = [f"arm/panda_joint{i}" for i in range(1, 8)]
# Long enough that the deadman never halts mid-test, except where a test sets its own.
DEADMAN_S = 5.0


def _free_endpoint() -> str:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return f"tcp/127.0.0.1:{s.getsockname()[1]}"


class FakeRunner:
    """RoboLab's runner as far as the bridge sees it: it sends state and records commands."""

    def __init__(self, endpoint: str) -> None:
        config = zenoh.Config()
        config.insert_json5("scouting/multicast/enabled", "false")
        config.insert_json5("listen/endpoints", json.dumps([endpoint]))
        self.session = zenoh.open(config)
        self.commands: list[dict[str, Any]] = []
        # The step the runner was at when each command came in.
        self.command_steps: list[int] = []
        self.step = 0
        # Wall seconds between states: above 1/15, the sim is slower than the wall clock.
        self.period_s = 0.05
        self.session.declare_subscriber("robolab/cmd", self._on_cmd)
        self._state = self.session.declare_publisher("robolab/state")
        self._status = self.session.declare_publisher("robolab/status")
        # rad that joint 1 turns in each state; 0 keeps the arm still.
        self.step_rad = 0.0
        # Send "paused" states: the sim waits at its target and its clock stands still.
        self.paused = False
        # Set, the arm goes where it is told but joint 7 stays this far (rad) under
        # its target, as under a load.
        self.sag_rad: float | None = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._send_state, daemon=True)
        self._thread.start()

    def _on_cmd(self, sample: zenoh.Sample) -> None:
        self.command_steps.append(self.step)
        self.commands.append(msgpack.unpackb(sample.payload.to_bytes()))

    def _send_state(self) -> None:
        while not self._stop.is_set():
            step = self.step
            self._state.put(
                msgpack.packb(
                    {
                        "step": step,
                        "sim_time": step / 15,
                        "paused": self.paused,
                        "seq": -1,
                        "q": self._arm(step),
                        "gripper": 0.5,
                    }
                )
            )
            if not self.paused:
                self.step = step + 1
            time.sleep(self.period_s)

    def _arm(self, step: int) -> list[float]:
        if self.sag_rad is None or not self.commands:
            return [HOME[0] + step * self.step_rad, *HOME[1:]]
        target = list(self.commands[-1]["q"])
        return [*target[:6], target[6] - self.sag_rad]

    def end_episode(self) -> None:
        """Stop the sim mid-motion: no more state, then the episode's end on ``status``."""
        self._stop.set()
        self._thread.join(timeout=1.0)
        self._status.put(msgpack.packb({"event": "episode_end", "episode": 0, "steps": 1}))

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)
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


def droid_like_model(tmp_path: Path) -> RobotModel:
    """A stand-in for the DROID URDF: panda_joint1 to panda_joint7, each within 4 rad
    of 0, and finger_joint from 0 to pi/4."""
    limit = '<limit lower="-4" upper="4" velocity="2" effort="80"/>'
    joints = [
        f'<joint name="panda_joint{i}" type="revolute"><parent link="link{i - 1}"/>'
        f'<child link="link{i}"/>{limit}</joint>'
        for i in range(1, 8)
    ]
    joints.append(
        '<joint name="finger_joint" type="revolute"><parent link="link7"/><child link="finger"/>'
        f'<limit lower="0" upper="{math.pi / 4}" velocity="1" effort="50"/></joint>'
    )
    links = [f'<link name="link{i}"/>' for i in range(8)] + ['<link name="finger"/>']
    path = tmp_path / "droid.urdf"
    path.write_text(f'<robot name="droid">{"".join(links)}{"".join(joints)}</robot>')
    return RobotModel.from_file(path)


class Rig:
    """One ``RoboLabConnection`` on a fake runner, with an in-process transport on every port."""

    def __init__(self, module: RoboLabConnection, runner: FakeRunner | None) -> None:
        self.module = module
        self.runner = runner
        self.ports = {name: LocalTransport() for name in {**module.inputs, **module.outputs}}
        for name, transport in self.ports.items():
            module.set_transport(name, transport)  # type: ignore[arg-type]

    def move(self, **positions: float) -> None:
        """Send targets in rad on ``position_command``, e.g. ``move(panda_joint7=0.3)``."""
        names = [f"arm/{joint}" for joint in positions]
        self.ports["position_command"].publish(
            JointState(name=names, position=list(positions.values()))
        )

    def readings(self) -> list[JointState]:
        return list(self.ports["joint_state"].sent)

    def commands(self) -> list[dict[str, Any]]:
        assert self.runner is not None
        return list(self.runner.commands)


@pytest.fixture
def rig(tmp_path: Path) -> Iterator[Callable[..., Rig]]:
    """Build a ``RoboLabConnection`` on a fake runner and start it; stop both at the
    end of the test. ``runner=False`` builds it with no runner and does not start it."""
    made: list[Rig] = []

    def build(runner: bool = True, **config: Any) -> Rig:
        endpoint = _free_endpoint()
        config.setdefault("deadman_timeout_s", DEADMAN_S)
        module = RoboLabConnection(address=endpoint, model=droid_like_model(tmp_path), **config)
        made.append(Rig(module, FakeRunner(endpoint) if runner else None))
        if runner:
            module.start()
        return made[-1]

    yield build
    for each in made:
        each.module.stop()
        if each.runner is not None:
            each.runner.close()


def test_joint_state_names_the_arm_then_finger_joint_in_radians(rig: Callable[..., Rig]) -> None:
    r = rig()

    wait_until(lambda: len(r.readings()) >= 2, timeout=5.0)
    msg = r.readings()[-1]

    assert msg.name == [*ARM, "arm/finger_joint"]
    # RoboLab measures the gripper 0 open .. 1 closed; finger_joint closes at pi/4.
    assert msg.position == pytest.approx([*HOME, 0.5 * math.pi / 4])
    assert msg.velocity == pytest.approx([0.0] * 8)
    assert r.module.limits["arm/finger_joint/position"].hi == pytest.approx(math.pi / 4)


def test_a_changed_target_is_sent_once(rig: Callable[..., Rig]) -> None:
    r = rig()
    target = dict(zip([f"panda_joint{i}" for i in range(1, 8)], [*HOME[:6], 0.3], strict=True))

    r.move(**target, finger_joint=math.pi / 4)
    r.move(**target, finger_joint=math.pi / 4)
    wait_until(lambda: len(r.commands()) >= 1, timeout=5.0)
    time.sleep(0.2)

    assert len(r.commands()) == 1
    assert r.commands()[0]["seq"] == 1
    assert r.commands()[0]["q"] == pytest.approx([*HOME[:6], 0.3])
    assert r.commands()[0]["gripper"] == pytest.approx(1.0)


def test_a_joint_left_out_keeps_its_last_target(rig: Callable[..., Rig]) -> None:
    r = rig()

    # Before the first target, the arm's is where it is measured and the gripper's is open.
    r.move(panda_joint7=0.3)
    r.move(finger_joint=math.pi / 4)
    wait_until(lambda: len(r.commands()) >= 2, timeout=5.0)

    first, second = r.commands()
    assert first["q"] == pytest.approx([*HOME[:6], 0.3])
    assert first["gripper"] == pytest.approx(0.0)
    assert second["q"] == pytest.approx([*HOME[:6], 0.3])
    assert second["gripper"] == pytest.approx(1.0)


def test_a_motion_plays_back_on_the_sims_clock(rig: Callable[..., Rig]) -> None:
    r = rig()
    assert r.runner is not None
    # Three wall seconds for each second of sim.
    r.runner.period_s = 0.2
    wait_until(lambda: len(r.readings()) >= 2, timeout=5.0)

    # A motion of 0.6 s: joint 7 turns 1 rad/s, so its target in rad is the time in s.
    for i in range(1, 61):
        r.move(panda_joint7=i * 0.01)
        time.sleep(0.01)
    sent_so_far = len(r.commands())
    wait_until(lambda: r.commands()[-1]["q"][6] == pytest.approx(0.6), timeout=10.0)

    # Most of the motion was still to play when its last target came in.
    assert sent_so_far <= 5
    targets = [command["q"][6] for command in r.commands()]
    steps = r.runner.command_steps
    assert targets == sorted(targets)
    # One target for a sim step, never further into the motion than the sim's clock
    # (and the two steps a target is sent ahead).
    assert len(targets) <= 12
    for target, step in zip(targets, steps, strict=True):
        assert target <= (step - steps[0] + 3) / 15 + 0.011


def test_without_playback_every_target_goes_out_at_once(rig: Callable[..., Rig]) -> None:
    r = rig(playback_speed=None)
    assert r.runner is not None
    r.runner.period_s = 0.2

    for i in range(1, 21):
        r.move(panda_joint7=i * 0.01)
        time.sleep(0.01)
    wait_until(lambda: len(r.commands()) >= 20, timeout=5.0)

    assert r.commands()[-1]["q"][6] == pytest.approx(0.2)


def test_a_halt_drops_the_rest_of_the_motion(rig: Callable[..., Rig]) -> None:
    r = rig(deadman_timeout_s=0.3)
    assert r.runner is not None
    r.runner.period_s = 0.2
    wait_until(lambda: len(r.readings()) >= 2, timeout=5.0)

    for i in range(1, 61):
        r.move(panda_joint7=i * 0.01)
        time.sleep(0.01)
    wait_until(lambda: r.module.status().deadman_fired, timeout=5.0)
    time.sleep(1.0)

    # The arm is held where it is measured: the motion's end never goes out.
    assert r.commands()[-1]["q"] == pytest.approx(HOME)
    assert max(command["q"][6] for command in r.commands()) < 0.6


def test_an_arm_stopped_short_of_its_target_is_held_where_it_is(rig: Callable[..., Rig]) -> None:
    r = rig(stall_steps=4)
    wait_until(lambda: len(r.readings()) >= 2, timeout=5.0)

    # The fake arm never moves: a target 0.3 rad away is one it stops short of.
    blocked = dict(zip([f"panda_joint{i}" for i in range(1, 8)], [*HOME[:6], 0.3], strict=True))
    r.move(**blocked)
    wait_until(lambda: len(r.commands()) >= 2, timeout=5.0)
    assert r.commands()[0]["q"] == pytest.approx([*HOME[:6], 0.3])
    assert r.commands()[1]["q"] == pytest.approx(HOME)

    # The coordinator goes on asking for the blocked target, and closes the gripper:
    # the arm stays held, and the gripper closes.
    r.move(**blocked, finger_joint=math.pi / 4)
    wait_until(lambda: len(r.commands()) >= 3, timeout=5.0)
    time.sleep(0.5)
    assert len(r.commands()) == 3
    assert r.commands()[2]["q"] == pytest.approx(HOME)
    assert r.commands()[2]["gripper"] == pytest.approx(1.0)

    # A new target ends the hold.
    r.move(**{**blocked, "panda_joint7": 0.1})
    wait_until(lambda: len(r.commands()) >= 4, timeout=5.0)
    assert r.commands()[3]["q"] == pytest.approx([*HOME[:6], 0.1])


def test_an_arm_bent_by_its_load_is_held_once_and_does_not_sink(rig: Callable[..., Rig]) -> None:
    r = rig(stall_steps=4)
    assert r.runner is not None
    wait_until(lambda: len(r.readings()) >= 2, timeout=5.0)
    r.runner.sag_rad = 0.03

    r.move(panda_joint7=0.3)
    wait_until(lambda: len(r.commands()) >= 2, timeout=5.0)
    time.sleep(1.5)

    # Held once, where it came to rest; it rests 0.03 rad under that too, and is left there.
    assert len(r.commands()) == 2
    assert r.commands()[1]["q"][6] == pytest.approx(0.27)


def test_an_arm_at_rest_at_its_target_is_left_alone(rig: Callable[..., Rig]) -> None:
    r = rig(stall_steps=4)
    wait_until(lambda: len(r.readings()) >= 2, timeout=5.0)

    r.move(panda_joint7=0.005)
    wait_until(lambda: len(r.commands()) >= 1, timeout=5.0)
    time.sleep(1.0)

    # 0.005 rad from the target counts as there for RoboLab: nothing more is sent.
    assert len(r.commands()) == 1


def test_a_speed_is_refused(rig: Callable[..., Rig]) -> None:
    r = rig()

    r.module.command({"arm/panda_joint1/velocity": 0.1})
    time.sleep(0.2)

    assert r.commands() == []
    assert r.module.status().last_rejection is not None


def test_no_command_within_the_deadman_holds_the_arm_and_keeps_the_grip(
    rig: Callable[..., Rig],
) -> None:
    r = rig(deadman_timeout_s=0.2)

    r.move(panda_joint7=0.3, finger_joint=math.pi / 4)
    wait_until(lambda: len(r.commands()) >= 2, timeout=5.0)

    held = r.commands()[-1]
    assert held["q"] == pytest.approx(HOME)
    assert held["gripper"] == pytest.approx(1.0)
    assert r.module.status().deadman_fired


def test_the_arm_reads_at_rest_once_the_episode_ends(rig: Callable[..., Rig]) -> None:
    r = rig()
    assert r.runner is not None
    r.runner.step_rad = 0.01
    wait_until(lambda: abs(r.readings()[-1].velocity[0]) > 0.05, timeout=5.0)

    r.runner.end_episode()

    wait_until(lambda: r.readings()[-1].velocity == [0.0] * 8, timeout=5.0)
    assert r.readings()[-1].position[0] > HOME[0]


def test_state_and_camera_frame_decode() -> None:
    state = RobotState.decode(
        {"step": 3, "sim_time": 0.2, "paused": True, "seq": 7, "q": HOME, "gripper": 1.0}
    )
    rgb = np.zeros((4, 6, 3), np.uint8)
    depth = np.full((4, 6, 1), np.inf, np.float32)
    frame = CameraFrame.decode(
        {
            "step": 3,
            "sim_time": 0.2,
            "camera": DEFAULT_CAMERA,
            "rgb": {"shape": rgb.shape, "data": rgb.tobytes()},
            "depth": {"shape": depth.shape, "data": depth.tobytes()},
            "K": [500.0, 0.0, 3.0, 0.0, 500.0, 2.0, 0.0, 0.0, 1.0],
            "cam_pos": [0.05, 0.57, 0.66],
            "cam_quat": [0.805, -0.393, -0.195, 0.399],
        }
    )

    assert (state.paused, state.seq, state.q.tolist()) == (True, 7, HOME)
    assert frame.rgb.shape == (4, 6, 3)
    assert frame.depth.shape == (4, 6)
    assert frame.K[0, 2] == 3.0
    # RoboLab sends w, x, y, z; the frame keeps x, y, z, w.
    assert frame.quat_xyzw.tolist() == [-0.393, -0.195, 0.399, 0.805]


def test_start_waits_for_a_runner_that_starts_later(
    rig: Callable[..., Rig], monkeypatch: pytest.MonkeyPatch
) -> None:
    r = rig(runner=False)
    failures: list[BaseException] = []
    refused = threading.Event()
    zenoh_open = zenoh.open

    def open_and_note_a_refusal(config: zenoh.Config) -> zenoh.Session:
        try:
            return zenoh_open(config)
        except zenoh.ZError:
            refused.set()
            raise

    monkeypatch.setattr(zenoh, "open", open_and_note_a_refusal)

    def start() -> None:
        try:
            r.module.start()
        except BaseException as error:
            failures.append(error)

    thread = threading.Thread(target=start)
    thread.start()
    # No runner yet: the first try to connect is refused, and start keeps trying.
    assert refused.wait(timeout=10.0)
    r.runner = FakeRunner(r.module.config.address)
    thread.join(timeout=15.0)

    assert not thread.is_alive() and failures == []
    wait_until(lambda: len(r.readings()) >= 1, timeout=5.0)
    assert r.readings()[-1].position[:7] == pytest.approx(HOME)
