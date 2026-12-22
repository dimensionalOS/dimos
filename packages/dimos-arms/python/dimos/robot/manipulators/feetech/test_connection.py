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
import math
from typing import Any

import pytest

from dimos.core.coordination.blueprint_config.errors import BlueprintConfigError
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import autoconnect
from dimos.robot.get_all_blueprints import get_by_name
from dimos.robot.manipulators.feetech.connection import (
    GUARDED_JOINT_FRAME_ID,
    DualFeetechConnectionConfig,
    FeetechConnection,
)
from dimos.robot.manipulators.feetech.robot import (
    FeetechBus,
    FeetechMotor,
    FeetechRobot,
    FeetechTrigger,
)


def test_dual_feetech_config_requires_a_port_or_mock_positions() -> None:
    with pytest.raises(ValueError, match="serial port"):
        DualFeetechConnectionConfig()
    with pytest.raises(ValueError, match="serial port"):
        DualFeetechConnectionConfig(left_serial_port=" ")

    left = DualFeetechConnectionConfig(left_serial_port="/dev/left")
    assert left.configured_ports(left.serial_ports()) == {"left": "/dev/left"}
    right = DualFeetechConnectionConfig(left_serial_port=" ", right_serial_port="/dev/right")
    assert right.configured_ports(right.serial_ports()) == {"right": "/dev/right"}
    mocked = DualFeetechConnectionConfig(mock_positions={})
    assert mocked.configured_ports(mocked.serial_ports()) == {}


@pytest.mark.parametrize(
    ("blueprint", "valid"),
    [
        ("teleop-openarm-mini-leader", ["--right-serial-port", "/dev/example"]),
        ("dual-open-yam-leader-connection", ["--mock-positions", "{}"]),
    ],
)
def test_leader_requires_a_port_or_mock_positions(blueprint: str, valid: list[str]) -> None:
    pytest.importorskip("dimos.registry.hardware", reason="dimos-hardware is not installed")
    parser = BlueprintConfigParser(autoconnect(get_by_name(blueprint)).solidify())
    with pytest.raises(BlueprintConfigError, match="serial port"):
        parser.parse(["--left-serial-port", " "], environ={})
    parser.parse(valid, environ={})


class _Leaders(FeetechConnection):
    robot = FeetechRobot(
        buses=(
            FeetechBus(
                "left",
                (
                    FeetechMotor("joint_1", "left_joint1", lower=-1.0, upper=1.0),
                    FeetechMotor("joint_2", "left_joint2", lower=0.0, upper=2.0),
                ),
                trigger=FeetechTrigger("joint_7", travel_radians=1.5),
            ),
            FeetechBus("right", (FeetechMotor("joint_1", "right_joint1", lower=-1.0, upper=1.0),)),
        )
    )

    def serial_ports(self) -> dict[str, str]:
        return {}


def test_a_reading_becomes_clamped_follower_targets_and_a_jaw_opening(mocker: Any) -> None:
    connection = _Leaders(mock_positions={})
    joints = mocker.patch.object(connection.joint_state, "publish")
    left = mocker.patch.object(connection.left_gripper_command, "publish")
    right = mocker.patch.object(connection.right_gripper_command, "publish")
    try:
        # The right leader is not connected; the left trigger is half squeezed.
        connection.publish_reading({"left": {"joint_1": 1.4, "joint_2": -0.3, "joint_7": -0.75}})
    finally:
        connection.stop()

    targets = joints.call_args.args[0]
    assert targets.name == ["arm/left_joint1", "arm/left_joint2"]
    assert targets.position == pytest.approx([1.0, 0.0])
    assert targets.frame_id == GUARDED_JOINT_FRAME_ID
    assert left.call_args.args[0].data == pytest.approx(0.5)
    right.assert_not_called()


def test_the_filter_moves_each_target_a_fraction_toward_the_reading(mocker: Any) -> None:
    connection = _Leaders(mock_positions={}, filter_cutoff_hz=6.0)
    joints = mocker.patch.object(connection.joint_state, "publish")
    try:
        connection.publish_reading({"right": {"joint_1": 0.0}})
        connection.publish_reading({"right": {"joint_1": 0.5}})
    finally:
        connection.stop()

    assert 0.0 < joints.call_args.args[0].position[0] < 0.5


def test_a_joint_whose_range_crosses_half_a_turn_follows_the_leader_across_it() -> None:
    # The OpenArm left shoulder reaches -3.45 rad, past -pi, where the encoder wraps.
    shoulder = FeetechMotor("joint_1", "left_joint1", lower=-3.45, upper=1.35)
    just_inside = shoulder.target(-3.10)
    # Just past -pi the encoder reports +3.10; the target keeps going the same way.
    just_past = shoulder.target(3.10)
    assert just_inside == pytest.approx(-3.10)
    assert just_past == pytest.approx(3.10 - 2 * math.pi)
