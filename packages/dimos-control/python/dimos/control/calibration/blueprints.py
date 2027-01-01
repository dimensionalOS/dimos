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

"""The ``<robot>-calibrate`` blueprints: an MIT arm connection that takes ``set_config``, and the calibration module.

The module's ``position_command`` and the connection's ``joint_state`` connect by name.
``dimos run <robot>-calibrate`` runs one and ``dimos shell`` drives the module's RPCs.
"""

from __future__ import annotations

from collections.abc import Mapping
from typing import Any

from dimos.control.calibration.module import CalibrationModule
from dimos.control.connection.connection_module import ConnectionConfig, ConnectionModule
from dimos.control.contract.keys import Interface
from dimos.control.mit.robot import MitRobot
from dimos.core.coordination.blueprints import MetaBlueprint, autoconnect
from dimos.core.global_config import global_config


def calibration_blueprint(
    connection: type[ConnectionModule],
    connection_config: Mapping[str, Any] | None = None,
    **defaults: Any,
) -> MetaBlueprint:
    """``connection`` with ``config_writes`` and a calibration module for an arm of its robot.

    Args:
        connection: The robot's connection: one that drives its arms in MIT mode
            and serves ``set_config``, with the robot as its ``robot``.
        connection_config: More of the connection's settings, e.g. its mode.
        defaults: The calibration module's settings.

    Calibration drives the real arm, so this refuses ``--simulation``.
    """
    if global_config.simulation:
        raise ValueError(
            "calibration drives the real arm: run the calibration blueprint without --simulation"
        )
    robot: MitRobot | None = getattr(connection, "robot", None)
    if robot is None:
        raise TypeError(f"{connection.__name__} names no robot to calibrate")
    declaration = ConnectionConfig(
        source="arm",
        model=robot.model,
        joint_commands={name: (Interface.POSITION,) for name in robot.joint_names},
    )
    return autoconnect(
        connection.blueprint(
            **declaration.model_dump(),
            config_writes=True,
            **(connection_config or {}),
        ),
        CalibrationModule.blueprint(robot=robot, **defaults),
    )
