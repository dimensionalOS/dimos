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

"""The Piper in MIT mode, gravity compensated, as a Damiao-style connection.

``PiperMitConnection`` is a ``DamiaoConnection`` whose arm is a
:class:`~dimos.robot.manipulators.piper.mit_arm.PiperMitArm`, so it serves the
calibration's ``get_config`` and ``set_config`` and applies the arm's
calibration file (``~/.local/state/dimos/arms/piper/calibration.json``) at
every start, like the Damiao arms. ``PiperConnection`` is unchanged: it still
drives the arm by the arm's own joint position controller.
"""

from __future__ import annotations

from importlib import import_module
from pathlib import Path
import subprocess
from typing import Any

from pydantic import model_validator
from typing_extensions import Self

from dimos.core.core import rpc
from dimos.robot.manipulators.damiao.arm import DamiaoArm
from dimos.robot.manipulators.damiao.connection import (
    DamiaoConnection,
    DamiaoConnectionConfig,
)
from dimos.robot.manipulators.piper.config import PIPER_MIT
from dimos.robot.manipulators.piper.mit_arm import PiperMitArm


class PiperMitConnectionConfig(DamiaoConnectionConfig):
    """Where the Piper is.

    Attributes:
        can_port: The CAN interface the arm is on, e.g. "can0".
        setup_can: Bring ``can_port`` up at 1 Mbit/s with ``can_setup.sh``
            before any module starts, unless it is up already. The script
            asks for sudo in the terminal.
    """

    can_port: str = "can0"
    setup_can: bool = True

    @model_validator(mode="after")
    def _check_port(self) -> Self:
        if not self.can_port.strip():
            raise ValueError("CAN port must not be empty")
        return self


class PiperMitConnection(DamiaoConnection):
    """One Piper on one CAN port, driven joint by joint in MIT mode.

    Joint targets come in on ``position_command`` in rad; the gripper is not
    driven. Stopping, or a fault, puts the arm in its emergency stop, where
    it sinks slowly to rest. See ``mit_arm`` for how the arm is driven.
    """

    config: PiperMitConnectionConfig
    robot = PIPER_MIT

    @classmethod
    def check_dependencies(cls, **kwargs: Any) -> None:
        try:
            import_module("piper_sdk")
        except ImportError as exc:
            raise ImportError(
                f"Piper vendor SDK unavailable: {exc}. "
                "Install piper-sdk via the control extra: `uv sync --extra control`."
            ) from exc

    @rpc
    def build(self) -> None:
        super().build()
        # In build, so the CAN port is up before any module starts.
        if self.config.setup_can:
            setup = Path(__file__).with_name("can_setup.sh")
            subprocess.run(["bash", str(setup), self.config.can_port], check=True)

    def can_ports(self) -> list[str]:
        return [self.config.can_port]

    def _make_arm(self, ports: list[str]) -> DamiaoArm:
        return PiperMitArm(self.robot, ports, teach=self.config.teach)
