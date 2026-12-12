# Copyright 2025-2026 Dimensional Inc.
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

from contextlib import AbstractContextManager, nullcontext
import os
from pathlib import Path
import socket
import sys
from typing import Literal

from pydantic import Field

from dimos.core.global_config import global_config
from dimos.protocol.service.spec import BaseConfig


def inherited_wayland_socket() -> AbstractContextManager[socket.socket | None]:
    """Return a scoped duplicate of the connected Wayland stream, if supplied."""
    value = os.getenv("WAYLAND_SOCKET")
    if sys.platform == "linux" and value is not None:
        try:
            inherited = socket.socket(fileno=int(value))
            try:
                if inherited.family == socket.AF_UNIX and inherited.type == socket.SOCK_STREAM:
                    inherited.getpeername()
                    # The simulator redirects stdout/stderr, even if one is the inherited socket.
                    return inherited.dup()
            finally:
                inherited.detach()
        except (OSError, ValueError, OverflowError):
            pass
    return nullcontext()


def _wayland_display_is_listening() -> bool:
    """Whether WAYLAND_DISPLAY names a compositor socket that accepts connections."""
    name = os.getenv("WAYLAND_DISPLAY")
    if not name:
        return False
    # An absolute WAYLAND_DISPLAY is used as given; a name is looked up in XDG_RUNTIME_DIR.
    path = os.path.join(os.getenv("XDG_RUNTIME_DIR", ""), name)
    if not os.path.isabs(path):
        return False
    try:
        with socket.socket(socket.AF_UNIX) as probe:
            probe.setblocking(False)
            probe.connect(path)
    except OSError:
        return False
    return True


def is_displayless_linux() -> bool:
    if sys.platform != "linux" or os.getenv("DISPLAY") or _wayland_display_is_listening():
        return False
    with inherited_wayland_socket() as display:
        return display is None


def _headless_by_default() -> bool:
    return global_config.viewer == "none" or is_displayless_linux()


class MujocoConfig(BaseConfig):
    """Settings for the Unitree MuJoCo subprocess."""

    headless: bool = Field(
        default_factory=_headless_by_default,
        description="Disable the MuJoCo window. Defaults on for viewer none or displayless Linux.",
    )
    camera_position: tuple[float, float, float, float, float, float] = (
        -0.906,
        0.008,
        1.101,
        4.931,
        89.749,
        -46.378,
    )
    room: str = "office_555"
    room_from_occupancy: Path | None = None
    start_pos: tuple[float, float] = (-1.0, 1.0)
    steps_per_frame: int = 7
    # Auto disables shadows when rendering cannot keep up with realtime.
    shadows: Literal["auto", "on", "off"] = "auto"
