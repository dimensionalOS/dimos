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

"""The gateway's settings, read once: `DIMOS_APP` (what Desktop starts it with), else `<home>/config.yaml`."""

from __future__ import annotations

from dataclasses import dataclass
import functools
from pathlib import Path
from typing import Any

from dimos.utils import desktop_settings


@dataclass(frozen=True)
class SharedConfig:
    home: Path
    socket: str | None
    recordings_dir: str | None
    zenoh_namespace: str | None
    zenoh_connect: str | None
    zenoh_gossip: bool | None
    topics_enabled: bool | None


@functools.cache
def shared_config() -> SharedConfig:
    """Read on first use and kept: Desktop restarts the gateway when any of these change."""
    app = desktop_settings.app_env()
    home = desktop_settings.home(app)
    on_disk = desktop_settings.config_yaml(home)

    def pick(field: str | None, section: str, key: str) -> Any:
        return desktop_settings.setting(app, on_disk, field, section, key)

    return SharedConfig(
        home=home,
        socket=pick("socket", "dimos-gateway", "socket"),
        recordings_dir=pick("recordingsDir", "recordings", "dir"),
        zenoh_namespace=pick("zenohNamespace", "zenoh", "namespace"),
        zenoh_connect=pick("zenohConnect", "zenoh", "connect"),
        zenoh_gossip=pick(None, "zenoh", "gossip"),
        topics_enabled=pick(None, "topics", "enabled"),
    )
