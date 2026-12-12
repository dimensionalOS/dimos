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

"""Desktop's settings: `DIMOS_APP` (the JSON it starts each component with), else `<home>/config.yaml`."""

from __future__ import annotations

import json
import logging
import os
from pathlib import Path
from typing import Any

import yaml

from dimos import DIMOS_PROJECT_ROOT


def app_env() -> dict[str, Any]:
    """`DIMOS_APP` as JSON; an unusable one is logged and ignored, since every field has a fallback."""
    text = os.environ.get("DIMOS_APP")
    if not text:
        return {}
    try:
        loaded = json.loads(text)
    except ValueError as error:
        logging.getLogger(__name__).warning("DIMOS_APP is not JSON, so it is ignored: %s", error)
        return {}
    return loaded if isinstance(loaded, dict) else {}


def home(app: dict[str, Any]) -> Path:
    """Desktop's home: `DIMOS_APP`'s, else ~/.dimos."""
    return Path(app["home"]) if app.get("home") else Path.home() / ".dimos"


def config_yaml(at: Path) -> dict[str, Any]:
    """`<home>/config.yaml`; empty when it's missing, and also (with a warning) when it's unreadable or not a mapping."""
    path = at / "config.yaml"
    if not path.exists():
        return {}
    try:
        loaded = yaml.safe_load(path.read_text()) or {}
    except (OSError, yaml.YAMLError) as error:
        logging.getLogger(__name__).warning("%s can't be read, so it is ignored: %s", path, error)
        return {}
    if not isinstance(loaded, dict):
        logging.getLogger(__name__).warning("%s is not a mapping, so it is ignored", path)
        return {}
    return loaded


def setting(
    app: dict[str, Any], on_disk: dict[str, Any], field: str | None, section: str, key: str
) -> Any:
    """`DIMOS_APP`'s field, else config.yaml's `section.key`; None when neither has it (empty counts as unset)."""
    if field and app.get(field) not in (None, ""):
        return app[field]
    found = on_disk.get(section)
    value = found.get(key) if isinstance(found, dict) else None
    return None if value == "" else value


def recordings_dir(default: Path) -> Path:
    """DIMOS_APP's recordingsDir, else DIMOS_RECORDINGS_DIR, else config.yaml's recordings.dir, else `default`."""
    app = app_env()
    if app.get("recordingsDir"):
        return _under_checkout(app["recordingsDir"])
    if os.environ.get("DIMOS_RECORDINGS_DIR"):
        return Path(os.environ["DIMOS_RECORDINGS_DIR"]).expanduser()
    recordings = config_yaml(home(app)).get("recordings")
    if isinstance(recordings, dict) and recordings.get("dir"):
        return _under_checkout(recordings["dir"])
    return default


def _under_checkout(folder: Any) -> Path:
    # Desktop's folder; a relative one is under the checkout, as the gateway reads it
    return DIMOS_PROJECT_ROOT / Path(str(folder)).expanduser()
