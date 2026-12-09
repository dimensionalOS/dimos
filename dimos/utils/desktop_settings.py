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
    """`<home>/config.yaml`; empty when it's missing, unreadable or not a mapping."""
    try:
        loaded = yaml.safe_load((at / "config.yaml").read_text()) or {}
    except (OSError, yaml.YAMLError):
        return {}
    return loaded if isinstance(loaded, dict) else {}


def setting(
    app: dict[str, Any], on_disk: dict[str, Any], field: str | None, section: str, key: str
) -> Any:
    """`DIMOS_APP`'s field, else config.yaml's `section.key`; None when neither has it (empty counts as unset)."""
    if field and app.get(field) not in (None, ""):
        return app[field]
    found = on_disk.get(section)
    value = found.get(key) if isinstance(found, dict) else None
    return None if value == "" else value
