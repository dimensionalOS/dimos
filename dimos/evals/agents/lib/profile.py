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

"""Resolve the files a saved DimOS profile needs in a fresh eval gateway."""

from pathlib import Path
import re
from typing import Any

import yaml

from dimos.constants import CONFIG_DIR, DIMOS_PROJECT_ROOT


def _frontmatter(path: Path) -> dict[str, Any]:
    header = re.match(r"---\n(.*?)\n---(?:\n|$)", path.read_text(), re.DOTALL)
    data = yaml.safe_load(header[1]) if header else None
    if not isinstance(data, dict):
        raise ValueError(f"Expected YAML frontmatter in {path}")
    return data


def profile_inputs(profile: str) -> tuple[str, dict[Path, Path]]:
    """Return the stable CLI selector and sources keyed by their gateway-relative paths."""
    if not profile or profile == ".." or Path(profile).name != profile:
        raise ValueError(f"Expected a profile directory name, got {profile!r}")
    source = CONFIG_DIR / "agent/profiles" / profile
    manifest = source / "SKILL.md"
    if not manifest.is_file():
        raise ValueError(f"No saved profile {profile!r} at {manifest}")
    metadata = _frontmatter(manifest).get("dimos", {})
    if not isinstance(metadata, dict):
        raise ValueError(f"Invalid dimos metadata in {manifest}")
    profile_id = metadata.get("id")
    if not isinstance(profile_id, str) or not profile_id.strip() or profile_id == "general":
        raise ValueError(f"Expected a saved custom profile with dimos.id in {manifest}")

    files = {Path("profiles") / source.name: source}
    required = set(metadata.get("alwaysLoadedSkills", ())) | set(
        metadata.get("availableSkills", ())
    )
    if not required:
        return profile_id, files

    bundled = DIMOS_PROJECT_ROOT / "dimos/agents/harness/skills"
    user = CONFIG_DIR / "agent/skills"
    selected: dict[str, Path] = {}
    for root in (bundled, user):
        for skill in sorted(root.glob("*/SKILL.md")):
            try:
                header = _frontmatter(skill)
            except (OSError, ValueError, yaml.YAMLError):
                continue  # the gateway also skips unreadable skills
            name, description = header.get("name"), header.get("description")
            if not isinstance(name, str) or name not in required:
                continue
            if not isinstance(description, str) or not description.strip():
                continue
            if header.get("disable-model-invocation") is True:
                selected.pop(name, None)
            else:
                selected[name] = skill.parent
    if missing := required - selected.keys():
        raise ValueError(f"Missing skills for profile {profile_id}: {sorted(missing)}")
    for path in selected.values():
        if path.parent == user:
            files[Path("skills") / path.name] = path
    return profile_id, files
