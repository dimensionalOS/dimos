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

"""Load CLI settings before imports that read the environment."""

from collections.abc import MutableMapping
import json
import os

from dotenv import load_dotenv

from dimos import DIMOS_PROJECT_ROOT, IS_CHECKOUT
from dimos.core.domain_id import domain_env_alias, workspace_dotenv_paths

# A daemon can re-exec the CLI. Carry the names across exec without copying values.
DOTENV_KEYS_ENV = "_DIMOS_DOTENV_KEYS"
_loaded_values: dict[str, str] = {}


def dotenv_keys() -> set[str]:
    return set(json.loads(os.environ.get(DOTENV_KEYS_ENV, "[]")))


def set_domain_env(environment: MutableMapping[str, str], domain_id: str | None) -> None:
    """Replace domain aliases with one explicit domain, or clear them for automatic selection."""
    for key in list(environment):
        if domain_env_alias(key) is not None:
            del environment[key]
    if domain_id is not None:
        environment["DIMOS_DOMAIN_ID"] = domain_id


def load_cli_dotenv() -> None:
    inherited = set(os.environ)
    loaded = dotenv_keys()
    if IS_CHECKOUT:
        load_dotenv(DIMOS_PROJECT_ROOT / ".env")
    # Load current directory's .env before enclosing checkout/worktree root .env
    # (load_dotenv keeps the first value set, so more specific directories win).
    for dotenv_path in reversed(workspace_dotenv_paths()):
        load_dotenv(dotenv_path)
    added: dict[str, str] = {}
    for name in os.environ.keys() - inherited:
        if name == DOTENV_KEYS_ENV or name.upper().startswith("HOST__"):
            # HostConfig reads HOST_ENV_FILE; working-directory .env must not override it.
            del os.environ[name]
        else:
            added[name] = os.environ[name]
    if DOTENV_KEYS_ENV not in inherited:
        _loaded_values.clear()
    _loaded_values.update(added)
    loaded.update(added)
    if loaded:
        os.environ[DOTENV_KEYS_ENV] = json.dumps(sorted(loaded))


def clear_cli_dotenv() -> None:
    """Drop values loaded from .env by this invocation so a restarted CLI reloads them."""
    if not _loaded_values:
        return
    for name, value in _loaded_values.items():
        if os.environ.get(name) == value:
            del os.environ[name]
    remaining = dotenv_keys() - _loaded_values.keys()
    if remaining:
        os.environ[DOTENV_KEYS_ENV] = json.dumps(sorted(remaining))
    else:
        os.environ.pop(DOTENV_KEYS_ENV, None)
    _loaded_values.clear()
