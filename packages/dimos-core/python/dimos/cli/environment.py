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
    # load_dotenv keeps the first value set. The checkout precedes the working
    # directory, which in turn precedes its enclosing workspace.
    paths = list(reversed(workspace_dotenv_paths()))
    if IS_CHECKOUT:
        paths.insert(0, DIMOS_PROJECT_ROOT / ".env")
    origins = dict.fromkeys(inherited, 0)
    for priority, dotenv_path in enumerate(dict.fromkeys(paths), start=1):
        load_dotenv(dotenv_path)
        for key in os.environ.keys() - origins.keys():
            origins[key] = priority

    # GlobalConfig imports the XDG paths, so load all files before importing it.
    from dimos.core.global_config import global_environment_names, normalize_global_environment_name

    names = global_environment_names()
    # Keep competing spellings from the same source for the model to rank.
    first_source: dict[str, int] = {}
    for key, priority in origins.items():
        field = names.get(normalize_global_environment_name(key))
        if field is not None and first_source.setdefault(field, priority) < priority:
            del os.environ[key]

    loaded.update(os.environ.keys() - inherited)
    if loaded:
        os.environ[DOTENV_KEYS_ENV] = json.dumps(sorted(loaded))
