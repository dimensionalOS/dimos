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

import json
import os

from dotenv import load_dotenv

from dimos import DIMOS_PROJECT_ROOT, IS_CHECKOUT

# A daemon can re-exec the CLI. Carry the names across exec without copying values.
DOTENV_KEYS_ENV = "_DIMOS_DOTENV_KEYS"


def dotenv_keys() -> set[str]:
    return set(json.loads(os.environ.get(DOTENV_KEYS_ENV, "[]")))


def load_cli_dotenv() -> None:
    inherited = set(os.environ)
    loaded = dotenv_keys()
    if IS_CHECKOUT:
        load_dotenv(DIMOS_PROJECT_ROOT / ".env")
    after_checkout = set(os.environ)
    # A relative path: Path.cwd() raises when the working directory has been deleted.
    load_dotenv(".env")

    # GlobalConfig imports the XDG paths, so both files must be loaded first.
    from dimos.core.global_config import global_environment_names

    names = global_environment_names()
    # Keep all spellings within a source, but never shadow a higher-priority alias.
    for higher, current in ((inherited, after_checkout), (after_checkout, set(os.environ))):
        fields = {names[key.lower()] for key in higher if key.lower() in names}
        for key in current - higher:
            if names.get(key.lower()) in fields:
                del os.environ[key]

    loaded.update(os.environ.keys() - inherited)
    if loaded:
        os.environ[DOTENV_KEYS_ENV] = json.dumps(sorted(loaded))
