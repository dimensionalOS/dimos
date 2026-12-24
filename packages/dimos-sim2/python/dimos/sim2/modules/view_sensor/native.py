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

"""The sim2_ray_scene extension (the crate in ./rust): an install ships it beside this file, a checkout builds it with nix as a native module's binary is built."""

import importlib
import importlib.machinery
import importlib.util
import subprocess
import threading
from types import ModuleType

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.utils.data import get_project_root

CRATE = DIMOS_PROJECT_ROOT / "packages/dimos-sim2/crates/dimos-sim2-ray-scene"
NAME = "sim2_ray_scene"
_loading = threading.Lock()
_loaded: list[ModuleType] = []


def ray_scene_native(rebuild: bool = False) -> ModuleType:
    """The extension, built first in a checkout when it has no build yet or `rebuild` (a run's build_native) asks."""
    with _loading:
        if not _loaded:
            _loaded.append(_installed() or _checkout_build(rebuild))
        return _loaded[0]


def _installed() -> ModuleType | None:
    try:
        return importlib.import_module(f"{__package__}.{NAME}")
    except ModuleNotFoundError:
        return None


def _checkout_build(rebuild: bool) -> ModuleType:
    # nix names the link to a derivation's lib output result-lib.
    out = CRATE / "result-lib"
    if rebuild or not out.exists():
        native = get_project_root() / "native" / "rust"
        build = ["nix", "build", "-L", "-f", str(native), "dimos-sim2-ray-scene.lib"]
        subprocess.run([*build, "--out-link", str(CRATE / "result")], check=True)
    library = next((out / "lib").glob(f"lib{NAME}.*"))
    loader = importlib.machinery.ExtensionFileLoader(NAME, str(library))
    spec = importlib.util.spec_from_file_location(NAME, library, loader=loader)
    assert spec is not None
    module = importlib.util.module_from_spec(spec)
    loader.exec_module(module)
    return module
