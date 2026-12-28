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

"""The sim2_ray_scene extension (Rust and Embree, the crate in packages/dimos-m20sim/crates): an install ships it beside this file, a checkout builds it: with nix on macOS, and on Linux with cargo against Intel's Embree release, since a nix glibc newer than the system's cannot load into the venv's Python."""

import hashlib
import importlib
import importlib.machinery
import importlib.util
import os
from pathlib import Path
import subprocess
import sys
import tarfile
import threading
from types import ModuleType
import urllib.request

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.utils.data import get_generated_data_dir, get_project_root

CRATE = DIMOS_PROJECT_ROOT / "packages/dimos-m20sim/crates/dimos-sim2-ray-scene"
NAME = "sim2_ray_scene"
_loading = threading.Lock()
_loaded: list[ModuleType] = []


def ray_scene_native(rebuild: bool = False) -> ModuleType:
    """The extension, built first in a checkout when it has no build yet or rebuild asks."""
    with _loading:
        if not _loaded:
            _loaded.append(_installed() or _checkout_build(rebuild))
        return _loaded[0]


def _installed() -> ModuleType | None:
    try:
        return importlib.import_module(f"{__package__}.{NAME}")
    except ModuleNotFoundError:
        return None


# Intel's Linux build of Embree, linked against an old glibc so any distro's Python loads it.
EMBREE_LINUX = (
    "https://github.com/RenderKit/embree/releases/download/v4.4.0/embree-4.4.0.x86_64.linux.tar.gz",
    "cb3d4402537fc9165c76c3316b8953dcfea523cd1eaf588e2de7639864ee3c57",
)


def _checkout_build(rebuild: bool) -> ModuleType:
    library = _cargo_build(rebuild) if sys.platform == "linux" else _nix_build(rebuild)
    loader = importlib.machinery.ExtensionFileLoader(NAME, str(library))
    spec = importlib.util.spec_from_file_location(NAME, library, loader=loader)
    assert spec is not None
    module = importlib.util.module_from_spec(spec)
    loader.exec_module(module)
    return module


def _nix_build(rebuild: bool) -> Path:
    # nix names the link to a derivation's lib output result-lib.
    out = CRATE / "result-lib"
    if rebuild or not out.exists():
        native = get_project_root() / "native" / "rust"
        build = ["nix", "build", "-L", "-f", str(native), "dimos-sim2-ray-scene.lib"]
        subprocess.run([*build, "--out-link", str(CRATE / "result")], check=True)
    return next((out / "lib").glob(f"lib{NAME}.*"))


def _cargo_build(rebuild: bool) -> Path:
    embree = _embree_linux()
    target = get_generated_data_dir("m20_sim2/ray_scene_target")
    library = target / "release" / f"lib{NAME}.so"
    if rebuild or not library.exists():
        flags = f"-L {embree} -C link-arg=-Wl,-rpath,{embree}"
        build = ["cargo", "build", "--release", "-p", CRATE.name, "--features", "python"]
        env = {**os.environ, "RUSTFLAGS": flags, "CARGO_TARGET_DIR": str(target)}
        subprocess.run(build, check=True, cwd=get_project_root(), env=env)
    return library


def _embree_linux() -> Path:
    """Embree's lib folder, downloaded and checked against its hash the first time."""
    url, sha256 = EMBREE_LINUX
    root = get_generated_data_dir(f"m20_sim2/embree_{sha256[:12]}")
    if not (root / "lib").exists():
        archive = root.with_suffix(".tar.gz")
        urllib.request.urlretrieve(url, archive)
        if hashlib.sha256(archive.read_bytes()).hexdigest() != sha256:
            raise RuntimeError(f"{url} does not match its sha256")
        with tarfile.open(archive) as tar:
            tar.extractall(root, filter="data")
        archive.unlink()
    return root / "lib"
