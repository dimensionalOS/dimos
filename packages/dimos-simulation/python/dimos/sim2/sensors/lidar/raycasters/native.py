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

"""The sim2_ray_scene extension (Rust and Embree, the crate in packages/dimos-simulation/crates), built only in a checkout: with nix on macOS, and on x86_64 Linux with cargo against Intel's Embree release, since a nix glibc newer than the system's cannot load into the venv's Python. Wheels ship no extension, so an install's auto lidar backend falls back to MuJoCo."""

from collections.abc import Callable
import fcntl
import hashlib
import importlib
import importlib.machinery
import importlib.util
from pathlib import Path
import platform
import subprocess
import sys
import tarfile
import tempfile
import threading
from types import ModuleType
import urllib.request

from dimos.constants import DIMOS_PROJECT_ROOT, IS_CHECKOUT
from dimos.core.global_config import global_config
from dimos.core.native_module import skip_build
from dimos.utils.data import get_generated_data_dir, get_project_root

CRATE = DIMOS_PROJECT_ROOT / "packages/dimos-simulation/crates/dimos-sim2-ray-scene"
NAME = "sim2_ray_scene"
_loading = threading.Lock()
_loaded: list[ModuleType] = []


def ray_scene_native() -> ModuleType:
    """The Embree ray scene extension, as a checkout builds it."""
    with _loading:
        if not _loaded:
            _loaded.append(load_extension(NAME, lambda: nix_build(CRATE, NAME), _cargo_build))
        return _loaded[0]


def load_extension(
    name: str, nix_built: Callable[[], Path], cargo_built: Callable[[], Path]
) -> ModuleType:
    """Extension ``name`` if one was put beside this module, else built in a checkout: by cargo on Linux (where a nix glibc newer than the system's cannot load into the venv's Python), by nix elsewhere."""
    try:
        return importlib.import_module(f"{__package__}.{name}")
    except ModuleNotFoundError as exc:
        if exc.name != f"{__package__}.{name}":
            raise
        if not IS_CHECKOUT:
            raise ImportError(
                f"{name} is not installed. Build the extension from a DimOS checkout."
            ) from exc
    library = cargo_built() if sys.platform == "linux" else nix_built()
    loader = importlib.machinery.ExtensionFileLoader(name, str(library))
    spec = importlib.util.spec_from_file_location(name, library, loader=loader)
    assert spec is not None
    module = importlib.util.module_from_spec(spec)
    loader.exec_module(module)
    return module


# Intel's Linux build of Embree (x86_64 only), linked against an old glibc so any distro's Python loads it.
EMBREE_LINUX = (
    "https://github.com/RenderKit/embree/releases/download/v4.4.0/embree-4.4.0.x86_64.linux.tar.gz",
    "cb3d4402537fc9165c76c3316b8953dcfea523cd1eaf588e2de7639864ee3c57",
)


def nix_build(crate: Path, name: str) -> Path:
    """Crate ``crate``'s library ``name``, checked against the current checkout by nix."""
    # nix names the link to a derivation's lib output result-lib.
    out = crate / "result-lib"
    library = next((out / "lib").glob(f"lib{name}.*"), None)
    if library is not None and skip_build(library, build_native=global_config.build_native):
        return library
    native = get_project_root() / "native" / "rust"
    build = ["nix", "build", "-L", "-f", str(native), f"{crate.name}.lib"]
    subprocess.run([*build, "--out-link", str(crate / "result")], check=True)
    return next((out / "lib").glob(f"lib{name}.*"))


def _cargo_build() -> Path:
    target = get_generated_data_dir("sim2/ray_scene_target")
    library = target / "release" / f"lib{NAME}.so"
    if skip_build(library, build_native=global_config.build_native):
        return library
    embree = _embree_linux()
    cargo = ["cargo", "rustc", "--lib", "--release", "-p", CRATE.name, "--features", "python"]
    link = ["-L", str(embree), "-C", f"link-arg=-Wl,-rpath,{embree}"]
    build = [*cargo, "--target-dir", str(target), "--", *link]
    subprocess.run(build, check=True, cwd=get_project_root())
    return library


def _embree_linux() -> Path:
    """Embree's lib folder, downloaded and checked against its hash the first time."""
    if platform.machine() != "x86_64":
        raise ImportError(f"Intel's Embree release has no {platform.machine()} Linux build")
    url, sha256 = EMBREE_LINUX
    root = get_generated_data_dir(f"sim2/embree_{sha256[:12]}")
    library = root / "lib"
    if library.is_dir():
        return library
    root.parent.mkdir(parents=True, exist_ok=True)
    # The coordinator builds multiple lidar modules in separate workers.
    with root.with_suffix(".lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if library.is_dir():
            return library
        with tempfile.TemporaryDirectory(dir=root.parent) as temp:
            archive = Path(temp) / "embree.tar.gz"
            urllib.request.urlretrieve(url, archive)
            if hashlib.sha256(archive.read_bytes()).hexdigest() != sha256:
                raise RuntimeError(f"{url} does not match its sha256")
            staged = Path(temp) / "unpacked"
            with tarfile.open(archive) as tar:
                tar.extractall(staged, filter="data")
            staged.rename(root)
    return library
