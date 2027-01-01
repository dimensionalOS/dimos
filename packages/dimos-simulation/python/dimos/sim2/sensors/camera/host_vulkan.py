# Copyright 2026-2027 Dimensional Inc.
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

"""The host's NVIDIA Vulkan driver for a nix-built binary (whose glibc ignores ld.so.cache): only the driver's libraries, found through ldconfig -p, linked into one directory."""

from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

from dimos.constants import CACHE_DIR
from dimos.sim2.constants import DRIVER_SET_HASH_DIGITS

# Where the Vulkan loader looks for ICD manifests, and glvnd for EGL vendor manifests: their specs' system locations, in their order.
_ICD_DIRS = (
    Path("/etc/vulkan/icd.d"),
    Path("/usr/local/share/vulkan/icd.d"),
    Path("/usr/share/vulkan/icd.d"),
)
_EGL_VENDOR_DIRS = (Path("/etc/glvnd/egl_vendor.d"), Path("/usr/share/glvnd/egl_vendor.d"))
# NVIDIA's Vulkan ICD library, and the EGL library its ICD creates an instance through.
_NVIDIA_ICD_LIBRARY = "libGLX_nvidia"
_NVIDIA_EGL_LIBRARY = "libEGL_nvidia"
# Where NixOS puts its GPU driver, which its nix-built binaries already find.
_NIXOS_DRIVER = Path("/run/opengl-driver")
# Beside the ICD library and the driver's own libnvidia-* parts: the Vulkan loader and the EGL NVIDIA's ICD goes through.
_DRIVER_LIBS = ("libvulkan.so.1", "libEGL.so.1", "libGLdispatch.so.0", "libEGL_nvidia.so.0")
# The C runtime every process already has (the binary's own); a second copy from the host would shadow it.
_RUNTIME = re.compile(r"^(ld-linux.*|libc|libm|libdl|libpthread|librt|libgcc_s|libstdc\+\+)\.so")
# One ``ldconfig -p`` entry: ``libvulkan.so.1 (libc6,x86-64) => /usr/lib/x86_64-linux-gnu/libvulkan.so.1``.
_CACHED = re.compile(r"^\s*(?P<soname>\S+) \((?P<abi>[^)]*)\) => (?P<path>/\S+)$")
_LINKED = re.compile(r"^\s*(\S+) => (/\S+)")


def _host_libraries() -> dict[str, Path]:
    """Each soname in the host's linker cache -> its file, for this machine's architecture."""
    listed = subprocess.run(["ldconfig", "-p"], capture_output=True, text=True, check=False)
    arch = "x86-64" if os.uname().machine == "x86_64" else "AArch64"
    found: dict[str, Path] = {}
    for match in map(_CACHED.match, listed.stdout.splitlines()):
        if match and arch in match["abi"]:
            found.setdefault(match["soname"], Path(match["path"]))
    return found


def _manifest_for(dirs: tuple[Path, ...], library: str) -> Path | None:
    """The first JSON manifest in ``dirs`` whose ICD is ``library`` (any version, by name or path)."""
    for directory in dirs:
        for manifest in sorted(directory.glob("*.json")):
            try:
                named = json.loads(manifest.read_text())["ICD"]["library_path"]
            except (OSError, ValueError, KeyError, TypeError):
                continue
            if Path(named).name.startswith(f"{library}."):
                return manifest
    return None


def _driver_files(host: dict[str, Path], icd: Path) -> list[Path]:
    icd_library = Path(json.loads(icd.read_text())["ICD"]["library_path"])
    roots = [icd_library if icd_library.is_absolute() else host.get(icd_library.name)]
    roots += [host.get(name) for name in _DRIVER_LIBS]
    driver = roots[0]
    if driver is None:
        return []
    # The driver's own parts, which it loads by name as it needs them: those of its version, minus PKCS#11 (it brings OpenSSL).
    version = driver.resolve().name.rpartition(".so.")[2]
    roots += [
        path
        for name, path in sorted(host.items())
        if name.startswith("libnvidia-")
        and path.resolve().name.endswith(f".so.{version}")
        and "pkcs11" not in name
    ]
    files = {root.name: root for root in roots if root is not None and root.exists()}
    for root in list(files.values()):
        linked = subprocess.run(
            ["ldd", str(root)], capture_output=True, text=True, check=False
        ).stdout
        for name, path in (m.groups() for m in map(_LINKED.match, linked.splitlines()) if m):
            if not _RUNTIME.match(name):
                files.setdefault(name, Path(path))
    return sorted(files.values(), key=lambda path: path.name)


def _link_dir(files: list[Path]) -> Path:
    """A directory of links to ``files`` under their sonames, made once per set (atomically, for cameras starting together)."""
    digest = hashlib.sha256("\n".join(f"{f.name}={f}" for f in files).encode()).hexdigest()[
        :DRIVER_SET_HASH_DIGITS
    ]
    target = CACHE_DIR / "host_vulkan" / digest
    if target.exists():
        return target
    target.parent.mkdir(parents=True, exist_ok=True)
    staging = Path(tempfile.mkdtemp(dir=target.parent))
    for f in files:
        (staging / f.name).symlink_to(f)
    try:
        staging.rename(target)
    except OSError:
        # Another camera made the same directory first.
        shutil.rmtree(staging)
    return target


def host_vulkan_env() -> dict[str, str]:
    """The environment a nix-built binary needs to draw on the host's NVIDIA GPU; empty on a Mac, NixOS, or a host without NVIDIA's Vulkan driver."""
    if sys.platform != "linux" or _NIXOS_DRIVER.exists():
        return {}
    icd = _manifest_for(_ICD_DIRS, _NVIDIA_ICD_LIBRARY)
    host = _host_libraries()
    if icd is None or "libvulkan.so.1" not in host:
        return {}
    files = _driver_files(host, icd)
    if not files:
        return {}
    env = {
        "LD_LIBRARY_PATH": ":".join(
            filter(None, (str(_link_dir(files)), os.environ.get("LD_LIBRARY_PATH")))
        ),
        "VK_ICD_FILENAMES": str(icd),
        # The host's implicit layers (Mesa's device select) need libraries the directory leaves out.
        "VK_LOADER_LAYERS_DISABLE": "~implicit~",
    }
    egl_vendor = _manifest_for(_EGL_VENDOR_DIRS, _NVIDIA_EGL_LIBRARY)
    if egl_vendor is not None:
        env["__EGL_VENDOR_LIBRARY_FILENAMES"] = str(egl_vendor)
    return env
