# Copyright 2025-2026 Dimensional Inc.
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

import os
from pathlib import Path
import sys

from dimos import DIMOS_PROJECT_ROOT as DIMOS_PROJECT_ROOT, IS_CHECKOUT as IS_CHECKOUT
from dimos.utils import desktop_settings

try:
    # Not a dependency, just the best way to get config path if available.
    from gi.repository import GLib  # type: ignore[import-untyped,import-not-found]
except ImportError:
    CONFIG_DIR = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "dimos"
    STATE_DIR = Path(os.environ.get("XDG_STATE_HOME", Path.home() / ".local" / "state")) / "dimos"
    CACHE_DIR = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache")) / "dimos"
else:
    CONFIG_DIR = Path(GLib.get_user_config_dir()) / "dimos"
    STATE_DIR = Path(GLib.get_user_state_dir()) / "dimos"
    CACHE_DIR = Path(GLib.get_user_cache_dir()) / "dimos"

# Per-boot files of running daemons; a plain `ssh host cmd` has no XDG_RUNTIME_DIR.
_USER_RUN = Path(f"/run/user/{os.getuid()}") if hasattr(os, "getuid") else None
if os.environ.get("XDG_RUNTIME_DIR"):
    RUNTIME_DIR = Path(os.environ["XDG_RUNTIME_DIR"]) / "dimos"
elif sys.platform == "darwin":
    # _CS_DARWIN_USER_TEMP_DIR from <unistd.h>. os.confstr_names doesn't list it.
    RUNTIME_DIR = Path(os.confstr(65537)) / "dimos"
elif _USER_RUN is not None and _USER_RUN.is_dir():
    RUNTIME_DIR = _USER_RUN / "dimos"
else:
    RUNTIME_DIR = STATE_DIR

# Python modules saved at runtime, e.g. by an agent. The coordinator and its workers
# import from here, so a running system can load a module saved after it started.
RUNTIME_MODULES_DIR = STATE_DIR / "modules"

# The on-robot agent's runtime state: agent module metadata and exports.
HARNESS_STATE_DIR = STATE_DIR / "harness"

# Where DimOS writes its working files, and where a relative output path goes. A
# checkout uses its own folder. An installed package cannot write next to its code.
WRITE_ROOT = DIMOS_PROJECT_ROOT if IS_CHECKOUT else STATE_DIR

LOG_DIR = WRITE_ROOT / "logs"


def _recordings_dir() -> Path:
    """DIMOS_APP's recordingsDir, else DIMOS_RECORDINGS_DIR, else config.yaml's recordings.dir, else the write root's."""
    app = desktop_settings.app_env()
    given = desktop_settings.setting(app, {}, "recordingsDir", "recordings", "dir")
    if not given and os.environ.get("DIMOS_RECORDINGS_DIR"):
        return Path(os.environ["DIMOS_RECORDINGS_DIR"]).expanduser()
    if not given:
        on_disk = desktop_settings.config_yaml(desktop_settings.home(app))
        given = desktop_settings.setting({}, on_disk, None, "recordings", "dir")
    # Desktop's folder; a relative one is under the checkout, as the gateway reads it
    return (
        DIMOS_PROJECT_ROOT / Path(str(given)).expanduser() if given else WRITE_ROOT / "recordings"
    )


RECORDINGS_DIR = _recordings_dir()
DOWNLOADS_DIR = WRITE_ROOT / "downloads"

CREDENTIALS_PATH = CONFIG_DIR / "credentials"

# From https://github.com/lcm-proj/lcm.git
LCM_MAX_CHANNEL_NAME_LENGTH = 63

# Default timeout (seconds) for thread.join() during shutdown.
DEFAULT_THREAD_JOIN_TIMEOUT = 2.0

# Allow slow module cleanup, including recorder finalization, before terminating a worker.
WORKER_SHUTDOWN_TIMEOUT = 10.0
# Cover both worker waits plus escalation and coordinator cleanup before killing the run.
RUN_SHUTDOWN_TIMEOUT = 2 * WORKER_SHUTDOWN_TIMEOUT + 10.0

# When a test gives up waiting and fails. Well under pytest's 600 s timeout, which kills the whole worker.
HUNG_TEST_TIMEOUT = 30.0

DEFAULT_BUILD_NATIVE = False

# streaming compression libraries sharing the open(path, mode) API: id -> (module, suffix)
CODEC_LIBS = {
    "lz4": ("lz4.frame", ".lz4"),
    "gzip": ("gzip", ".gz"),
    "bz2": ("bz2", ".bz2"),
    "xz": ("lzma", ".xz"),
}
