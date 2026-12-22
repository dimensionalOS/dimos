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

import argparse
import os
from pathlib import Path
import re
import subprocess
import threading
from typing import IO

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.protocol.service.zenoh_wire import make_zenoh_config
from dimos.protocol.service.zenohservice import ZenohConfig
from dimos.simulation.dimsim.config import DIMSIM_DIR, DimSimConfig
from dimos.simulation.dimsim.deno_utils import ensure_playwright_chromium
from dimos.utils.deno import ensure_deno
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

_VIDEO_RATE = 50
_LIDAR_RATE = 100
# Printed by the bridge (cli/bridge/server.ts) once the browser has delivered
# the scene snapshot and server-side physics and lidar are running. Odom only
# flows, and scene commands only reach a browser, from this point on.
_READY_LINE = re.compile(r"^\[bridge:[^\]]*\] ready$")


class DimSimProcess:
    def __init__(self, config: DimSimConfig, *, zenoh_key: str) -> None:
        self.config = config
        # The zenoh key the simulator publishes under.
        self.zenoh_key = zenoh_key
        self.process: subprocess.Popen[bytes] | None = None
        self._ready = threading.Event()
        # Set by the ready line, or by the child's stdout closing as it exits.
        self._woken = threading.Event()
        # A stop and a cancelled start's cleanup may stop it at once.
        self._stop_lock = threading.Lock()

    def start(self, cancel: threading.Event | None = None) -> None:
        """Launch the simulator; a headless one is waited for until ready.

        ``cancel`` set ends the start early: before launching, nothing is
        launched; while waiting, the wait ends. The caller stops what was launched.
        """
        scene = self.config.scene
        _check_lfs_stubs(scene)

        deno_path = ensure_deno()
        base_cmd = _deno_cmd(deno_path, DIMSIM_DIR)

        port = self.config.port
        headless = self.config.headless

        if headless:
            ensure_playwright_chromium(deno_path)

        render = os.environ.get("DIMSIM_RENDER", "").strip()
        if not render:
            render = "cpu" if os.environ.get("CI") else "gpu"

        cmd = [
            *base_cmd,
            "dev",
            "--scene",
            scene,
            "--port",
            str(port),
            "--no-depth",
            *(("--headless",) if headless else ()),
            "--render",
            render,
            "--image-rate",
            str(_VIDEO_RATE),
            "--lidar-rate",
            str(_LIDAR_RATE),
            # The simulator joins the stack's zenoh network with the stack's own settings.
            "--zenoh-config",
            str(make_zenoh_config(ZenohConfig().to_wire())),
            "--zenoh-key",
            self.zenoh_key,
        ]

        if not headless:
            logger.info(
                f"Open http://localhost:{port} in your browser; sensors won't publish until that tab is loaded."
            )

        # Installing deno or Chromium above can take minutes.
        if cancel is not None and cancel.is_set():
            return
        self._ready.clear()
        self._woken.clear()
        self.process = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)

        self._start_log_reader()

        # A headed sim only becomes ready once a person opens the tab, so the
        # gate is headless-only.
        if headless:
            try:
                self.wait_until_ready(self.config.ready_timeout, cancel)
            except BaseException:
                self.stop()
                raise

    def wait_until_ready(
        self, timeout: float | None = None, cancel: threading.Event | None = None
    ) -> None:
        """Block until the bridge reports server physics live, or fail fast.

        Anything started after this can reach the sim: teleports land, scene
        commands have a browser to run in, and odom is on the bus. Without the
        gate the blueprint reports ready while DimSim may still be building
        its frontend or launching Chromium. ``cancel`` set ends the wait at once.
        """
        # stop() from another thread clears self.process.
        process = self.process
        assert process is not None
        if not self._woken.wait(timeout):
            raise TimeoutError(
                f"DimSim did not report ready within {timeout} s. A cold start builds "
                "the frontend and launches Chromium inside this window; run "
                "bin/dimsim-prepare first or raise --go2connection.dimsim.ready-timeout."
            )
        # A cancelled start's stop() kills the child, which also wakes the wait.
        if self._ready.is_set() or (cancel is not None and cancel.is_set()):
            return
        raise RuntimeError(
            f"DimSim exited with code {process.wait()} before reporting ready; "
            "see the '[dimsim err]' log lines above."
        )

    def stop(self) -> None:
        with self._stop_lock:
            process = self.process
            if process is None:
                return
            try:
                process.terminate()
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                logger.warning("DimSim process did not stop gracefully, killing")
                process.kill()
                process.wait(timeout=2)
            except Exception as e:
                logger.error(f"Error stopping DimSim process: {e}")
            # Close only once the child is gone: closing a pipe the log reader
            # is blocked on waits for that read to return, i.e. for the child
            # to write or exit.
            if process.stderr:
                process.stderr.close()
            self.process = None

    def _start_log_reader(self) -> None:
        assert self.process is not None

        def _reader(stream: IO[bytes] | None, label: str) -> None:
            if stream is None:
                return
            try:
                for raw in stream:
                    line = raw.decode("utf-8", errors="replace").rstrip()
                    if line:
                        logger.info(f"[dimsim {label}] {line}")
                        if _READY_LINE.match(line):
                            self._ready.set()
                            self._woken.set()
            except ValueError:
                # stop() closes the pipe from another thread.
                pass
            if label == "out":
                self._woken.set()

        for stream, label in [
            (self.process.stdout, "out"),
            (self.process.stderr, "err"),
        ]:
            t = threading.Thread(target=_reader, args=(stream, label), daemon=True)
            t.start()


def prepare(*, with_deps: bool = False) -> None:
    """Check DimSim's headless browser and build the frontend ahead of a run.

    ``start()`` does both lazily inside the blueprint's startup window. CI
    runs this first (bin/dimsim-prepare) because ``git clean -ffdx`` leaves
    every job with a cold checkout.
    """
    deno_path = ensure_deno()
    ensure_playwright_chromium(deno_path, with_deps=with_deps)
    subprocess.run([*_deno_cmd(deno_path, DIMSIM_DIR), "build", "--headless"], check=True)


def _deno_cmd(deno_path: str, repo_dir: Path) -> list[str]:
    cli_ts = repo_dir / "cli" / "cli.ts"
    return [deno_path, "run", "--allow-all", str(cli_ts)]


_LFS_POINTER_PREFIX = b"version https://git-lfs.github.com/spec/v1"


def _check_lfs_stubs(scene: str) -> None:
    """Fail fast when DimSim assets are un-fetched Git LFS pointer stubs."""
    stubs = []
    for asset_dir in (DIMSIM_DIR / "scenes" / scene, DIMSIM_DIR / "public" / "embodiment"):
        for pattern in ("*.glb", "*.gltf"):
            for path in sorted(asset_dir.rglob(pattern)):
                with open(path, "rb") as f:
                    if f.read(len(_LFS_POINTER_PREFIX)) == _LFS_POINTER_PREFIX:
                        stubs.append(path)
    if stubs:
        shown = "\n".join(f"  {p.relative_to(DIMOS_PROJECT_ROOT)}" for p in stubs[:5])
        more = f"\n  ... and {len(stubs) - 5} more" if len(stubs) > 5 else ""
        raise RuntimeError(
            f"{len(stubs)} DimSim asset file(s) are Git LFS pointer stubs, not real content:\n"
            f"{shown}{more}\n"
            'Fetch them with: git lfs pull --include="misc/DimSim/**"'
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description="Prepare the DimSim frontend and headless browser."
    )
    parser.add_argument(
        "--with-deps",
        action="store_true",
        help="Install Chromium system dependencies (may require sudo).",
    )
    prepare(with_deps=parser.parse_args().with_deps)
