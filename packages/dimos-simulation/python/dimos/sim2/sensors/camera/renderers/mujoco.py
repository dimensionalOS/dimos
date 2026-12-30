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

"""MuJoCo 4 RGB-D rendering through a bounded process and shared pixel buffer."""

from dataclasses import replace
import mmap
from multiprocessing.connection import Connection
import socket
import subprocess
import sys
import tempfile
import threading
from typing import TYPE_CHECKING, Any

import numpy as np
from numpy.typing import NDArray

from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.sensors.camera.config import CameraConfig

if TYPE_CHECKING:
    import mujoco


def normalize_legacy_lights(model: "mujoco.MjModel") -> float:
    """Convert imported HDR RGB strengths to Filament's fallback color range.

    USD's classic adapter bakes radiance/exposure into RGB. Filament multiplies
    those colors by its fallback light intensity (80000 by default), so leaving
    values like 64 in RGB washes out the image. One shared scale preserves the
    relative strengths and hues. Authored photometric intensities are unchanged.
    """
    import mujoco

    # An image-based light (a dome's) is photometric by nature; the other lights decide.
    legacy = model.light_type != mujoco.mjtLightType.mjLIGHT_IMAGE
    if not legacy.any() or np.any(model.light_intensity[legacy] > 0):
        return 1.0
    scale = 1.0 / max(1.0, float(np.max(model.light_diffuse)))
    for light in (model.light_diffuse, model.light_specular, model.light_ambient):
        light *= scale
    return scale


_NO_COLOR: NDArray[np.uint8] = np.empty((0, 0, 3), dtype=np.uint8)
_NO_DEPTH: NDArray[np.float32] = np.empty((0, 0), dtype=np.float32)


def _shared_views(
    memory: mmap.mmap, cameras: tuple[CameraConfig, ...]
) -> dict[str, tuple[NDArray[np.uint8], NDArray[np.float32]]]:
    images = {}
    offset = 0
    for camera in cameras:
        color, depth = _NO_COLOR, _NO_DEPTH
        if camera.color:
            color = np.ndarray((camera.height, camera.width, 3), np.uint8, memory, offset)
            offset += color.nbytes
        if camera.depth:
            offset = (offset + 3) // 4 * 4
            depth = np.ndarray((camera.height, camera.width), np.float32, memory, offset)
            offset += depth.nbytes
        images[camera.frame_id] = color, depth
    return images


class MujocoRenderer:
    """MuJoCo Filament RGB-D, with shared pixels and one capture in flight.

    Color-only, depth-only and RGB-D devices share retained scene resources.
    Depth is float32 optical-axis distance in metres, with zero for no return.

    Cocoa's offscreen swapchain needs the process main thread. A native renderer
    on a sensor thread deadlocks while the DimOS worker's main thread handles RPC.
    Keep that requirement inside this adapter; physics and other sensors keep
    their existing workers and the camera module keeps its latest-pose mailbox.
    """

    def __init__(self, dome_lux: float = 0.0) -> None:
        # The image-based light a USD dome of intensity 1 gives (0: its ambient light alone, which Filament ignores).
        self._dome_lux = dome_lux
        self._process: subprocess.Popen[bytes] | None = None
        self._connection: Connection | None = None
        self._memory: mmap.mmap | None = None
        self._images: dict[str, tuple[NDArray[np.uint8], NDArray[np.float32]]] = {}
        self._cancelled = threading.Event()

    def _receive(self) -> Any:
        """The worker's answer; cancel() ends a wait by ending the worker."""
        if self._connection is None:
            raise RuntimeError("Filament renderer is closed")
        try:
            ok, result = self._connection.recv()
        except EOFError as error:
            raise RuntimeError("Filament renderer exited") from error
        if not ok:
            raise RuntimeError(f"Filament renderer: {result}")
        return result

    def load(self, scene: UsdModel, cameras: tuple[CameraConfig, ...]) -> None:
        if self._process is not None:
            raise RuntimeError("close the existing camera scene before loading another")
        if (
            not cameras
            or len({c.frame_id for c in cameras}) != len(cameras)
            or any(not c.frame_id for c in cameras)
        ):
            raise ValueError("cameras require distinct, nonempty frame IDs")
        if self._cancelled.is_set():
            raise RuntimeError("camera load cancelled")
        parent, child = socket.socketpair()
        self._connection = Connection(parent.detach())
        size = sum(c.width * c.height * (3 * c.color + 4 * c.depth) + 3 for c in cameras)
        try:
            # Pixels go through an inherited file, never the pipe: it needs no named SHM tracker and vanishes if either process crashes.
            with tempfile.TemporaryFile() as pixels:
                pixels.truncate(size)
                self._memory = mmap.mmap(pixels.fileno(), size)
                self._images = _shared_views(self._memory, cameras)
                self._process = subprocess.Popen(
                    [
                        sys.executable,
                        "-m",
                        f"{__package__}.mujoco_native",
                        str(child.fileno()),
                        str(pixels.fileno()),
                    ],
                    pass_fds=(child.fileno(), pixels.fileno()),
                    stdin=subprocess.DEVNULL,
                    stdout=subprocess.DEVNULL,
                )
            child.close()
            # stop() can run while Popen is still returning the child handle.
            if self._cancelled.is_set():
                self.cancel()
                raise RuntimeError("camera load cancelled")
            # Copy just the description fields, not cached USD objects.
            self._connection.send((replace(scene), cameras, self._dome_lux))
            self._receive()
        except BaseException:
            child.close()
            self.close()
            raise

    def render(
        self, sample: WorldState, camera_ids: tuple[str, ...]
    ) -> dict[str, tuple[NDArray[np.uint8], NDArray[np.float32]]]:
        if len(set(camera_ids)) != len(camera_ids) or not set(camera_ids) <= self._images.keys():
            raise ValueError("render requests require distinct configured camera IDs")
        if self._cancelled.is_set() or self._connection is None:
            raise RuntimeError("Filament renderer is closed")
        if not camera_ids:
            return {}
        self._connection.send((sample.lcm_encode(), camera_ids))
        self._receive()
        return {
            name: (self._images[name][0].copy(), self._images[name][1].copy())
            for name in camera_ids
        }

    @property
    def pid(self) -> int | None:
        return self._process.pid if self._process is not None else None

    def cancel(self) -> None:
        self._cancelled.set()
        process = self._process
        if process is not None and process.poll() is None:
            process.terminate()

    def close(self) -> None:
        if self._connection is not None:
            self._connection.close()
            self._connection = None
        if self._process is not None:
            try:
                self._process.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                self._process.kill()
                self._process.wait(timeout=1.0)
            self._process = None
        self._images.clear()
        if self._memory is not None:
            self._memory.close()
            self._memory = None
        self._cancelled.clear()
