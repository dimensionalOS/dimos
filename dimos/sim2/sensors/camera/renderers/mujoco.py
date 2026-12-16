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

from dimos.msgs.raw.world_msgs.WorldState import WorldState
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
    if model.nlight == 0 or np.any(model.light_intensity > 0):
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

    def __init__(self, *, frame_timeout: float | None = 5.0) -> None:
        self._frame_timeout = frame_timeout
        self._process: subprocess.Popen[bytes] | None = None
        self._connection: Connection | None = None
        self._memory: mmap.mmap | None = None
        self._images: dict[str, tuple[NDArray[np.uint8], NDArray[np.float32]]] = {}
        self._cancelled = threading.Event()

    def _receive(self, timeout: float | None) -> Any:
        if self._connection is None or not self._connection.poll(timeout):
            self.cancel()
            raise TimeoutError("Filament renderer did not answer within its deadline")
        ok, result = self._connection.recv()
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
        self._cancelled.clear()
        parent, child = socket.socketpair()
        self._connection = Connection(parent.detach())
        size = sum(c.width * c.height * (3 * c.color + 4 * c.depth) + 3 for c in cameras)
        try:
            # Inherited file descriptors need no named SHM resource tracker and
            # disappear even if either process crashes. Pixels never enter the pipe.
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
            # Copy just the description fields, not cached USD objects.
            self._connection.send((replace(scene), cameras))
            self._receive(60.0)
        except BaseException:
            child.close()
            self.close()
            raise

    def render(
        self, sample: WorldState, camera_ids: tuple[str, ...]
    ) -> dict[str, tuple[NDArray[np.uint8], NDArray[np.float32]]]:
        if not camera_ids:
            return {}
        self._request(sample, camera_ids, segmentation=False)
        return {
            name: (self._images[name][0].copy(), self._images[name][1].copy())
            for name in camera_ids
        }

    def geom_ids(self, sample: WorldState, camera_id: str) -> NDArray[np.int32]:
        """Render one optical ownership pass. Zero is background, otherwise geom index + 1."""
        if not self._images[camera_id][0].size:
            raise ValueError("Segmentation requires the RGB target")
        self._request(sample, (camera_id,), segmentation=True)
        # Filament encodes the 24-bit index least-significant byte first.
        red, green, blue = np.moveaxis(self._images[camera_id][0].astype(np.int32), 2, 0)
        return np.asarray(red | (green << 8) | (blue << 16), dtype=np.int32)

    def _request(
        self, sample: WorldState, camera_ids: tuple[str, ...], *, segmentation: bool
    ) -> None:
        if len(set(camera_ids)) != len(camera_ids) or not set(camera_ids) <= self._images.keys():
            raise ValueError("render requests require distinct configured camera IDs")
        if self._cancelled.is_set() or self._connection is None:
            raise RuntimeError("Filament renderer is closed")
        self._connection.send((sample.lcm_encode(), camera_ids, segmentation))
        self._receive(self._frame_timeout)

    @property
    def pid(self) -> int | None:
        return self._process.pid if self._process is not None else None

    def cancel(self) -> None:
        self._cancelled.set()
        if self._process is not None and self._process.poll() is None:
            self._process.terminate()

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
