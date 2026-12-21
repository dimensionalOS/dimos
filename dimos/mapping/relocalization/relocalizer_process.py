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

"""A `CloudRelocalizer` in a child process at a given nice value, so a match never holds the caller's GIL or outranks its CPU."""

from __future__ import annotations

import json
from multiprocessing.connection import Connection
import os
from pathlib import Path
import socket
import subprocess
import sys
import threading
from typing import TYPE_CHECKING

import numpy as np

from dimos.mapping.relocalization.cloud_relocalizer import (
    CloudRelocalizer,
    RelocalizeConfig,
    RelocAttempt,
)
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2

if TYPE_CHECKING:
    from open3d.geometry import PointCloud

    from dimos.msgs.geometry_msgs.Transform import Transform

# Sets the parent's import path and the nice value before anything imported can start a thread
_BOOTSTRAP = """
import json, os, sys
sys.path[:] = json.loads(sys.argv[1])
os.setpriority(os.PRIO_PROCESS, 0, max(int(sys.argv[2]), os.getpriority(os.PRIO_PROCESS, 0)))
from dimos.mapping.relocalization.relocalizer_process import serve
serve(int(sys.argv[3]))
"""


class RelocalizerProcess:
    """`CloudRelocalizer.attempt` run in a child that prepares *premap* once and runs at *nice*."""

    def __init__(self, premap: np.ndarray, config: RelocalizeConfig, nice: int) -> None:
        ours, theirs = socket.socketpair()
        self._process = subprocess.Popen(
            [
                sys.executable,
                "-c",
                _BOOTSTRAP,
                json.dumps([str(Path(__file__).resolve().parents[3]), *sys.path]),
                str(nice),
                str(theirs.fileno()),
            ],
            pass_fds=(theirs.fileno(),),
            env={**os.environ, "OPENBLAS_NUM_THREADS": "1"},
        )
        theirs.close()
        self._conn = Connection(ours.detach())
        self._lock = threading.Lock()
        self._ready = False
        self._conn.send((premap, config.model_dump()))

    @property
    def pid(self) -> int:
        return self._process.pid

    @property
    def ready(self) -> bool:
        """Whether the child has prepared the premap."""
        with self._lock:
            if not self._ready and self._conn.poll():
                self._ready = self._conn.recv()
            return self._ready

    def attempt(
        self,
        local_map: PointCloud,
        world_frame: str,
        map_frame: str,
        initial_fix: Transform | None = None,
    ) -> RelocAttempt:
        points = np.asarray(local_map.points, dtype=np.float32)
        with self._lock:
            if not self._ready:
                self._ready = self._conn.recv()
            self._conn.send((points, world_frame, map_frame, initial_fix))
            reply: RelocAttempt | Exception = self._conn.recv()
        if isinstance(reply, Exception):
            raise reply
        return reply

    def close(self) -> None:
        self._process.kill()
        self._process.wait()
        self._conn.close()


def serve(fd: int) -> None:
    """The child's loop: prepare the premap, say so, then answer attempts until the parent hangs up."""
    conn = Connection(fd)
    premap, config = conn.recv()
    relocalizer = CloudRelocalizer(
        PointCloud2.from_numpy(premap).pointcloud, RelocalizeConfig(**config)
    )
    conn.send(True)
    while True:
        try:
            points, world_frame, map_frame, initial_fix = conn.recv()
        except EOFError:
            return
        cloud = PointCloud2.from_numpy(points).pointcloud
        try:
            reply: RelocAttempt | Exception = relocalizer.attempt(
                cloud, world_frame, map_frame, initial_fix
            )
        except Exception as error:
            reply = error
        conn.send(reply)
