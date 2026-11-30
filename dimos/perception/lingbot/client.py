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

"""Own the optional model process and terminate it on failure or shutdown."""

from __future__ import annotations

import asyncio
import os
from pathlib import Path

import numpy as np
from numpy.typing import NDArray

from dimos.perception.lingbot.protocol import Packet, encode_packet, read_packet_async


class LingBotClient:
    def __init__(
        self,
        python: str,
        checkpoint: Path,
        model_config: Path,
        max_frames: int,
        source_dir: str | None = None,
        cuda_home: str | None = None,
        timeout_s: float = 120.0,
    ) -> None:
        self._python = python
        self._checkpoint = checkpoint
        self._model_config = model_config
        self._max_frames = max_frames
        self._source_dir = source_dir
        self._cuda_home = cuda_home
        self._timeout_s = timeout_s
        self._process: asyncio.subprocess.Process | None = None
        self._lock = asyncio.Lock()

    async def start(self) -> None:
        env = dict(os.environ)
        paths = [str(Path(__file__).resolve().parents[3])]
        if self._source_dir:
            paths.append(str(Path(self._source_dir).expanduser()))
        if env.get("PYTHONPATH"):
            paths.append(env["PYTHONPATH"])
        env["PYTHONPATH"] = os.pathsep.join(paths)
        if self._cuda_home:
            env["CUDA_HOME"] = str(Path(self._cuda_home).expanduser())
            env["PATH"] = env["CUDA_HOME"] + "/bin" + os.pathsep + env["PATH"]
        self._process = await asyncio.create_subprocess_exec(
            self._python,
            "-u",
            "-m",
            "dimos.perception.lingbot.worker",
            "--checkpoint",
            str(self._checkpoint),
            "--model-config",
            str(self._model_config),
            "--max-frames",
            str(self._max_frames),
            stdin=asyncio.subprocess.PIPE,
            stdout=asyncio.subprocess.PIPE,
            env=env,
        )
        try:
            assert self._process.stdout is not None
            ready = await asyncio.wait_for(read_packet_async(self._process.stdout), self._timeout_s)
            if not bool(ready.get("ready", np.array(False))):
                raise RuntimeError("LingBot worker did not report ready")
        except BaseException:
            await self.close()
            raise

    async def _request(self, packet: Packet) -> Packet:
        async with self._lock:
            process = self._process
            if process is None or process.returncode is not None:
                raise RuntimeError("LingBot worker is not running")
            assert process.stdin is not None and process.stdout is not None
            stdin, stdout = process.stdin, process.stdout

            async def exchange() -> Packet:
                stdin.write(encode_packet(packet))
                await stdin.drain()
                return await read_packet_async(stdout)

            try:
                return await asyncio.wait_for(exchange(), self._timeout_s)
            except BaseException:
                await self.close()
                raise

    async def predict(self, rgb: NDArray[np.uint8], input_id: int) -> Packet:
        return await self._request({"rgb": rgb, "input_id": np.array(input_id)})

    async def reset(self) -> None:
        response = await self._request({"reset": np.array(True)})
        if not bool(response.get("reset", np.array(False))):
            raise RuntimeError("LingBot worker did not reset its stream")

    async def close(self) -> None:
        process, self._process = self._process, None
        if process is None:
            return
        if process.stdin is not None:
            process.stdin.close()
        if process.returncode is None:
            try:
                process.terminate()
            except ProcessLookupError:
                # The child can exit between checking returncode and signalling.
                await process.wait()
                return
            try:
                await asyncio.wait_for(process.wait(), 5.0)
            except TimeoutError:
                process.kill()
                await process.wait()
