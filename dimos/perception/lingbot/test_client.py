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

import asyncio
from pathlib import Path
import sys

import numpy as np
import pytest

from dimos.perception.lingbot.client import LingBotClient


@pytest.fixture
async def client_process(mocker):
    # Replace only the optional GPU executable; exercise real pipes and cleanup.
    create_process = asyncio.create_subprocess_exec
    children = []

    async def create(*args, **kwargs):
        process = await create_process(
            sys.executable,
            "-u",
            "-c",
            "import sys, time, numpy as np; "
            "from dimos.perception.lingbot.protocol import encode_packet; "
            "sys.stdout.buffer.write(encode_packet({'ready': np.array(True)})); "
            "sys.stdout.buffer.flush(); time.sleep(60)",
            **kwargs,
        )
        children.append(process)
        return process

    mocker.patch(
        "dimos.perception.lingbot.client.asyncio.create_subprocess_exec", side_effect=create
    )
    client = LingBotClient(sys.executable, Path("unused"), Path("unused"), 24, timeout_s=5)
    try:
        await client.start()
        yield client, children[0]
    finally:
        await client.close()


async def test_timed_out_inference_reaps_worker(client_process):
    client, process = client_process
    client._timeout_s = 0.02
    with pytest.raises(TimeoutError):
        await client.predict(np.zeros((2, 2, 3), dtype=np.uint8), 0)
    assert process.returncode is not None
    with pytest.raises(RuntimeError, match="not running"):
        await client.predict(np.zeros((2, 2, 3), dtype=np.uint8), 1)


async def test_cancelled_inference_reaps_worker(client_process):
    client, process = client_process
    task = asyncio.create_task(client.predict(np.zeros((2, 2, 3), dtype=np.uint8), 0))
    await asyncio.sleep(0)  # Enter the request; cancellation must reach its cleanup.
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task
    assert process.returncode is not None
