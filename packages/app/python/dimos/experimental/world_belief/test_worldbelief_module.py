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

from contextlib import closing, nullcontext
from pathlib import Path
import sqlite3
from unittest.mock import MagicMock

import numpy as np
import pytest
from pytest_mock import MockerFixture

from dimos.experimental.world_belief.recall import DEFAULT_CLIP_MODEL, index_stream_name
from dimos.experimental.world_belief.worldbelief_module import WorldBeliefModule
from dimos.memory.blobstore.sqlite import SqliteBlobStore
from dimos.memory.store.sqlite import SqliteStore
from dimos.models.embedding.base import Embedding
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.protocol.rpc.spec import RPCSpec


class MockRPC(MagicMock, RPCSpec):
    """Keep the module's RPC transport local to this test."""


@pytest.mark.parametrize("invalid", ["unrelated", "corrupt", "incomplete", "missing-blob-db"])
def test_recall_returns_cached_hit_when_historical_recording_is_unavailable(
    tmp_path: Path, mocker: MockerFixture, invalid: str
) -> None:
    current = tmp_path / "session.db"
    old = tmp_path / "session_20000101_010101_000001.db"
    history = tmp_path / "history.db"
    image = Image(data=np.zeros((8, 8, 3), dtype=np.uint8), format=ImageFormat.RGB)
    with SqliteStore(path=current) as store:
        store.stream("color_image", Image)
    if invalid == "unrelated":
        with closing(sqlite3.connect(old)) as db:
            db.execute("CREATE TABLE unrelated (value TEXT)")
    elif invalid == "corrupt":
        old.write_bytes(b"corrupt recording")
    elif invalid == "missing-blob-db":
        blobs = tmp_path / "blobs.db"
        with SqliteStore(path=old) as store:
            store.stream("color_image", Image, blob_store=SqliteBlobStore(path=str(blobs))).append(
                image, ts=1.0
            )
        blobs.unlink()
    else:
        with SqliteStore(path=old) as store:
            store.stream("color_image", Image)
    original = old.read_bytes()
    vector = Embedding(vector=np.array([1.0, 0.0], dtype=np.float32))
    with SqliteStore(path=history) as store:
        store.stream(index_stream_name(DEFAULT_CLIP_MODEL), Image).append(
            image, ts=1.0, tags={"rec": str(old)}, embedding=vector
        )

    module = WorldBeliefModule(db_path=current, history_path=history, rpc_transport=MockRPC)
    try:
        mocker.patch.object(module, "_recording_path", return_value=str(current))
        mocker.patch.object(module, "_engine", return_value=nullcontext((mocker.Mock(), None)))
        mocker.patch.object(
            module, "_get_recall_clip"
        ).return_value.embed_text.return_value = vector
        result = module.recall("cup")
    finally:
        module.stop()

    assert result is not None
    assert (result["recording"], result["when_ts"], result["where_object"]) == (old.name, 1.0, None)
    assert old.read_bytes() == original
