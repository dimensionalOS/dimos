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

"""Graph skills over the live or replayed retrieval_index.v1 snapshot."""

from __future__ import annotations

from dataclasses import dataclass, field
import json
from typing import Any

from dimos.agents.annotation import skill
from dimos.agents.graph.index import LOOK_K, GraphIndex
from dimos.agents.graph.protocols.graph_index_spec import GraphIndexSpec
from dimos.agents.skill_result import SkillResult
from dimos.core.core import rpc
from dimos.core.module import Module


@dataclass
class LookFramesResult(SkillResult):
    """Keyframe look result. Images travel as MCP image content, not JSON text."""

    images: list[str] = field(default_factory=list)

    def agent_encode(self) -> list[dict[str, Any]]:
        content: list[dict[str, Any]] = [{"type": "text", "text": json.dumps(self.to_json())}]
        for jpeg in self.images:
            content.append(
                {
                    "type": "image_url",
                    "image_url": {"url": f"data:image/jpeg;base64,{jpeg}"},
                }
            )
        return content


class GraphSkillContainer(Module):
    """Agent tools that read the current graph index."""

    _graph: GraphIndexSpec

    @skill
    def labels(self) -> str:
        """Object label histogram from the retrieval index."""
        return _dump(self._memory().labels())

    @skill
    def rooms(self) -> str:
        """Rooms with names and object counts."""
        return _dump(self._memory().rooms())

    @skill
    def objects(self, label: str | None = None, limit: int = 40) -> str:
        """List objects, optional exact label filter.

        Args:
            label: Exact object label. Omit to list every object.
            limit: Maximum number of objects to return.
        """
        return _dump(self._memory().objects(label=label, limit=limit))

    @skill
    def search(self, text: str, k: int = 12) -> str:
        """Substring search over object labels.

        Args:
            text: Label text to search for.
            k: Maximum number of hits.
        """
        return _dump(self._memory().search(text, k=k))

    @skill
    def describe(self, id: int) -> str:
        """One object: label, kind, room, center, frames, relations.

        Args:
            id: Object id from the retrieval index.
        """
        return _dump(self._memory().describe(id))

    @skill
    def related(self, id: int) -> str:
        """Relation snippets involving an object id.

        Args:
            id: Object id from the retrieval index.
        """
        return _dump(self._memory().related(id))

    @skill
    def frame_summary(self, frame_id: int) -> str:
        """One keyframe: t, room, objects, relations, caption.

        Args:
            frame_id: Scheduled keyframe index.
        """
        return _dump(self._memory().frame_summary(frame_id))

    @skill
    def look_frames(
        self,
        id: int | None = None,
        frame_ids: list[int] | None = None,
        k: int = LOOK_K,
    ) -> LookFramesResult:
        """Up to k RGB keyframes for an object or explicit frame ids.

        Args:
            id: Object id whose visible frames should be loaded.
            frame_ids: Explicit frame ids. Used when ``id`` is omitted.
            k: Maximum number of frames.
        """
        memory = self._memory()
        rows = memory.look_frames(oid=id, frame_ids=frame_ids, k=k)
        frames: list[dict[str, Any]] = []
        images: list[str] = []
        for row in rows:
            frame_id = row.get("frame_id")
            jpeg = row.get("image_b64")
            if frame_id is not None and not jpeg:
                jpeg = self._graph.frame_jpeg_b64(int(frame_id))
            summary = {
                "frame_id": frame_id,
                "t": row.get("t"),
                "room": row.get("room"),
                "objects": list(row.get("objects") or []),
            }
            if jpeg:
                images.append(str(jpeg))
            elif row.get("error"):
                summary["error"] = row["error"]
            frames.append(summary)
        return LookFramesResult(
            message=f"Loaded {len(images)} keyframe image(s)",
            metadata={"frames": frames},
            images=images,
        )

    @rpc
    def index_snapshot(self) -> str:
        """Current retrieval_index.v1 JSON for shell and debugging."""
        return self._graph.index_snapshot()

    def _memory(self) -> GraphIndex:
        index = GraphIndex()
        index.load_snapshot(json.loads(self._graph.index_snapshot()))
        return index


def _dump(value: Any) -> str:
    return json.dumps(value)
