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

"""Agent skills that search the videos-only library and return frames."""

from __future__ import annotations

from dataclasses import dataclass, field
import json
from typing import Any

from dimos.agents.annotation import skill
from dimos.agents.skill_result import SkillResult
from dimos.agents.video_memory.protocols.video_memory_spec import VideoMemorySpec
from dimos.core.module import Module


@dataclass
class LookFramesResult(SkillResult):
    """Frame look result. Images travel as MCP image content, not JSON text."""

    images: list[str] = field(default_factory=list)

    def agent_encode(self) -> list[dict[str, Any]]:
        content: list[dict[str, Any]] = [{"type": "text", "text": json.dumps(self.to_json())}]
        for jpeg in self.images:
            content.append(
                {
                    "type": "image",
                    "data": jpeg,
                    "mimeType": "image/jpeg",
                }
            )
        return content


class VideoMemorySkillContainer(Module):
    """Agent tools over the videos-only memory index."""

    _memory: VideoMemorySpec

    @skill
    def search_memory(self, text: str, k: int = 0) -> str:
        """Keyword search over stored segment summaries and entries.

        Args:
            text: Words to look up in the memory index.
            k: Maximum segments to return. Zero uses the library config.
        """
        return self._memory.search_memory(text, k=k)

    @skill
    def look_frames(
        self,
        frame_ids: list[int] | None = None,
        k: int = 0,
    ) -> LookFramesResult:
        """Load stored frames so the answer can be read from the pictures.

        Args:
            frame_ids: Explicit frame ids. Omit to take stored keyframes.
            k: Maximum frames to return. Zero uses the library config.
        """
        rows = json.loads(self._memory.look_memory_frames(frame_ids=frame_ids, k=k))
        return self._look_result(rows)

    @skill
    def retrieve_and_look(self, question: str) -> LookFramesResult:
        """Retrieve candidate segments for a question and return their frames.

        Lookup fuses keyword, text-vector, and image-vector ranks.

        Args:
            question: The user question about the recording.
        """
        payload = json.loads(self._memory.retrieve_question(question))
        frame_ids = [
            int(row["frame_id"])
            for row in payload.get("frames") or []
            if row.get("frame_id") is not None
        ]
        if not frame_ids:
            return LookFramesResult(
                message="No frames matched the question",
                metadata={"frames": [], "segments": payload.get("segments") or []},
            )
        looked = json.loads(self._memory.look_memory_frames(frame_ids=frame_ids, k=len(frame_ids)))
        result = self._look_result(looked)
        result.metadata["segments"] = payload.get("segments") or []
        result.message = f"Loaded {len(result.images)} frame(s) for the question"
        return result

    def _look_result(self, rows: list[dict[str, Any]]) -> LookFramesResult:
        frames: list[dict[str, Any]] = []
        images: list[str] = []
        for row in rows:
            frame_id = row.get("frame_id")
            jpeg = ""
            if frame_id is not None:
                jpeg = self._memory.frame_jpeg_b64(int(frame_id))
            summary = {"frame_id": frame_id, "t": row.get("t")}
            if jpeg:
                images.append(jpeg)
            elif row.get("error"):
                summary["error"] = row["error"]
            frames.append(summary)
        return LookFramesResult(
            message=f"Loaded {len(images)} frame image(s)",
            metadata={"frames": frames},
            images=images,
        )
