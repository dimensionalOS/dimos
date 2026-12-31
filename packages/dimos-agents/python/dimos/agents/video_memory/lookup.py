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

"""Retrieve candidate segments and frames. Times come from the library config."""

from __future__ import annotations

from typing import Any

from dimos.agents.video_memory.library import VideoMemoryLibrary


def retrieve_for_question(library: VideoMemoryLibrary, question: str) -> dict[str, Any]:
    config = library.config
    retrieved = library.retrieve(question, k=config.retrieve_k)
    hits = retrieved["segments"]
    frame_ids: list[int] = []
    for hit in hits:
        for frame_id in hit.get("keyframes") or []:
            if frame_id not in frame_ids:
                frame_ids.append(int(frame_id))
            if len(frame_ids) >= config.look_frames_max:
                break
        if len(frame_ids) >= config.look_frames_max:
            break
    frames = library.look_frames(frame_ids=frame_ids, k=config.look_frames_max)
    for row in frames:
        frame_id = row.get("frame_id")
        if frame_id is not None:
            row["t"] = config.seconds(int(frame_id)) if row.get("t") is None else row["t"]
    return {
        "question": question,
        "retrieve_k": config.retrieve_k,
        "look_frames_max": config.look_frames_max,
        "backend": retrieved.get("backend"),
        "keyword": retrieved.get("keyword") or [],
        "text": retrieved.get("text") or [],
        "image": retrieved.get("image") or [],
        "fused": retrieved.get("fused") or [],
        "segments": [
            {
                "id": hit["id"],
                "start_s": hit["start_s"],
                "end_s": hit["end_s"],
                "keyframes": hit["keyframes"],
            }
            for hit in hits
        ],
        "frames": [
            {"frame_id": row.get("frame_id"), "t": row.get("t"), "error": row.get("error")}
            for row in frames
        ],
        "images": [row["image_b64"] for row in frames if row.get("image_b64")],
    }
