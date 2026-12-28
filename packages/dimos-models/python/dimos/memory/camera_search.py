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

"""Text to recorded camera moments. No similarity score establishes presence or absence."""

from __future__ import annotations

from typing import TYPE_CHECKING, Any

import numpy as np

if TYPE_CHECKING:
    from dimos.memory.camera_index import CameraIndex

PAGE = 24
CENTER = "camera_clip_vit_b32"
FULL = "camera_full_clip_vit_b32"


class Search:
    def __init__(
        self, store: CameraIndex, keys: list[str], recordings: dict[str, str] | None = None
    ):
        self.model = store.model
        self.keys = keys
        self.recordings = recordings
        rows: list[tuple[str, float, int]] = []
        for key in keys:
            # One row per exact image per recording, even for hours of identical frames.
            rows.extend(
                store.db.execute(
                    """
                SELECT f.path,max(ts),image FROM frame f JOIN source s USING(path)
                WHERE f.path=? AND s.complete GROUP BY image
            """,
                    (key,),
                )
            )
        if not rows:
            raise ValueError("No readable camera frames in these recordings.")
        self.paths = [row[0] for row in rows]
        self.times = np.array([row[1] for row in rows])
        # Cameras in the same recording count once when grouping near duplicates.
        files = [recordings[key] for key in self.paths] if recordings else self.paths
        self.files = np.unique(files, return_inverse=True)[1]

        def features(stream: str) -> np.ndarray:
            vectors = []
            for _, _, image in rows:
                vector = store.vectors.get(stream, image)
                if vector is None:
                    raise ValueError(f"Missing vector {stream}/{image}")
                vectors.append(vector.to_numpy())
            return np.stack(vectors)

        self.center = features(CENTER)
        self.full = features(FULL)

    def ask(self, question: str, offset: int = 0) -> dict[str, Any]:
        if type(offset) is not int or offset < 0 or not isinstance(question, str):
            raise ValueError("Expected a question and non-negative offset")
        text = question.strip()
        if not text or len(text) > 240:
            raise ValueError("Describe an object or scene in 1-240 characters.")
        query = self.model.embed_text(text).to_numpy()
        scores = np.maximum(self.center @ query, self.full @ query)
        hits = []
        # Suppress repeated views globally, then adjacent frames within each recording.
        for _ in range(offset + PAGE + 1):
            peak = int(scores.argmax())
            if not np.isfinite(scores[peak]):
                break
            similarity = self.full @ self.full[peak]
            group = np.flatnonzero((similarity >= 0.96) & np.isfinite(scores))
            others = len(set(self.files[group])) - 1
            best = group if others else group[scores[group] == scores[peak]]
            representative = int(best[self.times[best].argmax()])
            # Also suppress neighbors of the displayed view if the newest sample displaced the peak.
            if representative != peak:
                similarity = np.maximum(similarity, self.full @ self.full[representative])
            path, ts = self.paths[representative], float(self.times[representative])
            hits.append(dict(key=path, ts=ts, others=others))
            scores[similarity >= 0.92] = -np.inf
            same_file = self.files == self.files[representative]
            scores[same_file & (np.abs(self.times - ts) <= 1.5)] = -np.inf
        return dict(text=text, hits=hits[offset : offset + PAGE], more=len(hits) > offset + PAGE)
