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

"""Replay ScanNet RGB, pose, and sparse depth through the graph tools.

Default path names objects with the same offboard segmenter the live graph
uses. Prebuilt artifact centers are a fallback only.

Example::

    python -m dimos.agents.graph.replay --episode <scannet-episode-id> --search oven
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

from dimos.agents.graph.artifacts import default_episode_dir, load_index
from dimos.agents.graph.index import GraphIndex
from dimos.agents.graph.paths import dimos_write_data
from dimos.agents.graph.replay_feed import iter_replay_observations
from dimos.agents.graph.segment import (
    DEFAULT_SEGMENTER_BACKEND,
    GraphSegmenter,
    complete_detections,
    load_segmenter,
)


def build_index_from_replay(
    *,
    episode: str,
    episode_dir: Path | None = None,
    scene_path: Path | None = None,
    stride: int = 10,
    sparse_stride: int = 8,
    max_frames: int = 0,
    use_artifact_centers: bool = False,
    segmenter: GraphSegmenter | None = None,
    segmenter_backend: str = DEFAULT_SEGMENTER_BACKEND,
) -> GraphIndex:
    """Ingest replay observations into a fresh index. Same call live modules use."""
    mode = "artifact-fallback" if use_artifact_centers else "replay"
    index = GraphIndex(
        source={
            "kind": "m20-graph-agent",
            "mode": mode,
            "episode": episode,
        }
    )
    labeler = segmenter
    if not use_artifact_centers and labeler is None:
        labeler = load_segmenter(segmenter_backend)
        if labeler is None:
            raise RuntimeError(
                f"graph replay needs segmenter_backend={segmenter_backend!r}; "
                "RGB, pose, and sparse depth do not name objects"
            )
    for observation in iter_replay_observations(
        episode=episode,
        episode_dir=episode_dir,
        scene_path=scene_path,
        stride=stride,
        sparse_stride=sparse_stride,
        max_frames=max_frames,
        use_artifact_centers=use_artifact_centers,
    ):
        observation.detections = complete_detections(
            observation.color,
            observation.detections,
            None if use_artifact_centers else labeler,
        )
        index.ingest_observation(observation)
    return index


def answer(index: GraphIndex, *, search: str | None, describe_id: int | None) -> dict[str, Any]:
    result: dict[str, Any] = {
        "schema": index.snapshot()["schema"],
        "stats": index.snapshot()["stats"],
        "labels": index.call_tool("labels"),
    }
    if search:
        hits = index.call_tool("search", {"text": search, "k": 8})
        result["search"] = hits
        if hits:
            oid = int(hits[0]["id"])
            result["describe"] = index.call_tool("describe", {"id": oid})
            result["look_frames"] = _look_meta(index.call_tool("look_frames", {"id": oid, "k": 1}))
    if describe_id is not None:
        result["describe"] = index.call_tool("describe", {"id": describe_id})
    return result


def _look_meta(rows: list[dict[str, Any]]) -> list[dict[str, Any]]:
    slim = []
    for row in rows:
        item = {key: row[key] for key in row if key != "image_b64"}
        item["has_image"] = bool(row.get("image_b64"))
        slim.append(item)
    return slim


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--episode",
        required=True,
        help="ScanNet/OpenEQA episode id (config/CLI; no hardcoded default).",
    )
    parser.add_argument("--episode-dir", type=Path, default=None)
    parser.add_argument("--scene", type=Path, default=None)
    parser.add_argument("--from-index", type=Path, default=None)
    parser.add_argument(
        "--from-artifacts",
        action="store_true",
        help="Fallback: take object centers from already-built graph artifacts.",
    )
    parser.add_argument("--stride", type=int, default=10)
    parser.add_argument("--sparse-stride", type=int, default=8)
    parser.add_argument("--max-frames", type=int, default=0)
    parser.add_argument("--search", default=None)
    parser.add_argument("--describe-id", type=int, default=None)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args(argv)

    if args.from_index is not None:
        index = GraphIndex()
        index.load_snapshot(load_index(args.from_index))
    else:
        episode_dir = args.episode_dir or default_episode_dir(args.episode)
        index_path = episode_dir / "retrieval_index.json"
        try:
            index = build_index_from_replay(
                episode=args.episode,
                episode_dir=episode_dir,
                scene_path=args.scene,
                stride=args.stride,
                sparse_stride=args.sparse_stride,
                max_frames=args.max_frames,
                use_artifact_centers=args.from_artifacts,
            )
        except FileNotFoundError:
            if not args.from_artifacts or not index_path.is_file():
                raise
            index = GraphIndex()
            index.load_snapshot(load_index(index_path))

    report = answer(index, search=args.search, describe_id=args.describe_id)
    out = args.out or (
        dimos_write_data() / "runs" / "m20-graph-agent" / args.episode / "replay.json"
    )
    out.parent.mkdir(parents=True, exist_ok=True)
    snapshot_path = out.with_name("retrieval_index.json")
    snapshot_path.write_text(json.dumps(index.snapshot(), indent=2), encoding="utf-8")
    out.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))
    print(f"wrote {snapshot_path}")
    print(f"wrote {out}")
    stats = report["stats"]
    if int(stats.get("n_objects") or 0) < 1 or int(stats.get("n_frames") or 0) < 1:
        return 1
    if args.search and not report.get("search"):
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
