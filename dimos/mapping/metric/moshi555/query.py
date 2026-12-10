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

"""Structured query layer over the Moshi memory: typed functions, the system computes the geometry.

Structured Interfaces (Ray et al. 2025) keeps the scene graph out of the prompt; the agent calls
queries and reads back rows. Distances, containment and paths are computed here, never by the model.
Everything reads the files the memory stages already wrote:
objects.json (records), presence.json (ray-tested timelines), relations.json (on / inside),
scene-both.json (places, place edges, rooms), object-features.npz (OneFormer features, optional).
"""

import json
from functools import cached_property
from typing import Any

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree

from dimos.mapping.metric.moshi555 import paths
from dimos.mapping.metric.moshi555.data import Lift, frames, scheduled_rows

OBJECTS = paths.objects_dir()
SCENE = paths.places_scene()
NEAR_K = 5
# Text tower only: maps free text onto the segmenter's class names. Passage embedders (Qwen3-Embedding)
# match one-word class names poorly (sofa -> dining table); a vision-language text tower does not.
EMBEDDER = "google/siglip-base-patch16-224"
PROMPT = "a photo of a {}"
# A part is folded into a same-label object when this share of its voxels are that object's voxels.
PART_SHARE = .5
# object_by_text gates: class-path is only a candidate index, not a final answer.
# Softmax always peaks somewhere — gate on raw cosine, token overlap, and label presence.
TEXT_MIN_CLASS_SIM = 0.80
TEXT_MIN_OBJECT_SCORE = 0.04
TEXT_MIN_SCORE_MARGIN = 0.015
_TEXT_STOP = frozenset("a an the of on in at to for with from by near next over under".split())
# Labels used as human landmarks in describe()/where strings.
LANDMARK_LABELS = frozenset({
    "stairs", "door-stuff", "couch", "tv", "dining table", "refrigerator",
    "window-other", "potted plant", "curtain", "window-blind",
})
LANDMARK_MAX_M = 5.0


def class_text(name: str) -> str:
    """COCO panoptic names as plain words: 'window-other' -> 'window', 'paper-merged' -> 'paper'."""
    return name.replace("-merged", "").replace("-other", "").replace("-stuff", "").replace("-", " ")


def _terms(text: str) -> set[str]:
    return {w for w in class_text(text).lower().split() if w and w not in _TEXT_STOP}


class TextEncoder:
    """SigLIP text features; `scale` is the model's learned logit scale, used as the softmax temperature."""

    def __init__(self) -> None:
        import torch
        from transformers import AutoModel, AutoTokenizer

        self.torch = torch
        self.tokenizer = AutoTokenizer.from_pretrained(EMBEDDER)
        self.model = AutoModel.from_pretrained(EMBEDDER).eval()
        self.scale = float(self.model.logit_scale.exp())

    def __call__(self, texts: list[str]) -> np.ndarray:
        with self.torch.inference_mode():
            batch = self.tokenizer([PROMPT.format(t) for t in texts], padding="max_length", return_tensors="pt")
            f = self.model.get_text_features(**batch)
            f = f if isinstance(f, self.torch.Tensor) else f.pooler_output
            return self.torch.nn.functional.normalize(f.float(), dim=-1).numpy()


def rounded(x: Any, n: int = 2) -> Any:
    return np.round(np.asarray(x, float), n).tolist()


class SceneMemory:
    def __init__(self) -> None:
        records = json.loads((OBJECTS / "objects.json").read_text())["records"]
        self.records = {r["id"]: r for r in records}
        self.presence_records = {r["id"]: r for r in json.loads((OBJECTS / "presence.json").read_text())["records"]}
        self.edges = json.loads((OBJECTS / "relations.json").read_text())["edges"]
        self.scene = json.loads(SCENE.read_text())
        self.places = {p["id"]: p for p in self.scene["places"]}
        self.place_room = {p["id"]: p["room"] for p in self.scene["places"]}
        self.room_names = {r["id"]: r["name"] for r in self.scene["rooms"]}
        self.object_place = {int(k): v for k, v in self.scene["object_place"].items()}
        self.frames = scheduled_rows()

    # ---- objects ---------------------------------------------------------------------------------

    def static(self) -> list[dict[str, Any]]:
        return [r for r in self.records.values() if r["kind"] != "agent"]

    def describe(self, oid: int, t: float | None = None) -> dict[str, Any]:
        r = self.records[oid]
        out = dict(id=oid, label=r["label"], kind=r["kind"], first_seen=r["first_seen"], last_seen=r["last_seen"],
                   visits=r["visits"], observations=r["observations"])
        if r["kind"] == "agent":
            track = np.array([x[1:] for x in r["trajectory"]])
            times = np.array([x[0] for x in r["trajectory"]])
            k = int(np.abs(times - (t if t is not None else times[-1])).argmin())
            out.update(position=rounded(track[k]), position_t=float(times[k]), moved_m=r.get("moved_m"))
            return out
        box = np.array(r["box"])
        out.update(center=rounded(r["center"]), size_m=rounded(box[1] - box[0]),
                   bottom_z=round(float(box[0][2] - self.scene["floor_z"]), 2),
                   top_z=round(float(box[1][2] - self.scene["floor_z"]), 2),
                   label_votes=r.get("label_votes"),
                   # Geometry/labels only — appearance and fine state live in pixels; use look(id).
                   appearance="unknown",
                   state="unknown",
                   look="call look(id) / look_around(id) / look_place for pixels")
        room = self.room_of(oid)
        if room is not None:
            out["room"] = room
        landmarks = self.landmarks_near(oid)
        if landmarks:
            out["landmarks"] = landmarks
        out["where"] = self.where_string(oid, room, landmarks)
        if t is not None:
            out["presence"] = self.presence(oid, t)["state"]
        return out

    def landmarks_near(self, oid: int, k: int = 3, max_m: float = LANDMARK_MAX_M) -> list[dict[str, Any]]:
        """Nearest landmark-labeled objects — for localization answers, not coordinates alone."""
        me = np.array(self.records[oid]["center"])
        self_label = self.records[oid]["label"]
        hits = []
        for r in self.static():
            if r["id"] == oid or r["label"] not in LANDMARK_LABELS or r["label"] == self_label:
                continue
            d = float(np.linalg.norm(np.array(r["center"]) - me))
            if d <= max_m:
                hits.append(dict(id=r["id"], label=r["label"], distance_m=round(d, 2)))
        hits.sort(key=lambda x: x["distance_m"])
        return hits[:k]

    def where_string(
        self,
        oid: int,
        room: dict[str, Any] | None = None,
        landmarks: list[dict[str, Any]] | None = None,
    ) -> str:
        room = room if room is not None else self.room_of(oid)
        landmarks = landmarks if landmarks is not None else self.landmarks_near(oid)
        parts = []
        if room:
            parts.append(room["name"])
        for lm in landmarks[:2]:
            parts.append(f"near {lm['label']} ({lm['distance_m']} m)")
        return "; ".join(parts) if parts else "unknown area"

    def objects(self, label: str | None = None, room: int | None = None, t: float | None = None) -> list[dict[str, Any]]:
        """Objects confirmed by t (all if None), optionally of one label or inside one room."""
        out = []
        for r in self.static():
            if label and r["label"] != label:
                continue
            if t is not None and r["confirmed_t"] > t:
                continue
            if room is not None and (self.room_of(r["id"]) or {}).get("id") != room:
                continue
            out.append(self.describe(r["id"], t))
        return out

    def labels(self) -> dict[str, int]:
        counts: dict[str, int] = {}
        for r in self.static():
            counts[r["label"]] = counts.get(r["label"], 0) + 1
        return dict(sorted(counts.items(), key=lambda kv: -kv[1]))

    # ---- features and text -----------------------------------------------------------------------

    @cached_property
    def features(self) -> dict[str, Any]:
        with np.load(OBJECTS / "object-features.npz") as f:
            data = {k: f[k] for k in f.files}
        data["row"] = {int(k): n for n, k in enumerate(data["ids"])}
        return data

    @cached_property
    def encoder(self) -> TextEncoder:
        return TextEncoder()

    @cached_property
    def class_embeddings(self) -> np.ndarray:
        names = [str(n) for n in self.features["class_names"]]
        cache = OBJECTS / "class-text-embeddings.npz"
        if cache.exists():
            with np.load(cache) as f:
                if list(f["names"]) == names and str(f["model"]) == EMBEDDER:
                    return f["emb"]
        emb = self.encoder([class_text(n) for n in names])
        np.savez_compressed(cache, names=names, emb=emb, model=EMBEDDER)
        return emb

    def object_by_text(self, text: str, t: float | None = None, k: int = 5) -> dict[str, Any]:
        """Candidate objects via class-name match — not a final open-vocab answer.

        Text → SigLIP → 133 COCO classes → objects whose *label* is among the top classes.
        Abstains when the query is outside the closed vocab, the matched class has no instances,
        or scores are too weak — so the agent must look() at pixels instead of a wrong top-1.
        """
        sims = self.encoder([text])[0] @ self.class_embeddings.T
        weights = np.exp((sims - sims.max()) * self.encoder.scale)
        weights /= weights.sum()
        names = self.features["class_names"]
        top = np.argsort(-sims)[:3]
        matched = [dict(name=str(names[c]), similarity=round(float(sims[c]), 3),
                        weight=round(float(weights[c]), 3)) for c in top]
        top_sim = float(sims[top[0]])
        top_names = {str(names[c]) for c in top}
        q_terms = _terms(text)
        class_terms = set().union(*(_terms(str(names[c])) for c in top))

        if top_sim < TEXT_MIN_CLASS_SIM:
            return dict(text=text, matched_classes=matched, results=[], reliably_absent=[],
                        abstain=True, confidence="low",
                        reason=f"max class cosine {top_sim:.3f} < {TEXT_MIN_CLASS_SIM}; "
                               "outside closed vocabulary — find area candidates then look()")

        # "step ladder" → stairs (0.91) is a confident wrong class; require term overlap unless near-exact.
        if not (q_terms & class_terms) and top_sim < 0.98:
            return dict(text=text, matched_classes=matched, results=[], reliably_absent=[],
                        abstain=True, confidence="low",
                        reason="query terms do not overlap top class names; "
                               "likely open-vocab — use rooms/related then look()")

        scores = np.maximum(self.features["classes_mean"] @ weights, self.features["classes_latest"] @ weights)
        hits, absent = [], []
        for n in np.argsort(-scores):
            oid = int(self.features["ids"][n])
            if t is not None and self.records[oid]["confirmed_t"] > t:
                continue
            label = self.records[oid]["label"]
            # Only keep objects whose voted label is among the matched classes — blocks
            # "microwave" soft-matching onto refrigerator when no microwave instance exists.
            if label not in top_names:
                continue
            entry = dict(self.describe(oid, t), score=round(float(scores[n]), 3))
            state = self.presence(oid, t if t is not None else 1e9)
            if state["state"] == "absent":
                p = self.presence_records[oid]
                absent.append(dict(id=oid, label=entry["label"], score=entry["score"], since=state["since"],
                                   rays=p.get("rays")))
                continue
            hits.append(entry)
            if len(hits) >= max(k, 2):
                break

        if not hits or float(hits[0]["score"]) < TEXT_MIN_OBJECT_SCORE:
            return dict(text=text, matched_classes=matched, results=[], reliably_absent=absent[:k],
                        abstain=True, confidence="low",
                        reason="matched class has no present instances (or scores too low); "
                               "detection gap — look at nearby labeled objects in that area")

        ambiguous = (
            hits[0]["label"] != str(names[top[0]])
            or (len(hits) >= 2 and float(hits[0]["score"]) - float(hits[1]["score"]) < TEXT_MIN_SCORE_MARGIN)
        )
        return dict(text=text, matched_classes=matched, results=hits[:k], reliably_absent=absent[:k],
                    abstain=False, confidence="ambiguous" if ambiguous else "ok",
                    reason=("label≠top class or tied scores — confirm with look()"
                            if ambiguous else "class-path candidates only; confirm with look()"))

    def similar(self, oid: int, k: int = NEAR_K) -> list[dict[str, Any]]:
        """Objects whose OneFormer query embedding is closest to this one's (instance look-alikes)."""
        f = self.features
        me = f["feature_latest"][f["row"][oid]]
        cos = f["feature_mean"] @ me
        order = [n for n in np.argsort(-cos) if int(f["ids"][n]) != oid][:k]
        return [dict(id=int(f["ids"][n]), label=self.records[int(f["ids"][n])]["label"],
                     cosine=round(float(cos[n]), 3), distance_m=self.distance(oid, int(f["ids"][n]))) for n in order]

    # ---- parts -----------------------------------------------------------------------------------

    @cached_property
    def voxels(self) -> dict[int, np.ndarray]:
        with np.load(OBJECTS / "object-voxels.npz") as f:
            return {int(k): f[k] for k in f.files if k != "voxel"}

    @cached_property
    def parent(self) -> dict[int, int]:
        """Smaller same-label objects whose voxels are mostly a bigger one's voxels are its parts.

        Voxel overlap, not box containment: neighbours in a row (three screens on one wall) sit
        inside each other's boxes when one box spans a merge, but do not share voxels.
        """
        sets = {k: {tuple(v) for v in vox.tolist()} for k, vox in self.voxels.items()}
        out = {}
        for a in self.voxels:
            best = None
            for b in self.voxels:
                if a == b or self.records[a]["label"] != self.records[b]["label"]:
                    continue
                if len(sets[a]) >= len(sets[b]):
                    continue
                share = len(sets[a] & sets[b]) / len(sets[a])
                if share >= PART_SHARE and (best is None or len(sets[b]) > len(sets[best])):
                    best = b
            if best is not None:
                out[a] = best
        return out

    def collapse(self, ids: list[int]) -> list[int]:
        """Fold parts into their parent at return time; storage keeps both."""
        out = []
        for oid in ids:
            while oid in self.parent:
                oid = self.parent[oid]
            if oid not in out:
                out.append(oid)
        return out

    # ---- presence --------------------------------------------------------------------------------

    def presence(self, oid: int, t: float) -> dict[str, Any]:
        """Ray-tested state at t: present / absent / unknown, carrying the last decided state forward."""
        r = self.records[oid]
        if t < r["first_seen"]:
            return dict(id=oid, t=t, state="not yet observed", first_seen=r["first_seen"])
        p = self.presence_records.get(oid)
        if p is None:
            return dict(id=oid, t=t, state="unknown", reason="no ray test (agent or untracked)")
        state, since = "unknown", None
        current = [(t0, s) for t0, s in p["timeline"] if t0 <= t + 1e-6]
        for t0, s in current:
            if s != "?":
                state, since = s, t0
        out = dict(id=oid, label=r["label"], t=t, state=state, since=since, final=p["final"])
        if current and current[-1][1] == "?":
            out["unobserved_since"] = current[-1][0]
        # An event is known only once the frame that decided the new state has been seen.
        events = [e for e in p["events"] if e["between"][1] <= t + 1e-6]
        if events:
            out["last_event"] = events[-1]
        if since is None:
            out["reason"] = "never reliably observed by rays"
        return out

    # ---- relations -------------------------------------------------------------------------------

    def related(self, oid: int, k: int = NEAR_K) -> dict[str, Any]:
        """on / inside edges in both directions, plus the k nearest objects by centroid distance."""
        rests_on = [dict(relation=e["relation"], target=e["object"], target_label=e["object_label"],
                         surface_height_m=e.get("surface_height_m"))
                    for e in self.edges if e["subject"] == oid]
        supports = [dict(relation=e["relation"], subject=e["subject"], subject_label=e["subject_label"])
                    for e in self.edges if e["object"] == oid]
        out = dict(id=oid, label=self.records[oid]["label"], rests_on=rests_on, supports=supports,
                   nearest=self.nearest(oid, k))
        return out

    def nearest(self, oid: int, k: int = NEAR_K) -> list[dict[str, Any]]:
        me = np.array(self.records[oid]["center"])
        others = [r for r in self.static() if r["id"] != oid]
        d = [float(np.linalg.norm(np.array(r["center"]) - me)) for r in others]
        order = np.argsort(d)[:k]
        return [dict(id=others[j]["id"], label=others[j]["label"], distance_m=round(d[j], 2)) for j in order]

    def distance(self, a: int, b: int) -> float:
        return round(float(np.linalg.norm(np.array(self.records[a]["center"]) - np.array(self.records[b]["center"]))), 2)

    def co_visible_frames(self, a: int, b: int) -> list[int]:
        """Frame indices where both object tracks were observed."""
        ta = {x[0] for x in self.records[a]["track"]}
        tb = {x[0] for x in self.records[b]["track"]}
        return sorted(ta & tb)

    def same_support_candidates(self, oid: int, label: str | None = None, k: int = 5) -> list[dict[str, Any]]:
        """Objects sharing an on-support with oid (same desk/table), optional label filter."""
        supports = {e["object"] for e in self.edges if e["subject"] == oid and e["relation"] == "on"}
        rests = {e["subject"] for e in self.edges if e["object"] == oid and e["relation"] == "on"}
        # Peers that rest on the same surface oid rests on.
        surfaces = supports
        peers = set()
        for e in self.edges:
            if e["relation"] != "on":
                continue
            if e["object"] in surfaces and e["subject"] != oid:
                peers.add(e["subject"])
            if e["object"] == oid:
                peers.add(e["subject"])
        out = []
        for pid in peers:
            r = self.records[pid]
            if label and r["label"] != label:
                continue
            out.append(dict(id=pid, label=r["label"], distance_m=self.distance(oid, pid)))
        out.sort(key=lambda x: x["distance_m"])
        return out[:k]

    def relative(self, a: int, b: int) -> dict[str, Any]:
        """Where b is relative to a in a co-visible camera frame.

        Abstains when a and b were never seen together — left/right from different frames is
        misleading; call look_together(a,b) or look_place near them instead.
        """
        both = self.co_visible_frames(a, b)
        if not both:
            peers_b = self.same_support_candidates(a, label=self.records[b]["label"])
            return dict(
                a=a, b=b, seen_together=False, abstain=True,
                reason="not co-visible in any frame; call look_together(a,b) before concluding left/right",
                same_support_candidates=peers_b,
            )
        i = both[len(both) // 2]
        cam = self.camera(i)
        pa, pb = (np.linalg.inv(cam) @ np.r_[self.records[o]["center"], 1] for o in (a, b))
        d = pb[:3] - pa[:3]
        right, down, depth = d
        words = ["right" if right > 0 else "left", "further away (behind)" if depth > 0 else "closer (in front)",
                 "higher" if -down > 0 else "lower"]
        return dict(
            a=a, b=b, frame_t=round(float(self.frames[i]["t"]), 2), frame_i=int(i),
            seen_together=True, abstain=False,
            right_m=round(float(right), 2), further_m=round(float(depth), 2), up_m=round(float(-down), 2),
            summary=f"{words[0]} {abs(right):.2f} m, {words[1]} {abs(depth):.2f} m, {words[2]} {abs(down):.2f} m",
            hint="confirm with look_together(a,b) if the geometric summary conflicts with the question frame",
        )

    # ---- places and rooms ------------------------------------------------------------------------

    @cached_property
    def place_ids(self) -> list[int]:
        return sorted(self.places)

    @cached_property
    def place_tree(self) -> cKDTree:
        return cKDTree([self.places[p]["position"][:2] for p in self.place_ids])

    @cached_property
    def graph(self) -> Any:
        index = {p: n for n, p in enumerate(self.place_ids)}
        a, b, w = [], [], []
        for u, v in self.scene["place_edges"]:
            d = float(np.linalg.norm(np.array(self.places[u]["position"]) - np.array(self.places[v]["position"])))
            a += [index[u], index[v]]
            b += [index[v], index[u]]
            w += [d, d]
        n = len(self.place_ids)
        return coo_matrix((w, (a, b)), shape=(n, n)).tocsr()

    def place_of(self, where: int | list[float]) -> int:
        """Place for an object id (its attached place) or a world xyz (nearest place)."""
        if isinstance(where, int):
            if where in self.object_place:
                return self.object_place[where]
            where = self.records[where]["center"]
        return self.place_ids[int(self.place_tree.query(np.asarray(where)[:2])[1])]

    def room_of(self, oid: int) -> dict[str, Any] | None:
        place = self.object_place.get(oid)
        if place is None:
            if self.records[oid]["kind"] == "agent":
                return None
            place = self.place_of(oid)
        room = self.place_room.get(place)
        return None if room is None or room < 0 else dict(id=room, name=self.room_names.get(room))

    def rooms(self) -> list[dict[str, Any]]:
        out = []
        for r in self.scene["rooms"]:
            out.append(dict(id=r["id"], name=r["name"], area_m2=r["area_m2"], center=rounded(r["center"]),
                            places=len(r["places"]), object_labels=r["object_labels"]))
        return out

    def places_between(self, a: int | list[float], b: int | list[float]) -> dict[str, Any]:
        """Shortest traversable route on the place graph between two objects or world points."""
        pa, pb = self.place_of(a), self.place_of(b)
        index = {p: n for n, p in enumerate(self.place_ids)}
        dist, pred = dijkstra(self.graph, indices=index[pa], return_predecessors=True)
        if not np.isfinite(dist[index[pb]]):
            return dict(start=pa, goal=pb, reachable=False)
        path, n = [], index[pb]
        while n != index[pa]:
            path.append(self.place_ids[n])
            n = pred[n]
        path = [pa] + path[::-1]
        rooms = []
        for p in path:
            room = self.place_room.get(p)
            if room is not None and room >= 0 and (not rooms or rooms[-1] != room):
                rooms.append(room)
        return dict(start=pa, goal=pb, reachable=True, length_m=round(float(dist[index[pb]]), 2),
                    places=path, rooms=[dict(id=r, name=self.room_names.get(r)) for r in rooms],
                    straight_m=round(float(np.linalg.norm(np.array(self.places[pa]["position"][:2]) -
                                                          np.array(self.places[pb]["position"][:2]))), 2))

    # ---- robot -----------------------------------------------------------------------------------

    @cached_property
    def poses(self) -> tuple[np.ndarray, np.ndarray]:
        with np.load(paths.scans_npz()) as data:
            ts = (data["pose_t"] - int(frames()[0]["color_ns"])) / 1e9
            return ts, data["poses"]

    def robot_pose(self, t: float) -> dict[str, Any]:
        """Robot position (m) and heading (deg, counter-clockwise from +x) at recording time t."""
        ts, poses = self.poses
        k = int(np.abs(ts - t).argmin())
        x, y, z, qx, qy, qz, qw = poses[k]
        yaw = np.degrees(np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))
        out = dict(t=round(float(ts[k]), 2), position=rounded([x, y, z]), heading_deg=round(float(yaw), 1),
                   height_above_floor_m=round(float(z - self.scene["floor_z"]), 2))
        place = self.place_of([x, y, z])
        room = self.place_room.get(place)
        if room is not None and room >= 0:
            out["room"] = dict(id=room, name=self.room_names.get(room))
        return out

    def camera(self, i: int) -> np.ndarray:
        return self.lift.pose(int(self.frames[i]["color_ns"])) @ self.lift.tc

    @cached_property
    def lift(self) -> Lift:
        return Lift()
