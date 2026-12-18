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

"""Generate bilateral wrist examples from stepped delivery trajectories."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation
from wrist_render import wrist_replay

from dimos.robot.unitree.g1.carry import GRIP_PIVOT_M
from dimos.robot.unitree.g1.pickup_observation import STRIDE


def reaches(
    phase: NDArray[np.str_], decisions: list[dict[str, Any]]
) -> list[tuple[int, NDArray[np.int64]]]:
    """Group by descent, preserving a single active hand across close and insertion."""
    start = np.flatnonzero((phase == "lower") & np.r_[True, phase[:-1] != "lower"])
    result = []
    for a, b in zip(start, np.r_[start, len(phase)][1:], strict=True):
        hands = {d["hand"] for d in decisions if a <= d["tick"] < b and d["phase"] == "lower"}
        (hand,) = hands
        ticks = np.concatenate(
            [a + np.flatnonzero(phase[a:b] == p)[::STRIDE] for p in ("lower", "close", "set")]
        )
        result.append((hand, ticks))
    return result


def labels(batch: dict[str, Any]) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """Horizontal displacement in the current wrist yaw frame, in centimetres."""
    turn = Rotation.from_quat(batch["wrist_true_wxyz"], scalar_first=True)
    pinch = batch["wrist_true_m"] + turn.apply([GRIP_PIVOT_M, 0, 0])
    rpy = turn.as_euler("xyz")
    yaw = Rotation.from_euler("z", rpy[:, 2:3])
    target = yaw.inv().apply(batch["wrist_object_m"] - pinch)[:, :2] * 100
    return rpy, target


def collect(root: Path, manifest: Path, out: Path, *, seed: int, repeats: int) -> None:
    rng = np.random.default_rng(seed)
    plan = json.loads(manifest.read_text())
    batches: list[dict[str, NDArray[Any]]] = []
    with wrist_replay(root) as replay:
        for i, run in enumerate(plan):
            path = Path(run["path"])
            decisions = json.loads(path.with_name("decisions.json").read_text())
            with np.load(path) as trace:
                phase = trace["phase"]
                qpos = trace["qpos"]
            for (hand, ticks), chamber in zip(
                reaches(phase, decisions), run["targets"], strict=True
            ):
                if chamber is None:
                    continue
                augment = run["split"] in ("train", "probe")
                # A geometry variant reuses the recorded wrist kinematics. Both
                # free bodies exchange poses, so the original is never rendered
                # inside the substituted target. No contact is inferred.
                original = chamber
                if augment:
                    chamber = run.get("variant", original)
                replay.select(hand, chamber)
                view = replay.view
                model = view.backend.model
                start = model.jnt_qposadr[model.body_jntadr[view.bottle]]
                # Preserve actual contact and held poses. Perturb only the free
                # object on descent. A probe is a synthetic evaluation only.
                lower = ticks[phase[ticks] == "lower"]
                extra: NDArray[np.int64] = np.repeat(lower, repeats if augment else 0)
                all_ticks = np.r_[ticks, extra]
                q = qpos[all_ticks].copy()
                if original != chamber:
                    original_body = model.body(original.rsplit("/", 1)[0]).id
                    initial = model.jnt_qposadr[model.body_jntadr[original_body]]
                    a, b = slice(start, start + 7), slice(initial, initial + 7)
                    q[:, a], q[:, b] = q[:, b].copy(), q[:, a].copy()
                extent = run.get("perturb_m", 0.027)
                q[len(ticks) :, start : start + 2] += rng.uniform(-extent, extent, (len(extra), 2))
                for j in range(0, len(q), 16):
                    indices = np.arange(j, min(j + 16, len(q)))
                    batch = replay.render(q, indices)
                    rpy, target = labels(batch)
                    frame_ticks = all_ticks[indices]
                    batches.append(
                        dict(
                            rgb=np.stack(
                                [
                                    cv2.resize(image, (80, 60), interpolation=cv2.INTER_AREA)
                                    for image in batch["wrist_rgb"]
                                ]
                            ),
                            rpy=rpy,
                            target=target,
                            in_frame=batch["wrist_in_frame"],
                            source=np.full(len(indices), i),
                            hand=np.full(len(indices), hand),
                            tick=frame_ticks,
                            phase=phase[frame_ticks],
                            augmented=(indices >= len(ticks)) | (chamber != original),
                            chamber=np.repeat(chamber, len(indices)),
                        )
                    )
                print(i, run["split"], chamber, hand, len(q), flush=True)
    data = {name: np.concatenate([b[name] for b in batches]) for name in batches[0]}
    np.savez(out, paths=[r["path"] for r in plan], split=[r["split"] for r in plan], **data)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("manifest", type=Path)
    p.add_argument("examples", type=Path)
    p.add_argument("--seed", type=int, default=4506)
    p.add_argument("--repeats", type=int, default=4)
    args = p.parse_args()
    collect(args.root, args.manifest, args.examples, seed=args.seed, repeats=args.repeats)
