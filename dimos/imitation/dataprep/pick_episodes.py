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

"""Cut pick episodes out of a long arm recording that has no episode markers.

Made for the xArm6 bar-sort recordings: a planner looks at the pile (the arm
stands still), moves to a bar, closes the gripper, waits, and lifts. One pick
episode runs from the moment the arm leaves that still pose to a short time
after the lift starts. A pick is a miss when the gripper closes all the way
(nothing between the fingers) or opens again before the episode ends.

Each recording becomes its own LeRobot dataset (DataPrep takes one source).

The action is the measured arm joints with the *commanded* gripper. The planner
closes with a 0.85 command and the fingers stop on the bar at ~0.5-0.7; a policy
trained on the measured width commands ~0.6 and never squeezes. The arm keeps
its measured joints (the commands lead them by up to ~5 degrees while moving).
Each action is the target for the next frame: arm one frame ahead, gripper
command as of then. DataPrep reads one stream per feature, so each recording is
copied under ``--work`` with an extra ``action_next`` stream holding that action.

``--score`` grades recorded policy rollouts with the same grasp detection: a
grasp counts as picked when the gripper still holds something after the arm
moves on, whichever bar it took and however long it took.

    python -m dimos.imitation.dataprep.pick_episodes REC_DIR_OR_DB... --output OUT
    python -m dimos.imitation.dataprep.pick_episodes REC... --output OUT --dry-run
    python -m dimos.imitation.dataprep.pick_episodes ROLLOUT_REC... --score
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import json
from pathlib import Path
import shutil
import sqlite3

import numpy as np

from dimos.imitation.dataprep.formats.lerobot.adapter import run_lerobot_dataprep
from dimos.imitation.dataprep.schema import (
    DataPrepConfig,
    EpisodeExtractor,
    FeatureSpec,
    OutputConfig,
    QualityConfig,
    RecordingSchema,
    SyncConfig,
)
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.JointState import JointState

JOINTS = [f"arm/joint{i}" for i in range(1, 7)] + ["arm/drive_joint"]
STATE_STREAM = "coordinator_joint_state"
COMMAND_STREAM = "coordinator_joint_command"
ACTION_STREAM = "action_next"  # written by with_action_stream
ACTION_LEAD_S = 1 / 15  # one dataset frame: an action is the target for the next frame
TASK = "pick up the easiest bar from the pile"

# xArm gripper drive_joint: higher = more closed. ~0.29-0.35 open for a grasp,
# ~0.53-0.72 closed on a bar, ~0.85 closed on nothing.
CLOSING = 0.45  # crossing this upward = a grasp attempt
OPEN = 0.42  # back below this after closing = the gripper let go
EMPTY = 0.83  # at or above this = closed on nothing
STILL_RAD_S = 0.01  # max joint speed that counts as standing still
LOOK_MIN_S = 2.0  # the look/choose pause before a pick lasts at least this long
SETTLE_S = 1.8  # the planner waits this long after closing
LIFT_S = 2.5  # keep this much of the lift
SLIP = 0.10  # the gripper closing this much more during the lift = the bar is slipping
MAX_S = 15.0  # a longer pick is not a normal planner cycle
ALIGN_MS = 35.0  # max time between a 15 Hz frame and the samples matched to it


LIFT_RAD = 0.05  # the arm moving at least this much after the settle = it lifted


@dataclass
class Pick:
    start_ts: float
    close_ts: float
    end_ts: float
    grip_settled: float
    grip_end: float
    held: bool  # a training episode: picked up and a normal planner cycle
    picked: bool = False  # still holding something after lifting; any bar, any timing


def find_picks(store: SqliteStore, stream: str = "coordinator_joint_state") -> list[Pick]:
    """Find grasp attempts from the measured joints and gripper."""
    states = list(store.stream(stream, JointState))
    names = list(states[0].data.name)
    cols = [names.index(j) for j in JOINTS]
    t = np.array([s.ts for s in states])
    p = np.array([s.data.position for s in states], dtype=float)[:, cols]
    q, g = p[:, :6], p[:, 6]

    ahead = np.searchsorted(t, t + 0.2).clip(max=len(t) - 1)
    speed = np.abs(q[ahead] - q).max(1) / np.maximum(t[ahead] - t, 1e-3)
    still = speed < STILL_RAD_S

    # stretches where the arm stands still for at least LOOK_MIN_S
    pauses: list[tuple[int, int]] = []
    i = 0
    while i < len(t):
        if still[i]:
            j = i
            while j + 1 < len(t) and still[j + 1]:
                j += 1
            if t[j] - t[i] >= LOOK_MIN_S:
                pauses.append((i, j))
            i = j + 1
        else:
            i += 1

    picks: list[Pick] = []
    i = 1
    while i < len(g):
        if g[i - 1] < CLOSING <= g[i]:
            c = i
            while c > 0 and g[c - 1] < g[c] and g[c] > OPEN - 0.05:
                c -= 1  # back to where the close started
            before = [pause for pause in pauses if t[pause[1]] < t[c] - 0.5]
            a = before[-1][1] if before else 0
            k = min(int(np.searchsorted(t, t[c] + SETTLE_S)), len(t) - 1)
            m = k
            while m < len(t) - 1 and still[m] and t[m] < t[k] + 3.0:
                m += 1  # the lift starts
            e = min(int(np.searchsorted(t, t[m] + LIFT_S)), len(t) - 1)
            let_go = bool((g[k : e + 1] < OPEN).any())
            slipped = g[e] - g[k] > SLIP
            normal = bool(t[e] - t[a] <= MAX_S)
            gripping = bool(g[k] < EMPTY and g[e] < EMPTY and not (let_go or slipped))
            lifted = bool(np.abs(q[e] - q[k]).max() >= LIFT_RAD)
            picks.append(
                Pick(
                    float(t[a]),
                    float(t[c]),
                    float(t[e]),
                    float(g[k]),
                    float(g[e]),
                    held=gripping and normal,
                    picked=gripping and lifted,
                )
            )
            while i < len(g) and g[i] > OPEN:
                i += 1
        i += 1
    return picks


def with_action_stream(db: Path, work: Path) -> Path:
    """Copy a recording into ``work`` (once) and add the ``action_next`` stream.

    One sample per measured joint state at time t: the measured arm joints at
    t + ACTION_LEAD_S (interpolated) and the last gripper command at or before
    t + ACTION_LEAD_S. The runtime sends a chunk's first action one step after
    the current state, so an action equal to the current state would hold the
    arm still for a step. States with no command yet, or no state a step
    later, get no sample.
    """
    out = work / db.parent.name / "memory.db"
    if not out.exists():
        out.parent.mkdir(parents=True, exist_ok=True)
        tmp = out.with_name("memory.db.partial")
        shutil.copyfile(db, tmp)
        tmp.rename(out)
    with sqlite3.connect(f"file:{out}?mode=ro", uri=True) as con:
        tables = {row[0] for row in con.execute("select name from sqlite_master")}
    if ACTION_STREAM in tables:
        return out
    with SqliteStore(path=str(out)) as store:
        states = sorted(store.stream(STATE_STREAM, JointState), key=lambda o: o.ts)
        commands = sorted(store.stream(COMMAND_STREAM, JointState), key=lambda o: o.ts)
        t = np.array([state.ts for state in states])
        names = list(states[0].data.name)
        arm = np.array([state.data.position for state in states], dtype=float)[
            :, [names.index(j) for j in JOINTS[:6]]
        ]
        grip_t, grip = [], []
        for command in commands:
            if JOINTS[6] in command.data.name:
                grip_t.append(command.ts)
                grip.append(command.data.position[list(command.data.name).index(JOINTS[6])])
        ahead = t + ACTION_LEAD_S
        arm_ahead = np.stack([np.interp(ahead, t, arm[:, j]) for j in range(6)], axis=1)
        last = np.searchsorted(np.array(grip_t), ahead, side="right") - 1
        target = store.stream(ACTION_STREAM, JointState, codec="lcm")
        for i in np.flatnonzero((last >= 0) & (ahead <= t[-1])):
            position = [*map(float, arm_ahead[i]), float(grip[last[i]])]
            target.append(JointState(ts=t[i], name=JOINTS, position=position), ts=float(t[i]))
    return out


def pick_config(
    db: Path, ranges: list[tuple[float, float]], output: Path, task: str, shape: tuple[int, ...]
) -> DataPrepConfig:
    state = FeatureSpec(
        stream=STATE_STREAM,
        field="position",
        dtype="float32",
        shape=(len(JOINTS),),
        names=JOINTS,
    )
    return DataPrepConfig(
        source=str(db),
        output=OutputConfig(
            format="lerobot",
            path=output,
            metadata={
                "robot": "xarm6",
                "repo_id": f"local/{output.name}",
                "default_task_label": task,
            },
        ),
        recording_schema=RecordingSchema(
            name="xarm6-bar-sort-picks",
            robot_type="xarm6",
            episodes=EpisodeExtractor(extractor="ranges", ranges=ranges),
            observation={
                "wrist": FeatureSpec(
                    stream="color_image",
                    field="data",
                    dtype="video",
                    shape=shape,
                    names=["height", "width", "channels"],
                ),
                "state": state,
            },
            action={"action": state.model_copy(update={"stream": ACTION_STREAM}, deep=True)},
            # the camera and joint streams jitter by 20-25 ms at times: allow half a frame
            sync=SyncConfig(anchor="wrist", rate_hz=15.0, tolerance_ms=ALIGN_MS),
            quality=QualityConfig(max_alignment_error_ms=ALIGN_MS),
        ),
    )


def _db(path: Path) -> Path:
    return path / "memory.db" if path.is_dir() else path


def score(recordings: list[Path]) -> None:
    """Print each grasp of a policy rollout: a pick when it still holds a bar after lifting."""
    attempts = picked = 0
    for recording in recordings:
        db = _db(recording)
        picks = find_picks(SqliteStore(path=str(db), read_only=True))
        print(f"{db.parent.name if db.name == 'memory.db' else db.stem}: {len(picks)} grasps")
        for n, p in enumerate(picks, 1):
            print(
                f"  #{n:2d} grip {p.grip_settled:.3f} -> {p.grip_end:.3f} "
                f"{'PICKED' if p.picked else 'MISS'}"
            )
        attempts += len(picks)
        picked += sum(p.picked for p in picks)
    print(f"picked {picked} of {attempts} grasps")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("recordings", nargs="+", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument(
        "--work",
        type=Path,
        help="where to copy recordings with the action stream (default: OUT/.work)",
    )
    parser.add_argument("--task", default=TASK)
    parser.add_argument("--dry-run", action="store_true", help="only list the picks")
    parser.add_argument(
        "--score", action="store_true", help="score policy rollouts: picks held after lifting"
    )
    args = parser.parse_args()
    if args.score:
        score(args.recordings)
        return
    if args.output is None:
        parser.error("--output is required unless --score")

    args.output.mkdir(parents=True, exist_ok=True)
    summary = {}
    for recording in args.recordings:
        db = _db(recording)
        name = db.parent.name if db.name == "memory.db" else db.stem
        store = SqliteStore(path=str(db), read_only=True)
        picks = find_picks(store)
        held = [p for p in picks if p.held]
        summary[name] = [asdict(p) for p in picks]
        print(f"{name}: {len(picks)} grasps, {len(held)} held")
        for n, p in enumerate(picks, 1):
            print(
                f"  #{n:2d} {p.end_ts - p.start_ts:5.1f}s grip {p.grip_settled:.3f}"
                f" -> {p.grip_end:.3f} {'held' if p.held else 'MISS'}"
            )
        if args.dry_run or not held:
            continue
        shape: tuple[int, ...] = tuple(
            next(iter(store.stream("color_image", Image))).data.data.shape
        )
        ranges = [(p.start_ts, p.end_ts) for p in held]
        source = with_action_stream(db, args.work or args.output / ".work")
        path = run_lerobot_dataprep(
            pick_config(source, ranges, args.output / name, args.task, shape)
        )
        print(f"  -> {path}")
    (args.output / "picks.json").write_text(json.dumps(summary, indent=1))


if __name__ == "__main__":
    main()
