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

"""High-level policy selection and physical branch evaluation for one approach."""

from __future__ import annotations

import argparse
from collections.abc import Callable, Mapping
from contextlib import ExitStack
from hashlib import sha256
import json
from pathlib import Path
import time

from branch_search import search
from grasp import (
    END,
    FINISH,
    GOALS_MM,
    MOVE,
    PROBE,
    START,
    WITHDRAW,
    Array,
    Grasp,
    Policy,
    Tape,
    feedback,
    objective,
    proportional,
    training,
    unchanged,
)
import numpy as np
from privileged_actor import PrivilegedActor
from scipy.spatial.transform import Rotation
from sonic_branch import Loop, benchmark


def compare(
    loop: Loop,
    task: Grasp,
    resume: Callable[[], None],
    out: Path,
    case: str,
    actors: Mapping[str, Path],
    *,
    place: bool,
) -> None:
    initial = sha256(loop.env.artifacts["initial"].read_bytes()).hexdigest()
    stop = WITHDRAW if place else FINISH

    def write(key: str, tape: Tape, start: int) -> None:
        wall = (time.perf_counter_ns() - start) * 1e-9
        np.savez(
            out / f"{case}-{key}.npz", allow_pickle=False, initial=initial, wall_s=wall, **tape
        )
        print("EVALUATED", case, key, wall, flush=True)

    policies: dict[str, Policy] = {"zero": unchanged, "prop": proportional}
    for key, path in actors.items():
        policies[key] = PrivilegedActor.load(path)
    for key, actor in policies.items():
        start = time.perf_counter_ns()
        resume()
        write(key, task.trial(actor, stop), start)

    start = time.perf_counter_ns()
    probes = [feedback(*pair) for pair in GOALS_MM]
    index, planned, scores = search(probes, resume, lambda p: task.trial(p, PROBE), objective)
    tape = task.trial(probes[index], stop)
    for k, value in planned.items():
        np.testing.assert_array_equal(tape[k][: len(value)], value)
    tape.update(winner=np.asarray(index), scores=np.asarray(scores))
    write("direct", tape, start)


def grade(tape: Tape, surface: float, tote: Array) -> dict[str, bool | float]:
    """Two solved pad forces throughout movement and a separate hands-off placement."""
    samples = tape["measured"][MOVE - START - 1 : FINISH - START]
    height = samples[:, 2] - surface
    squeezed = np.asarray((samples[:, 4:6] > 0).all(1))
    high = height > tote[2]
    values: dict[str, bool | float] = dict(
        grasp=bool((high & squeezed).all()),
        final_grasp=bool(high[-1] & squeezed[-1]),
        min_height_m=float(height.min()),
        min_pad_n=float(samples[:, 4:6].min()),
    )
    if "tote" in tape:
        pose = tape["tote"]
        local = (tape["measured"][-1, :3] - pose[:3]) @ Rotation.from_quat(
            pose[3:], scalar_first=True
        ).as_matrix()
        inside = bool(
            (np.abs(local[:2]) < tote[:2] / 2 - 0.005).all() and -0.003 < local[2] < tote[2]
        )
        values.update(inside=inside, placed=bool(inside and tape["free"]))
    return values


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "mode", choices=("benchmark", "collect", "refresh", "compare", "place", "grade")
    )
    parser.add_argument("reference", type=Path)
    parser.add_argument(
        "--branch-tick", type=int, help="Benchmark the entire capture, restoring at this tick."
    )
    parser.add_argument("--split", type=Path)
    parser.add_argument("--case", nargs="+")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--actor", action="append", default=[], metavar="NAME=NPZ")
    args = parser.parse_args()
    if args.mode == "grade":
        site = json.loads((args.reference / "reset.json").read_bytes())["config"]["site"]
        for path in sorted(args.output.glob("*.npz")):
            with np.load(path) as row:
                print(
                    json.dumps(
                        {
                            "trial": path.stem,
                            **grade(
                                dict(row), site["source"]["height"], np.asarray(site["tote_m"])
                            ),
                        }
                    )
                )
        return
    with ExitStack() as stack:
        loop = Loop(stack, args.reference)
        if args.mode == "benchmark":
            print(json.dumps(benchmark(loop, args.reference, branch_tick=args.branch_tick)))
            return
        actors = {name: Path(path) for name, path in (token.split("=", 1) for token in args.actor)}
        task = Grasp(loop, args.reference)
        rows = json.loads(args.split.read_bytes())
        out = args.output
        out.mkdir(exist_ok=True, parents=True)
        for case in args.case or rows:
            loop.reset(rows[case])
            loop.advance(START)
            restore = loop.mark()
            if args.mode in ("compare", "place"):
                compare(loop, task, restore, out, case, actors, place=args.mode == "place")
                continue
            policies: dict[str, Policy]
            if args.mode == "collect":
                policies = dict(training(int(case[-2:]) + 100 * int(case.startswith("valid"))))
            else:
                policies = {key: PrivilegedActor.load(path) for key, path in actors.items()}
            for name, policy in policies.items():
                restore()
                np.savez(
                    out / f"{case}-{name}.npz",
                    allow_pickle=False,
                    initial=sha256(loop.env.artifacts["initial"].read_bytes()).hexdigest(),
                    **task.trial(policy, END),
                )


if __name__ == "__main__":
    main()
