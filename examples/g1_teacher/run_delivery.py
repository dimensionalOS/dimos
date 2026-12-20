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

"""Plan in stepped Sim2, then grade one uninterrupted six-bottle delivery."""

from __future__ import annotations

import argparse
from collections.abc import Callable, Iterable, Iterator, Mapping, Sequence
from contextlib import ExitStack
from dataclasses import asdict
from hashlib import sha256
import json
from pathlib import Path
import time
from typing import Any

from branch_search import Progress, best_first, plan
from delivery import delivery
from delivery_motion import Follower, Segment, View
from delivery_teacher import Choice, Teacher, options
import numpy as np
from numpy.typing import NDArray
from sonic_branch import Loop
from staged_delivery import APPROACH, Staged, placements

from dimos.autoresearch.artifact import digest
from dimos.evals.environments.lib.packing_score import PackingAudit, _Force
from dimos.robot.unitree.g1.body_reference import BodyTarget

Observer = Callable[[Segment], View]
Request = tuple[int, BodyTarget | None]


def follow(
    targets: Sequence[BodyTarget | None],
    segment: Segment,
    policy: Follower | None,
    observe: Observer,
) -> Iterator[Request]:
    """Evaluate the next reference only after the previous one has been applied."""
    for tick in range(segment.start, segment.stop):
        target = targets[tick]
        if policy is not None and target is not None and target.wrists is not None:
            target = policy.command(tick, target, observe(segment))
        yield tick, target


def apply_requests(
    loop: Loop,
    requests: Iterable[Request],
    record: Callable[[int], None] | None = None,
    audit: PackingAudit | None = None,
) -> str:
    """Issue only normal body requests. Hash every applied control and resulting state."""
    trace = sha256()
    for tick, target in requests:
        if record:
            record(tick)
        loop.step(target, on_substep=audit.observe if audit is not None else None)
        for value in (loop.d.qpos, loop.d.qvel, loop.d.ctrl):
            trace.update(value.tobytes())
    return trace.hexdigest()


def rehearse(
    teacher: Teacher,
    actions: Sequence[Sequence[Choice]],
    budget: int,
    journal: Path,
    staged: Staged | None = None,
    ranked: bool = False,
) -> tuple[tuple[int, ...], dict[tuple[int, ...], str], int]:
    loop = teacher.loop
    start = time.perf_counter_ns()
    hashes: dict[tuple[int, ...], str] = {}
    ticks = 0
    steps = staged.steps if staged else teacher.segments
    observe = staged.observe if staged else teacher.observe
    choices = staged.choices if staged else [range(len(a)) for a in actions]
    with journal.open("w") as out:

        def probe(route: tuple[int, ...]) -> Progress:
            nonlocal ticks
            k = len(route) - 1
            section = steps[k]
            assert loop.tick == section.start
            control = (
                staged.control(route)
                if staged
                else Follower(section, loop.targets, actions[k][route[-1]])
            )
            hashes[route] = apply_requests(loop, follow(loop.targets, section, control, observe))
            ticks += section.stop - section.start
            value, relative = staged.grade(k) if staged else teacher.evaluate(section)
            if staged and ranked:
                value = staged.priority(k, value)
            row = {
                "route": route,
                "state_sha256": hashes[route],
                "progress": value._asdict(),
                "local_m": relative.tolist() if relative is not None else None,
                "wall_s": (time.perf_counter_ns() - start) * 1e-9,
                "ticks": ticks,
            }
            print(json.dumps(row), file=out, flush=True)
            return value

        if ranked:
            # Search preference in units of one seated bottle per stage.
            chosen = best_first(choices, loop.mark, probe, budget=budget, alternative_cost=0.21)
        else:
            chosen = plan(choices, loop.mark, probe, budget=budget)
    return chosen, hashes, ticks


def score(
    loop: Loop,
    segments: Sequence[Segment],
    phase: NDArray[np.str_],
    control: Callable[[int], Follower | None],
    observer: Observer,
    path: Path,
    display: Callable[[], None] | None = None,
) -> dict[str, Any]:
    """Score one continuous execution. Neither the observation nor motion code receives the audit."""
    return score_requests(
        loop,
        segments,
        phase,
        lambda k: follow(loop.targets, segments[k], control(k), observer),
        path,
        display,
    )


def score_requests(
    loop: Loop,
    segments: Sequence[Segment],
    phase: NDArray[np.str_],
    requests: Callable[[int], Iterable[Request]],
    path: Path,
    display: Callable[[], None] | None = None,
) -> dict[str, Any]:
    """Keep simulated time monotonic when the program holds or revisits a reference.

    The reference locates a gesture in the demonstration. Poses, controls, contacts
    and sustained support all use elapsed physical samples, including every retry.
    """
    start = time.perf_counter_ns()
    audit = PackingAudit(loop.m, loop.env.settings.bodies)
    q: list[NDArray[np.float32]] = []
    timeline: list[int] = []

    def record(tick: int) -> None:
        audit.phase = phase[tick]
        q.append(loop.d.qpos.astype(np.float32))
        timeline.append(tick)
        if display:
            display()

    executed = [apply_requests(loop, requests(k), record, audit) for k in range(len(segments))]
    q.append(loop.d.qpos.astype(np.float32))
    stop = time.perf_counter_ns()
    forces = np.asarray(audit._forces)
    loads = np.asarray(audit._loads)
    assert len(forces) == len(timeline) * 10
    result = delivery(loop.env.settings.site, loads, forces, audit.dt)
    lift = timeline.index(segments[-1].ticks["carry"]) * 10
    result.update(
        initial=digest(loop.env.artifacts["initial"]),
        execution_sha256=executed,
        total_ticks=len(timeline),
        wall=(stop - start) * 1e-9,
        carry_height_m=float(loads[lift, 0, 2] - loads[0, 0, 2]),
        handoff_pads_n=forces[lift, _Force.TOTE : _Force.BOTTOM].tolist(),
    )
    np.savez_compressed(
        path,
        q=np.asarray(q),
        ref=np.asarray([*timeline, len(loop.targets)], dtype=np.int32),
        forces=forces[
            :,
            [
                _Force.ROBOT_LOAD,
                _Force.TOTE_SOURCE,
                _Force.TOTE_DESTINATION,
                *range(_Force.TOTE, _Force.BOTTOM),
            ],
        ].astype("f"),
    )
    return result


def run(
    teacher: Teacher,
    case: str,
    initial: Mapping[str, Any],
    out: Path,
    *,
    method: str,
    budget: int,
    actions: Sequence[Sequence[Choice]] | None = None,
    selected: Sequence[int] | None = None,
    observer: Observer,
    display: Callable[[], None] | None = None,
) -> dict[str, Any]:
    """Always execute the entire task, including when a search ran out of probes."""
    loop = teacher.loop
    menu = actions if actions is not None else options()
    loop.reset(initial)
    initial_sha = digest(loop.env.artifacts["initial"])
    t = time.perf_counter_ns()
    chosen: tuple[int, ...] = ()
    hashes: dict[tuple[int, ...], str] = {}
    planning_ticks = 0
    staged = Staged(teacher, menu) if method in ("staged", "ranked") else None
    if method == "search" or staged:
        chosen, hashes, planning_ticks = rehearse(
            teacher, menu, budget, out / f"{case}.jsonl", staged, ranked=method == "ranked"
        )
        loop.reset(initial)
        assert initial_sha == digest(loop.env.artifacts["initial"])
    search_stop = time.perf_counter_ns()
    prefix = len(chosen)
    steps = staged.steps if staged else teacher.segments
    route = tuple(selected) if selected is not None else chosen + (0,) * (len(steps) - prefix)
    indices = tuple(a[i] for a, i in zip(APPROACH, route[::2], strict=True)) if staged else route
    if staged:
        # Rebuild every picker and its handoff from the independent execution.
        staged.handoffs.clear()
        observer = staged.observe

    def controller(k: int) -> Follower | None:
        if method == "replay":
            return None
        if staged:
            return staged.control(route[: k + 1])
        return Follower(teacher.segments[k], loop.targets, menu[k][indices[k]])

    result = score(loop, steps, teacher.phase, controller, observer, out / f"{case}.npz", display)
    for k in range(prefix):
        assert result["execution_sha256"][k] == hashes[route[: k + 1]], (case, k)
    result.update(
        method=method,
        case=case,
        program=indices,
        actions=[asdict(a[i]) for a, i in zip(menu, indices, strict=True)]
        if method != "replay"
        else [],
        probes=len(hashes),
        planning_ticks=planning_ticks,
        prefix_exact=prefix,
        planning_s=(search_stop - t) * 1e-9,
    )
    if staged:
        result["route"] = route
        moves = [placements(k)[j] for k, j in enumerate(route[1::2])]
        result["insertions"] = [asdict(m) if m is not None else None for m in moves]
    (out / f"{case}.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("--split", type=Path, required=True)
    parser.add_argument("--case", nargs="+")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument(
        "--method", choices=("replay", "feedback", "search", "staged", "ranked"), required=True
    )
    parser.add_argument("--budget", type=int, default=39, help="Segment probes per planning run")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    rows = json.loads(args.split.read_bytes())
    with ExitStack() as stack:
        teacher = Teacher(Loop(stack, args.reference), args.reference)
        for name in args.case or rows:
            result = run(
                teacher,
                name,
                rows[name],
                args.output,
                observer=teacher.observe,
                method=args.method,
                budget=args.budget,
            )
            print(json.dumps(result), flush=True)


if __name__ == "__main__":
    main()
