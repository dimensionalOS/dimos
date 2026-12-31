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

"""``dimos evals compare``: what a change broke or fixed, and whether the setup moved as well.

Whether a case passed is its own scorer's word. The recordings add what a score cannot say: whether
its readings count, where objects were before the robot moved, and what moved after it stopped.
"""

from __future__ import annotations

from collections import Counter, defaultdict
from collections.abc import Iterable, Sequence
from contextlib import suppress
from dataclasses import dataclass, field
from enum import Enum
import hashlib
from itertools import chain, combinations, pairwise, product
import json
import math
import os
from pathlib import Path
import random
import re
import tempfile
from typing import Any

import numpy as np
from numpy.typing import NDArray

from dimos.constants import STATE_DIR
from dimos.evals.environments.lib.recorded_poses import checked_records, is_finite_pose
from dimos.evals.environments.live import LiveEnvironmentConfig
from dimos.evals.types import OperatorAnswer
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat

Shift = tuple[float, float]  # mm and degrees
Times = NDArray[np.float64]
Manifests = dict[Path, dict[str, Any]]
Results = dict[str, dict[str, Any]]
SAME_PLACE = 1.0, 1.0  # two starts closer than this are the same, whatever the task
SAME = "Every tracked object started within 1 mm and 1 degree of its place in the other run."
TREMBLE = 4.0, 10.0  # in a second; a gripped part does up to 2.5 mm and 7.5 degrees in simulation
CREEP_RAD = 0.002  # in a second; that moves the hand by a millimetre or two
SETTLE_S = 1.0  # a part that drops as the robot stops lies still by then; older readings are old
MOVE_WINDOW_S = 0.25  # long enough to tell a slow joint from a noisy one
LABEL_PX = 32  # above each picture
JOINTS = "coordinator_joint_state"
WAIT = "Leave the motion alone until then"
CHANCE = "One run of each cannot rule out chance"
NO_CASE = (
    "Safe to keep the change? Cannot tell: the runs have no case in common, as with another suite "
    "or renamed cases."
)
CHECK_PHOTOS = "see in the photos if the camera or the light changed. The objects do not show it."
SIDES = "the start, BEFORE on the left and AFTER on the right"
UNSAVED = "could not be saved in"
DIRTY = "Code had uncommitted changes, which are not compared."
SPLITS = 200_000  # ways to sort several runs into before and after; all of them up to 10 of each


class Group(Enum):
    """What became of a case, what the first line answers then, and what it calls such cases."""

    BROKE = "BROKE", "Not yet", "broke"
    HELPED = "NEEDED HELP", "Not yet", "needed help"
    UNMEASURED = "COULD NOT BE MEASURED", "Cannot tell yet", "could not be measured"
    UNSURE = "PASSED, CAUSE UNKNOWN", "Cannot tell yet", "passed this time"
    FAILS = "STILL FAILS", "Nothing broke", "still missed"
    STILL_HELPED = "FINISHED WITH HELP", "Nothing broke", "finished with help"
    APART = "PASSED BOTH TIMES, NOT COMPARABLE", "Nothing broke", "could not be compared"
    FIXED = "FIXED", "Nothing broke", ""
    UNCHANGED = "PASSED BOTH TIMES", "Nothing broke", ""


ATTACHED = "its recording covers more than this case (attach=True)"
STILL = "no joint of the robot moved"
WAS_STILL = "NO JOINT OF THE ROBOT MOVED IN THE EARLIER RUN"
MOVED = "SETUP CHANGED BETWEEN RUNS"
UNSEEN = "CANNOT TELL WHETHER THE SETUP CHANGED"
LATE = "SOMETHING MOVED AFTER THE ROBOT STOPPED"
COUNTED = tuple(group for group in Group if group.value[2])
SETUP = Group.BROKE, Group.HELPED, Group.UNSURE, Group.APART
CAVEATS = {  # what the first line adds for whoever reads no further, and to which counts
    STILL.upper(): (STILL, COUNTED),
    WAS_STILL: (f"{STILL} in the earlier run", COUNTED),
    MOVED: ("the setup changed", SETUP),
    UNSEEN: ("the setup could not be checked", SETUP),
    LATE: ("something moved after the robot stopped", (Group.UNSURE,)),
}


@dataclass
class _Side:
    """How one run of a case ended, and what its recording adds."""

    outcome: str  # as saved; empty without a result
    said: str
    fix: str = ""  # what to do when that says nothing about the robot
    graded: list[str] = field(default_factory=list)  # the objects the score was read from
    seen: set[str] = field(default_factory=set)  # every object with a reading
    start: dict[str, Transform] = field(default_factory=dict)  # just before the robot moved
    gap: str = ""  # why there is no start
    moved: bool | None = False  # None if damaged joint readings could be hiding motion
    late: list[str] = field(default_factory=list)  # what moved after the robot stopped
    views: dict[str, NDArray[Any]] = field(default_factory=dict)  # each camera at the start
    skipped: set[str] = field(default_factory=set)  # streams with bad samples we could do without

    def needs(self, missing: set[str]) -> bool:
        return bool(missing.intersection(self.graded) if self.graded else missing - self.skipped)


def _exclude(case_id: str, rows: Results, notes: list[str], omitted: list[str]) -> bool:
    """Report which objects each grader reached. Only conflicting lift targets rule out a case."""
    graded: defaultdict[str, list[str]] = defaultdict(list)
    targets: defaultdict[str, set[float]] = defaultdict(set)
    ends: defaultdict[str, list[float]] = defaultdict(list)
    for name, row in rows.items():
        if (bodies := row.get("graded_bodies")) is not None:
            graded[" and ".join(sorted(set(bodies))) or "no objects"].append(name)
        if (lift := row.get("lift")) and lift.get("body") and lift.get("by_m") is not None:
            targets[lift["body"]].add(lift["by_m"])
            if (end := lift.get("end_m")) is not None:
                ends[lift["body"]].append(end)
    if len(graded) > 1:
        parts = [f"{', '.join(runs)} graded {what}" for what, runs in graded.items()]
        notes.append(f"For {case_id}, {', while '.join(parts)}.")
    # Ignore subtraction roundoff only if it cannot change which lifts earn full credit.
    different = []
    for body, heights in targets.items():
        low, high = min(heights), max(heights)
        if high - low > 1e-15 or any(low <= end < high for end in ends[body]):
            different.append(body)
    if different:
        omitted.append(f"Left out {case_id} because lift targets differ for {_names(different)}.")
    return bool(different)


def _headline(answer: str, omitted: list[str], detail: str = "") -> str:
    if omitted and answer.startswith("Nothing broke"):
        answer = "Cannot tell"
    return " ".join([f"Safe to keep the change? {answer}.{detail}", *omitted])


def compare_runs(before: Path, after: Path) -> str:
    """What changed between two run folders, broken cases first."""
    before, after = before.resolve(), after.resolve()
    if before == after:
        raise ValueError("BEFORE and AFTER are the same folder")
    manifests, mismatch = _manifests([before, after], pair=True)
    if mismatch:
        return mismatch
    runs = [_load(run, manifests, pair=True) for run in (before, after)]
    changed = _changes(manifests, before, after)
    if not runs[0].keys() & runs[1].keys():
        return f"{NO_CASE}\n{changed}"
    # Cases that share a finding and what to do about it are told together.
    groups: dict[Group, dict[tuple[str, ...], dict[str, Any]]] = {group: {} for group in Group}
    caveats: defaultdict[str, Counter[str]] = defaultdict(Counter)
    photos = STATE_DIR / "evals" / "compare" / _file_name([before], [after])
    labeled = dict(zip(_run_names([before, after]), runs, strict=True))
    notes: list[str] = []
    omitted: list[str] = []
    for number, case_id in enumerate(runs[0] | runs[1], 1):
        rows = {name: run.get(case_id, {}) for name, run in labeled.items()}
        old, new = rows.values()
        loss = old.get("passed") is True and new.get("passed") is False
        earlier, later = (_side(row, saved_loss=loss) for row in rows.values())
        if not (earlier.fix or later.fix) and _exclude(case_id, rows, notes, omitted):
            continue
        group, said = _compare(earlier, later)
        head = "".join(said[""][:1])
        look = earlier.outcome != later.outcome or head in (MOVED, UNSEEN)
        if look and group != Group.UNCHANGED and earlier.views and later.views:
            # The number keeps apart what looks the same as a file name, and sorts like the suite.
            name = re.sub(r"[^\w.-]", "_", case_id)
            said["Photos:"] = _save_photo(photos / f"{number:03}_{name}.png", earlier, later)
        groups[group].setdefault((head, *said["Next:"]), {})[case_id] = said
        caveat, concerns = CAVEATS.get(head, ("", ()))
        if group in concerns:
            caveats[group.value[1]][caveat] += 1

    counts = {group: sum(map(len, blocks.values())) for group, blocks in groups.items()}
    if not any(counts.values()):
        return "\n".join([_headline("Cannot tell", omitted), *notes, changed])
    answer = next(group.value[1] for group in Group if counts[group])
    named = [group for group in COUNTED if counts[group] and group.value[1] == answer]
    total = sum(counts[group] for group in named)
    found = _names([f"{counts[group]} {group.value[2]}" for group in named])
    reasons = caveats[answer].items()
    caveat = _names([why + f" in {count}" * (count < total) for why, count in reasons])
    fine = answer == "Nothing broke"
    first, second = (", but ", ": ") if fine else (": ", ", but ")
    answer += first * bool(found) + found + second * bool(caveat) + caveat
    chance = f" {CHANCE}." if fine or counts[Group.BROKE] else ""
    report = [_headline(answer, omitted, chance)]
    one, other = (_began(run, cases) for run, cases in zip((before, after), runs, strict=True))
    if one[:1] == other[:1] and one > other:  # both a time, or both a name
        report.insert(0, "BEFORE is the newer run. If you swapped them, broke and fixed swap too.")
    totals = (f"{group.value[0].lower()}: {count}" for group, count in counts.items() if count)
    report += [" | ".join(totals), changed, *notes]
    for group, blocks in groups.items():
        if blocks and group != Group.UNCHANGED:
            lines = [line for cases in blocks.values() for line in _block(cases)]
            report += [group.value[0], *lines, ""]
    return "\n".join(report).rstrip()


def compare_repeats(before: list[Path], after: list[Path]) -> str:
    """Whether the runs after a change pass more or less often than chance explains."""
    before, after = ([run.resolve() for run in side] for side in (before, after))
    runs = before + after
    if len(set(runs)) < len(runs):
        raise ValueError("a run was named twice")
    manifests, mismatch = _manifests(runs)
    if mismatch:
        return mismatch
    names = dict(zip(runs, _run_names(runs), strict=True))
    loaded = {run: _load(run, manifests) for run in sorted(runs)}
    everywhere = [id_ for id_ in loaded[runs[0]] if all(id_ in cases for cases in loaded.values())]
    changed = _repeat_changes(before, after, names, manifests)
    if not everywhere:
        return f"{NO_CASE}\n{changed}"
    counted: list[dict[Path, bool | None]] = []  # for each case, whether a run passed it, if known
    enough: list[dict[Path, bool | None]] = []  # the cases that three runs completed on each side
    left: defaultdict[str, list[str]] = defaultdict(list)  # the cases that do not count, by reason
    first: list[bool] = []
    last: list[bool] = []
    idle: list[str] = []  # the misses of a robot that did nothing
    blind: defaultdict[str, list[str]] = defaultdict(list)  # the cases without a common setup
    drop, look = 0.0, ""
    notes: list[str] = []
    omitted: list[str] = []
    for case_id in everywhere:
        sides = {run: _side(cases[case_id], repeated=True) for run, cases in loaded.items()}
        completed = {run for run, side in sides.items() if not side.fix}
        rows = {names[run]: loaded[run][case_id] for run in runs if run in completed}
        if _exclude(case_id, rows, notes, omitted):
            continue
        usual, uncertain = _usual_start([*sides.values()])
        # Not the robot's pass, unless the task takes no motion at all, as a question does.
        may_move = any(side.moved is not False for side in sides.values())
        passed: dict[Path, bool | None] = {}
        for run, side in sides.items():
            if side.skipped and not side.fix:
                notes.append(f"For {case_id}, {names[run]} {side.said}.")
            good, still = side.outcome == "passed", side.gap == STILL
            doubts = [STILL] * (still and may_move) + side.late
            why = side.said if side.fix else _names(doubts) if good else ""
            if still and may_move and not why:  # a miss wherever the objects were
                idle.append(f"{names[run]} ({case_id})")
            elif not why and (lacks := usual.keys() - side.start.keys()):
                if side.gap or side.needs(lacks):
                    why = side.gap or f"{_names(sorted(lacks))} not seen before the robot moved"
            if not why and (shifts := _shifts(usual, side.start)):
                why = f"{_names([*shifts.values()])} from the usual place"
            passed[run] = None if why else good
            if why:
                left[f"{names[run]}, {why}"].append(case_id)
        counted.append(passed)
        if all(len(completed.intersection(group)) >= 3 for group in (before, after)):
            enough.append(passed)
        kept = {run for run, ok in passed.items() if ok is not None}
        earlier, later = ([sides[run] for run in group if run in kept] for group in (before, after))
        # Even an unanswered question records an explicit null. A missing result does not.
        no_robot = all(cases[case_id].get("recording", "") is None for cases in loaded.values())
        spares: set[str] = set()
        if not no_robot and (why := uncertain or _setup_gap(earlier, later, spares)):
            blind[why].append(case_id)
        elif spares:
            notes.append(f"For {case_id}, some {_names(sorted(spares))} starts were not measured.")
        was, now = ([side.outcome == "passed" for side in group] for group in (earlier, later))
        if not was or not now:
            left["no results that count on both sides"].append(case_id)
            continue
        first += was
        last += now
        if (fell := sum(was) / len(was) - sum(now) / len(now)) > drop:
            drop, look = fell, f"Check {case_id} first: {_counts(was, now)}."

    if not counted:
        return "\n".join([_headline("Cannot tell", omitted), *notes, changed])
    verdict, reason = _judge(counted, before)
    if len(enough) < len(counted) and (not enough or _judge(enough, before)[0] != verdict):
        verdict, reason = "", "Each case must be completed in at least three runs on each side."
    doubt = ", but the setup could not be compared" * bool(blind)
    answer = "Cannot tell yet"
    if verdict:
        found = f"{verdict} by more than chance"
        answer = f"{answer}: {found}{doubt}" if doubt else found.capitalize()
    elif last and all(last) and not left:
        answer = f"Nothing broke{doubt}"
    elif blind:
        answer += ": the setup could not be compared"
    counts = _counts(first, last) if first else "No case has results that count on both sides"
    report = [_headline(answer, omitted, f" {counts}."), reason]
    older, newer = ([_began(run, loaded[run]) for run in side] for side in (before, after))
    if len({began[:1] for began in older + newer}) == 1 and min(older) > max(newer):
        report.insert(0, "BEFORE is newer. Check which runs came before the change.")
    if idle:
        report.append(f"{STILL.capitalize()} in these misses: {_names(idle)}.")
    if look and len(counted) > 1:
        report.append(look)
    report += [changed, *notes]
    for title, whys in (("The setup could not be compared", blind), ("Left out", left)):
        report += [f"{title}: {why} ({_names(ids)})." for why, ids in whys.items()]
    if extra := [case for case in dict.fromkeys(chain(*loaded.values())) if case not in everywhere]:
        report.append(f"Not in every run, so not compared: {_names(extra)}.")
    return "\n".join(report)


def _judge(cases: list[dict[Path, bool | None]], before: list[Path]) -> tuple[str, str]:
    """Whether the runs after the change did better or worse than chance explains, and why.

    If the change did nothing, any of the runs could have come before it. So this counts in how
    many ways to sort them into before and after the gap in passes is as large. Whole runs are
    sorted, since a bumped camera spoils every case of a run.
    """
    size, total = len(before), len(cases[0])
    # What does not count (None) is counted against a verdict, so that none can come from it.
    missing = any(None in case.values() for case in cases)
    against = ", counting what was left out against it" if missing else ""
    ways, sample = math.comb(total, size), ""
    earlier = set(before)
    later = cases[0].keys() - earlier
    for verdict, change, lower in (("better", "gain", earlier), ("worse", "loss", later)):
        size = len(lower)
        passes = {
            run: sum((run in lower) if (known := case[run]) is None else known for case in cases)
            for run in cases[0]
        }
        values, real = list(passes.values()), sum(passes[run] for run in lower)
        if real * total >= sum(values) * size:
            continue  # no gain, or no loss
        splits: Iterable[Sequence[int]] = combinations(values, size)
        if ways > SPLITS:  # the real one, and others at random
            draw, ways, sample = random.Random(0), SPLITS, "random "
            # Sample the same side in the same order after swapping sides or renaming folders.
            values.sort()
            splits = chain([[real]], (draw.sample(values, size) for _ in range(ways - 1)))
        as_large = sum(passed <= real for passed in map(sum, splits))
        if 20 * as_large <= ways:
            frequency = f"{as_large:,} of {ways:,} {sample}ways"
            sorts = f"{frequency} to sort these runs into before and after"
            return verdict, f"As large a {change} comes up in only {sorts}{against}."
    more = "To find out, make more new runs and compare only those."
    return "", f"This can be chance{against}. {more}"


def _setup_gap(before: list[_Side], after: list[_Side], spares: set[str]) -> str:
    """The usual place can exclude outliers, but closeness to it is not transitive."""
    bodies = {body for side in before + after for body in chain(side.seen, side.graded, side.start)}
    for when, group in (("before", before), ("after", after)):
        if not group:
            return f"no matching start was measured {when} the change"
        if all(side.gap == STILL for side in group):
            return f"{STILL} {when} the change"
        for side in group:
            missing = bodies - side.start.keys()
            if not side.start or side.needs(missing):
                what = f"some starts of {_names(sorted(missing))}" if missing else "starts"
                return f"{what} were not measured {when} the change"
            spares.update(missing)
    for earlier, later in product(before, after):
        if earlier.start.keys().isdisjoint(later.start):
            return "some runs have no object in common at the start"
        if moved := _shifts(earlier.start, later.start):
            return f"{_names(sorted(moved))} started in different places"
    return ""


def _usual_start(sides: list[_Side]) -> tuple[dict[str, Transform], str]:
    """Where each object usually started and which positions remain uncertain."""
    # A robot that did nothing missed wherever the objects were.
    active = [side for side in sides if side.gap != STILL]
    # An unknown operator answer can still show the start. A failed reading cannot.
    starts = [side.start for side in active if side.start and not (side.fix and side.outcome)]
    if not starts:
        gap = next((side.gap for side in active if side.gap), "")
        missing = "no object was seen before the robot moved" if any(s.seen for s in active) else ""
        return {}, gap or missing or (STILL if len(active) < len(sides) else "")
    usual: dict[str, Transform] = {}
    doubts = []
    seen = Counter(body for side in active for body in side.seen)
    for body in dict.fromkeys(chain(*starts, *(side.graded for side in active), sorted(seen))):
        places = [{body: start[body]} for start in starts if body in start]
        alike = [sum(not _shifts(place, other) for other in places) for place in places]
        most = max(alike, default=0)
        if 2 * most > len(active):  # an unknown start is not at this place
            # If several places have as many, the names of the runs must not choose.
            ties = (place[body] for place, n in zip(places, alike, strict=True) if n == most)
            usual[body] = max(ties, key=lambda p: (p.translation.to_tuple(), p.rotation.to_tuple()))
        elif any(count < len(places) for count in alike):
            doubts.append(f"{body} started in different places")
        elif seen[body] > 1 or any(body in side.graded for side in active):
            if any(s.needs({body}) for s in active if body not in s.start):
                doubts.append(f"few runs show where {body} started")
    if not usual and not doubts:
        return {}, "no object was seen at the start of most runs"
    return usual, _names(doubts)


def _counts(was: list[bool], now: list[bool]) -> str:
    return f"{sum(was)} of {len(was)} passed before, {sum(now)} of {len(now)} after"


def save_answer(before: list[Path], after: list[Path], report: str) -> None:
    """Save the report next to the last run, for a viewer that shows these runs."""
    before, after = ([run.resolve() for run in side] for side in (before, after))
    runs, cut = before + after, len(before)
    # Others may read it, on other computers.
    texts = report, *map(str, runs), *_run_names(runs)
    report, *names = (text.replace(str(Path.home()), "~") for text in texts)
    folders, names = names[: len(runs)], names[len(runs) :]
    lines = report.splitlines()
    answer = " ".join(lines[: 1 + lines[0].startswith("BEFORE")])  # with the warning about a swap
    path = after[-1].parent / "compare" / f"{_file_name(before, after)}.json"
    path.parent.mkdir(exist_ok=True)
    saved = {"before": names[:cut], "after": names[cut:], "folders": folders}
    with tempfile.TemporaryDirectory(dir=path.parent) as folder:
        partial = Path(folder) / "answer.tmp"
        partial.write_text(json.dumps(saved | {"answer": answer, "report": report}))
        partial.replace(path)  # at once, so that nobody reads half an answer


def _run_names(runs: list[Path]) -> list[str]:
    """What a viewer calls them. Another benchmark can give all runs one name: then, whole paths."""
    names = [run.name for run in runs]
    return names if len({*names}) == len(names) else [str(run) for run in runs]


def _file_name(before: list[Path], after: list[Path]) -> str:
    """The name of what is saved about these runs, also if other runs have the same names."""
    # Keep existing pairs and their photos. Encode both lists so paths can contain separators.
    if len(before) == len(after) == 1 and "\n" not in str(before[0]) + str(after[0]):
        key = f"{before[0]}\n{after[0]}"
    else:
        key = json.dumps((before, after), default=str)
    tag = hashlib.sha256(key.encode()).hexdigest()[:8]
    return f"{before[0].name}_{after[-1].name}_{tag}"


def _block(cases: dict[str, dict[str, list[str]]]) -> list[str]:
    """Cases that share an explanation, and the explanation once."""
    lines = [f"  {', '.join(cases)}"]
    for label in ("", "Before:", "After:", "Photos:", "Next:"):
        holds: dict[str, list[str]] = {}
        for case_id, said in cases.items():
            for text in said.get(label, ()):
                holds.setdefault(text, []).append(case_id)
        if label == "Photos:" and len(holds) > 2:
            folder = next(str(Path(text).parent) for text in holds if text.endswith(".png"))
            each = {f"{SIDES}, one for each case": holds[SIDES], folder: holds[SIDES]}
            holds = each | {text: ids for text, ids in holds.items() if text.startswith(UNSAVED)}
        for index, (text, ids) in enumerate(holds.items()):
            only = "" if len(ids) == len(cases) else f" ({', '.join(ids)})"
            lines.append(f"    {'' if index else label:{8 * bool(label)}}{text}{only}")
    return lines


def _suite(source: dict[str, Any]) -> str | None:
    return source.get("path" if source.get("kind") == "vqa_dataset" else "value")


def _manifests(runs: list[Path], *, pair: bool = False) -> tuple[Manifests, str]:
    """Check all known suites before comparing settings or even matching case IDs."""
    manifests: Manifests = {}
    sources = []
    hashes: list[dict[str, str]] = []
    invalid = None
    for run in runs:
        try:
            manifest = json.loads((run / "manifest.json").read_text())
        except FileNotFoundError:
            continue
        except ValueError as error:
            raise ValueError(f"cannot read manifest.json in {run}: {error}") from error
        if not isinstance(manifest, dict) or not isinstance(manifest.get("source", {}), dict):
            raise ValueError(f"invalid manifest.json in {run}")
        source = manifest.get("source", {})
        files = source.get("fingerprints", {})
        labels = (source.get(key, "") for key in ("kind", "value", "path"))
        if not isinstance(files, dict) or not all(
            isinstance(v, str) for v in chain(labels, files.values())
        ):
            raise ValueError(f"invalid suite in manifest.json in {run}")
        sources.append(source)
        if source.get("kind") == "vqa_dataset" and files:
            hashes.append({k: v for k, v in files.items() if Path(k).name != ".DS_Store"})
        # Defer settings errors until after checking for genuinely different suites.
        agent = manifest.get("agent")
        code, selection = (manifest.get(key, {}) for key in ("code", "selection"))
        if (
            isinstance(agent, dict | None)
            and isinstance((agent or {}).get("module", ""), str)
            and isinstance((agent or {}).get("kwargs"), dict | None)
            and isinstance(code, dict)
            and isinstance(code.get("git_sha"), str | None)
            and isinstance(code.get("dirty", False), bool)
            and isinstance(selection, dict)
            and isinstance(ids := selection.get("case_ids", []), list)
            and all(isinstance(case, str) for case in ids)
        ):
            manifests[run] = manifest
        else:
            invalid = run
    # Compare every known fact. Only matching full datasets can move between folders.
    kinds = {s.get("kind", "") for s in sources} - {"", "unavailable"}
    suites = {name for source in sources if (name := _suite(source))}
    required = ("cases.jsonl", "labels.jsonl")
    moved = len(hashes) == len(runs) and all(hashes[0].get(key) for key in required)
    changed = any(files != hashes[0] for files in hashes)
    if changed or len(kinds) > 1 or (len(suites) > 1 and not moved):
        why = f"the runs are from different suites ({_names(sorted(suites or kinds))})"
        message = f"Safe to keep the change? Cannot tell: {why}."
        if pair:
            message += "\nThe same case ID can name different tasks."
            if len(suites) > 1 and not invalid:
                message += "\n" + _changes(manifests, *runs)
        return manifests, message
    if invalid is not None:
        raise ValueError(f"invalid manifest.json in {invalid}")
    return manifests, ""


def _repeat_changes(
    before: list[Path], after: list[Path], names: dict[Path, str], manifests: Manifests
) -> str:
    """Compare neighboring saved settings, even across runs with no manifest."""
    missing = [run for run in before + after if run not in manifests]
    earlier, later = ([run for run in side if run not in missing] for side in (before, after))
    lines = []
    if missing:
        lines.append(f"No manifest.json in {_names([names[run] for run in missing])}.")
    # A dirty run may come after the first difference, or have no neighbor at all.
    if any((manifest.get("code") or {}).get("dirty") for manifest in manifests.values()):
        lines.append(DIRTY)
    for when, repeats in (("Before", earlier), ("After", later)):
        for one, other in pairwise(repeats):
            if text := _changes(manifests, one, other, diff_only=True):
                both, what = f"{names[one]} and {names[other]}", text.removeprefix("Changed: ")
                lines.append(f"{when} the change, {both} differ too: {what}")
                break
    if earlier and later:
        changed = _changes(manifests, earlier[-1], later[0], diff_only=bool(lines))
        if changed:
            lines.insert(0, changed)
    return "\n".join(lines)


def _changes(manifests: Manifests, *runs: Path, diff_only: bool = False) -> str:
    """What the two manifests say was changed."""
    if missing := [run.name for run in runs if run not in manifests]:
        return f"Changed: unknown, no manifest.json in {_names(missing)}."
    saved, dirty = [], False
    for run in runs:
        manifest = manifests[run]
        agent, code, suite = (manifest.get(key) or {} for key in ("agent", "code", "source"))
        # The suite first, since another one can mean other cases by the same names.
        facts = {"suite": _suite(suite), "agent": agent.get("module")}
        facts["code version"] = str(code.get("git_sha"))[:10]
        for key, value in (agent.get("kwargs") or {}).items():
            facts[f"agent.{key}" if key in facts else key] = value
        saved.append(facts)
        dirty |= bool(code.get("dirty"))
    changed = []
    for key in saved[0] | saved[1]:
        if saved[0].get(key) != saved[1].get(key):
            one, other = (str(run.get(key)) for run in saved)
            # Without the folder or values they share, but with the key of a value that differs.
            shared = os.path.commonprefix([one, other]).replace(": ", "  ")
            cut = max(len(shared) - 20, *(shared.rfind(mark) + 1 for mark in "/:,{[("))
            changed.append(f"{key} {one[cut:].strip():.40} -> {other[cut:].strip():.40}")
    changed[4:] = [f"{len(changed) - 4} more in manifest.json"] * (len(changed) > 4)
    text = f"Changed: {', '.join(changed)}." if changed else ""
    if diff_only:
        return text
    same = "Changed: nothing in the saved agent, its settings or the code."
    why = "Only the setup, an unsaved change or chance can explain a new result."
    return f"{text or same} {DIRTY}" if dirty else text or f"{same} {why}"


def _load(run_dir: Path, manifests: Manifests, *, pair: bool = False) -> Results:
    """The results of a run by case, with the full path of each recording."""
    *lines, last = (run_dir / "results.jsonl").read_text().split("\n")
    done = [json.loads(line) for line in lines if line]
    with suppress(json.JSONDecodeError):  # cut off, if the run was killed or the disk was full
        done.append(json.loads(last))
    rows = {row["case_id"]: row for row in done}
    for row in rows.values():
        if row.get("recording"):
            row["recording"] = (run_dir / row["recording"]).resolve()
    # A stopped run may have selected cases it never reached.
    selection = manifests.get(run_dir, {}).get("selection", {})
    cases = {case: {} for case in selection.get("case_ids", [])} | rows
    if not cases or (pair and not rows):
        raise ValueError(f"{run_dir} ran no cases")
    return cases


def _began(run: Path, cases: Results) -> str:
    """When the first case of a run was put to the agent, or else the name dimOS gave the run."""
    for case_id, row in cases.items():
        # Try both the local copy and the saved path. A stopped run can leave either incomplete.
        for path in (run / case_id / "trajectory.json", run / (row.get("trajectory") or case_id)):
            if not path.is_file():
                continue
            with suppress(ValueError):
                steps = json.loads(path.read_text()).get("steps")
                if steps and (stamp := steps[0].get("timestamp")) is not None:
                    return str(stamp)
    return run.name[:19] if re.match(r"run-\d{8}-\d{6}", run.name) else ""


def _side(row: dict[str, Any], *, repeated: bool = False, saved_loss: bool = False) -> _Side:
    """How one run of a case ended, from its line in the results and from its recording."""
    if not row:
        return _Side("", "not run", "run this case both times.")
    answer, path = row.get("operator_answer"), row.get("recording", "")
    if answer == OperatorAnswer.UNKNOWN:
        side = _Side("", "not measured, the operator couldn't tell", "run it again.")
    elif row["error"]:
        said = f"not measured, an error stopped it: {' '.join(row['error'].split())}"
        return _Side("", said, "clear the error, then run it again.")
    else:
        helped = answer == OperatorAnswer.WITH_HELP
        outcome = "finished with help" if helped else "passed" if row["passed"] else "missed"
        score = min(row["score"], 0.99)  # a near miss is no full score
        part = f" (score {score:.2f})" if not row["passed"] and score >= 0.005 else ""
        side = _Side(outcome, outcome + (", the operator said" if answer else part))
    if path is None or (not path and side.fix):
        return side
    zero = row.get("graded_bodies") and not (row["passed"] or row["score"])
    problem = "its results name no recording"
    why = [f"it scored 0 and {problem}"] if zero else []
    if path:
        try:
            with SqliteStore(path=path, read_only=True) as store:
                why = _read(store, row, side, photos=not repeated)
        except Exception as error:
            gone = isinstance(error, FileNotFoundError) and not path.exists()
            problem = f"its recording {'is gone' if gone else 'cannot be read'}: {path}"
            # A saved grade can show a loss, never a gain. A tracking failure also scores zero.
            human = answer and (gone or isinstance(error, ModuleNotFoundError))
            scored = gone and not zero
            if saved_loss and not side.fix and (human or scored):
                return _Side(side.outcome, side.said, gap=problem)
            said = side.said if side.fix else "not measured"
            prefix = "it scored 0 and " if zero else ""
            fix = "check the recording, then run it again."
            return _Side("", f"{said}, {prefix}{problem}", fix, gap=problem, moved=side.moved)
        problem = ATTACHED if row.get("attached") else ""
    if why and not answer:
        side.said = f"not measured, {_names(why)}"
        side.fix = "check tracking or the recording, then run it again."
    if side.skipped and not side.fix:
        side.said += f" (skipped bad readings of {_names(sorted(side.skipped))})"
    return _Side(side.outcome, side.said, side.fix, gap=problem) if problem else side


def _read(store: SqliteStore, row: dict[str, Any], side: _Side, photos: bool) -> list[str]:
    """Add what the recording shows, and return why the score may not rest on it."""
    streams = store.streams
    # A failed joint decode may precede all the motion.
    side.moved = None if JOINTS in streams else False
    states = list(checked_records(streams[JOINTS])) if JOINTS in streams else []
    try:
        records = list(checked_records(streams.body_poses)) if "body_poses" in streams else []
        clock, reset = _clock(records)
        ticks, joint_reset = _clock(states)
    except Exception:
        # Positions alone can disprove a stationary pass in another run.
        side.moved = _robot(states, None, [], side.skipped)[-1]
        raise
    # Joints alone can show motion, but not where things were if the clocks disagree.
    shared = not (records and joint_reset and not reset)
    both = sorted(chain(clock, ticks) if shared else clock) or [math.nan]
    motion = _robot(states, ticks if shared else None, both, side.skipped)
    side.gap, began, stopped, ended, window, side.moved = motion
    moved = math.nan if side.gap else began
    # Use the first quarter second as a fallback for cameras that start after the joints.
    if photos:
        _look(store, max(both[0] + MOVE_WINDOW_S, window), side.views)
    side.graded = row.get("graded_bodies", [])
    seen: dict[str, dict[int, Transform]] = {}
    # Index any isolated bad pose. Conflicting copies can never count as a gap.
    bad: dict[str, int | None] = {}
    for index, record in enumerate(records):
        frame: defaultdict[str, list[Transform]] = defaultdict(list)
        for pose in record.data.transforms:
            frame[pose.child_frame_id].append(pose)
        for body, copies in frame.items():
            pose = copies[0]
            conflict = any(other.lcm_encode() != pose.lcm_encode() for other in copies[1:])
            if conflict or (len(copies) > 1 and body not in side.graded):
                bad[body] = None
            elif is_finite_pose(pose.translation, pose.rotation):
                seen.setdefault(body, {})[index] = pose
            else:
                bad[body] = None if body in bad else index
    side.skipped.update(bad)
    side.seen = set(seen)
    if not seen and side.gap != STILL:
        side.gap = "no object positions recorded (body_poses)"
    # The recording starts before the agent does and ends once the robot is at rest.
    lasted = max(row["agent_duration_s"], row.get("settled_s", 0.0))
    short = lasted - (both[-1] - both[0])
    step = np.median(np.diff(clock)) if len(clock) > 1 else 0.0  # of the tracker
    lost = dict.fromkeys(side.graded, "no reading of {}")
    for body, poses in seen.items():
        if row.get("attached") and body in row.get("missing_bodies", ()):
            continue  # a later case supplied this reading
        lost[body] = ""
        if row.get("attached"):
            continue  # what happened to it in another case is no reason to doubt this one
        first, last = min(poses), max(poses)
        before = max((index for index in poses if clock[index] <= moved), default=first)
        if 0 <= moved - clock[before] <= SETTLE_S:
            side.start[body] = poses[before]
        if side.graded and body not in side.graded:
            continue  # a spare can show a change of setup without affecting the grade
        rest = both[-1] - clock[last]
        if short > SETTLE_S:  # and nobody knows at which end
            lost[body] = f"the recording is {short:.1f} s shorter than the run"
        elif rest > SETTLE_S or clock[-1] - clock[last] > MOVE_WINDOW_S:
            # It may have left the view as it fell.
            lost[body] = f"tracking of {{}} stopped {rest:.1f} s before the end"
        elif clock[last] < ended and (last < len(records) - 1 or rest > 1.5 * step):
            # A part can drop in the moment before. But if the time ran out as the robot moved, a
            # tracker that is slower than the joints had not come to its next reading.
            lost[body] = "the last reading of {} came before the robot stopped moving"
        elif sum(records[index].ts >= records[last].ts for index in poses) > 1:
            lost[body] = "the clock stopped or jumped back, so the last reading of {} is uncertain"
        elif not row["passed"] and clock[first] > began:
            # It may have been lifted before anyone saw it. A pass that rose since then did rise.
            lost[body] = "no reading of {} before the robot moved"

        rise = 1000 * (poses[before].translation.z - poses[first].translation.z)
        if row["passed"] and rise > TREMBLE[0] and not lost[body]:
            lost[body] = f"{{}} rose {rise:.1f} mm before the robot moved, which may have counted"

        # From the last reading within a second of the stop. If the part was hidden then, from the
        # one before that: a hand that pushes a part in also hides it.
        known = max((index for index in poses if clock[index] < stopped + SETTLE_S), default=first)
        if side.gap == STILL:
            # What spawned in the air settles straight down. Anything else was moved.
            far_mm, turned = _apart(poses[first], poses[last])
            up_mm = 1000 * (poses[last].translation.z - poses[first].translation.z)
            if up_mm > 0 or _amount((math.sqrt(max(far_mm**2 - up_mm**2, 0.0)), turned), TREMBLE):
                known = first
        if far := _amount(_apart(poses[known], poses[last]), SAME_PLACE):
            settled = [index for index in poses if index >= known]
            path, times = [poses[index] for index in settled], clock[settled]
            # Any two readings within a second, or neighbours across a longer gap if hidden.
            ends = times.searchsorted(times + SETTLE_S, "right")
            if any(
                _amount(_apart(path[i], other), TREMBLE)
                for i, end in enumerate(ends)
                for other in path[i + 1 : max(i + 2, end)]
            ):
                # It left when it got nearer to where it ended. Before, it may only have swung.
                nearer = [sum(_apart(path[0], at)) >= sum(_apart(at, path[-1])) for at in path]
                when = f", seen {times[nearer.index(True)] - stopped:.1f} s after the robot stopped"
                side.late.append(f"{body} moved {far}" + when * (side.gap != STILL))
    problems = list(dict.fromkeys(lost[body].format(body) for body in side.graded if lost[body]))
    if problems or not bad:
        return problems  # prefer a specific tracking loss
    if not side.graded and (row.get("graded_bodies") != [] or not side.start.keys() - bad.keys()):
        raise ValueError("no reliable start")
    for body in bad.keys() & set(side.graded):
        i, valid = bad[body], seen[body]
        if i is None or not (i - 1 in valid and i + 1 in valid and clock[i] < window - SETTLE_S):
            raise ValueError("invalid body pose")
    return problems


def _clock(records: list[Any]) -> tuple[Times, bool]:
    """When each reading was saved and whether the clock jumped back."""
    stamps = np.array([record.ts for record in records])
    if not records:
        return stamps, False
    if stamps.dtype.kind not in "iuf" or not np.isfinite(stamps).all():
        raise ValueError("invalid recording timestamp")
    with np.errstate(over="raise", invalid="raise"):
        elapsed = np.diff(stamps, prepend=stamps[0])
        steady = elapsed.clip(min=0.0).cumsum()
        # Right at its latest, so that streams line up whether or not they saw the jump.
        return np.asarray(steady + (stamps - steady)[stamps.argmax()]), bool((elapsed < 0).any())


def _robot(
    states: list[Any], clock: Times | None, both: list[float], skipped: set[str]
) -> tuple[str, float, float, float, float, bool]:
    """Start problem, last still sample, stop, tracking deadline, camera cutoff and motion."""
    unknown = f"robot joints were not recorded for over a second ({JOINTS})"
    names = {name for state in states for name in state.data.name}
    if not names:
        return unknown, math.nan, math.inf, -math.inf, math.nan, False
    # From positions, because some drivers report no speeds.
    read = []
    short = []
    for index, state in enumerate(states):
        labels, positions = state.data.name, state.data.position
        if len(set(labels)) != len(labels) or len(positions) > len(labels):
            raise ValueError("ambiguous joint positions")
        if 0 < len(positions) < len(labels):
            short.append(index)
        read.append(dict(zip(labels, positions, strict=False)))
    at = np.array([[joints.get(name, math.nan) for name in names] for joints in read])
    if np.isinf(at).any():  # only NaN means the driver omitted a reading
        raise ValueError("invalid joint position")
    known = np.isfinite(at)
    # A joint that is missing from a reading is where it was before.
    rows = np.where(known, np.arange(len(at))[:, None], known.argmax(axis=0))
    at = np.take_along_axis(at, np.maximum.accumulate(rows), axis=0)
    rest = LiveEnvironmentConfig.model_fields["at_rest_rad_s"].default
    slow = rest * MOVE_WINDOW_S
    span = np.ptp(at, axis=0)
    moved = bool((span > slow).any())
    if clock is None:
        why = "the computer's clock was set back during the recording"
        return why, math.nan, math.inf, -math.inf, math.nan, moved
    gap = max(np.diff(clock[joint], prepend=both[0], append=both[-1]).max() for joint in known.T)
    ahead = np.searchsorted(clock, clock + MOVE_WINDOW_S).clip(max=len(clock) - 1)
    swing = np.array([np.ptp(at[now : then + 1], axis=0) for now, then in enumerate(ahead)])
    moving = np.flatnonzero((swing > slow).any(axis=1))

    def last_motion(index: int) -> float:
        # The last moving window can contain several smaller steps above the rest speed.
        window = slice(index, ahead[index] + 1)
        delta = np.abs(np.diff(at[window], axis=0))
        elapsed = np.diff(clock[window])
        steps = np.flatnonzero((delta > rest * elapsed[:, None]).any(axis=1))
        return float(clock[index + (steps[-1] if steps.size else 0) + 1])

    began, ended = math.nan, -math.inf
    if moving.size:
        began, ended = clock[moving[0]], last_motion(moving[-1])
    if short:
        i = short[0]
        early = len(short) == 1 and 0 < i < len(states) - 1 and clock[i] < began - SETTLE_S
        if not early or gap > SETTLE_S or not known[[i - 1, i + 1]].all():
            raise ValueError("incomplete joint positions")
        skipped.add(JOINTS)
    if gap > SETTLE_S:
        return unknown, began, math.inf, ended, math.nan, moved
    if (span <= slow).all():
        # By then, what spawned in the air has landed.
        return STILL, began, both[0], ended, math.nan, False
    why = "the recording does not show when the robot began to move"
    if not moving.size:  # it crept, too slowly for any window to show
        return why, began, math.inf, ended, math.nan, moved
    moves = np.split(moving, np.flatnonzero(np.diff(clock[moving]) > SETTLE_S) + 1)
    # A gripper that snaps shut as the part slips out is not the robot still working. After a rest,
    # one joint alone goes less than a tenth of the way it went in the run.
    final = np.ptp(at[moves[-1][0] : ahead[moves[-1][-1]] + 1], axis=0)
    stopped = ended
    if len(moves) > 1 and (final > slow).sum() < 2 and (final <= span / 10).all():
        stopped = last_motion(moves[-2][-1])
    # Below the rest speed, an arm can still creep on with the part in its hand. It has stopped once
    # no two joints go further within a second. A gripper alone does that as a part slips out.
    for now in range(int(clock.searchsorted(stopped)), len(clock)):
        second = at[now : clock.searchsorted(clock[now] + SETTLE_S, "right")]
        if (np.ptp(second, axis=0) > CREEP_RAD).sum() < 2:
            stopped = float(clock[now])
            break
    # NaN where the driver reports no speeds. The coordinator makes 0 of that.
    read = [dict(zip(state.data.name, state.data.velocity or (), strict=False)) for state in states]
    speeds = np.abs([[joints.get(name, math.nan) for name in names] for joints in read])
    # A robot that moves at once was still at the first reading if the drivers of the joints that
    # move then say so, and do report speeds.
    says_still = (speeds[0] <= rest) & (speeds > rest).any(axis=0)
    still = moving[0] or says_still[swing[0] > slow].all()
    window = began if still else math.nan
    if still:
        # Keep photos at the window start. The last sample before the first step still shows
        # the setup, even when the step is smaller than the motion threshold.
        start = moving[0]
        delta = np.diff(at[start : ahead[start] + 1], axis=0)
        first_step = np.flatnonzero((np.abs(delta) > 0).any(axis=1))[0]
        began = clock[start + first_step]
    # Tracking must cover both the arm's creep and any later gripper step.
    return "" if still else why, began, stopped, max(ended, stopped), window, True


def _look(store: SqliteStore, until: float, views: dict[str, NDArray[Any]]) -> None:
    """Take the last picture before motion, or each camera's first if it came within 0.25 s."""
    taken: dict[str, float] = {}
    for name in store.list_streams():
        try:
            stream = store.streams[name]
            if issubclass(stream.data_type or object, Image | CompressedImage):
                frames = list(stream)
                clock, _ = _clock(frames)
                in_time = 1 if math.isnan(until) else int((clock <= until).sum())
                for frame, when in list(zip(frames, clock, strict=True))[:in_time][-1:]:
                    picture = frame.data if isinstance(frame.data, Image) else frame.data.decode()
                    if picture.format not in (ImageFormat.DEPTH, ImageFormat.DEPTH16):
                        views[name], taken[name] = picture.to_bgr().data, when
        except Exception:
            continue  # a damaged picture, or a type of message that this computer does not have
    if math.isnan(until):
        for name, when in taken.items():
            if when > min(taken.values()) + MOVE_WINDOW_S:
                del views[name]  # the robot may have been on its way


def _save_photo(path: Path, *sides: _Side) -> list[str]:
    """Show the start as the cameras saw it, one row for each."""
    unsaved = [f"{UNSAVED} {path.parent}"]
    try:
        import cv2  # Only needed to render the photo.
    except ImportError:
        return unsaved

    cameras = sorted(sides[0].views | sides[1].views)
    height, width = np.max([view.shape[:2] for side in sides for view in side.views.values()], 0)
    sheet = np.zeros((len(cameras), LABEL_PX + height, 2, width, 3), np.uint8)
    for row, camera in enumerate(cameras):
        for column, side in enumerate(sides):
            cell = sheet[row, :, column]
            view = side.views.get(camera, cell[:0])
            cell[LABEL_PX : LABEL_PX + len(view), : view.shape[1]] = view
            label = f"{('BEFORE', 'AFTER')[column]} {camera}{'' if len(view) else ': no picture'}"
            cv2.putText(cell, label, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255))
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        saved = cv2.imwrite(str(path), sheet.reshape(-1, 2 * width, 3))
    except OSError:
        saved = False
    return [SIDES, str(path)] if saved else unsaved


def _shifts(starts: dict[str, Transform], others: dict[str, Transform]) -> dict[str, str]:
    """The objects that started elsewhere in the other run, and how far."""
    return {
        body: f"{body} started {far}"
        for body, start in starts.items()
        if body in others and (far := _amount(_apart(start, others[body]), SAME_PLACE))
    }


def _compare(earlier: _Side, later: _Side) -> tuple[Group, dict[str, list[str]]]:
    """The group a case belongs to, and what to say about it."""
    was, now = earlier.outcome == "passed", later.outcome == "passed"
    both, moved = earlier.start.keys() & later.start.keys(), _shifts(earlier.start, later.start)
    if moved:
        # Told on the line of the run that missed, or of the later one if both ended alike.
        missed, reference = (earlier, "later") if now and not was else (later, "earlier")
        shifts = _names([*moved.values()])
        they = "it" if len(moved) == 1 else "they"
        missed.said += f". {shifts} from where {they} started in the {reference} run"
    said: dict[str, list[str]] = {"": [], "Before:": [earlier.said], "After:": [later.said]}
    if fixes := sorted({earlier.fix, later.fix} - {""}):
        fixes += [f"{WAIT}: a run without a reading is not a miss."] * bool(later.fix)
        return Group.UNMEASURED, said | {"Next:": fixes}

    used = {*earlier.graded, *later.graded}
    notes, late = [], []
    unread = was != now and not both and bool(earlier.start and later.start)
    uncertain = bool(earlier.gap or later.gap)
    for run, side in (("Earlier", earlier), ("Later", later)):
        lacks = (earlier.seen | later.seen) - side.start.keys()
        if lacks and not side.gap:  # of an object, not of the whole recording
            unread |= bool(lacks.intersection(side.graded or used))  # a spare cannot change a score
            uncertain |= not side.graded
            side.gap = f"no reading of {_names(sorted(lacks))} in the second before the robot moved"
        if side.gap:
            notes.append(f"{run} run: {side.gap}")
        # A part that started elsewhere explains the miss. What it did after that would hide it.
        if not moved or side.outcome == "passed":
            late += [f"{run} run: {text}" for text in side.late]
    late_pass = (now and later.late) or (was and earlier.late)
    if was and now and not late_pass:
        # Joints or objects that neither run has are how the suite is recorded, and no news.
        blind = later.gap and (unread or later.gap != earlier.gap)
        news = moved.keys() & (used or moved) or blind
        group = Group.APART if news else Group.UNCHANGED
    elif unread or (was and not now and (earlier.late or earlier.gap == STILL != later.gap)):
        group = Group.UNMEASURED
    elif now:
        group = Group.UNSURE if moved or uncertain or late_pass else Group.FIXED
    elif later.outcome == "finished with help":
        group = Group.HELPED if was else Group.STILL_HELPED
    else:
        group = Group.BROKE if was else Group.FAILS

    if later.gap == STILL:
        head = STILL.upper()
        then = ["check the emergency stop, that the arm is enabled, the command and joint driver."]
        then += ["Do not credit the robot for that pass."] * now
    elif earlier.gap == STILL:
        head, then = WAS_STILL, ["repeat the earlier run, where the robot did nothing."]
        then += ["Do not credit your change for this pass until then."] * now
    elif moved:
        head, rest = MOVED, "Leave the motion alone for now."
        if used and not moved.keys() & used:
            rest = f"The score only uses {_names(sorted(used))}, so check the motion or policy too."
        then = [f"find out what moved {_names([*moved])}. {rest}"]
        if now and not was:
            then.append("Do not credit your change for this pass: the start was different.")
    elif unread or (notes and not late_pass):
        head, look = UNSEEN, "check by eye that every part is back where it was"
        if unread or JOINTS in "".join(notes):
            part = "the joint driver" if JOINTS in "".join(notes) else "tracking"
            look = f"check {part} or the recorder, then repeat both runs"
        then = [f"{look}. {WAIT}."]
    elif late_pass or (was and later.late):
        head, then = LATE, ["find out why: it may have slipped, dropped or been pushed."]
        which = "that" if later.late or not now else "the earlier"
        then += [f"Do not credit the robot for {which} pass."] * bool(late_pass)
    else:
        part = "motion or policy" if both else "agent or its model"
        look = f"the {part} may be the reason." if now else f"check the {part}."
        then = [look, f"{CHANCE}, so repeat both before you decide."]
        if not both:
            return group, said | {"Next:": then}
        head, notes = "OBJECTS STARTED IN THE SAME PLACE", [SAME]
        if earlier.views and later.views:
            then[:1] = [CHECK_PHOTOS, f"If not, {look}"]
        if not was and not now:
            then = ["compare with a run that passed. These two started alike and cannot show why."]
    return group, said | {"": [head, *notes, *late], "Next:": then}


def _apart(one: Transform, other: Transform) -> Shift:
    """Millimetres and degrees between two poses."""
    turned = math.degrees(one.rotation.angle_to(other.rotation))
    return 1000 * one.translation.distance(other.translation), turned


def _amount(shift: Shift, limit: Shift) -> str:
    """How far something shifted, e.g. ``18.0 mm and 3.2 degrees``. Empty within the limit."""
    units = zip(shift, limit, ("mm", "degrees"), strict=True)
    return _names([f"{far:.1f} {unit}" for far, most, unit in units if far > most])


def _names(parts: list[str]) -> str:
    parts = parts[:6] + [f"{len(parts) - 6} more"] * (len(parts) > 6)
    return " and ".join(filter(None, (", ".join(parts[:-1]), *parts[-1:])))
