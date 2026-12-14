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

"""One self-contained HTML page per run, from its results and the suite it names, optionally against a baseline."""

from __future__ import annotations

import base64
from collections import Counter
from collections.abc import Iterable
from dataclasses import dataclass, field, replace
import json
import math
from pathlib import Path
import re
import shlex
from statistics import median
import time
from typing import Literal, TypeAlias, get_args

from jinja2 import Environment, FileSystemLoader
from pydantic import TypeAdapter

from dimos.navigation.bench.paired import (
    Attempt,
    LevelTally,
    Pair,
    Reason,
    Tally,
    level_tallies,
    pair,
    tally,
)
from dimos.navigation.bench.runner import RECORDING_FILE, RESULTS_FILE, RUN_FILE, SUITE_FILE
from dimos.navigation.bench.scorer import Outcome, contact_name, definitions
from dimos.navigation.bench.snapshot import bounds, sample, snapshot_path
from dimos.navigation.bench.suite import (
    PROBES,
    REFERENCE_ENVELOPE,
    Case,
    Manifest,
    Point,
    Pose,
    Rules,
)
from dimos.simulation.scenes.procedural import Rect

REPORT_FILE = "report.html"
TEMPLATE_FILE = "report_template.html"
OUTCOMES: tuple[str, ...] = get_args(Outcome)
ARRIVED = ("success", "reached_with_collision")
STRIP_M = 1.0
STRIP_TICK_M = 0.25
STRIP_PX = 240
CURVE_PX = (1120, 180)
CURVE_PAD_PX = 56
CURVE_LABEL_PX = 34
CURVE_ROW_PX = 28
THUMBNAIL_PX = 240
SNAPSHOT_PX = 480
BAR_PX = 100
FAILURE_NAMES = {"reached_with_collision": "collision"}
MEASURES = ("first_contact_speed", "final_error_xy", "arrived_s", "spl")

Json: TypeAlias = "dict[str, Json] | list[Json] | str | int | float | bool | None"


@dataclass(frozen=True)
class Row:
    """One scored episode as the report sees it."""

    case: Case
    episode: Path
    outcome: str
    signature: str | None
    signatures: tuple[str, ...]
    terminal: str | None
    spl: float | None
    arrived_s: float | None
    final_xy: tuple[float, float] | None
    final_error_xy: float | None
    collisions: int | None
    feature_m: float | None
    feature_met: bool | None
    first_contact_speed: float | None
    near_fall: bool
    mismatch: bool
    contacts: tuple[str, ...]

    @property
    def unexplained(self) -> bool:
        """A failure that no signature check applies to."""
        return self.outcome not in ARRIVED and not self.signatures


@dataclass(frozen=True)
class Invalid:
    """An episode that produced no outcome. It is listed and left out of every count."""

    case: Case
    episode: Path
    error: str
    terminal: str | None


@dataclass(frozen=True)
class Run:
    """What run.json records that the report shows."""

    split: str | None
    blueprint: str
    policy: str | None
    overrides: list[str]
    episodes: int
    finished: bool
    time: float
    started: float | None = None
    commit: str | None = None
    dirty: bool | None = None
    procs: int | None = None
    machine: str | None = None


_RUN = TypeAdapter(Run)


@dataclass(frozen=True)
class _Placement:
    probe: tuple[str, str]
    family: str
    seed: int
    sampling_seed: int
    start: Pose
    goal: Point | None
    feature: tuple[float, float] | None
    premap_objects: bool


def _placement(case: Case, sampling_seed: int) -> _Placement:
    assert case.level is not None
    # through_a_leg moves the target and crossing with leg width, keeping the drawn start.
    leg = case.family == "table" and case.level.variable == "leg_width"
    return _Placement(
        (case.tag, case.level.variable),
        case.family,
        case.seed,
        sampling_seed,
        case.start,
        None if leg else case.goal,
        None if leg else case.feature,
        case.premap_objects,
    )


# The case ID and the generated geometry have independent hashes.
_Declarations: TypeAlias = dict[_Placement, set[tuple[str, str]]]


@dataclass(frozen=True)
class Report:
    run_dir: Path
    suite: str
    rules: Rules
    run: Run
    rows: list[Row]
    invalid: list[Invalid]
    sampling_seed: int
    declared: _Declarations
    linked_treatments: set[tuple[_Placement, str, str]]
    # A missing key means uncontrolled. None means a required control has no unique result.
    control_for: dict[str, Row | Invalid | None] = field(default_factory=dict)
    sources: list[Report] = field(default_factory=list)

    @property
    def level_axis(self) -> tuple[str, str] | None:
        episodes: list[Row | Invalid] = [*self.rows, *self.invalid]
        return _level_axis(episode.case for episode in episodes)

    @property
    def outcomes(self) -> list[str]:
        """Outcome columns in rank order."""
        seen = {r.outcome for r in self.rows}
        return [o for o in OUTCOMES if o in seen]

    @property
    def successes(self) -> list[Row]:
        return [r for r in self.rows if r.outcome == "success"]

    @property
    def unexplained(self) -> list[Row]:
        return [r for r in self.rows if r.unexplained]

    @property
    def mismatches(self) -> list[Row]:
        """The episodes where the driver's verdict and the recording disagree."""
        return [r for r in self.rows if r.mismatch]


@dataclass(frozen=True)
class DifficultyRow:
    """Medians of the difficulty measures over one outcome's episodes, and a dot per bottleneck."""

    outcome: str
    n: int
    clearance: float
    doors: float
    detour: float
    route: float
    dots: list[int]


@dataclass(frozen=True)
class LevelRow:
    """Outcomes and signatures at one curve level, with excluded cases counted separately."""

    value: float
    outcomes: Counter[str]
    signatures: Counter[str]
    left_out: Counter[str]
    left_out_collisions: int
    near_falls: int = 0
    contacts: Counter[str] = field(default_factory=Counter)
    unexplained: int = 0

    @property
    def not_encountered(self) -> int:
        """Legacy count of exclusions, including unresolved controls."""
        return sum(self.left_out.values())

    @property
    def n(self) -> int:
        return sum(self.outcomes.values())

    @property
    def successes(self) -> int:
        return self.outcomes["success"]

    @property
    def rate(self) -> float:
        return self.successes / self.n


@dataclass(frozen=True)
class CurvePoint:
    """A level on the success curve, in pixels."""

    x: int
    y: int
    label: str
    count: str
    drop: int = 0


def load(run_dir: Path) -> Report:
    """The run's results joined with the suite's cases."""
    return _load_run(run_dir.resolve(strict=True))


def _load_run(run_dir: Path) -> Report:
    """Read and attribute the results using the same resolved directory."""
    meta = json.loads((run_dir / RUN_FILE).read_text())
    if meta["time"] is None:
        meta["time"] = (run_dir / RESULTS_FILE).stat().st_mtime
    run = _RUN.validate_python(meta)
    manifest = Manifest.load(run_dir / SUITE_FILE)
    cases = {c.id: c for c in manifest.cases}
    rows, invalid = [], []
    for record in map(json.loads, (run_dir / RESULTS_FILE).read_text().splitlines()):
        case, episode = cases[record["case_id"]], run_dir / record["case_id"]
        if record["outcome"] is None:
            terminal = _text(record.get("terminal"))
            invalid.append(Invalid(case, episode, str(record["error"]), terminal))
        else:
            rows.append(_row(case, record, episode))
    declared: _Declarations = {}
    for case in manifest.cases:
        if case.level is not None and case.level.control:
            key = _placement(case, manifest.sampling_seed)
            declared.setdefault(key, set()).add((case.id, case.scene_digest))
    # Only a manifest containing both cases can vouch for a treatment-only retry.
    linked_treatments = set()
    for case in manifest.cases:
        if case.level is not None and not case.level.control:
            key = _placement(case, manifest.sampling_seed)
            if key in declared:
                linked_treatments.add((key, case.id, case.scene_digest))
    report = Report(
        run_dir,
        manifest.suite,
        manifest.rules,
        run,
        sorted(rows, key=lambda r: r.case.id),
        sorted(invalid, key=lambda r: r.case.id),
        manifest.sampling_seed,
        declared,
        linked_treatments,
    )
    episodes: list[Row | Invalid] = [*rows, *invalid]
    local = {row.case.id: (report, row) for row in episodes}
    return replace(report, control_for=_control_evidence([report], local))


@dataclass(frozen=True)
class Side:
    """One side's suite runs oldest first, and one report per suite holding each case's latest attempt."""

    label: str
    runs: list[Report]
    reports: list[Report]
    roots: list[Path] = field(default_factory=list)

    @property
    def cases(self) -> int:
        return sum(len(r.rows) + len(r.invalid) for r in self.reports)

    @property
    def default_output(self) -> Path:
        """Write under the deepest directory shared by the requested roots, even for groups."""
        first, *others = self.roots
        if not others or len(_unique_dirs(self.roots)) == 1:
            return first / REPORT_FILE
        parents = {root.parent.parts: root.parent for root in self.roots}
        if len(parents) == 1 or len(_unique_dirs(parents.values())) == 1:
            return first.parent / REPORT_FILE

        # A mount can put the same directory at different depths. Keep the first
        # spelling, nearest first, and require a match on every requested chain.
        chain = [(path, _dir_id(path)) for path in (first, *first.parents)]
        common = {key for _, key in chain}
        for root in others:
            common.intersection_update(_dir_id(path) for path in (root, *root.parents))
        for path, key in chain:
            if key in common:
                return path / REPORT_FILE
        raise ValueError("no common directory for the runs, specify --out")

    @property
    def replaced(self) -> int:
        """The episodes that a later attempt at the same case replaced."""
        return sum(len(r.rows) + len(r.invalid) for r in self.runs) - self.cases


def _dir_id(directory: Path) -> tuple[int, int]:
    info = directory.stat()
    return info.st_dev, info.st_ino


def _unique_dirs(dirs: Iterable[Path]) -> list[Path]:
    """Keep each physical run directory once across overlapping paths, symlinks, and case variants."""
    unique: dict[tuple[int, int], Path] = {}
    for directory in dirs:
        unique.setdefault(_dir_id(directory), directory)
    return list(unique.values())


def _has_results(directory: Path) -> bool:
    try:
        (directory / RESULTS_FILE).stat()
    except (FileNotFoundError, NotADirectoryError):  # Includes sibling manifest files.
        return False
    return True


def suite_runs(path: Path) -> list[Path]:
    """The run at a resolved root, or the resolved suite runs directly under it."""
    if _has_results(path):
        return [path]
    children = (child.resolve(strict=True) for child in path.iterdir() if _has_results(child))
    runs = sorted(_unique_dirs(children))
    if not runs:
        raise ValueError(f"no suite run in {path}")
    return runs


def started(report: Report) -> float:
    run = report.run
    return run.started if run.started is not None else run.time


def _control_evidence(
    runs: list[Report], latest: dict[str, tuple[Report, Row | Invalid]]
) -> dict[str, Row | Invalid | None]:
    """Link each treatment to its declared control, including across narrowed reruns."""
    declared: _Declarations = {}
    linked_treatments: set[tuple[_Placement, str, str]] = set()
    for run in runs:
        linked_treatments.update(run.linked_treatments)
        for placement, controls in run.declared.items():
            declared.setdefault(placement, set()).update(controls)
    controlled = {placement.probe for placement in declared}
    evidence: dict[str, Row | Invalid | None] = {}
    for case_id, (treatment, episode) in latest.items():
        case = episode.case
        if isinstance(episode, Invalid) or case.level is None or case.level.control:
            continue
        key = _placement(case, treatment.sampling_seed)
        probe = PROBES.get(case.tag) or PROBES.get(treatment.suite)
        if key.probe not in controlled and (
            probe is None or probe.variable != case.level.variable or probe.control is None
        ):
            continue
        evidence[case_id] = None
        if (key, case_id, case.scene_digest) not in linked_treatments:
            continue
        # A narrowed manifest can borrow only an unambiguous control for this placement.
        expected = treatment.declared.get(key) or declared.get(key)
        if not expected or len(expected) != 1:
            continue
        ((control_id, digest),) = expected
        winner = latest.get(control_id)
        if winner is None:
            continue
        source, control = winner
        # Only a known, clean revision can establish the same route across runs.
        if source is not treatment and not (
            source.run.commit
            and source.run.commit == treatment.run.commit
            and source.run.dirty is False
            and treatment.run.dirty is False
        ):
            continue
        if (
            source.run.policy == treatment.run.policy
            and source.run.blueprint == treatment.run.blueprint
            and source.run.overrides == treatment.run.overrides
            and source.rules == treatment.rules
            and control.case.level is not None
            and control.case.level.control
            and control.case.scene_digest == digest
            and _placement(control.case, source.sampling_seed) == key
        ):
            evidence[case_id] = control
    return evidence


def _label_of(dirs: list[Path]) -> str:
    """A side's default name: its run directory's, the name its chunks share, or their parent's."""
    names = sorted({directory.name for directory in dirs})
    stems = {re.sub(r"-\d+$", "", name) for name in names}
    parents = {directory.parent.name for directory in dirs}
    if len(names) == 1:
        return names[0]
    if len(stems) == 1:
        return stems.pop()
    return parents.pop() if len(parents) == 1 else "+".join(names)


def load_side(label: str | None, paths: Iterable[Path]) -> Side:
    """Keep the latest attempt at each case, even across renamed or narrowed suites."""
    # Even duplicate inputs contribute to the label and default output directory.
    # Keep the requested roots separate from any suite runs discovered below them.
    roots = [path.resolve(strict=True) for path in paths]
    label = label or _label_of(roots)
    dirs = _unique_dirs(directory for root in roots for directory in suite_runs(root))
    runs = sorted(map(_load_run, dirs), key=lambda run: (started(run), run.run_dir))
    latest: dict[str, tuple[Report, Row | Invalid]] = {}
    tied: dict[str, list[Path]] = {}
    for run in runs:
        episodes: list[Row | Invalid] = [*run.rows, *run.invalid]
        for episode in episodes:
            case_id = episode.case.id
            prev = latest.get(case_id)
            if prev is not None and started(prev[0]) == started(run):
                tied.setdefault(case_id, [prev[0].run_dir]).append(run.run_dir)
            else:
                tied.pop(case_id, None)
                latest[case_id] = (run, episode)
    if tied:
        case_id = min(tied)
        joined = ", ".join(str(path) for path in tied[case_id])
        raise ValueError(
            f"case {case_id} has multiple latest attempts with the same start time"
            f" ({started(latest[case_id][0])}): {joined}"
        )

    evidence = _control_evidence(runs, latest)
    by_suite: dict[str, list[Row | Invalid]] = {}
    sources: dict[str, dict[Path, Report]] = {}
    for _, (run, episode) in sorted(latest.items()):
        by_suite.setdefault(run.suite, []).append(episode)
        sources.setdefault(run.suite, {})[run.run_dir] = run
    if not latest:
        return Side(label, runs, list({run.suite: run for run in runs}.values()), roots)

    reports = []
    for suite, cases in by_suite.items():
        winners = sources[suite]
        representative = max(winners.values(), key=lambda run: (started(run), run.run_dir))
        reports.append(
            replace(
                representative,
                rows=[row for row in cases if isinstance(row, Row)],
                invalid=[row for row in cases if isinstance(row, Invalid)],
                control_for={
                    row.case.id: evidence[row.case.id] for row in cases if row.case.id in evidence
                },
                sources=list(winners.values()),
            )
        )
    return Side(label, runs, sorted(reports, key=lambda report: report.run_dir), roots)


def write(new: Side, out: Path, baseline: Side | None = None) -> Path:
    """The report of the side's runs at out, with a baseline comparison on top and its numbers in out.json."""
    comparison = None if baseline is None else compare(baseline, new)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(render(new.reports, comparison))
    if comparison is not None:
        numbers = out.with_name(out.name + ".json")
        numbers.write_text(json.dumps(to_json(comparison), indent=2) + "\n")
    return out


def _row(case: Case, record: dict[str, object], episode: Path) -> Row:
    metrics = record.get("metrics") or {}
    assert isinstance(metrics, dict)
    final = metrics.get("final_xy")
    return Row(
        case=case,
        episode=episode,
        outcome=str(record["outcome"]),
        signature=_text(metrics.get("signature")),
        signatures=tuple(metrics.get("signatures") or filter(None, [metrics.get("signature")])),
        terminal=_text(record.get("terminal")),
        spl=_float(metrics.get("spl")),
        arrived_s=_float(metrics.get("arrived_s")),
        final_xy=(float(final[0]), float(final[1])) if final else None,
        final_error_xy=_float(metrics.get("final_error_xy")),
        collisions=None if metrics.get("collisions") is None else int(metrics["collisions"]),
        feature_m=_float(metrics.get("feature_m")),
        feature_met=_feature_met(metrics),
        first_contact_speed=_float(metrics.get("first_contact_speed")),
        near_fall=record["outcome"] != "fall" and bool(metrics.get("trunk_floor_s")),
        mismatch=bool(metrics.get("mismatch")),
        contacts=tuple(_contact(name) for name in metrics.get("contacts") or ()),
    )


def _contact(name: str) -> str:
    """A contact name in today's wording, whichever wording the score was written in."""
    words = name.split()
    return contact_name(*words) if len(words) == 2 else name


def _text(value: object) -> str | None:
    return None if value is None else str(value)


def _feature_met(metrics: dict[str, object]) -> bool | None:
    """Whether the body reached the feature, at the reference half width if results lack the flag."""
    if (met := metrics.get("feature_met")) is not None:
        return bool(met)
    feature_m = _float(metrics.get("feature_m"))
    return None if feature_m is None else feature_m < REFERENCE_ENVELOPE.half_width


def _float(value: object) -> float | None:
    return None if value is None else float(value)  # type: ignore[arg-type]


def by_stressor(report: Report) -> dict[str, Counter[str]]:
    """Outcome counts per stressor tag."""
    table: dict[str, Counter[str]] = {}
    for row in report.rows:
        table.setdefault(row.case.tag, Counter())[row.outcome] += 1
    return dict(sorted(table.items()))


def by_signature(report: Report) -> dict[str, Counter[str]]:
    """Stressor counts per failure signature."""
    table: dict[str, Counter[str]] = {}
    for row in report.rows:
        for signature in row.signatures:
            table.setdefault(signature, Counter())[row.case.tag] += 1
    return dict(sorted(table.items(), key=lambda item: -sum(item[1].values())))


def by_difficulty(report: Report) -> list[DifficultyRow]:
    """Difficulty medians per outcome, in column order."""
    rows = []
    for outcome in report.outcomes:
        cases = [r.case for r in report.rows if r.outcome == outcome]
        clearances = [c.difficulty.min_clearance for c in cases]
        rows.append(
            DifficultyRow(
                outcome=outcome,
                n=len(cases),
                clearance=median(clearances),
                doors=median(c.difficulty.doors for c in cases),
                detour=median(c.difficulty.detour for c in cases),
                route=median(c.route_length for c in cases),
                dots=[_strip_x(v) for v in clearances],
            )
        )
    return rows


def controls(report: Report) -> list[Row]:
    """Only the scored controls belonging to this section."""
    return [r for r in report.rows if r.case.level is not None and r.case.level.control]


def _control_summary(report: Report) -> tuple[str, str]:
    """The overview cell and headline for the same section's scored controls."""
    counts = Counter(row.feature_met for row in controls(report))
    measured = counts[True] + counts[False]
    unknown = counts[None]
    if not counts:
        return "", ""
    if not measured:
        runs = "run" if unknown == 1 else "runs"
        return f"{unknown} unknown", f". Feature encounter unknown for {unknown} control {runs}"
    met = f"{counts[True]} of {measured}"
    if unknown:
        return (
            f"{met} measured, {unknown} unknown",
            f". Feature encountered in {met} measured control runs ({unknown} unknown)",
        )
    return met, f". Feature encountered in {met} control runs"


def encountered(report: Report) -> set[int] | None:
    """Seeds with an encounter, for inspection only. A seed can have several placements."""
    rows = controls(report)
    if (
        not rows
        and not report.control_for
        and not any(row.case.level and row.case.level.control for row in report.invalid)
    ):
        return None
    rows.extend(row for row in report.control_for.values() if isinstance(row, Row))
    return {r.case.seed for r in rows if r.feature_met}


def by_level(report: Report) -> list[LevelRow]:
    """One curve needs one probe, swept variable and scoring rule set."""
    if report.level_axis is None or any(source.rules != report.rules for source in report.sources):
        return []
    groups: dict[float, list[Row]] = {}
    for row in report.rows:
        if row.case.level is not None and not row.case.level.control:
            groups.setdefault(row.case.level.value, []).append(row)
    levels = []
    for value, rows in sorted(groups.items()):
        faced: list[Row] = []
        rest: list[Row] = []
        for row in rows:
            control = report.control_for.get(row.case.id)
            if row.case.id not in report.control_for or (
                isinstance(control, Row) and control.feature_met
            ):
                faced.append(row)
            else:
                rest.append(row)
        if faced:
            levels.append(
                LevelRow(
                    value=value,
                    outcomes=Counter(r.outcome for r in faced),
                    signatures=Counter(name for r in faced for name in r.signatures),
                    unexplained=sum(r.unexplained for r in faced),
                    left_out=Counter(r.outcome for r in rest),
                    left_out_collisions=sum(bool(r.collisions) for r in rest),
                    near_falls=sum(r.near_fall for r in faced),
                    contacts=Counter(name for r in faced for name in r.contacts),
                )
            )
    return levels


def _curve_y(rate: float) -> int:
    return round(CURVE_PAD_PX / 2 + (1 - rate) * (CURVE_PX[1] - CURVE_PAD_PX))


def _level_axis(cases: Iterable[Case]) -> tuple[str, str] | None:
    """A suite name or a numeric value alone cannot identify a sweep."""
    axes = {(case.tag, case.level.variable if case.level is not None else "") for case in cases}
    return axes.pop() if len(axes) == 1 else None


def _level_unit(tag: str, variable: str | None) -> str:
    """Prefer the winning probe. Legacy tags can use an unambiguous variable unit."""
    probe = PROBES.get(tag)
    if probe is not None:
        return probe.unit if variable is None or variable == probe.variable else ""
    units = {spec.unit for spec in PROBES.values() if spec.variable == variable}
    return units.pop() if len(units) == 1 else ""


def level_text(value: float, unit: str) -> str:
    """Keep fractional values intact when there is no reliable unit."""
    return f"{value:.2f}" if unit else str(value).removesuffix(".0")


def _curve(levels: list[LevelRow], unit: str) -> list[CurvePoint]:
    inner = CURVE_PX[0] - 2 * CURVE_PAD_PX
    span = (levels[-1].value - levels[0].value) or 1.0
    points, last = [], [-CURVE_LABEL_PX, -CURVE_LABEL_PX]
    for row in levels:
        x = round(CURVE_PAD_PX + (row.value - levels[0].value) / span * inner)
        line = 0 if x - last[0] >= CURVE_LABEL_PX else int(last[1] < last[0])
        last[line] = x
        points.append(
            CurvePoint(
                x=x,
                y=_curve_y(row.rate),
                label=level_text(row.value, unit),
                count=f"{row.successes}/{row.n}",
                drop=line * CURVE_ROW_PX,
            )
        )
    return points


@dataclass(frozen=True)
class Shape:
    """A box seen from above. A raised one stands clear of the floor."""

    kind: str
    rect: Rect
    turn_deg: float
    raised: bool


@dataclass(frozen=True)
class Thumbnail:
    """One room of a probe seen from above, in meters."""

    bounds: Rect
    shapes: list[Shape]
    start: Pose
    goal: tuple[float, float]
    feature: tuple[float, float] | None
    image: str | None


def thumbnail(report: Report) -> Thumbnail | None:
    """The sample case's room, or None when its scene is not the one that ran.

    The image is the run's saved rendering as base64. Without one the shapes are drawn.
    """
    episodes: list[Row | Invalid] = [*report.rows, *report.invalid]
    case = sample([row.case for row in episodes])
    if case is None:
        return None
    try:
        scene = case.scene()
    except (TypeError, ValueError):
        return None
    if scene.digest() != case.scene_digest:
        return None
    source = next(row.episode.parent for row in episodes if row.case.id == case.id)
    saved = snapshot_path(source, case)
    shapes = [
        Shape(
            kind=box.kind,
            rect=(
                box.center[0] - box.half[0],
                box.center[1] - box.half[1],
                box.center[0] + box.half[0],
                box.center[1] + box.half[1],
            ),
            turn_deg=math.degrees(box.yaw),
            raised=box.center[2] - box.half[2] > scene.start[2] + REFERENCE_ENVELOPE.step,
        )
        for box in scene.boxes
        if box.kind != "floor"
    ]
    return Thumbnail(
        bounds=bounds(scene),
        shapes=sorted(shapes, key=lambda shape: shape.raised),
        start=case.start,
        goal=case.goal[:2],
        feature=case.feature,
        image=base64.b64encode(saved.read_bytes()).decode() if saved.exists() else None,
    )


def _strip_x(meters: float) -> int:
    return round(min(meters / STRIP_M, 1.0) * STRIP_PX)


@dataclass(frozen=True)
class Section:
    """One suite's part of the page."""

    report: Report
    verdict: str
    wall: str
    finished_at: str
    stressors: dict[str, Counter[str]]
    totals: Counter[str]
    signatures: dict[str, Counter[str]]
    difficulty: list[DifficultyRow]
    variable: str
    unit: str
    levels: list[LevelRow]
    controlled: bool
    encountered: str
    curve: list[CurvePoint]
    thumbnail: Thumbnail | None
    description: str


def _section(report: Report) -> Section:
    run = report.run
    spls = [r.spl for r in report.successes if r.spl is not None]
    spl = f", median SPL of successes {median(spls):.2f}" if spls else ""
    levels = by_level(report)
    met, faced = _control_summary(report)
    tag, variable = report.level_axis or ("", "")
    unit = _level_unit(tag, variable)
    probe = PROBES.get(tag) or PROBES.get(report.suite)
    return Section(
        report=report,
        verdict=f"{len(report.successes)} of {len(report.rows)} episodes succeeded{spl}{faced}",
        wall=f"{(run.time - run.started) / 60:.1f} min" if run.started is not None else "unknown",
        finished_at=time.strftime("%Y-%m-%d %H:%M", time.localtime(run.time)),
        stressors=by_stressor(report),
        totals=Counter(r.outcome for r in report.rows),
        signatures=by_signature(report),
        difficulty=by_difficulty(report),
        variable=variable,
        unit=unit,
        levels=levels,
        controlled=encountered(report) is not None,
        encountered=met,
        curve=_curve(levels, unit) if levels else [],
        thumbnail=thumbnail(report) if levels else None,
        description=probe.description if probe and probe.variable == variable else "",
    )


@dataclass(frozen=True)
class Measure:
    """Medians of one continuous measure over the pairs with a value on both sides."""

    name: str
    n: int
    base: float
    new: float

    @property
    def change(self) -> float:
        return self.new - self.base


@dataclass(frozen=True)
class ProbeRow:
    """One probe's comparison."""

    probe: str
    tally: Tally
    levels: list[LevelTally]
    measures: list[Measure]
    variable: str | None = None
    comparable: bool = True


@dataclass(frozen=True)
class Comparison:
    """The runs against a baseline, case by case, with the latest episode of every case on each side."""

    base: Side
    new: Side
    base_rows: dict[str, Row]
    new_rows: dict[str, Row]
    pairs: list[Pair]
    left_out: dict[str, Counter[Reason]]
    scene_differs: list[str]
    probes: list[ProbeRow]

    @property
    def changed(self) -> list[Pair]:
        return [p for p in self.pairs if p.changed]


@dataclass(frozen=True)
class Bar:
    """A signed change drawn from the middle, as a share of the cases."""

    x: int
    width: int
    direction: Literal["up", "down", "flat"]
    significant: bool


@dataclass(frozen=True)
class Detail:
    """One line of the run details, for each side."""

    name: str
    base: str
    new: str


def _rows(side: Side) -> dict[str, Row]:
    return {r.case.id: r for report in side.reports for r in report.rows}


def _source_rules(reports: Iterable[Report]) -> dict[Path, Rules]:
    """Only the runs that contributed retained episodes supply scoring limits."""
    return {
        source.run_dir: source.rules for report in reports for source in report.sources or [report]
    }


def _attempts(side: Side) -> dict[str, Attempt]:
    attempts = {r.case.id: Attempt(r.case, None) for report in side.reports for r in report.invalid}
    return attempts | {case_id: Attempt(r.case, r.outcome) for case_id, r in _rows(side).items()}


def _measures(row: Row) -> dict[str, float | None]:
    return {
        "first_contact_speed": row.first_contact_speed,
        "final_error_xy": row.final_error_xy,
        "arrived_s": row.arrived_s,
        "spl": row.spl,
    }


def measures(pairs: list[Pair], base: dict[str, Row], new: dict[str, Row]) -> list[Measure]:
    """Medians of each continuous measure over the pairs that have it on both sides."""
    found = []
    for name in MEASURES:
        values = [
            (b, n)
            for p in pairs
            if (b := _measures(base[p.case.id])[name]) is not None
            and (n := _measures(new[p.case.id])[name]) is not None
        ]
        if values:
            found.append(
                Measure(
                    name, len(values), median(b for b, _ in values), median(n for _, n in values)
                )
            )
    return found


def compare(base: Side, new: Side) -> Comparison:
    """Pair the sides by case and tally every probe."""
    pairing = pair(_attempts(base), _attempts(new))
    base_rows, new_rows = _rows(base), _rows(new)
    groups: dict[str, list[Pair]] = {}
    for paired in pairing.pairs:
        groups.setdefault(paired.case.tag, []).append(paired)
    rules = _source_rules([*base.reports, *new.reports])
    probes = []
    for probe, group in sorted(groups.items()):
        axis = _level_axis(paired.case for paired in group)
        limits = {
            rules[rows[paired.case.id].episode.parent]
            for paired in group
            for rows in (base_rows, new_rows)
        }
        # Pairing checks ID and scene. A chart must also describe both sides.
        comparable = (
            axis is not None
            and len(limits) == 1
            and all(
                base_rows[paired.case.id].case.tag == probe
                and base_rows[paired.case.id].case.level == paired.case.level
                for paired in group
            )
        )
        probes.append(
            ProbeRow(
                probe,
                tally(group),
                level_tallies(group) if comparable else [],
                measures(group, base_rows, new_rows),
                axis[1] if axis else None,
                comparable,
            )
        )
    return Comparison(
        base,
        new,
        base_rows,
        new_rows,
        pairing.pairs,
        pairing.left_out,
        pairing.scene_differs,
        probes,
    )


def warnings(comparison: Comparison) -> list[str]:
    """What makes the two sides less comparable than they look."""
    found = []
    days = {name: _days(side) for name, side in _sides(comparison)}
    if days["base"] != days["new"]:
        found.append(
            f"The sides ran on different days, base {', '.join(days['base'])}"
            f" and new {', '.join(days['new'])}."
        )
    policies = {name: {r.run.policy for r in side.runs} for name, side in _sides(comparison)}
    for name in ("base", "new"):
        if None in policies[name]:
            found.append(f"A {name} run has no policy, so it ran the default body policy.")
    if policies["base"] != policies["new"]:
        found.append("The sides ran different body policies.")
    for field_name, ran in (
        ("machine", "on different machines"),
        ("procs", "a different number of episodes at once"),
    ):
        values = {name: _recorded(side, field_name) for name, side in _sides(comparison)}
        if values["base"] and values["new"] and values["base"] != values["new"]:
            found.append(
                f"The sides ran {ran}, base {', '.join(values['base'])}"
                f" and new {', '.join(values['new'])}."
            )
    if comparison.scene_differs:
        found.append(
            f"{len(comparison.scene_differs)} cases have a different scene on each side"
            " and are left out."
        )
    return found


def _sides(comparison: Comparison) -> list[tuple[str, Side]]:
    return [("base", comparison.base), ("new", comparison.new)]


def _recorded(side: Side, field_name: str) -> list[str]:
    """The values the side's runs recorded for the field. Older runs recorded none."""
    values = (getattr(r.run, field_name) for r in side.runs)
    return sorted({str(v) for v in values if v is not None})


def _days(side: Side) -> list[str]:
    return sorted({time.strftime("%Y-%m-%d", time.localtime(started(r))) for r in side.runs})


def _tally_json(t: Tally) -> dict[str, Json]:
    return {
        "cases": t.cases,
        "base_successes": t.base_successes,
        "new_successes": t.new_successes,
        "change": t.change,
        "became_success": t.became_success,
        "became_failure": t.became_failure,
        "unchanged": t.unchanged,
        "p": t.p,
        "verdict": t.verdict,
        "base_failures": dict(t.base_failures),
        "new_failures": dict(t.new_failures),
    }


def _side_json(side: Side) -> dict[str, Json]:
    return {
        "label": side.label,
        "episodes": side.cases,
        "replaced": side.replaced,
        "runs": [
            {
                "path": str(r.run_dir),
                "suite": r.suite,
                "commit": r.run.commit,
                "dirty": r.run.dirty,
                "policy": r.run.policy,
                "overrides": list(r.run.overrides),
                "started": r.run.started,
                "finished": r.run.finished,
            }
            for r in side.runs
        ],
    }


def recorded(row: Row) -> bool:
    return (row.episode / RECORDING_FILE).exists()


def _episode_json(row: Row) -> dict[str, Json]:
    return {"outcome": row.outcome, "episode": str(row.episode), "recorded": recorded(row)}


def to_json(comparison: Comparison) -> dict[str, Json]:
    """The comparison's numbers, for agents."""
    verdicts = Counter(row.tally.verdict for row in comparison.probes)
    total = tally(comparison.pairs)
    notices = warnings(comparison)
    rules = _source_rules([*comparison.base.reports, *comparison.new.reports])
    if len(set(rules.values())) > 1:
        notices.append("Scoring rules differ across runs.")
    return {
        "base": _side_json(comparison.base),
        "new": _side_json(comparison.new),
        "summary": {
            "cases": total.cases,
            "base_successes": total.base_successes,
            "new_successes": total.new_successes,
            "probes_better": verdicts["better"],
            "probes_worse": verdicts["worse"],
            "probes_no_clear_change": verdicts["no clear change"],
            "outcomes_changed": len(comparison.changed),
        },
        "left_out": {
            name: {reason: n for reason, n in counts.items()}
            for name, counts in comparison.left_out.items()
        },
        "scene_differs": list(comparison.scene_differs),
        "warnings": list(notices),
        "probes": [
            {
                "probe": row.probe,
                "comparable": row.comparable,
                **_tally_json(row.tally),
                "levels": [
                    {
                        "control": level.value is None,
                        "value": level.value,
                        **_tally_json(level.tally),
                    }
                    for level in row.levels
                ],
                "measures": [
                    {"name": m.name, "n": m.n, "base": m.base, "new": m.new, "change": m.change}
                    for m in row.measures
                ],
            }
            for row in comparison.probes
        ],
        "changed": [
            {
                "case": p.case.id,
                "probe": p.case.tag,
                "control": p.case.level is not None and p.case.level.control,
                "variable": None if p.case.level is None else p.case.level.variable,
                "level": None if p.case.level is None else p.case.level.value,
                "seed": p.case.seed,
                "base": _episode_json(comparison.base_rows[p.case.id]),
                "new": _episode_json(comparison.new_rows[p.case.id]),
            }
            for p in comparison.changed
        ],
    }


def bar(t: Tally) -> Bar:
    half = BAR_PX // 2
    width = round(abs(t.change) / t.cases * half) if t.cases else 0
    direction: Literal["up", "down", "flat"] = (
        "up" if t.change > 0 else "down" if t.change < 0 else "flat"
    )
    return Bar(
        half - width if t.change < 0 else half, width, direction, t.verdict != "no clear change"
    )


def failures(counts: Counter[str]) -> str:
    return ", ".join(f"{FAILURE_NAMES.get(o, o)} {counts[o]}" for o in OUTCOMES if counts[o])


def level_label(probe: str, value: float | None, variable: str | None = None) -> str:
    if value is None:
        return "control"
    unit = _level_unit(probe, variable)
    return level_text(value, unit) + (f" {unit}" if unit else "")


def case_level(case: Case, show_variable: bool) -> str:
    level = case.level
    if level is None:
        return ""
    label = level_label(case.tag, None if level.control else level.value, level.variable)
    return f"{level.variable.replace('_', ' ')} {label}" if show_variable else label


def direction(p: Pair) -> str:
    return {1: "became success", -1: "became failure"}.get(p.flip, "other change")


def signed(value: float, digits: int = 0) -> str:
    text = f"{abs(value):.{digits}f}"
    if float(text) == 0:
        return text
    return ("+" if value > 0 else "\u2212") + text


def p_text(p: float) -> str:
    return f"{p:.3f}" if p >= 0.001 else f"{p:.0e}"


def details(base: Side, new: Side) -> list[Detail]:
    """What each side ran, one line per field."""
    sides = [_details(base), _details(new)]
    return [Detail(name, sides[0][name], sides[1][name]) for name in sides[0]]


def _details(side: Side) -> dict[str, str]:
    runs = [r.run for r in side.runs]
    commits = [(r.commit or "unknown")[:10] + (", dirty" if r.dirty else "") for r in runs]
    return {
        "runs": f"{len(side.runs)} suite runs, {side.cases} cases",
        "suites": _join(sorted(r.suite for r in side.runs)),
        "commit": _join(commits),
        "policy": _join([r.policy or "none given" for r in runs]),
        "overrides": _join([" ".join(r.overrides) for r in runs if r.overrides]),
        "date": _join(_days(side)),
        "procs": _join(_recorded(side, "procs"), "not recorded"),
        "machine": _join(_recorded(side, "machine"), "not recorded"),
        "superseded attempts": str(side.replaced),
    }


def _join(values: list[str], empty: str = "none") -> str:
    return ", ".join(dict.fromkeys(values)) or empty


def _comparison_context(comparison: Comparison) -> dict[str, object]:
    changed = sorted(
        comparison.changed, key=lambda p: (p.case.tag, -p.flip, p.case.seed, p.case.id)
    )
    return {
        "c": comparison,
        "summary": to_json(comparison)["summary"],
        "warnings": warnings(comparison),
        "details": details(comparison.base, comparison.new),
        "changed": changed,
        "changed_probes": sorted({p.case.tag for p in changed}),
        "baseline": {
            case_id: a.outcome or "invalid" for case_id, a in _attempts(comparison.base).items()
        },
        "bar": bar,
        "bar_px": BAR_PX,
        "failures": failures,
        "mixed_probes": {row.probe for row in comparison.probes if not row.comparable},
        "direction": direction,
        "recorded": recorded,
        "written": time.strftime("%Y-%m-%d %H:%M"),
    }


def render(reports: list[Report], comparison: Comparison | None = None) -> str:
    """The whole page from the template beside this module, one section per suite, a comparison first when given."""
    env = Environment(loader=FileSystemLoader(Path(__file__).parent), autoescape=True)
    env.filters["quote"] = shlex.quote
    env.filters["degrees"] = math.degrees
    env.filters["level"] = level_text
    env.filters["signed"] = signed
    env.filters["p"] = p_text
    sources = reports if comparison is None else [*comparison.base.reports, *reports]
    by_rules: dict[Rules, list[Path]] = {}
    for directory, rules in _source_rules(sources).items():
        by_rules.setdefault(rules, []).append(directory)
    return env.get_template(TEMPLATE_FILE).render(
        sections=[_section(report) for report in reports],
        glossaries=[(paths, definitions(rules)) for rules, paths in by_rules.items()],
        level_label=level_label,
        case_level=case_level,
        curve_px=CURVE_PX,
        thumbnail_px=THUMBNAIL_PX,
        snapshot_px=SNAPSHOT_PX,
        curve_grid=[(f"{rate:.0%}", _curve_y(rate)) for rate in (0.0, 0.5, 1.0)],
        strip_m=STRIP_M,
        strip_px=STRIP_PX,
        strip_ticks=[_strip_x(k * STRIP_TICK_M) for k in range(int(STRIP_M / STRIP_TICK_M) + 1)],
        **({} if comparison is None else _comparison_context(comparison)),
    )
