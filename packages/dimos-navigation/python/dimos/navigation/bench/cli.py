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

"""dimos nav-bench: freeze a suite, run it against a blueprint, score, report and play episodes back."""

from __future__ import annotations

from collections import Counter
from dataclasses import replace
import glob
import json
import os
from pathlib import Path
import re
import signal
from typing import TYPE_CHECKING, cast

from rich.progress import (
    BarColumn,
    MofNCompleteColumn,
    Progress as Bar,
    TextColumn,
    TimeElapsedColumn,
    TimeRemainingColumn,
)
import typer

from dimos.core.packages import MissingPackageError, install_command, name_missing_package
from dimos.robot.all_blueprints import all_blueprints
from dimos.visualization.rerun.constants import require_rerun

if TYPE_CHECKING:
    from dimos.navigation.bench.runner import Keep, Progress, Report
    from dimos.navigation.bench.suite import Split

DEFAULT_SUITE = "v1"
DEFAULT_BLUEPRINT = "go2-sim-nav-episode"

app = typer.Typer(help="Compare navigation in simulated worlds or on recorded lidar.")


def require_simulation() -> None:
    """Simulation commands call this first, so that its --help does not."""
    try:
        with name_missing_package("nav-bench"):
            import dimos.simulation.scenes.procedural  # noqa: F401
    except MissingPackageError as error:
        typer.echo(error, err=True)
        raise typer.Exit(1) from error


def require_viewer() -> None:
    """An episode runs with the Rerun bridge, which saves its view. Without the viewer every
    episode would fail, and only its own log would say why."""
    try:
        require_rerun("nav-bench run")
    except ImportError as error:
        typer.echo(error, err=True)
        raise typer.Exit(1) from error


def require_default_blueprint() -> None:
    if DEFAULT_BLUEPRINT not in all_blueprints:
        typer.echo(
            f"blueprint {DEFAULT_BLUEPRINT} needs dimos-unitree: "
            f"{install_command('dimos-unitree')}\n"
            "To run another blueprint with an EpisodeDriver, name it with --blueprint.",
            err=True,
        )
        raise typer.Exit(1)


def seeds_of(text: str) -> tuple[int, ...]:
    """Seeds from a list like 1,3,5-8."""
    seeds: list[int] = []
    for part in text.split(","):
        lo, _, hi = part.strip().partition("-")
        seeds.extend(range(int(lo), int(hi or lo) + 1))
    return tuple(dict.fromkeys(seeds))


def override_flag(setting: str) -> str:
    """Module.field=value as the --module.field=value flag dimos run takes."""
    key, sep, value = setting.partition("=")
    if not sep or not key:
        raise typer.BadParameter(f"expected Module.field=value, got {setting!r}")
    return f"--{key.lower().replace('_', '-')}={value}"


def run_dirs(patterns: list[str]) -> list[Path]:
    """The run directories the patterns name, each a path or a glob."""
    dirs: list[Path] = []
    for pattern in patterns:
        matches = sorted(glob.glob(os.path.expanduser(pattern)))
        if not matches:
            raise typer.BadParameter(f"no run directory matches {pattern}")
        dirs.extend(Path(match) for match in matches)
    return dirs


def label_of(dirs: list[Path]) -> str:
    """A side's default name: its run directory's, the name its chunks share, or their parent's."""
    names = sorted({d.resolve().name for d in dirs})
    stems = {re.sub(r"-\d+$", "", name) for name in names}
    parents = {d.resolve().parent.name for d in dirs}
    if len(names) == 1:
        return names[0]
    if len(stems) == 1:
        return stems.pop()
    return parents.pop() if len(parents) == 1 else "+".join(names)


@app.command("freeze")
def freeze_command(
    out: Path = typer.Option(..., "--out", help="Where to write the manifest."),
    suite: str = typer.Option(DEFAULT_SUITE, help="Suite name recorded in the manifest."),
    probe: str | None = typer.Option(None, help="Freeze this probe suite and not the mixed one."),
    seeds: str | None = typer.Option(None, help="Scene seeds, e.g. 1,3,5-8. Default: the suite's."),
    sampling_seed: int = typer.Option(0, help="Seed for the case sampling."),
    stressor_samples: int = typer.Option(300, help="Candidate goals per stressor per scene."),
    samples_per_scene: int = typer.Option(60, help="Random start-goal pairs mined per scene."),
    cases_per_bin: int = typer.Option(3, help="Mined cases kept per difficulty bin."),
) -> None:
    """Generate, validate and bin the suite's cases into a manifest."""
    require_simulation()
    from dimos.navigation.bench.suite import PROBES, FreezeConfig, freeze, freeze_probe

    if probe is not None:
        if probe not in PROBES:
            raise typer.BadParameter(f"unknown probe {probe!r}, known: {sorted(PROBES)}")
        spec = PROBES[probe]
        if seeds is not None:
            spec = replace(spec, seeds=seeds_of(seeds))
        manifest = freeze_probe(spec, sampling_seed)
    else:
        config = FreezeConfig(
            suite=suite,
            sampling_seed=sampling_seed,
            stressor_samples=stressor_samples,
            samples_per_scene=samples_per_scene,
            cases_per_bin=cases_per_bin,
        )
        if seeds is not None:
            config = replace(config, seeds=seeds_of(seeds))
        with _Bar(suite) as bar:
            manifest = freeze(config, bar.tick)
    out.parent.mkdir(parents=True, exist_ok=True)
    manifest.save(out)
    tags = Counter(c.tag for c in manifest.cases)
    typer.echo(f"{len(manifest.cases)} cases -> {out}")
    for tag, count in sorted(tags.items()):
        typer.echo(f"  {tag}: {count}")


@app.command("run")
def run_command(
    suite: list[Path] = typer.Option(
        [],
        "--suite",
        exists=True,
        help=f"A frozen manifest. Repeatable. With none and no --probes, {DEFAULT_SUITE} is frozen once.",
    ),
    probes: bool = typer.Option(False, "--probes", help="Freeze and run every probe as well."),
    blueprint: str = typer.Option(DEFAULT_BLUEPRINT, help="Blueprint with an EpisodeDriver."),
    split: str = typer.Option("dev", help="dev, held_out or all."),
    case: list[str] = typer.Option(
        [],
        "--case",
        help="Only these cases: a tag, a tag and scene like narrow_door-s3, or a full id.",
    ),
    procs: int = typer.Option(4, min=1, help="Episodes running at once."),
    out: Path | None = typer.Option(None, "--out", help="Run directory, new."),
    policy: Path | None = typer.Option(
        None, help="Body policy file for the sim Go2, short for --set SimGo2World.policy=PATH."
    ),
    viewer: bool = typer.Option(
        False,
        "--viewer/--no-viewer",
        help="Open a Rerun viewer for every episode. One window each, so use --procs 1.",
    ),
    setting: list[str] = typer.Option(
        [], "--set", help="Module config override, Module.field=value. Repeatable."
    ),
    keep: str = typer.Option(
        "all", help="all, or failures to delete the recording of a success once it is scored."
    ),
) -> None:
    """Validate and run the selected cases, several at a time, and score each recording.

    Several suites run one after another, each into its own directory under the run directory,
    with one report for all of them.
    """
    require_simulation()
    require_viewer()
    if blueprint == DEFAULT_BLUEPRINT:
        require_default_blueprint()
    from dimos.navigation.bench.runner import (
        RUNS_DIR,
        LowDiskError,
        RunConfig,
        new_run_dir,
        run as run_suite,
    )
    from dimos.navigation.bench.suite import PROBES, FreezeConfig, Manifest, freeze, freeze_probe

    if split not in ("dev", "held_out", "all"):
        raise typer.BadParameter("split must be dev, held_out or all")
    if keep not in ("all", "failures"):
        raise typer.BadParameter("keep must be all or failures")
    suites = list(suite)
    if not suites and not probes:
        default = RUNS_DIR / f"{DEFAULT_SUITE}.json"
        if not default.exists():
            with _Bar(DEFAULT_SUITE) as bar:
                manifest = freeze(FreezeConfig(suite=DEFAULT_SUITE), bar.tick)
            default.parent.mkdir(parents=True, exist_ok=True)
            manifest.save(default)
        suites.append(default)
    several = probes or len(suites) > 1
    if out is None:
        out = new_run_dir("suites" if several else Manifest.load(suites[0]).suite)
    if probes:
        out.mkdir(parents=True)
        for name, probe in PROBES.items():
            typer.echo(f"freezing {name}")
            freeze_probe(probe).save(out / f"{name}.json")
            suites.append(out / f"{name}.json")
    config = RunConfig(
        suite=suites[0],
        blueprint=blueprint,
        split=None if split == "all" else cast("Split", split),
        cases=tuple(case),
        procs=procs,
        out_dir=out,
        overrides=tuple(override_flag(s) for s in setting)
        + (() if policy is None else (override_flag(f"SimGo2World.policy={policy}"),)),
        viewer=viewer,
        keep=cast("Keep", keep),
    )
    signal.signal(signal.SIGTERM, _interrupt)
    run_dir = out
    try:
        for path in suites:
            run_dir = out / Manifest.load(path).suite if several else out
            with _Bar(path.stem) as bar:
                run_suite(replace(config, suite=path, out_dir=run_dir), _report(bar))
            typer.echo(f"run finished -> {run_dir}")
            _finish(run_dir)
    except (KeyboardInterrupt, LowDiskError) as stop:
        low = isinstance(stop, LowDiskError)
        typer.echo(f"run stopped, {stop} -> {run_dir}" if low else f"run interrupted -> {run_dir}")
        _finish(run_dir)
        if several:
            typer.echo(f"report -> {_write_report(out)}")
        if low:
            raise typer.Exit(1) from stop
        raise
    if several:
        typer.echo(f"report -> {_write_report(out)}")


@app.command("score")
def score_command(
    run_dir: Path = typer.Argument(..., exists=True, help="A run directory."),
) -> None:
    """Score every episode of a run again from its recording."""
    require_simulation()
    from dimos.navigation.bench.runner import UnscorableRunError, rescore

    try:
        _summary(rescore(run_dir))
    except UnscorableRunError as refused:
        typer.echo(str(refused))
        raise typer.Exit(1) from refused


@app.command("report")
def report_command(
    runs: list[str] = typer.Argument(
        ...,
        help="A run directory, or a quoted glob of them. A case run again keeps its latest attempt.",
    ),
    baseline: list[str] = typer.Option(
        [],
        "--baseline",
        help="A baseline run directory, or a quoted glob of them. Repeatable. Adds a case by case comparison on top.",
    ),
    new_label: str | None = typer.Option(None, help="Name of the runs on the page."),
    baseline_label: str | None = typer.Option(None, help="Name of the baseline on the page."),
    out: Path | None = typer.Option(
        None,
        "--out",
        help="The page. Default: report.html in the run directory, or in the common parent of several.",
    ),
) -> None:
    """Write the report of the runs, with a comparison against a baseline and its numbers as json beside it."""
    require_simulation()
    from dimos.navigation.bench.report import REPORT_FILE, load_side, write

    new_dirs, base_dirs = run_dirs(runs), run_dirs(baseline)
    try:
        new = load_side(new_label or label_of(new_dirs), new_dirs)
        base = load_side(baseline_label or label_of(base_dirs), base_dirs) if base_dirs else None
    except ValueError as missing:
        raise typer.BadParameter(str(missing)) from missing
    if out is None:
        folder = (
            new_dirs[0]
            if len(new_dirs) == 1
            else os.path.commonpath([d.resolve() for d in new_dirs])
        )
        out = Path(folder) / REPORT_FILE
    path = write(new, out, base)
    typer.echo(path)
    if base is not None:
        typer.echo(f"{path}.json")


@app.command("replay")
def replay_command(
    episode: str = typer.Argument(
        ..., help="An episode directory, or a case id to find in the newest run."
    ),
    speed: float = typer.Option(1.0, min=0.01, help="Playback pace relative to the recording."),
    loop: bool = typer.Option(True, help="Start over at the end."),
    rerun: bool = typer.Option(True, help="Also open the episode's replay file in Rerun."),
) -> None:
    """Play the episode back: body motion in a MuJoCo viewer, the replay file in Rerun."""
    require_simulation()
    from dimos.navigation.bench.playback import find_episode, play

    play(find_episode(episode), speed=speed, loop=loop, rerun=rerun)


def _interrupt(*_: object) -> None:
    raise KeyboardInterrupt


class _Bar:
    """A bar over a long command's steps, with a status beside it and lines printed above it."""

    def __init__(self, name: str) -> None:
        self._bar = Bar(
            TextColumn("{task.description}"),
            BarColumn(),
            MofNCompleteColumn(),
            TimeElapsedColumn(),
            TimeRemainingColumn(),
            TextColumn("{task.fields[status]}"),
        )
        self._task = self._bar.add_task(name, total=None, status="")

    def __enter__(self) -> _Bar:
        self._bar.start()
        return self

    def __exit__(self, *_: object) -> None:
        self._bar.stop()

    def tick(self, done: int, total: int, status: str) -> None:
        self._bar.update(self._task, total=total, completed=done, status=status)

    def say(self, line: str) -> None:
        self._bar.console.print(line, highlight=False, markup=False)


def _report(bar: _Bar) -> Report:
    def report(progress: Progress) -> None:
        if progress.finished is not None:
            episode, verdict = progress.finished
            bar.say(f"{episode:44} {verdict}")
        tally = "  ".join(f"{k} {n}" for k, n in progress.outcomes.most_common())
        bar.tick(progress.done, progress.total, f"{tally}  running {len(progress.running)}")

    return report


def _finish(run_dir: Path) -> None:
    """Print the run's summary and write its report, if any episode finished."""
    from dimos.navigation.bench.runner import RESULTS_FILE

    results = run_dir / RESULTS_FILE
    if not results.exists():
        return
    _summary(results)
    typer.echo(f"report -> {_write_report(run_dir)}")


def _write_report(run_dir: Path) -> Path:
    from dimos.navigation.bench.report import REPORT_FILE, load_side, write

    return write(load_side(run_dir.name, [run_dir]), run_dir / REPORT_FILE)


def _summary(results: Path) -> None:
    rows = [json.loads(line) for line in results.read_text().splitlines() if line.strip()]
    outcomes = Counter(str(row["outcome"] or row["error"]) for row in rows)
    typer.echo(f"{len(rows)} episodes")
    for outcome, count in outcomes.most_common():
        typer.echo(f"  {outcome}: {count}")


@app.command("recordings")
def recordings_command(
    inputs: list[Path] = typer.Argument(..., exists=True, help="Go2 .db files or folders of them."),
    baseline: str = typer.Option("main", "--baseline", help="Baseline commit."),
    new: str | None = typer.Option(None, help="Candidate commit. Defaults to the working tree."),
    out: Path | None = typer.Option(None, help="Local HTML file. Includes camera stills."),
    open_page: bool = typer.Option(True, "--open/--no-open", help="Open the local report."),
) -> None:
    """Compare Go2 routes on real lidar. Run inside a trusted dimOS checkout."""
    import shutil
    import sqlite3
    import subprocess
    import tarfile
    import webbrowser

    from dimos.constants import STATE_DIR
    from dimos.navigation.bench.recordings import compare

    files = sorted(
        {file.resolve() for arg in inputs for file in (arg.glob("*.db") if arg.is_dir() else [arg])}
    )
    if not files or any(file.suffix != ".db" or not file.is_file() for file in files):
        raise typer.BadParameter("Expected local Go2 .db files")
    if len({file.stem for file in files}) != len(files):
        raise typer.BadParameter("Recordings must have distinct names")
    page = (out or STATE_DIR / "nav-bench" / "recordings.html").resolve()
    if page.suffix != ".html":
        raise typer.BadParameter("--out must end in .html")
    try:
        typer.echo(compare(files, baseline, new, page))
    except (
        ValueError,
        sqlite3.Error,
        OSError,
        subprocess.CalledProcessError,
        tarfile.TarError,
    ) as error:
        typer.echo(str(error), err=True)
        raise typer.Exit(1) from error
    typer.echo(page)
    if open_page and not webbrowser.open(page.as_uri()):
        if os.environ.get("WSL_DISTRO_NAME") and shutil.which("explorer.exe"):
            windows_path = subprocess.check_output(["wslpath", "-w", page], text=True).strip()
            subprocess.run(["explorer.exe", windows_path], check=False)
        else:
            typer.echo("No browser found. Open the HTML file above.")
