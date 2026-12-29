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

"""GSC benchmark: replay the recordings in recordings.json through pgo-eval for a candidate (and optionally a base),
then score every run against ground truth.

  run    -> <out>/cand/<map>/ and <out>/base/<map>/ (config.json, a.json, a.kf*, solve.jsonl, a.log, run.log,
            summary.json), then score
  score  -> <out>/scores.json keyed "<side>/<map>", and a cand vs base table
"""

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from typing import Any

from dimos.constants import CACHE_DIR
from dimos.navigation.gsc_pgo.benchmark import overshoots, timing as timing_report
from dimos.navigation.gsc_pgo.benchmark.score import ScoreLimits, score_run
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

HERE = Path(__file__).resolve().parent
CRATES = HERE.parents[4] / "crates"
CRATE = CRATES / "dimos-gsc-pgo"
SCAN_CONTEXT_CRATE = CRATES / "dimos-scan-context"
RECORDINGS = {
    recording["name"]: recording
    for recording in json.loads((HERE / "recordings.json").read_text())["recordings"]
}
DEFAULT_TIMING = "mac"
# what a run writes besides its a.* files
RUN_OUTPUTS = ("solve.jsonl", "summary.json", "overshoots.jsonl", "scan_context.json", "run.log")
# every run: the outputs the replay page reads
FIXED_ARGS = ["--config", "config.json", "--output", "a.json", "--event-dump", "a.kf"]


def unit_share(text: str) -> float:
    """A number from 0 to 1 (argparse type): NaN or one outside would silently miscount."""
    value = float(text)
    if not 0.0 <= value <= 1.0:
        raise argparse.ArgumentTypeError(f"{text} is not between 0 and 1")
    return value


def cargo_build(crate: Path, name: str = "pgo-eval") -> Path:
    """Build the `name` binary in `crate` (cargo, else the repo's nix dev shell) and return it."""
    cargo = ["cargo", "build", "--release", "--features", "native", "--bin", name]
    if not shutil.which("cargo"):
        # the nearest flake: the repo's, or an older rev's own crate flake
        flake_dir = next(
            folder for folder in (crate, *crate.parents) if (folder / "flake.nix").is_file()
        )
        cargo = ["nix", "develop", f"path:{flake_dir}", "--command", *cargo]
    logger.info(f"building {name} in {crate}")
    subprocess.run(cargo, cwd=crate, check=True)
    return target_dir(crate, cargo[: cargo.index("cargo")]) / "release" / name


def target_dir(crate: Path, prefix: list[str] | None = None) -> Path:
    """The crate's cargo target dir (honours CARGO_TARGET_DIR and the workspace)."""
    command = [*(prefix or []), "cargo", "metadata", "--format-version", "1", "--no-deps"]
    metadata = subprocess.run(command, cwd=crate, check=True, capture_output=True, text=True)
    return Path(json.loads(metadata.stdout)["target_directory"])


def binary(path: str | None, rev: str | None, build: bool) -> Path:
    """pgo-eval: a given path, a git rev built once into the cache, or this working tree's (built with --build)."""
    if path:
        return Path(path).expanduser().resolve()
    if rev:
        sha = subprocess.run(
            ["git", "rev-parse", rev], cwd=HERE, check=True, capture_output=True, text=True
        ).stdout.strip()
        out = CACHE_DIR / "gsc_benchmark/bin" / sha / "pgo-eval"
        # a rev split into packages has its own scan_context, which must write the candidates its pgo-eval reads
        has_scan_context = (
            subprocess.run(
                [
                    "git",
                    "cat-file",
                    "-e",
                    f"{sha}:packages/dimos-navigation/crates/dimos-scan-context",
                ],
                cwd=HERE,
                capture_output=True,
            ).returncode
            == 0
        )
        if not out.is_file() or (
            has_scan_context and not (out.parent / "scan-context-offline").is_file()
        ):
            with tempfile.TemporaryDirectory() as tmp:
                subprocess.run(
                    ["git", "worktree", "add", "--detach", tmp, sha], cwd=HERE, check=True
                )
                try:
                    built = cargo_build(
                        next(
                            path
                            # the crate's folder before and after dimOS was split into packages
                            for pattern in (
                                "packages/*/crates/dimos-gsc-pgo",
                                "dimos/navigation/**/gsc_pgo/rust",
                            )
                            for path in Path(tmp).glob(pattern)
                        )
                    )
                    out.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(built, out)
                    # the rev's own scan_context beside it: candidates must be read as that rev wrote them
                    for crate in Path(tmp).glob("packages/*/crates/dimos-scan-context"):
                        shutil.copy2(cargo_build(crate, "scan-context-offline"), out.parent)
                finally:
                    subprocess.run(
                        ["git", "worktree", "remove", "--force", tmp], cwd=HERE, check=True
                    )
        return out
    built = cargo_build(CRATE) if build else target_dir(CRATE) / "release/pgo-eval"
    if not built.is_file():
        sys.exit(f"no pgo-eval at {built}: pass --build, --binary or --rev")
    return built


def dataset(name: str, overrides: dict[str, Path], data_dir: Path) -> Path | None:
    """The recording's db: a --db override, else its cloud upload, pulled into data_dir once."""
    if name in overrides:
        return overrides[name]
    upload = RECORDINGS[name].get("cloud")
    if not upload:
        logger.info(f"{name}: skipped, {RECORDINGS[name]['note']}; pass --db {name}=PATH")
        return None
    out = data_dir / f"{upload}.db"
    if not out.is_file():
        logger.info(f"{name}: pulling {upload} -> {out} (needs `dimos login`)")
        # the app package's command, which dimos-navigation can't import
        dimos = Path(sys.executable).with_name("dimos")
        subprocess.run([str(dimos), "data", "pull", upload, "--dest", str(out)], check=True)
    return out


def json_arg(text: str) -> dict[str, Any]:
    """A json object given inline or as a file path."""
    obj: dict[str, Any] = (
        json.loads(text)
        if text.lstrip().startswith("{")
        else json.loads(Path(text).expanduser().read_text())
    )
    return obj


def parse_timing(text: str | None) -> tuple[str | None, dict[str, str]]:
    """--timing: one timing for every recording (mac, jetson or a file), or `mac=FILE,jetson=FILE`: each recording's
    own `timings`, with these files standing in for those names (an older rev's fields)."""
    if not text or "=" not in text:
        return text, {}
    return None, dict(pair.split("=", 1) for pair in text.split(","))


def side_config(timing: str, overlay: str, files: dict[str, str]) -> dict[str, Any]:
    """config.json | the timing estimates (mac, jetson or a json file; `files` replaces a name) | the overlay."""
    timing_file = files.get(timing) or (
        str(HERE / f"{timing}.json") if timing in ("mac", "jetson") else timing
    )
    return json_arg(str(HERE / "config.json")) | json_arg(timing_file) | json_arg(overlay or "{}")


def run_one(
    pgo_eval: Path,
    recording: dict[str, Any],
    db: Path,
    out: Path,
    config: dict[str, Any],
    timing: str,
    stationary_tail_s: float,
    nondeterministic: bool = False,
    extra_args: tuple[str, ...] = (),
) -> int:
    # a previous run's outputs must not be scored as this one's (other files, such as a --db inside, stay)
    for old_output in [*out.glob("a.*"), *(out / name for name in RUN_OUTPUTS)]:
        old_output.unlink(missing_ok=True)
    out.mkdir(parents=True, exist_ok=True)
    (out / "config.json").write_text(json.dumps(config, indent=1) + "\n")
    command = [str(pgo_eval), "--db", str(db), "--odom-stream", recording["odom"]]
    command += ["--lidar-stream", recording["lidar"], *FIXED_ARGS]
    command += ["--stationary-tail-s", f"{stationary_tail_s:g}", *extra_args]
    if nondeterministic:
        # a real robot as fast as possible: recorded scan times, real worker pools, no holds, a real-time stationary tail
        command.append("--live")
    logger.info(f"{out}: {' '.join(command)}")
    with open(out / "a.log", "w") as stdout, open(out / "run.log", "w") as stderr:
        result = subprocess.run(command, cwd=out, stdout=stdout, stderr=stderr)
    summary = {"recording": recording["name"], "timing": timing, "returncode": result.returncode}
    (out / "summary.json").write_text(json.dumps(summary | {"command": command}, indent=1) + "\n")
    logger.info(f"{out}: exit {result.returncode}")
    return result.returncode


def takes_scan_context(pgo_eval: Path) -> bool:
    """Whether this pgo-eval runs the scan_context module beside it (`--scan-context`); an older one runs it in process."""
    probe = subprocess.run([str(pgo_eval), "--scan-context"], capture_output=True, text=True)
    return "--scan-context needs a value" in probe.stderr


def run(args: argparse.Namespace) -> None:
    names = list(RECORDINGS) if args.recordings == "all" else args.recordings.split(",")
    if unknown := [name for name in names if name not in RECORDINGS]:
        sys.exit(f"unknown recordings {unknown}; known: {', '.join(RECORDINGS)}")
    overrides = parse_dbs(args.db)
    sides = {
        "cand": (binary(args.binary, args.rev, args.build), args.config, parse_timing(args.timing))
    }
    if args.base or args.base_binary:
        sides["base"] = (
            binary(args.base_binary, args.base, False),
            args.base_config or args.config,
            parse_timing(args.base_timing or args.timing),
        )
    head_scan_context = cargo_build(SCAN_CONTEXT_CRATE, "scan-context-offline")

    def scan_context_for(pgo_eval: Path) -> Path:
        """The scan-context-offline built with this pgo-eval (a rev's own, beside it), else this tree's."""
        beside = pgo_eval.parent / "scan-context-offline"
        return beside if beside.is_file() else head_scan_context

    streams = {side: takes_scan_context(pgo_eval) for side, (pgo_eval, _, _) in sides.items()}
    jobs = []
    for name in names:
        db = dataset(name, overrides, args.data_dir)
        if db is None:
            continue
        for side, (pgo_eval, overlay, (timing, files)) in sides.items():
            timings = [timing] if timing else RECORDINGS[name].get("timings", [DEFAULT_TIMING])
            # --only-timing: of a recording's own timings, run only these (e.g. mac: no <map>_jetson copy)
            if args.only_timing:
                timings = [
                    timing_name
                    for timing_name in timings
                    if timing_name in args.only_timing.split(",")
                ]
            for timing_name in timings:
                # a timing other than the default is its own map dir (huge_l1_jetson)
                map_dir = (
                    args.out
                    / side
                    / (
                        name
                        if timing_name == DEFAULT_TIMING
                        else f"{name}_{Path(timing_name).stem}"
                    )
                )
                config = side_config(timing_name, overlay, files)
                if args.nondeterministic:
                    config["mode"] = "fast"
                # scan context runs as its module would, in lockstep beside the replay
                extra_args = (
                    ("--scan-context", str(scan_context_for(pgo_eval))) if streams[side] else ()
                )
                jobs.append(
                    (
                        pgo_eval,
                        RECORDINGS[name],
                        db,
                        map_dir,
                        config,
                        timing_name,
                        args.stationary_tail_s,
                        args.nondeterministic,
                        extra_args,
                    )
                )
    with ThreadPoolExecutor(args.jobs) as pool:
        exit_codes = list(pool.map(lambda job: run_one(*job), jobs))
    score(argparse.Namespace(**vars(args), write=None))
    if failed := sum(code != 0 for code in exit_codes):
        sys.exit(f"{failed} of {len(jobs)} replays failed (see their run.log)")


def parse_dbs(pairs: list[str]) -> dict[str, Path]:
    return {
        name: Path(path).expanduser().resolve()
        for name, path in (pair.split("=", 1) for pair in pairs)
    }


def score(args: argparse.Namespace) -> None:
    overrides = parse_dbs(args.db)
    scores = {}
    for run_dir in sorted(args.out.glob("*/*/a.kf")):
        run_dir = run_dir.parent
        summary = (
            json.loads((run_dir / "summary.json").read_text())
            if (run_dir / "summary.json").is_file()
            else {}
        )
        name = summary.get("recording") or run_dir.name.removesuffix("_jetson")
        if name not in RECORDINGS:
            logger.info(f"{run_dir}: not a known recording, skipped")
            continue
        if summary.get("returncode", 0) != 0:
            logger.warning(f"{run_dir}: pgo-eval exited {summary['returncode']}, not scored")
            continue
        command = summary.get("command", [])
        db = overrides.get(name) or (
            Path(command[command.index("--db") + 1]) if "--db" in command else None
        )
        key = f"{run_dir.parent.name}/{run_dir.name}"
        logger.info(f"scoring {key}")
        scores[key] = score_run(
            run_dir,
            RECORDINGS[name],
            db,
            ScoreLimits(
                args.min_live_keyframes,
                args.gt_span_slack_s,
                args.closure_off_m,
                args.visit_gap_s,
                args.kept_weight,
            ),
        )
        records = overshoots.read(run_dir)
        if records is not None:
            scores[key]["overshoot_records"] = overshoots.summary(records, args.worst_overshoots)
    path = args.write or args.out / "scores.json"
    path.write_text(json.dumps(scores, indent=1) + "\n")
    print_table(scores)
    print()
    overshoots.print_report(scores)
    logger.info(f"wrote {path}")


def print_table(scores: dict[str, Any]) -> None:
    """One row per map and side: GT error, tag spread, closures, overshoots, speed."""
    columns = {
        "final med": ("gt", "final", "median_m"),
        "final p95": ("gt", "final", "p95_m"),
        "live med": ("live_moment", "robot_median_m"),
        "live p95": ("live_moment", "robot_p95_m"),
        "tag final": ("tags", "final", "mean_spread_m"),
        "tag live": ("tags", "live", "mean_spread_m"),
        "committed": ("committed",),
        "kept": ("kept",),
        "x real": ("summary", "x_real"),
    }

    def cell(entry: dict[str, Any] | None, path: tuple[str, ...]) -> str:
        for key in path:
            entry = entry.get(key) if isinstance(entry, dict) else None
        return "-" if entry is None else str(entry)

    print(
        f"{'map':24} {'side':5}" + "".join(f"{header:>11}" for header in [*columns, "overshoots"])
    )
    for key in sorted(scores, key=lambda score_key: (score_key.split("/", 1)[1], score_key)):
        entry = scores[key]
        overshoots = sum(
            overshoot_count
            for overshoot_count, _ in (entry["summary"].get("overshoots") or {}).values()
        )
        side, name = key.split("/", 1)
        print(
            f"{name:24} {side:5}"
            + "".join(f"{cell(entry, path):>11}" for path in columns.values())
            + f"{overshoots:>11}"
        )


def add_score_flags(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "--min-live-keyframes",
        type=int,
        default=20,
        help="GT keyframes the live error needs before a fit means anything",
    )
    parser.add_argument(
        "--gt-span-slack-s",
        type=float,
        default=1.0,
        help="keyframes this far outside GT's time span get no GT",
    )
    parser.add_argument(
        "--closure-off-m",
        type=float,
        default=10.0,
        help="a committed closure whose measured distance is this far from GT's counts as off",
    )
    parser.add_argument(
        "--visit-gap-s",
        type=float,
        default=20.0,
        help="tag sightings this far apart start a new visit",
    )
    parser.add_argument(
        "--kept-weight",
        type=unit_share,
        default=0.5,
        help="a closure whose final GNC weight is above this counts as kept",
    )
    parser.add_argument(
        "--worst-overshoots",
        type=int,
        default=5,
        help="overshoots listed per run in the score report, worst first",
    )


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    commands = parser.add_subparsers(dest="command", required=True)
    run_parser = commands.add_parser("run", help="run pgo-eval over the recordings, then score")
    run_parser.add_argument("--out", type=Path, required=True, help="output dir")
    run_parser.add_argument(
        "--recordings", default="all", help="comma-separated names from recordings.json, or all"
    )
    run_parser.add_argument(
        "--binary", help="candidate pgo-eval (default: this working tree's, see --build)"
    )
    run_parser.add_argument("--rev", help="candidate git rev, built once into the cache")
    run_parser.add_argument(
        "--build", action="store_true", help="build this working tree's pgo-eval first"
    )
    run_parser.add_argument("--base", help="base git rev, built once into the cache")
    run_parser.add_argument("--base-binary", help="base pgo-eval path")
    run_parser.add_argument(
        "--config",
        default="",
        help="settings laid over config.json (json object or file), both sides",
    )
    run_parser.add_argument("--base-config", help="settings for the base instead of --config")
    run_parser.add_argument(
        "--timing",
        help="deterministic_config estimates: mac, jetson or a json file (default: each "
        "recording's `timings`, else mac); a timing other than mac runs in <map>_<timing>/",
    )
    run_parser.add_argument(
        "--base-timing",
        help="timing for the base instead of --timing (an older rev's own fields; mac=FILE,jetson=FILE "
        "keeps each recording's timings)",
    )
    run_parser.add_argument(
        "--db", action="append", default=[], metavar="NAME=PATH", help="use this db for a recording"
    )
    run_parser.add_argument(
        "--data-dir",
        type=Path,
        default=CACHE_DIR / "gsc_benchmark",
        help="where cloud recordings are pulled to (default: the dimos cache)",
    )
    run_parser.add_argument("--jobs", type=int, default=1, help="pgo-eval runs at once")
    run_parser.add_argument(
        "--stationary-tail-s",
        type=float,
        default=3600.0,
        help="seconds of the robot standing still after the recording, so pending solves land (default an hour)",
    )
    run_parser.add_argument(
        "--nondeterministic",
        action="store_true",
        help="simulate a real robot running as fast as possible: scans at their recorded times (1x real time), every job "
        "on the real worker pools with no holds (mode fast); not reproducible run to run; the stationary tail runs until "
        "the pipeline is idle",
    )
    run_parser.add_argument(
        "--only-timing",
        help="comma-separated timing names (mac, jetson): of each recording's own timings, run only these",
    )
    add_score_flags(run_parser)
    score_parser = commands.add_parser("score", help="(re)score <out>/{cand,base}/<map>/")
    score_parser.add_argument("out", type=Path)
    score_parser.add_argument("--write", type=Path, help="scores file (default <out>/scores.json)")
    score_parser.add_argument(
        "--db",
        action="append",
        default=[],
        metavar="NAME=PATH",
        help="db for GT/tags instead of the run's --db",
    )
    add_score_flags(score_parser)
    timing_parser = commands.add_parser(
        "timing", help="per-job timing, cand vs base: slower or worse-scaling stages"
    )
    timing_parser.add_argument("out", type=Path)
    timing_parser.add_argument(
        "--timing-files",
        default=f"mac={HERE / 'mac.json'},jetson={HERE / 'jetson.json'}",
        help="NAME=FILE,...: what each timing file assumes relative to the first (not measured)",
    )
    timing_parser.add_argument(
        "--false-flag-rate",
        type=float,
        default=0.05,
        help='significance level of the cand-vs-base "slower" and "scales worse" tests',
    )
    args = parser.parse_args()
    if args.command == "run":
        run(args)
    elif args.command == "score":
        score(args)
    else:
        report = timing_report.compare(args.out, args.false_flag_rate)
        (args.out / "timing.json").write_text(json.dumps(report, indent=1) + "\n")
        files = {
            name: Path(path)
            for name, path in (pair.split("=", 1) for pair in args.timing_files.split(","))
        }
        timing_report.print_report(report, timing_report.implied_by(files))


if __name__ == "__main__":
    main()
