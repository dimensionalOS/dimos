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
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from typing import Any

from dimos.constants import CACHE_DIR
from dimos.navigation.gsc_pgo.benchmark import overshoots, timing as timing_report
from dimos.navigation.gsc_pgo.benchmark.score import score_run

HERE = Path(__file__).resolve().parent
CRATE = HERE.parent / "rust"
SCAN_CONTEXT_CRATE = HERE.parent.parent / "scan_context" / "rust"
RECORDINGS = {
    r["name"]: r for r in json.loads((HERE / "recordings.json").read_text())["recordings"]
}
DEFAULT_TIMING = "mac"
# every run: the outputs the replay page reads
FIXED_ARGS = ["--config", "config.json", "--output", "a.json", "--event-dump", "a.kf"]


# overshoots listed per run in the score report, worst first (a display length)
WORST_OVERSHOOTS = 5


def log(message: str) -> None:
    print(message, file=sys.stderr, flush=True)


def cargo_build(crate: Path, name: str = "pgo-eval") -> Path:
    """Build the `name` binary in `crate` (cargo, else the crate's nix flake) and return it."""
    cargo = ["cargo", "build", "--release", "--features", "native", "--bin", name]
    if not shutil.which("cargo"):
        cargo = ["nix", "develop", "path:.", "--command", *cargo]
    log(f"building {name} in {crate}")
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
        if not out.is_file():
            with tempfile.TemporaryDirectory() as tmp:
                subprocess.run(
                    ["git", "worktree", "add", "--detach", tmp, sha], cwd=HERE, check=True
                )
                try:
                    built = cargo_build(
                        next(Path(tmp).glob("dimos/navigation/**/gsc_pgo/rust/Cargo.toml")).parent
                    )
                    out.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(built, out)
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
        log(f"{name}: skipped, {RECORDINGS[name]['note']}; pass --db {name}=PATH")
        return None
    out = data_dir / f"{upload}.db"
    if not out.is_file():
        from dimos.cloud.data import CloudData

        log(f"{name}: pulling {upload} -> {out} (needs `dimos login`)")
        CloudData().pull(upload, out)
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
) -> None:
    out.mkdir(parents=True, exist_ok=True)
    (out / "config.json").write_text(json.dumps(config, indent=1) + "\n")
    command = [str(pgo_eval), "--db", str(db), "--odom-stream", recording["odom"]]
    command += ["--lidar-stream", recording["lidar"], *FIXED_ARGS]
    command += ["--stationary-tail-s", f"{stationary_tail_s:g}", *extra_args]
    if nondeterministic:
        # a real robot as fast as possible: recorded scan times, real worker pools, no holds, a real-time stationary tail
        command.append("--live")
    log(f"{out}: {' '.join(command)}")
    with open(out / "a.log", "w") as stdout, open(out / "run.log", "w") as stderr:
        result = subprocess.run(command, cwd=out, stdout=stdout, stderr=stderr)
    summary = {"recording": recording["name"], "timing": timing, "returncode": result.returncode}
    (out / "summary.json").write_text(json.dumps(summary | {"command": command}, indent=1) + "\n")
    log(f"{out}: exit {result.returncode}")


# the config fields that decide the keyframes or the scan context answers, and so key a precomputed candidate file
KEYFRAME_AND_SCAN_CONTEXT_FIELDS = (
    "keyframe_",
    "auto_aggregate_cloud_size",
    "submap_resolution",
    "scan_context_",
    "scan_reach_share",
    "closure_target_extra_",
    "planar_pose_graph",
)


def closure_candidates(
    cache: Path,
    pgo_eval: Path,
    recording: dict[str, Any],
    db: Path,
    config: dict[str, Any],
    stationary_tail_s: float,
) -> Path:
    """The map's precomputed scan context candidates, made once per keyframe/scan-context config: a pgo-eval run dumps
    its keyframe clouds, then scan-context-offline answers them."""
    keyed = {k: v for k, v in config.items() if k.startswith(KEYFRAME_AND_SCAN_CONTEXT_FIELDS)}
    key = hashlib.sha256(json.dumps(keyed, sort_keys=True).encode()).hexdigest()[:12]
    out = cache / f"{recording['name']}_{key}.candidates.bin"
    if out.is_file():
        return out
    prep = cache / f"{recording['name']}_{key}.prep"
    run_one(
        pgo_eval,
        recording,
        db,
        prep,
        config,
        DEFAULT_TIMING,
        stationary_tail_s,
        extra_args=("--keyframe-clouds", "kf_clouds.bin"),
    )
    offline = cargo_build(SCAN_CONTEXT_CRATE, "scan-context-offline")
    keyframes = prep / "kf_clouds.bin"
    subprocess.run([str(offline), "--keyframes", str(keyframes), "--output", str(out)], check=True)
    # the clouds run to hundreds of MB; the candidates and the prep run's logs stay
    keyframes.unlink()
    return out


def run(args: argparse.Namespace) -> None:
    names = list(RECORDINGS) if args.recordings == "all" else args.recordings.split(",")
    if unknown := [n for n in names if n not in RECORDINGS]:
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
    jobs = []
    for name in names:
        db = dataset(name, overrides, args.data_dir)
        if db is None:
            continue
        for side, (pgo_eval, overlay, (timing, files)) in sides.items():
            timings = [timing] if timing else RECORDINGS[name].get("timings", [DEFAULT_TIMING])
            # --only-timing: of a recording's own timings, run only these (e.g. mac: no <map>_jetson copy)
            if args.only_timing:
                timings = [t for t in timings if t in args.only_timing.split(",")]
            for t in timings:
                # a timing other than the default is its own map dir (huge_l1_jetson)
                map_dir = (
                    args.out / side / (name if t == DEFAULT_TIMING else f"{name}_{Path(t).stem}")
                )
                config = side_config(t, overlay, files)
                if args.nondeterministic:
                    config["mode"] = "fast"
                # precomputed scan context: every run takes the same candidates, and no scan context runs inside GSC
                extra_args: tuple[str, ...] = ()
                if args.closure_candidates:
                    candidates = closure_candidates(
                        args.closure_candidates,
                        pgo_eval,
                        RECORDINGS[name],
                        db,
                        config,
                        args.stationary_tail_s,
                    )
                    extra_args = ("--closure-candidates", str(candidates))
                jobs.append(
                    (
                        pgo_eval,
                        RECORDINGS[name],
                        db,
                        map_dir,
                        config,
                        t,
                        args.stationary_tail_s,
                        args.nondeterministic,
                        extra_args,
                    )
                )
    with ThreadPoolExecutor(args.jobs) as pool:
        list(pool.map(lambda job: run_one(*job), jobs))
    score(argparse.Namespace(out=args.out, write=None, db=args.db))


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
            log(f"{run_dir}: not a known recording, skipped")
            continue
        command = summary.get("command", [])
        db = overrides.get(name) or (
            Path(command[command.index("--db") + 1]) if "--db" in command else None
        )
        key = f"{run_dir.parent.name}/{run_dir.name}"
        log(f"scoring {key}")
        scores[key] = score_run(run_dir, RECORDINGS[name], db)
        records = overshoots.read(run_dir)
        if records is not None:
            scores[key]["overshoot_records"] = overshoots.summary(records, WORST_OVERSHOOTS)
    path = args.write or args.out / "scores.json"
    path.write_text(json.dumps(scores, indent=1) + "\n")
    print_table(scores)
    print()
    overshoots.print_report(scores)
    log(f"wrote {path}")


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

    print(f"{'map':24} {'side':5}" + "".join(f"{h:>11}" for h in [*columns, "overshoots"]))
    for key in sorted(scores, key=lambda k: (k.split("/", 1)[1], k)):
        entry = scores[key]
        overshoots = sum(o for o, _ in (entry["summary"].get("overshoots") or {}).values())
        side, name = key.split("/", 1)
        print(
            f"{name:24} {side:5}"
            + "".join(f"{cell(entry, p):>11}" for p in columns.values())
            + f"{overshoots:>11}"
        )


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    commands = parser.add_subparsers(dest="command", required=True)
    r = commands.add_parser("run", help="run pgo-eval over the recordings, then score")
    r.add_argument("--out", type=Path, required=True, help="output dir")
    r.add_argument(
        "--recordings", default="all", help="comma-separated names from recordings.json, or all"
    )
    r.add_argument(
        "--binary", help="candidate pgo-eval (default: this working tree's, see --build)"
    )
    r.add_argument("--rev", help="candidate git rev, built once into the cache")
    r.add_argument("--build", action="store_true", help="build this working tree's pgo-eval first")
    r.add_argument("--base", help="base git rev, built once into the cache")
    r.add_argument("--base-binary", help="base pgo-eval path")
    r.add_argument(
        "--config",
        default="",
        help="settings laid over config.json (json object or file), both sides",
    )
    r.add_argument("--base-config", help="settings for the base instead of --config")
    r.add_argument(
        "--timing",
        help="deterministic_config estimates: mac, jetson or a json file (default: each "
        "recording's `timings`, else mac); a timing other than mac runs in <map>_<timing>/",
    )
    r.add_argument(
        "--base-timing",
        help="timing for the base instead of --timing (an older rev's own fields; mac=FILE,jetson=FILE "
        "keeps each recording's timings)",
    )
    r.add_argument(
        "--db", action="append", default=[], metavar="NAME=PATH", help="use this db for a recording"
    )
    r.add_argument(
        "--data-dir",
        type=Path,
        default=Path(os.environ.get("GSC_BENCHMARK_DATA", CACHE_DIR / "gsc_benchmark")),
        help="where cloud recordings are pulled to (default $GSC_BENCHMARK_DATA or the dimos cache)",
    )
    r.add_argument("--jobs", type=int, default=1, help="pgo-eval runs at once")
    r.add_argument(
        "--stationary-tail-s",
        type=float,
        default=3600.0,
        help="seconds of the robot standing still after the recording, so pending solves land (default an hour)",
    )
    r.add_argument(
        "--nondeterministic",
        action="store_true",
        help="simulate a real robot running as fast as possible: scans at their recorded times (1x real time), every job "
        "on the real worker pools with no holds (mode fast); not reproducible run to run; the stationary tail runs until "
        "the pipeline is idle",
    )
    r.add_argument(
        "--closure-candidates",
        type=Path,
        metavar="DIR",
        help="precomputed scan context: each map's candidates are made once into DIR (a keyframe-cloud run, then "
        "scan-context-offline) and every run takes them (pgo-eval --closure-candidates), so GSC runs and is timed "
        "without scan context",
    )
    r.add_argument(
        "--only-timing",
        help="comma-separated timing names (mac, jetson): of each recording's own timings, run only these",
    )
    s = commands.add_parser("score", help="(re)score <out>/{cand,base}/<map>/")
    s.add_argument("out", type=Path)
    s.add_argument("--write", type=Path, help="scores file (default <out>/scores.json)")
    s.add_argument(
        "--db",
        action="append",
        default=[],
        metavar="NAME=PATH",
        help="db for GT/tags instead of the run's --db",
    )
    t = commands.add_parser(
        "timing", help="per-job timing, cand vs base: slower or worse-scaling stages"
    )
    t.add_argument("out", type=Path)
    t.add_argument(
        "--timing-files",
        default=f"mac={HERE / 'mac.json'},jetson={HERE / 'jetson.json'}",
        help="NAME=FILE,...: what each timing file assumes relative to the first (not measured)",
    )
    args = parser.parse_args()
    if args.command == "run":
        run(args)
    elif args.command == "score":
        score(args)
    else:
        report = timing_report.compare(args.out)
        (args.out / "timing.json").write_text(json.dumps(report, indent=1) + "\n")
        files = {
            n: Path(p) for n, p in (pair.split("=", 1) for pair in args.timing_files.split(","))
        }
        timing_report.print_report(report, timing_report.implied_by(files))


if __name__ == "__main__":
    main()
