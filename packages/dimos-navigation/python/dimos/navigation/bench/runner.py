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

"""Runs a suite: one blueprint process group per episode, several at a time, scored as they finish."""

from __future__ import annotations

from collections import Counter
from collections.abc import Callable, Iterator
from concurrent.futures import FIRST_EXCEPTION, ThreadPoolExecutor, wait
from contextlib import contextmanager, suppress
from dataclasses import asdict, dataclass, field, replace
import fcntl
import json
import os
from pathlib import Path
import re
import shutil
import signal
import socket
import stat
import subprocess
import sys
import tempfile
import threading
import time
from typing import Literal, cast

import numpy as np
from pydantic import BaseModel, ConfigDict, StrictBool, StrictFloat, StrictInt, TypeAdapter

from dimos.constants import DIMOS_PROJECT_ROOT, STATE_DIR
from dimos.navigation.bench.driver import HARNESS_REASONS, ROBOT_FILE, TERMINAL_FILE
from dimos.navigation.bench.scorer import Outcome, Recording, score
from dimos.navigation.bench.snapshot import sample, snapshot_path
from dimos.navigation.bench.suite import Case, ConflictingCaseError, Manifest, Split
from dimos.simulation.sim_world.body import BodyShape

RUNS_DIR = STATE_DIR / "nav-bench"
SLOTS_DIR = RUNS_DIR / "slots"
RUNS_INDEX = RUNS_DIR / "runs"
MAX_SLOTS = 64
RESULTS_FILE = "results.jsonl"
RUN_FILE = "run.json"
SUITE_FILE = "suite.json"
SCORE_FILE = "score.json"
RECORDING_FILE = "memory.db"
REPLAY_FILE = "rerun.rrd"
RECORD_TOPICS = (
    "ground_truth,joint_state,coordinator_joint_state,odometry,tf,scene,contacts,goal,"
    "planner_path,path,cmd_vel,goal_reached,reference_path,phase,lidar,local_map,surface_map"
)
LCM_PORT_BASE = 7800
ZENOH_SCOUT_GROUP = "224.0.0.224"
LCM_GROUP = "239.255.76.67"
EPISODE_CAP_S = 900.0
ZENOH_PORT_BASE = 7500
RERUN_PORT_BASE = 9900
WEBSOCKET_PORT_BASE = 3100
STOP_GRACE_S = 20.0
POLL_S = 0.5
VERDICT_SLACK_S = 0.1
GL_BACKENDS = ("egl", "osmesa")
SNAPSHOT_CAP_S = 60.0
RECORDING_GAP_S = 1.0
RECORDING_LINE = re.compile(r"Recording to (\S+memory\.db)")

Keep = Literal["all", "failures"]

_BODY = TypeAdapter(BodyShape)
_live: set[subprocess.Popen[bytes]] = set()
_live_lock = threading.Lock()


@dataclass(frozen=True)
class RunConfig:
    suite: Path
    blueprint: str = "go2-sim-nav-episode"
    split: Split | None = "dev"
    cases: tuple[str, ...] = ()
    procs: int = 4
    out_dir: Path | None = None
    overrides: tuple[str, ...] = ()
    viewer: bool = False
    keep: Keep = "all"
    min_free_gb: float = 15.0
    command: tuple[str, ...] = ("dimos",)


@dataclass(frozen=True)
class Episode:
    case: Case
    dir: Path


@dataclass
class Result:
    case_id: str
    tag: str
    split: str
    episode: str
    terminal: str | None
    outcome: Outcome | None
    error: str | None = None
    metrics: dict[str, object] = field(default_factory=dict)


class ReportMetrics(BaseModel):
    """Fields read from saved scores. Older runs can omit any of these measurements."""

    model_config = ConfigDict(allow_inf_nan=False)

    signature: str | None = None
    signatures: tuple[str, ...] | None = None
    spl: StrictFloat | None = None
    arrived_s: StrictFloat | None = None
    final_xy: tuple[StrictFloat, StrictFloat] | None = None
    final_error_xy: StrictFloat | None = None
    collisions: StrictInt | None = None
    feature_m: StrictFloat | None = None
    feature_met: StrictBool | None = None
    first_contact_speed: StrictFloat | None = None
    trunk_floor_s: StrictFloat | None = None
    mismatch: StrictBool | None = None
    contacts: dict[str, StrictInt] | list[str] | None = None


class _CachedScore(ReportMetrics):
    outcome: Outcome


@dataclass(frozen=True)
class Progress:
    """Where a run stands."""

    done: int
    total: int
    running: tuple[str, ...]
    outcomes: Counter[str]
    finished: tuple[str, str] | None = None


Report = Callable[[Progress], None]


class LowDiskError(RuntimeError):
    """Free disk fell below the run's floor, so no further episode starts."""


class UnscorableRunError(RuntimeError):
    """The saved evidence cannot be rescored safely."""


def selects(prefix: str, case_id: str) -> bool:
    """Whether a case id is the prefix or continues it at a dash, so s1 does not take s10."""
    return case_id == prefix or case_id.startswith(prefix + "-")


def new_run_dir(suite: str) -> Path:
    """A run directory named for now and the suite."""
    return RUNS_DIR / time.strftime(f"%Y%m%d-%H%M%S-{suite}")


def run(config: RunConfig, report: Report | None = None) -> Path:
    """Run every selected case once and return the run directory."""
    manifest = Manifest.load(config.suite)
    cases = [
        c
        for c in manifest.cases
        if (config.split is None or c.split == config.split)
        and (not config.cases or any(selects(prefix, c.id) for prefix in config.cases))
    ]
    if not cases:
        raise ValueError(
            f"no cases match split {config.split!r} and {config.cases} in {config.suite}"
        )
    replace(manifest, cases=cases).check_drift()
    run_dir = config.out_dir or new_run_dir(manifest.suite)
    run_dir.mkdir(parents=True, exist_ok=False)
    RUNS_INDEX.parent.mkdir(parents=True, exist_ok=True)
    with RUNS_INDEX.open("a") as index:
        index.write(f"{run_dir.resolve()}\n")
    episodes = [Episode(case, run_dir / case.id) for case in cases]
    manifest.save(run_dir / SUITE_FILE)
    pictured = sample(cases)
    started = time.time()
    provenance = _provenance(DIMOS_PROJECT_ROOT)
    _write_run(run_dir, config, len(episodes), started, provenance, ended=None)
    results = run_dir / RESULTS_FILE
    lock = threading.Lock()
    running: list[str] = []
    outcomes: Counter[str] = Counter()

    def progress(finished: tuple[str, str] | None = None) -> None:
        if report is not None:
            report(
                Progress(
                    sum(outcomes.values()),
                    len(episodes),
                    tuple(running),
                    Counter(outcomes),
                    finished,
                )
            )

    stopping = threading.Event()

    def drop(episode: Episode) -> None:
        """Forget an episode the run was stopped in the middle of, so nothing counts it."""
        shutil.rmtree(episode.dir, ignore_errors=True)
        with lock:
            running.remove(episode.dir.name)

    def one(episode: Episode) -> Result | None:
        free_gb = shutil.disk_usage(run_dir).free / 1e9
        if free_gb < config.min_free_gb:
            raise LowDiskError(f"{free_gb:.1f} GB free, under the {config.min_free_gb:g} GB floor")
        with lock:
            running.append(episode.dir.name)
            progress()
        try:
            with _slot() as slot:
                result = _episode(config, manifest, episode, slot)
        except KeyboardInterrupt:
            drop(episode)
            raise
        except BaseException:
            with lock:
                running.remove(episode.dir.name)
            raise
        if stopping.is_set() and result.terminal is None:
            drop(episode)
            return None
        with lock, results.open("a") as out:
            out.write(json.dumps(asdict(result)) + "\n")
            running.remove(episode.dir.name)
            verdict = str(result.outcome or result.error)
            outcomes[verdict] += 1
            progress((episode.dir.name, verdict))
        if pictured is not None and episode.case.id == pictured.id:
            _snapshot(run_dir, pictured, episode.dir / ROBOT_FILE)
        agreed = result.outcome == "success" and not result.metrics.get("mismatch")
        if config.keep == "failures" and agreed:
            _prune(episode.dir)
        return result

    pool = ThreadPoolExecutor(max_workers=config.procs)
    try:
        first = one(episodes[0])
        if first is not None and first.terminal is None:
            raise RuntimeError(
                f"the first episode produced no terminal record, see {episodes[0].dir}"
            )
        pending = {pool.submit(one, episode) for episode in episodes[1:]}
        while pending:
            done, pending = wait(pending, timeout=POLL_S, return_when=FIRST_EXCEPTION)
            for future in done:
                future.result()
    except BaseException:
        stopping.set()
        pool.shutdown(wait=False, cancel_futures=True)
        # An episode can start between the cancel and the stop, so stop until none is left.
        while running:
            stop_all()
            time.sleep(POLL_S)
        pool.shutdown()
        _write_run(run_dir, config, len(episodes), started, provenance, ended=time.time())
        raise
    pool.shutdown()
    _write_run(
        run_dir, config, len(episodes), started, provenance, ended=time.time(), finished=True
    )
    return run_dir


@contextmanager
def _slot() -> Iterator[int]:
    """A port slot no other runner on this machine holds, locked for the episode's lifetime."""
    SLOTS_DIR.mkdir(parents=True, exist_ok=True)
    for slot in range(MAX_SLOTS):
        handle = (SLOTS_DIR / f"{slot}.lock").open("w")
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            handle.close()
            continue
        try:
            yield slot
        finally:
            fcntl.flock(handle, fcntl.LOCK_UN)
            handle.close()
        return
    raise RuntimeError(f"all {MAX_SLOTS} episode slots are held by running episodes")


def stop_all() -> None:
    """Stop every episode process this runner has going."""
    with _live_lock:
        live = list(_live)
    for process in live:
        _stop(process)


def _saved_stat(path: Path) -> os.stat_result | None:
    """Path.exists() also returns False for I/O errors on Python 3.14."""
    try:
        return path.stat()
    except FileNotFoundError:
        return None
    except OSError as error:
        raise UnscorableRunError(f"cannot stat {path}, results kept: {error}") from error


def _missing_recorded(results: Path, found: set[str]) -> list[str]:
    """Case ids already in results.jsonl whose episode directory is no longer present."""
    lines = [line for line in results.read_text().splitlines() if line.strip()]
    if not lines:
        return []
    missing: set[str] = set()
    for line in lines:
        try:
            record = json.loads(line)
        except ValueError:
            continue
        if isinstance(record, dict) and isinstance(case_id := record.get("case_id"), str):
            if case_id not in found:
                missing.add(case_id)
    if missing:
        return sorted(missing)
    return [RESULTS_FILE] if not found else []


def _write_rescore(
    scores: list[tuple[Path, str]],
    results: Path,
    summary: str,
    previous: os.stat_result | None = None,
) -> None:
    """Stage all outputs and keep rollback links through the final summary rename."""
    staged: dict[Path, Path] = {}
    rollback: dict[Path, Path | None] = {}
    cleanup: set[Path] = set()
    try:
        for path, text in [*scores, (results, summary)]:
            with tempfile.NamedTemporaryFile(
                "w",
                encoding="utf-8",
                dir=path.parent,
                prefix=f".{path.name}.",
                suffix=".tmp",
                delete=False,
            ) as handle:
                staged[path] = Path(handle.name)
                cleanup.add(staged[path])
                handle.write(text)

        # load() uses the summary timestamp as the stop time for interrupted runs.
        meta = results.with_name(RUN_FILE)
        if (
            previous is not None
            and _saved_stat(meta) is not None
            and json.loads(meta.read_text()).get("time") is None
        ):
            os.utime(staged[results], ns=(previous.st_atime_ns, previous.st_mtime_ns))

        # Register each destination before its rename, including the summary (last).
        # A caught interrupt can arrive after the rename but before replace returns.
        for path, tmp in staged.items():
            link = tmp.with_name(tmp.name + ".bak")
            try:
                link.hardlink_to(path)
            except FileNotFoundError:
                rollback[path] = None
            else:
                rollback[path] = link
                shutil.copymode(link, tmp)
            tmp.replace(path)
    except BaseException as cause:
        failed = []
        for path, backup in reversed(rollback.items()):
            try:
                try:
                    staged[path].stat()
                except FileNotFoundError:  # The staged file moved into place.
                    if backup is None:
                        path.unlink(missing_ok=True)
                    else:
                        backup.replace(path)
                else:  # The original never moved.
                    if backup is not None:
                        cleanup.add(backup)
            except (OSError, KeyboardInterrupt) as error:
                # An interrupt can arrive before or after the restoring rename.
                where = f"original at destination or {backup}" if backup else "previously absent"
                failed.append(f"{path} ({where}): {error!r}")
        if failed:
            raise OSError(
                f"rescore rollback incomplete or unconfirmed after {cause!r}: " + ", ".join(failed)
            ) from cause
        raise
    else:
        # Only release all originals once the last rename has returned.
        cleanup.update(link for link in rollback.values() if link is not None)
    finally:
        # A locked directory must not prevent another cache from being restored.
        for artifact in cleanup:
            with suppress(OSError):
                artifact.unlink(missing_ok=True)


def rescore(run_dir: Path) -> Path:
    """Score every episode in the run again from its recording, by the suite the run saved."""
    run_dir = run_dir.resolve(strict=True)
    try:
        manifest = Manifest.load(run_dir / SUITE_FILE)
    except ConflictingCaseError as error:
        raise UnscorableRunError(f"{error}, results kept") from error
    cases = {case.id: case for case in manifest.cases}
    directories: dict[tuple[int, int], Path] = {}
    for directory in run_dir.iterdir():
        if directory.name not in cases:
            continue
        # A run alias is resolved above, but a linked episode could redirect score.json
        # into another run of the very same case.
        try:
            info = directory.lstat()
            if stat.S_ISLNK(info.st_mode):
                raise UnscorableRunError(
                    f"{directory} is a symlink to {directory.readlink()}, results kept"
                )
        except OSError as error:
            raise UnscorableRunError(
                f"cannot inspect {directory}, results kept: {error}"
            ) from error
        if not stat.S_ISDIR(info.st_mode):
            continue
        key = info.st_dev, info.st_ino
        if key in directories:
            raise UnscorableRunError(
                f"{directory} and {directories[key]} name the same episode, results kept"
            )
        directories[key] = directory
    episode_dirs = sorted(directories.values())
    terminals = {path: _terminal(path, rescoring=True) for path in episode_dirs}
    recorded = {path for path in episode_dirs if _saved_stat(path / RECORDING_FILE) is not None}
    unscorable = [
        path.name for path in episode_dirs if path in recorded and _lacks_body(terminals[path])
    ]
    if unscorable:
        raise UnscorableRunError(
            f"{len(unscorable)} episodes of {run_dir} have no body or route length in their"
            f" terminal record, results kept: rerun them to score them, first {unscorable[0]}"
        )
    results = run_dir / RESULTS_FILE
    previous = _saved_stat(results)
    if previous is not None:
        missing = _missing_recorded(results, {path.name for path in episode_dirs})
        if missing:
            raise UnscorableRunError(
                f"{len(missing)} recorded episodes of {run_dir} have no episode directory,"
                f" results kept: first {missing[0]}"
            )
    scores: list[tuple[Path, str]] = []
    lines: list[str] = []
    for path in episode_dirs:
        result, text = _score_episode(
            manifest,
            Episode(cases[path.name], path),
            terminals[path],
            has_recording=path in recorded,
        )
        lines.append(json.dumps(asdict(result)) + "\n")
        if text is not None:
            scores.append((path / SCORE_FILE, text))
    _write_rescore(scores, results, "".join(lines), previous)
    return results


def _snapshot(run_dir: Path, case: Case, robot: Path) -> None:
    """Save the picture of the run's sample case, if one can be rendered."""
    if not robot.exists():
        return
    command = [
        sys.executable,
        "-m",
        "dimos.navigation.bench.snapshot",
        str(run_dir / SUITE_FILE),
        case.id,
        str(robot),
        str(snapshot_path(run_dir, case)),
    ]
    for backend in GL_BACKENDS:
        try:
            done = subprocess.run(
                command,
                env={**os.environ, "MUJOCO_GL": backend},
                capture_output=True,
                timeout=SNAPSHOT_CAP_S,
            )
        except (OSError, subprocess.TimeoutExpired):
            continue
        if done.returncode == 0:
            return


def _provenance(root: Path) -> dict[str, str | bool | None]:
    """The commit the checkout at root is on and whether it has uncommitted changes."""
    if not (root / ".git").exists():
        return {"commit": None, "dirty": None}
    try:
        commit, status = (
            subprocess.run(
                ["git", "-C", str(root), *args], capture_output=True, text=True, check=True
            ).stdout.strip()
            for args in (("rev-parse", "HEAD"), ("status", "--porcelain"))
        )
    except (OSError, subprocess.CalledProcessError):
        return {"commit": None, "dirty": None}
    return {"commit": commit, "dirty": bool(status)}


def _write_run(
    run_dir: Path,
    config: RunConfig,
    episodes: int,
    started: float,
    provenance: dict[str, str | bool | None],
    ended: float | None,
    finished: bool = False,
) -> None:
    """Write run.json. No end time means the run is going or died without recording one."""
    record = {
        "blueprint": config.blueprint,
        "split": config.split,
        "cases": list(config.cases),
        "overrides": list(config.overrides),
        "policy": _policy(config.overrides),
        "procs": config.procs,
        "machine": socket.gethostname(),
        "episodes": episodes,
        "finished": finished,
        "started": started,
        "time": ended,
        **provenance,
    }
    (run_dir / RUN_FILE).write_text(json.dumps(record, indent=2) + "\n")


def _episode(config: RunConfig, manifest: Manifest, episode: Episode, slot: int) -> Result:
    episode.dir.mkdir(parents=True, exist_ok=True)
    log = episode.dir / "run.log"
    with log.open("w") as out:
        process = subprocess.Popen(
            _command(config, episode, slot),
            stdout=out,
            stderr=subprocess.STDOUT,
            env=_environment(slot),
            start_new_session=True,
        )
        with _live_lock:
            _live.add(process)
        try:
            deadline = time.time() + EPISODE_CAP_S
            while time.time() < deadline and process.poll() is None:
                if (episode.dir / TERMINAL_FILE).exists():
                    break
                time.sleep(POLL_S)
        finally:
            _stop(process)
            with _live_lock:
                _live.discard(process)
    _collect_recording(log, episode)
    return _score(manifest, episode, _terminal(episode.dir))


def _policy(overrides: tuple[str, ...]) -> str | None:
    """The body policy an override hands the sim world, if one does."""
    for flag in reversed(overrides):
        key, _, value = flag.partition("=")
        if key.endswith(".policy"):
            return value
    return None


def _command(config: RunConfig, episode: Episode, slot: int) -> list[str]:
    """The dimos run invocation, on a private zenoh scouting group and rerun port for its slot."""
    case = episode.case
    command = [
        *config.command,
        "--viewer",
        "rerun",
        "--zenoh-scout-addr",
        f"{ZENOH_SCOUT_GROUP}:{ZENOH_PORT_BASE + slot}",
        "run",
        config.blueprint,
        f"--rerunbridgemodule.connect-url=rerun+http://127.0.0.1:{RERUN_PORT_BASE + slot}/proxy",
        "--rerunbridgemodule.rerun-save=true",
        *(() if config.viewer else ("--rerunbridgemodule.rerun-open=none",)),
        f"--rerunwebsocketserver.port={WEBSOCKET_PORT_BASE + slot}",
        "--record",
        "sqlite",
        "--record-topics",
        RECORD_TOPICS,
        f"--episodedriver.manifest={episode.dir.parent / SUITE_FILE}",
        f"--episodedriver.case-id={case.id}",
        f"--episodedriver.out-dir={episode.dir}",
    ]
    return [*command, *config.overrides]


def _environment(slot: int) -> dict[str, str]:
    """A private LCM multicast port for the slot. LCM reads this variable itself."""
    env = dict(os.environ)
    env["LCM_DEFAULT_URL"] = f"udpm://{LCM_GROUP}:{LCM_PORT_BASE + slot}?ttl=0"
    return env


def _stop(process: subprocess.Popen[bytes]) -> None:
    """Stop the episode's whole session, whether or not its leader is still alive."""
    deadline = time.time() + STOP_GRACE_S
    _signal_session(process, signal.SIGTERM)
    while time.time() < deadline and _signal_session(process, 0):
        time.sleep(POLL_S)
    _signal_session(process, signal.SIGKILL)
    process.wait()


def _signal_session(process: subprocess.Popen[bytes], signum: int) -> bool:
    """Signal the session the leader started, and say whether anything is left in it."""
    process.poll()
    try:
        os.killpg(process.pid, signum)
    except ProcessLookupError:
        return False
    except PermissionError:
        # macOS answers this for a session whose leader is dead but not yet reaped
        return True
    return True


def _collect_recording(log: Path, episode: Episode) -> None:
    """Move the run's recording and rerun file into the episode, found from the log."""
    match = RECORDING_LINE.search(log.read_text(errors="replace"))
    if match is None:
        return
    source = Path(match.group(1))
    if not source.parent.exists():
        return
    for file in source.parent.iterdir():
        if file.name.startswith(RECORDING_FILE):
            shutil.move(str(file), episode.dir / file.name)
        elif file.name == REPLAY_FILE:
            shutil.move(str(file), episode.dir / REPLAY_FILE)
    if not any(source.parent.iterdir()):
        source.parent.rmdir()


def _prune(episode_dir: Path) -> None:
    """Delete the episode's recording and rerun file, leaving its score."""
    for file in episode_dir.iterdir():
        if file.name.startswith(RECORDING_FILE) or file.name == REPLAY_FILE:
            file.unlink()


def _terminal(episode_dir: Path, *, rescoring: bool = False) -> dict[str, object] | None:
    path = episode_dir / TERMINAL_FILE
    try:
        record: dict[str, object] = json.loads(path.read_text())
    except (FileNotFoundError, ValueError):
        return None
    except OSError as error:
        if rescoring:
            raise UnscorableRunError(f"cannot read {path}, results kept: {error}") from error
        return None
    # Older records and driver_error can lack an ID. An explicit ID must agree.
    if record and "case_id" in record and record["case_id"] != episode_dir.name:
        raise UnscorableRunError(f"{path} identifies case {record['case_id']!r}, results kept")
    return record


def _lacks_body(terminal: dict[str, object] | None) -> bool:
    """Whether a finished episode's terminal record is missing what scoring its recording needs."""
    if terminal is None or str(terminal["reason"]) in HARNESS_REASONS:
        return False
    return "body" not in terminal or "route_length" not in terminal


def _score_episode(
    manifest: Manifest,
    episode: Episode,
    terminal: dict[str, object] | None,
    *,
    has_recording: bool,
) -> tuple[Result, str | None]:
    case = episode.case
    result = Result(
        case_id=case.id,
        tag=case.tag,
        split=case.split,
        episode=str(episode.dir),
        terminal=str(terminal["reason"]) if terminal else None,
        outcome=None,
    )
    recording = episode.dir / RECORDING_FILE
    kept = episode.dir / SCORE_FILE
    if terminal is None:
        result.error = "no terminal record"
        return result, None
    if result.terminal in HARNESS_REASONS:
        result.error = result.terminal
        return result, None
    if not has_recording:
        if _saved_stat(kept) is None:
            result.error = "no recording"
            return result, None
        result.metrics = json.loads(kept.read_text())
        try:
            # Validate before staging, retaining even metrics the report doesn't use.
            result.outcome = _CachedScore.model_validate(result.metrics).outcome
        except ValueError as error:
            raise UnscorableRunError(f"invalid score in {kept}, results kept: {error}") from error
        return result, None
    if _lacks_body(terminal):
        result.error = "terminal record has no body or route length, rerun the case"
        return result, None
    try:
        recorded = Recording.from_store(recording)
        _require_whole(recorded, terminal)
        scored = score(
            _until_verdict(recorded, terminal),
            manifest.rules,
            case.goal,
            _BODY.validate_python(terminal["body"]),
            float(cast("float", terminal["route_length"])),
            case.feature,
            result.terminal,
            scene=case.scene(),
        )
    except ValueError as error:
        result.error = str(error)
        return result, None
    result.outcome = scored.outcome
    result.metrics = asdict(scored)
    return result, json.dumps(result.metrics, indent=2) + "\n"


def _score(manifest: Manifest, episode: Episode, terminal: dict[str, object] | None) -> Result:
    result, score_text = _score_episode(
        manifest, episode, terminal, has_recording=(episode.dir / RECORDING_FILE).exists()
    )
    if score_text is not None:
        (episode.dir / SCORE_FILE).write_text(score_text)
    return result


def _require_whole(recording: Recording, terminal: dict[str, object]) -> None:
    """Refuse a recording that lost ground truth between the goal and the driver's verdict."""
    t0, t_end = terminal.get("t0"), terminal.get("t_end")
    if recording.pose is None or not isinstance(t0, float) or not isinstance(t_end, float):
        return
    t = recording.pose.t
    gap = float(np.diff([t0, *t[(t > t0) & (t < t_end)], t_end]).max())
    if gap > RECORDING_GAP_S:
        raise ValueError(f"recording is missing {gap:.1f} s of ground truth")


def _until_verdict(recording: Recording, terminal: dict[str, object]) -> Recording:
    """The recording cut just after the driver's verdict, so the shutdown tail is not scored.

    Recorded stamps trail the driver's clock a little, hence the slack. An arrival is left whole.
    """
    t_end = terminal.get("t_end")
    if terminal["reason"] == "arrived" or not isinstance(t_end, float):
        return recording
    return replace(recording, end=min(recording.end, t_end + VERDICT_SLACK_S))
