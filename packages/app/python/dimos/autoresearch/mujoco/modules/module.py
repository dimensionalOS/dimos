# Copyright 2026-2027 Dimensional Inc.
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

"""The autoresearch module: one session on disk, candidate programs run trial
by trial in simulation, judged from the simulator's true object poses, with
the successful episodes saved through the collection recorder. The coding
agent drives it through the skills below, over MCP."""

from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import threading
import time
from typing import Any, Literal

from pydantic import Field, field_validator
from reactivex.disposable import Disposable

from dimos.agents.annotation import skill
from dimos.agents.capabilities import CAP_MOVEMENT
from dimos.agents.mcp.spec import McpServerSpec
from dimos.autoresearch.mujoco.actor import provider_key, run_actor
from dimos.autoresearch.mujoco.judge import Judge, LiftJudge, PlaceAtJudge
from dimos.autoresearch.mujoco.prompt import RoundBudget
from dimos.autoresearch.mujoco.protocols.trajectory import TrajectoryControlSpec
from dimos.autoresearch.mujoco.skill import export_skill
from dimos.autoresearch.mujoco.status import ActorState, AutoresearchStatus
from dimos.autoresearch.mujoco.trial import ArmEvaluator, ArmTrialRecord
from dimos.autoresearch.mujoco.world import MujocoWorld, PlacementBounds
from dimos.autoresearch.session import Session, SessionInfo, Split
from dimos.autoresearch.skill import USER_SKILLS_DIR
from dimos.cli.environment import set_domain_env
from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT, DIMOS_PROJECT_ROOT
from dimos.core.core import rpc
from dimos.core.global_config import GlobalConfig
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.imitation.collection.episode_monitor import EpisodeControlSpec
from dimos.manipulation.code_policy.api import API_REFERENCE, RunStoppedError
from dimos.manipulation.code_policy.protocols.scene_spec import SCAN_WINDOW_S, ObjectSceneSpec
from dimos.manipulation.code_policy.runner import DEFAULT_TIMEOUT_S, LIVE_BACKEND, validate_program
from dimos.manipulation.manipulation_spec import ManipulationSpec
from dimos.manipulation.sdk import Arm
from dimos.mapping.pointclouds.box_filter_spec import PointCloudBoxFilterSpec
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.String import String
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.simulation.engines.protocols.sim_scene_spec import SimSceneSpec
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# The one tool stream the trial loop holds, whichever skill started it.
_TOOL = "run"
# How long start() waits for the planner, which starts in parallel, to list the arm.
PLANNER_TIMEOUT_S = 120.0
# How long stop_actor waits for the Pi process to die and the actor thread to end.
ACTOR_STOP_TIMEOUT_S = 10.0
# GlobalConfig fields a client process needs to join this stack's bus.
_ZENOH_FIELDS = (
    "zenoh_mode",
    "zenoh_connect",
    "zenoh_scouting",
    "zenoh_interface",
    "zenoh_multicast",
    "zenoh_scout_addr",
    "zenoh_gossip",
    "zenoh_connect_timeout",
)


def bus_env(g: GlobalConfig) -> dict[str, str]:
    """This process's environment plus the bus settings of ``g`` under their
    environment names, so a client process reaches the same stack."""
    env = dict(os.environ)
    set_domain_env(env, g.domain_id)
    env["DIMOS_TRANSPORT"] = g.transport
    for name in _ZENOH_FIELDS:
        value = getattr(g, name)
        if value is None:
            env.pop(name.upper(), None)
        else:
            env[name.upper()] = value if isinstance(value, str) else json.dumps(value)
    return env


def _wait_for_arm(rpc: ManipulationSpec, timeout_s: float) -> Arm:
    """The one pose-capable planning group, once the planner lists it and knows its joints."""
    deadline = time.monotonic() + timeout_s
    while True:
        groups = [group for group in rpc.list_planning_groups() if group.tip_frame is not None]
        if groups:
            state = rpc.get_state().groups.get(groups[0].id)
            if state is not None and state.joints is not None:
                return Arm(rpc, groups[0])
        if time.monotonic() > deadline:
            raise RuntimeError(f"the planner listed no arm with a joint state within {timeout_s} s")
        time.sleep(0.5)


def _home_preset(arm: Arm) -> JointState:
    """The arm's "home" joint preset, in the controller's joint names."""
    presets = arm.state().joint_presets
    if "home" not in presets:
        raise RuntimeError(
            f"the planner has no 'home' preset for {arm.info.id!r}; available: {sorted(presets)}"
        )
    return presets["home"]


class AutoresearchModuleConfig(ModuleConfig):
    """One session's settings. A ``session_dir`` that holds a session of the same
    experiment is resumed with its own budget; another experiment's is refused.
    ``judge`` decides a trial from ``judge_body``, the object each reset puts
    somewhere inside ``placement_bounds``: lifted 5 cm, or placed within 5 cm of
    ``place_body``. The robot's blueprint names these for its scene; they have
    no default. ``program_timeout_s`` (seconds) kills a candidate run.
    ``backend_factory`` is what the program drives, ``"package.module:function"``.
    ``model`` at ``actor_provider`` is what ``start_actor`` runs unless told
    otherwise, for at most ``actor_max_steps`` model calls in ``actor_timeout_s``.
    ``blueprint`` (the stack's blueprint name) and ``scene_source`` (what finds
    objects for ``scene.objects``) go into session.json for skill exports.
    ``scene_objects`` are the names the ``scene`` tool looks for."""

    session_dir: Path
    task: str
    budget: RoundBudget = Field(default_factory=RoundBudget)
    model: str = "claude-sonnet-4-5"
    actor_provider: str = "anthropic"
    actor_max_steps: int = Field(default=600, gt=0)
    actor_timeout_s: float = Field(default=2 * 3600.0, gt=0)
    program_timeout_s: float = DEFAULT_TIMEOUT_S
    judge: Literal["lift", "place"] = "lift"
    judge_body: str
    place_body: str
    placement_bounds: PlacementBounds
    backend_factory: str = LIVE_BACKEND
    blueprint: str = ""
    scene_source: str = "simulator-truth"
    scene_objects: list[str] = Field(default_factory=list)

    @field_validator("actor_provider")
    @classmethod
    def _known_provider(cls, provider: str) -> str:
        provider_key(provider)
        return provider


class AutoresearchModule(Module):
    """The autoresearch module. ``start`` opens the session and homes the arm; the skills are
    the coding agent's tools. ``run`` and ``freeze`` move the arm on a background
    thread and return at once; ``stop_run`` ends that thread. ``start_actor``
    runs the coding agent itself, on a thread, against this stack's MCP
    server. The status stream and ``get_status`` carry an ``AutoresearchStatus``."""

    config: AutoresearchModuleConfig

    body_poses: In[TFMessage]
    coordinator_joint_state: In[JointState]
    voxel_map: In[PointCloud2]
    color_image: In[Image]
    # Not "status": the collection recorder records the episode monitor's stream of that name.
    autoresearch_status: Out[String]

    _sim: SimSceneSpec
    _arm: ManipulationSpec
    _control: TrajectoryControlSpec
    _box_filter: PointCloudBoxFilterSpec
    _episodes: EpisodeControlSpec
    _scene: ObjectSceneSpec
    _mcp_server: McpServerSpec

    _session: Session
    _arm_sdk: Arm
    _world: MujocoWorld
    _env: dict[str, str]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._run_lock = threading.Lock()
        self._status_lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._run_error: list[str | None] = [None]
        self._actor_lock = threading.Lock()
        self._actor_stop = threading.Event()
        self._actor_thread: threading.Thread | None = None
        self._frame: Image | None = None
        self._frames = 0
        self._status = AutoresearchStatus(
            ts=time.time(), state="idle", session_dir=str(self.config.session_dir)
        )

    @rpc
    def start(self) -> None:
        super().start()
        self._session = self._open_session(
            SessionInfo(
                task=self.config.task,
                budget=self.config.budget.trial_budget(),
                experiment="mujoco",
                metric="pass rate",
                settings=dict(
                    rounds=self.config.budget.model_dump(),
                    blueprint=self.config.blueprint,
                    success_rule=self._success_rule(),
                    dimos_commit=_dimos_commit(),
                    scene_source=self.config.scene_source,
                    placement_bounds=self.config.placement_bounds.model_dump(mode="json"),
                    program_timeout_s=self.config.program_timeout_s,
                ),
            )
        )
        self._env = bus_env(self.config.g)
        self._arm_sdk = _wait_for_arm(self._arm, PLANNER_TIMEOUT_S)
        self._world = MujocoWorld(
            self._sim,
            self._arm_sdk,
            self._control,
            self._box_filter,
            _home_preset(self._arm_sdk),
            self.config.judge_body,
            self.config.placement_bounds,
            self._stop,
            self._session.dir,
        )
        self.register_disposable(Disposable(self.body_poses.subscribe(self._world.on_body_poses)))
        self.register_disposable(
            Disposable(self.coordinator_joint_state.subscribe(self._world.on_joint_state))
        )
        self.register_disposable(Disposable(self.voxel_map.subscribe(self._world.on_voxel_map)))
        self.register_disposable(Disposable(self.color_image.subscribe(self._on_frame)))
        # Home and one gripper target before the first episode: the dataset
        # export seeds only joints that were commanded.
        self._world.home()
        info = self._session.info()
        with self._status_lock:
            self._status = self._status.model_copy(
                update={"state": info.status, "heldout_rate": info.heldout_score}
            )
        self._emit(self.status())

    @rpc
    def stop(self) -> None:
        self._stop_actor()
        self._stop.set()
        try:
            self._halt()
        finally:
            super().stop()

    def _open_session(self, info: SessionInfo) -> Session:
        """A new session, or the one an earlier stack left in ``session_dir``."""
        directory = self.config.session_dir
        if not (directory / "session.json").exists():
            return Session.create(directory, info)
        session = Session(directory)
        saved = session.info()
        # Keep completed trials comparable with the ones we are about to run.
        changed = [
            name for name in ("experiment", "task") if getattr(saved, name) != getattr(info, name)
        ]
        changed += [
            name
            for name in (
                "blueprint",
                "success_rule",
                "scene_source",
                "placement_bounds",
                "program_timeout_s",
            )
            if saved.settings.get(name) != info.settings[name]
        ]
        if changed:
            raise ValueError(
                f"{directory} holds a session with another {', '.join(changed)}; "
                "use the same settings to resume it, or a new session_dir"
            )
        session.recover()
        logger.info("autoresearch: session resumed", directory=str(directory), state=saved.status)
        return session

    def status(self) -> AutoresearchStatus:
        """The autoresearch module's current status document."""
        with self._status_lock:
            return self._status

    @rpc
    def get_status(self) -> str:
        """The autoresearch module's current status as JSON text, the document the status stream carries."""
        return self.status().to_json()

    @rpc
    def start_actor(self, model: str | None = None, provider: str | None = None) -> str:
        """Start the coding agent that drives this module over MCP, on a thread,
        and return the status at once; ``model`` and ``provider`` override the
        config. Refused while a coding agent runs or once the session is scored."""
        model = model or self.config.model
        provider = provider or self.config.actor_provider
        provider_key(provider)
        with self._actor_lock:
            if self._actor_thread is not None:
                raise RuntimeError("an actor is running; call stop_actor first")
            if self._session.info().status == "scored":
                raise RuntimeError(
                    "the session is scored; there is nothing left for a coding agent"
                )
            self._actor_stop.clear()
            self._session.set_model(model)
            self._actor_thread = threading.Thread(
                target=self._actor, args=(model, provider), name="autoresearch-actor"
            )
            self._publish(
                actor="running", actor_model=model, actor_provider=provider, actor_error=None
            )
            self._actor_thread.start()
        return self.get_status()

    @rpc
    def stop_actor(self) -> str:
        """Stop the coding agent: its Pi process is killed and the status goes idle.
        The session stays as it is; a trial loop the coding agent started runs on."""
        self._stop_actor()
        return self.get_status()

    @rpc
    def export_skill(self, name: str | None = None, force: bool = False) -> str:
        """Export the frozen candidate as an Agent Skill folder in the agent
        harness's user skills folder and return its path. ``name`` defaults to
        a slug of the task. Refused before a candidate is frozen, and while it
        has no held-out score or passed no held-out trial unless ``force``."""
        return str(export_skill(self._session, USER_SKILLS_DIR, name, force=force))

    @skill
    def task(self) -> str:
        """The task in words, the robot API a program may use, the budget left
        and the library notes from earlier work. Call this first."""
        info = self._session.info()
        submitted = len(self._session.candidates())
        return json.dumps(
            {
                "task": info.task,
                "success": self._success_rule(),
                "api": API_REFERENCE,
                "budget": {
                    **RoundBudget.model_validate(info.settings["rounds"]).model_dump(),
                    "candidates_submitted": submitted,
                    "candidates_left": info.budget.max_candidates - submitted,
                },
                "status": info.status,
                "frozen": info.frozen_candidate,
                "library": [path.read_text() for path in self._session.library()],
            },
            indent=1,
        )

    @skill
    def scene(self) -> str:
        """The objects in the scene now, with their box centres and sizes in
        world metres, and the path of a camera frame saved just now."""
        found = self._scene.scan(list(self.config.scene_objects), SCAN_WINDOW_S)
        objects = [
            {"name": entry["label"], "position": entry["position"], "size": entry["size"]}
            for entry in found
        ]
        return json.dumps(
            {
                "frame": "world",
                "objects": objects,
                "keyframe": str(self._keyframe()),
            },
            indent=1,
        )

    @skill
    def submit(self, program: str, hypothesis: str) -> int:
        """Store a candidate program and return its number. ``program`` is Python
        source defining run(robot, task) and importing nothing but math;
        ``hypothesis`` says what it should fix and where it may still fail.
        Candidates never change: submit a new one to try a repair.

        Args:
            program: The program's source text.
            hypothesis: What this candidate is expected to do better, and its likely failure.
        """
        validate_program(program)
        return self._session.submit("program.py", program.encode(), hypothesis)

    @skill(uses=[CAP_MOVEMENT], lifecycle="background")
    def run(self, candidate: int, split: Split = "dev") -> str:
        """Run a candidate on its pending trials in the background and return at
        once; poll results(candidate) until every trial is in. One run at a
        time: stop_run() ends it early.

        Args:
            candidate: The number submit returned.
            split: "dev" to iterate on, or "heldout" to resume a frozen candidate's held-out trials.
        """
        return self._start_trials(candidate, split)

    @skill
    def stop_run(self) -> str:
        """Stop the program and arm. Record confirmed recovery before retrying.
        Raises if the arm stop is unconfirmed or trial cleanup fails."""
        return "stopped" if self._halt() else "no run in progress"

    @skill
    def results(self, candidate: int) -> str:
        """A candidate's recorded trials: split, index, success, the stage reached,
        the judge's note, the program's status, its duration and the trace and
        keyframe paths. Also whether its run is still going and what ended the
        last run early, if anything did.

        Args:
            candidate: The number submit returned.
        """
        records = [ArmTrialRecord.from_record(r) for r in self._session.results(candidate)]
        status = self.status()
        return json.dumps(
            {
                "candidate": candidate,
                "hypothesis": self._session.hypothesis(candidate),
                "dev": _tally(self._session, candidate),
                "running": status.busy and status.candidate == candidate,
                "error": status.error,
                "attempts": [a.model_dump(mode="json") for a in self._session.attempts(candidate)],
                "trials": [
                    {
                        **record.model_dump(
                            mode="json", exclude={"backend", "start_ts", "episode"}
                        ),
                        "keyframes": str(record.trace.parent / "keyframes"),
                    }
                    for record in records
                ],
            },
            indent=1,
        )

    @skill
    def leaderboard(self) -> str:
        """Every candidate's dev tallies, best pass rate first."""
        return json.dumps(
            [
                {
                    "candidate": score.candidate,
                    "dev_passed": round((score.dev_score or 0) * score.dev_trials),
                    "dev_trials": score.dev_trials,
                    "dev_rate": round(score.dev_score or 0, 3),
                }
                for score in self._session.leaderboard()
            ],
            indent=1,
        )

    @skill(uses=[CAP_MOVEMENT], lifecycle="background")
    def freeze(self, candidate: int) -> str:
        """Name the final candidate and start its held-out trials in the
        background. Nothing can be submitted afterwards; session.json says
        "scored", with the held-out pass rate, when they are done.

        Args:
            candidate: The number submit returned.
        """
        return self._start_trials(candidate, "heldout", freeze=True)

    def _start_trials(self, candidate: int, split: Split, *, freeze: bool = False) -> str:
        with self._run_lock:
            self.start_tool(_TOOL)
            if self._thread is not None:
                return "a run is in progress; wait for its results or call stop_run first"
            try:
                if freeze:
                    self._session.freeze(candidate)
                indexes = self._session.pending(candidate, split)
                if not indexes and (split == "dev" or self._session.info().status == "scored"):
                    self.stop_tool(_TOOL)
                    return f"candidate {candidate} has already run every {split} trial"
                self._launch(candidate, split, indexes)
            except Exception:
                self.stop_tool(_TOOL)
                raise
        if freeze:
            return f"frozen candidate {candidate}; running {len(indexes)} held-out trials; poll results({candidate})"
        return f"started candidate {candidate} on {len(indexes)} {split} trials; poll results({candidate})"

    @skill
    def note(self, title: str, text: str) -> str:
        """Keep a library note for later sessions: a failure signature, when it
        applies, the repair and a code sketch. Returns the note's path.

        Args:
            title: A short name for the note.
            text: The note itself, Markdown.
        """
        return str(self._session.note(title, text))

    def _launch(self, candidate: int, split: Split, indexes: list[int]) -> None:
        self._publish(
            state="running" if split == "dev" else "frozen",
            busy=True,
            candidate=candidate,
            split=split,
            trial=indexes[0] if indexes else None,
            error=None,
            **_tally(self._session, candidate),
        )
        self._stop.clear()
        run_error: list[str | None] = [None]
        self._run_error = run_error
        self._thread = threading.Thread(
            target=self._trials,
            args=(candidate, split, run_error),
            name="autoresearch-trials",
        )
        self._thread.start()

    def _trials(self, candidate: int, split: Split, run_error: list[str | None]) -> None:
        error: str | None = None

        def progress(index: int) -> None:
            if self._stop.is_set():
                raise RunStoppedError("trial loop stopped")
            self._publish(trial=index, **_tally(self._session, candidate))

        try:
            evaluator = ArmEvaluator(
                self._world,
                self._judge(),
                self._episodes,
                self.config.backend_factory,
                self.config.program_timeout_s,
                self._env,
                self._stop,
            )
            self._session.evaluate(candidate, split, evaluator, on_trial=progress)
        except RunStoppedError:
            logger.info("autoresearch: run stopped", candidate=candidate, split=split)
        except Exception as exc:
            logger.exception("autoresearch: trial failed", candidate=candidate, split=split)
            error = f"{type(exc).__name__}: {exc}"
        finally:
            with self._run_lock:
                try:
                    if cancel_error := run_error[0]:
                        error = f"{cancel_error}\n{error}" if error else cancel_error
                    run_error[0] = error
                    info = self._session.info()
                    self._publish(
                        state=info.status,
                        busy=False,
                        trial=None,
                        error=error,
                        heldout_rate=info.heldout_score,
                        **_tally(self._session, candidate),
                    )
                finally:
                    self.stop_tool(_TOOL)
                    self._thread = None

    def _actor(self, model: str, provider: str) -> None:
        actor: ActorState = "done"
        error: str | None = None
        try:
            trajectory = run_actor(
                self._mcp_server.mcp_url(),
                self._session,
                model,
                provider,
                self.config.actor_max_steps,
                timeout_s=self.config.actor_timeout_s,
                run_dir=self.config.session_dir / "actor",
                stop=self._actor_stop,
            )
            logger.info("autoresearch: coding agent ended", ended_by=trajectory.extra.ended_by)
            if trajectory.extra.ended_by == "error":
                actor, error = "failed", trajectory.extra.error
        except Exception as exc:
            logger.exception("autoresearch: coding agent failed", model=model, provider=provider)
            actor, error = "failed", f"{type(exc).__name__}: {exc}"
        finally:
            if self._actor_stop.is_set():
                actor, error = "idle", None
            with self._actor_lock:
                self._actor_thread = None
            self._publish(actor=actor, actor_error=error)

    def _stop_actor(self) -> None:
        with self._actor_lock:
            thread = self._actor_thread
        if thread is None:
            return
        self._actor_stop.set()
        thread.join(ACTOR_STOP_TIMEOUT_S)

    def _halt(self) -> bool:
        """Stop a running loop and its program, then release the tool. False when none ran."""
        with self._run_lock:
            thread = self._thread
            if thread is None:
                return False
            run_error = self._run_error
            self._stop.set()
            try:
                self._arm_sdk.cancel()
            except Exception as exc:
                logger.exception("autoresearch: arm stop not confirmed")
                cancel_error = f"Arm stop not confirmed: {exc}"
                run_error[0] = cancel_error
                self._publish(error=cancel_error)
        thread.join(DEFAULT_THREAD_JOIN_TIMEOUT)
        if thread.is_alive():
            raise TimeoutError("trial is stopping; movement remains reserved until it exits")
        if error := run_error[0]:
            raise RuntimeError(error)
        return True

    def _success_rule(self) -> str:
        """How a trial is scored, in words, so the coding agent aims at what the judge checks."""
        if self.config.judge == "lift":
            return f"the {self.config.judge_body} ends at least 5 cm higher than it started"
        return (
            f"the {self.config.judge_body} ends within 5 cm, on every axis, "
            f"of where the {self.config.place_body} stood"
        )

    def _judge(self) -> Judge:
        if self.config.judge == "lift":
            return LiftJudge(self.config.judge_body)
        return PlaceAtJudge(self.config.judge_body, self.config.place_body)

    def _on_frame(self, image: Image) -> None:
        with self._status_lock:
            self._frame = image

    def _keyframe(self) -> Path:
        with self._status_lock:
            frame = self._frame
            self._frames += 1
            number = self._frames
        if frame is None:
            raise RuntimeError("no camera frame received yet")
        path = self._session.dir / "scene" / f"{number:03d}.png"
        path.parent.mkdir(exist_ok=True)
        if not frame.save(str(path)):
            raise RuntimeError(f"could not write {path}")
        return path

    def _publish(self, **changes: Any) -> None:
        """Apply ``changes`` to the status and publish it when anything but the time changed."""
        with self._status_lock:
            status = self._status.model_copy(update={"ts": time.time(), **changes})
            changed = status.model_dump(exclude={"ts"}) != self._status.model_dump(exclude={"ts"})
            self._status = status
        if changed:
            self._emit(status)

    def _emit(self, status: AutoresearchStatus) -> None:
        self.autoresearch_status.publish(String(status.to_json()))


def _dimos_commit() -> str:
    """The checkout's ``git rev-parse HEAD``, or empty for an installed package."""
    if not (DIMOS_PROJECT_ROOT / ".git").exists():
        return ""
    return subprocess.run(
        ["git", "rev-parse", "HEAD"],
        cwd=DIMOS_PROJECT_ROOT,
        check=True,
        capture_output=True,
        text=True,
    ).stdout.strip()


def _tally(session: Session, candidate: int) -> dict[str, int]:
    dev = [record for record in session.results(candidate) if record.split == "dev"]
    return {"dev_passed": sum(int(record.score) for record in dev), "dev_trials": len(dev)}


autoresearch_module = AutoresearchModule.blueprint
