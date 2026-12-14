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

"""The robot-use API, as a dimOS module: an agent works a robot's arms and cameras.

It reads the robot's joints, its cameras' pictures and calibrations (``CameraInfo``) and tf
from their streams, and moves the arms through ManipulationModule (``ManipulationSpec``),
which plans on the shared planning world and runs each move on the ControlCoordinator's
joint-trajectory and gripper tasks, with stop guards. It perceives with the localize pieces:
SAM 3 (``Sam3Detector`` on a ``PromptedSegmentationSpec`` module), cameras posed by tf at each picture's stamp
(ManipulationModule publishes the camera mounts with the arms), the arms' own pixels blind
(``self_mask``: every arm link, which ManipulationModule also puts on tf), and the RGB-only
lift. The arms' grasp points and bases are tf's too: the module keeps no kinematics of its
own. When the stack has a scene memory (ManipulationLocalize), what it measures is
remembered there.

It knows the robot only from its config: the arms (planning groups and tf frames), the
table's height, the links to mask out of the pictures and a description for the agent. A
robot with cameras subclasses it to declare them (``<camera>_image`` and
``<camera>_camera_info`` inputs), as ``X5RobotUseModule`` does; a depth camera also declares
``<camera>_depth`` (aligned to its colour image).

An object only one camera sees has an unknown height, and its place along that camera's rays
rests on the height. ``height_policy`` says where it comes from: ``depth`` (the default) reads
it from the camera's depth (a guess, flagged, for a camera without depth), ``agent`` makes the
agent give it (``measure(..., height=)``, ``locate(..., height=)``: it knows a puck is flat),
and ``none`` keeps the silhouette's guess (about as tall as it is wide). A ``height=`` the
agent passes wins under every policy.

Agents call it over RPC: each robot API method (profile/SKILL.md, ``types.PUBLIC_METHODS``) is an
``@rpc`` here, which a code-writing agent's ``robot`` proxy calls (``client.py``). It offers no
``@skill``: MCP clients move the arms with ManipulationSkills. Every task starts an
``Episode`` (``episode.py``): the state the robot API builds up in it (found outlines, pinned
snapshots, pictures for the agent, grasp targets) starts clean with each task. The arms'
motions are ``robot.py``'s, what it sees ``perception.py``'s.
"""

from __future__ import annotations

from collections.abc import Callable, Iterator, Sequence
from contextlib import contextmanager
from contextvars import ContextVar
import functools
import inspect
import json
import math
from pathlib import Path
import threading
import time
from typing import Any, Concatenate, Literal, ParamSpec, TypeVar
import uuid

import numpy as np
from numpy.typing import NDArray
from pydantic import Field
from reactivex.disposable import Disposable

from dimos.agents.capabilities import CAP_ACQUIRE_TIMEOUT_S, CAP_MOVEMENT, CapabilitySpec
from dimos.agents.robot_use import geometry, perception, types as api
from dimos.agents.robot_use.episode import (
    LATEST_LOOKBACK,
    Episode,
    EpisodeContext,
    EpisodeEndedError,
    SceneMemorySpec,
    Snapshot,
    TfCameras,
    camera_names,
)
from dimos.agents.robot_use.robot import (
    AUTO_PITCHES,
    PATH_NAMES,
    FloatArray,
    RobotArms,
    RobotUseArm,
    arm_name,
    gripper_rotation,
    jaw_and_pitch,
)
from dimos.constants import LOG_DIR
from dimos.control.tasks.trajectory_task.trajectory_task import StopReason
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In
from dimos.manipulation.manipulation_spec import (
    ExecutionStatus,
    ManipulationSpec,
    MoveResult,
    PlanStatus,
)
from dimos.models.depth.spec import MonocularDepthSpec
from dimos.models.segmentation.prompted import PromptedSegmentationSpec
from dimos.models.segmentation.sam3_detector import Sam3Detector
from dimos.msgs.agent_msgs.RobotTask import RobotTask
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.perception.camera_view import CameraView
from dimos.perception.localize.self_mask import LinkHulls, SelfMaskConfig
from dimos.protocol.tf.tf import TF
from dimos.utils.logging_config import setup_logger
from dimos.utils.transform_utils import pose_to_matrix

logger = setup_logger()

P = ParamSpec("P")
R = TypeVar("R")

_xyz = geometry.as_xyz

#: Where episodes log when their task names no folder.
DEFAULT_LOG_DIR = LOG_DIR / "robot_use"
#: Longest a robot API call waits for a task to start, and a motion's last pictures, seconds.
_TASK_WAIT_S = 30.0
_PICTURES_WAIT_S = 10.0
#: ``grasp``: how far above the object it looks from, the most looks it takes, and the
#: correction small enough to stop looking (mm); a look that sees it farther than
#: ``GRASP_LOST_M`` from where it was has lost it. It closes this share of the way up the
#: object, and trusts a measured height above ``MIN_MEASURED_HEIGHT_M`` for later looks.
GRASP_HOVER_M = 0.05
GRASP_LOOKS = 3
GRASP_ALIGNED_MM = 3.0
GRASP_LOST_M = 0.06
GRASP_UP_SHARE = 0.6
MIN_MEASURED_HEIGHT_M = 0.005


#: Where a single view's height comes from (``RobotUseConfig.height_policy``).
HeightPolicy = Literal["depth", "agent", "none"]


class RobotUseConfig(ModuleConfig):
    """The robot: its arms, cameras, table and timing.

    Attributes:
        arms: The arms, by the name the agent uses (for example ``left`` and ``right``).
        description: The robot as the agent needs to know it (where the arms and table are,
            each arm's reach, the gripper's span, the cameras): the opening message's first
            part (``RobotUseClient.opening``).
        camera_aliases: Short camera names the agent may use, e.g. ``{"head": "cam_head"}``.
        overview_camera: The camera that sees the whole table, which ``locate`` matches the
            other cameras' outlines to first; None: the first camera.
        robot: Only joint readings with a name starting ``<robot>/`` count ("": every one).
        step_s: One control step, in seconds of the robot's clock.
        step_origin: ``zero``: step 0 is stamped ``clock_start_s`` (a simulator's clock).
            ``first``: count from the first reading (a robot on the wall clock).
        clock_start_s: The stamp of step 0 for ``step_origin="zero"``.
        cameras: The cameras whose pictures a motion waits for; None: every camera input.
        tf_horizon_s: Seconds of the robot's clock of tf kept, so pinned snapshots' cameras
            can still be posed.
        tf_wait_s: Longest a camera (or arm frame) lookup waits for tf at a picture's (or
            reading's) stamp.
        table_z: Height of the table top (m): what ``measure`` and ``to_world`` rest on.
        motion_timeout_s: Longest one motion call to ManipulationModule may take.
        self_mask: The arms' links, posed by tf, whose pixels are blind to ``measure``;
            None: none.
        standby: Serve the API without a task (a robot that takes tasks from people): the
            first call starts a standing episode with no step limit.
        log_dir: Where an episode logs when its task names no folder.
        keep_measurements: Save every measurement's inputs (outlines, cameras) in the
            episode's log, for offline analysis.
        height_policy: Where the height of an object only one camera sees comes from:
            ``depth`` (the camera's aligned depth, ``<camera>_depth``; a flagged guess for a
            camera without), ``agent`` (``measure``/``locate`` refuse without ``height=``)
            or ``none`` (a flagged guess).
        depth_cameras: The cameras whose ``<camera>_depth`` is connected; None: every camera
            with that input.
        depth_wait_s: How long ``find`` and ``locate`` wait for a depth camera's depth of the
            picture they search; a depth model's (``DepthEstimatorModule``) lags its picture.
            A camera with no depth stream gets the module's ``_depth_model``'s instead
            (``MonocularDepthSpec``, e.g. ``DepthPro2``), asked for the very picture.
    """

    arms: dict[str, RobotUseArm] = Field(default_factory=dict)
    description: str = ""
    camera_aliases: dict[str, str] = Field(default_factory=dict)
    overview_camera: str | None = None
    robot: str = ""
    step_s: float = 0.04
    step_origin: str = "first"
    clock_start_s: float = 1.0
    cameras: list[str] | None = None
    tf_horizon_s: float = 600.0
    tf_wait_s: float = 2.0
    table_z: float = 0.0
    motion_timeout_s: float = 3600.0
    self_mask: SelfMaskConfig | None = None
    standby: bool = False
    log_dir: Path = DEFAULT_LOG_DIR
    keep_measurements: bool = False
    height_policy: HeightPolicy = "depth"
    depth_cameras: list[str] | None = None
    depth_wait_s: float = 1.0


def _height(height: float | None) -> float | None:
    """The agent's ``height=``: None or a positive height in metres."""
    if height is None:
        return None
    value = float(height)
    if not 0.0 < value < 1.0:
        raise api.RobotError(f"height={height!r}: give the object's height above its support in m")
    return value


def append_event(log_dir: str | Path | None, kind: str, data: dict[str, Any], step: int) -> None:
    """Append one record to the episode's ``events.jsonl``."""
    if not log_dir:
        return
    record = {"t": time.time(), "step": step, "event": kind, **data}
    with (Path(log_dir) / "events.jsonl").open("a") as events:
        events.write(json.dumps(record, default=str) + "\n")


#: The largest structured result (JSON characters) an event keeps; a bigger one keeps its
#: ``repr`` only.
EVENT_VALUE_CHARS = 20000


def event_value(result: Any) -> Any:
    """``result`` as plain JSON values for the event log (results are dataclasses), or None
    when it has no plain form or is too big to log."""

    def plain(value: Any) -> Any:
        if isinstance(value, api._Result):
            return {k: plain(v) for k, v in value.to_dict().items()}
        if isinstance(value, np.ndarray):
            return value.tolist() if value.size <= 64 else None
        if isinstance(value, (np.floating, np.integer)):
            return value.item()
        if isinstance(value, dict):
            return {str(k): plain(v) for k, v in value.items()}
        if isinstance(value, (list, tuple)):
            return [plain(v) for v in value]
        if value is None or isinstance(value, (str, int, float, bool)):
            return value
        return None

    value = plain(result)
    try:
        text = json.dumps(value)
    except (TypeError, ValueError):
        return None
    return value if len(text) <= EVENT_VALUE_CHARS else None


#: The episode the robot API call running on this thread works on.
_CALL_EPISODE: ContextVar[Episode | None] = ContextVar("robot_use_episode", default=None)


def robot_api(
    method: Callable[Concatenate[RobotUseModule, P], R],
) -> Callable[Concatenate[RobotUseModule, P], R]:
    """A robot API method: it runs on the current episode (waiting for one to start), is
    logged to the episode's events, and fails only with ``RobotError``.

    The call is logged as ``robot_call`` (its arguments with the defaults filled in, also by
    name) and ``robot_result``, or ``robot_error`` when it fails. An ended episode, bad arguments and unexpected failures become
    ``RobotError``s; arguments that do not fit the signature raise ``TypeError`` as a plain
    call would. Put it under ``@rpc``; the RPC proxy shows the method's own signature.
    """
    name = method.__name__
    signature = inspect.signature(method)

    @functools.wraps(method)
    def call(self: RobotUseModule, /, *args: P.args, **kwargs: P.kwargs) -> R:
        bound = signature.bind(self, *args, **kwargs)
        bound.apply_defaults()
        episode = self._ready_episode()
        token = _CALL_EPISODE.set(episode)
        try:
            arguments = dict(list(bound.arguments.items())[1:])
            episode.ctx.events(
                "robot_call",
                {
                    "name": name,
                    "args": bound.args[1:],
                    "kwargs": bound.kwargs,
                    "arguments": arguments,
                },
            )
            try:
                with self._holding(name):
                    result = method(self, *args, **kwargs)
            except EpisodeEndedError as error:
                raise api.RobotError("the episode is over") from error
            episode.ctx.events(
                "robot_result",
                {"name": name, "result": repr(result)[:2000], "value": event_value(result)},
            )
            return result
        except api.RobotError as error:
            episode.ctx.events("robot_error", {"name": name, "error": str(error)})
            raise
        except (TypeError, ValueError) as error:
            message = f"robot.{name}: {error}"
            episode.ctx.events("robot_error", {"name": name, "error": message})
            raise api.RobotError(message) from None
        except Exception as error:
            logger.exception("robot call failed", name=name)
            message = f"robot.{name} failed: {type(error).__name__}: {error}"
            episode.ctx.events("robot_error", {"name": name, "error": message})
            raise api.RobotError(message) from None
        finally:
            _CALL_EPISODE.reset(token)

    return call


class RobotUseModule(Module):
    """Serves the robot-use API to agents. Subclass it to declare the robot's cameras."""

    config: RobotUseConfig
    dedicated_worker = True

    joint_state: In[JointState]
    tf: In[TFMessage]
    robot_task: In[RobotTask]

    _manipulation: ManipulationSpec
    _segmentation: PromptedSegmentationSpec | None = None
    _scene: SceneMemorySpec | None = None
    # The capability referee (McpServer), when the blueprint has one: moves hold movement.
    _capabilities: CapabilitySpec | None = None
    #: A depth model asked for the depth of the exact pictures measured, for cameras that
    #: stream no depth of their own (``<camera>_depth``).
    _depth_model: MonocularDepthSpec | None = None

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._state = threading.Condition()
        self._snapshots: list[Snapshot] = []
        # The newest picture of each camera: its step, pixels and stamp; and each depth
        # camera's newest depth image, by its step.
        self._images: dict[str, tuple[int, np.ndarray, float]] = {}
        self._depths: dict[str, tuple[int, Image]] = {}
        # Each snapshot's reading stamp, and its pictures' stamps by (snapshot, camera).
        self._reading_ts: dict[int, float] = {}
        self._image_ts: dict[tuple[int, str], float] = {}
        self._infos: dict[str, CameraInfo] = {}
        self._tf: TF | None = None
        self._origin: int | None = None
        self._task: RobotTask | None = None
        # The running task's episode (see ``_episode``).
        self._current: Episode | None = None
        self._detector: Sam3Detector | None = None
        self._self_mask: LinkHulls | None = None
        self._warm = threading.Thread(target=self._warm_up, name="robot-use-warm", daemon=True)

    @contextmanager
    def _holding(self, name: str) -> Iterator[None]:
        """Hold the movement capability while robot API method ``name`` moves the robot.

        The movement skills (``ManipulationSkills``) take the same capability, so an MCP
        client's move waits for a cell's move instead of driving the same arm at once.
        Without a referee in the blueprint, or for a method that does not move, nothing
        is held.
        """
        referee = self._capabilities
        if referee is None or name not in api.MOVING_METHODS:
            yield
            return
        token = uuid.uuid4().hex
        conflict = referee.acquire_capabilities(
            [CAP_MOVEMENT], f"robot.{name}", token, CAP_ACQUIRE_TIMEOUT_S
        )
        if conflict is not None:
            raise api.NotExecuted(
                f"the robot is being moved by {conflict[1]!r}; nothing moved, try again "
                "when it is done"
            )
        try:
            yield
        finally:
            try:
                referee.release_capabilities(token)
            except Exception:
                logger.exception("could not release the movement capability", method=name)

    @rpc
    def start(self) -> None:
        super().start()
        self._tf = TF(self.tf, buffer_size=self.config.tf_horizon_s)
        self.register_disposable(Disposable(self._tf.dispose))
        self.register_disposable(Disposable(self.joint_state.subscribe(self._on_joint_state)))
        if not self.config.arms:
            raise ValueError(f"{type(self).__name__} needs at least one arm (config.arms)")
        for camera in self.camera_names:
            image: In[Image] = getattr(self, f"{camera}_image")
            info: In[CameraInfo] = getattr(self, f"{camera}_camera_info")
            self.register_disposable(Disposable(image.subscribe(self._image_handler(camera))))
            self.register_disposable(Disposable(info.subscribe(self._info_handler(camera))))
        for camera in self.depth_cameras:
            depth: In[Image] = getattr(self, f"{camera}_depth")
            self.register_disposable(Disposable(depth.subscribe(self._depth_handler(camera))))
        self.register_disposable(Disposable(self.robot_task.subscribe(self._on_task)))
        self._warm.start()

    @rpc
    def stop(self) -> None:
        self._end_motions()
        super().stop()

    def _end_motions(self) -> None:
        episode = self._current
        if episode is None or episode.arms.episode_over():
            return
        try:
            episode.arms.end()
        except Exception:
            logger.warning("Could not end the motions of the last task", exc_info=True)

    @property
    def camera_names(self) -> list[str]:
        """The cameras: every ``<camera>_image`` input with a ``<camera>_camera_info`` one."""
        inputs = self.inputs
        return [
            name[: -len("_image")]
            for name in inputs
            if name.endswith("_image") and f"{name[: -len('_image')]}_camera_info" in inputs
        ]

    @property
    def _uses_depth(self) -> bool:
        return self.config.height_policy == "depth"

    @property
    def depth_cameras(self) -> list[str]:
        """The cameras whose depth ``measure`` uses: those with a ``<camera>_depth`` input,
        under the ``depth`` height policy."""
        if self.config.height_policy != "depth":
            return []
        wired = self.config.depth_cameras
        return [
            camera
            for camera in self.camera_names
            if f"{camera}_depth" in self.inputs and (wired is None or camera in wired)
        ]

    def _with_depth(self, snap: Snapshot, cams: Sequence[str]) -> Snapshot:
        """``snap``, once the depth of its pictures in ``cams`` arrived (or ``depth_wait_s``
        passed), for the cameras whose depth has arrived before; the depth model's
        (``_depth_model``) for the pictures that still have none."""
        if not self._uses_depth:
            return snap
        with self._state:
            # Only cameras whose depth has come before: one without never waits.
            wanted = [cam for cam in cams if cam in self._depths and cam in snap.images]
            self._state.wait_for(
                lambda: all(cam in snap.depths for cam in wanted), timeout=self.config.depth_wait_s
            )
            missing = [
                cam
                for cam in cams
                if cam in snap.images and cam not in snap.depths and cam in self._infos
            ]
            pictures = {cam: snap.images[cam] for cam in missing}
        if self._depth_model is None:
            return snap
        for cam, pixels in pictures.items():
            # Outside the lock: a picture takes the model about a second.
            info = self._infos[cam]
            try:
                metres = self._depth_model.estimate(
                    pixels,
                    list(info.K),
                    list(info.D) if info.D is not None else None,
                    info.distortion_model or "plumb_bob",
                )
            except Exception as exc:
                logger.warning("The depth model failed; no depth", camera=cam, error=str(exc))
                continue
            depth = Image.from_numpy(
                np.asarray(metres, dtype=np.float32),
                format=ImageFormat.DEPTH,
                frame_id=info.frame_id,
                ts=self._image_ts.get((snap.index, cam), 0.0),
            )
            with self._state:
                snap.depths.setdefault(cam, depth)
        return snap

    def _cams(self, cams: str | Sequence[str] | None) -> list[str]:
        """The cameras the agent named; None: the overview camera."""
        if cams is None:
            overview = self._overview()
            if overview is None:
                raise api.RobotError("the robot has no camera")
            return [overview]
        return camera_names(cams, self.camera_names, self.config.camera_aliases)

    def _warm_up(self) -> None:
        """Load the arms' links, and connect SAM 3, before the first task needs them."""
        mask = self.config.self_mask
        self._self_mask = mask.hulls() if mask is not None else LinkHulls({})
        if self._segmentation is not None:
            self._detector = Sam3Detector(self._segmentation)

    def _step_of(self, stamp: float) -> int:
        return round(stamp / self.config.step_s)

    def _on_joint_state(self, msg: JointState) -> None:
        prefix = f"{self.config.robot}/" if self.config.robot else ""
        if not any(name.startswith(prefix) for name in msg.name):
            return
        raw = self._step_of(msg.ts)
        with self._state:
            if self._origin is None:
                self._origin = (
                    raw
                    if self.config.step_origin == "first"
                    else self._step_of(self.config.clock_start_s)
                )
            step = raw - self._origin
            latest = self._snapshots[-1] if self._snapshots else None
            if latest is not None and latest.step == step:
                self._reading_ts[latest.index] = msg.ts
            else:
                latest = Snapshot(index=len(self._snapshots), step=step, images={})
                self._snapshots.append(latest)
                if len(self._snapshots) > LATEST_LOOKBACK:
                    # Only the newest LATEST_LOOKBACK snapshots' pictures and the pinned ones
                    # are kept: a step's pictures arrive after its reading, so the newest is
                    # often still waiting for them and ``latest`` falls back on the one before.
                    gone = self._snapshots[-LATEST_LOOKBACK - 1]
                    if not gone.pinned:
                        gone.images = {}
                        gone.depths = {}
                self._reading_ts[latest.index] = msg.ts
            for camera, (image_step, pixels, stamp) in self._images.items():
                if image_step == raw:
                    latest.images[camera] = pixels
                    self._image_ts[(latest.index, camera)] = stamp
            for camera, (depth_step, depth) in self._depths.items():
                if depth_step == raw:
                    latest.depths[camera] = depth
            self._state.notify_all()

    def _image_handler(self, camera: str) -> Callable[[Image], None]:
        return lambda image: self._on_image(camera, image)

    def _on_image(self, camera: str, image: Image) -> None:
        raw = self._step_of(image.ts)
        pixels = np.array(image.as_numpy(), dtype=np.uint8, copy=True)
        with self._state:
            self._images[camera] = (raw, pixels, image.ts)
            latest = self._snapshots[-1] if self._snapshots else None
            if (
                latest is not None
                and self._origin is not None
                and latest.step == raw - self._origin
            ):
                latest.images[camera] = pixels
                self._image_ts[(latest.index, camera)] = image.ts
            self._state.notify_all()

    def _depth_handler(self, camera: str) -> Callable[[Image], None]:
        return lambda image: self._on_depth(camera, image)

    def _on_depth(self, camera: str, image: Image) -> None:
        raw = self._step_of(image.ts)
        with self._state:
            self._depths[camera] = (raw, image)
            if self._origin is None:
                return
            # The snapshot of its step, if it still keeps its pictures (the latest or a pinned
            # one): a depth model's depth arrives after newer pictures.
            step = raw - self._origin
            for snap in reversed(self._snapshots):
                if snap.step <= step:
                    if snap.step == step and camera in snap.images:
                        snap.depths[camera] = image
                        self._state.notify_all()
                    break

    def _info_handler(self, camera: str) -> Callable[[CameraInfo], None]:
        def on_info(info: CameraInfo) -> None:
            self._infos[camera] = info

        return on_info

    def _stamp(self, snapshot: Snapshot, camera: str | None) -> float:
        """When ``camera`` took ``snapshot``'s picture (the reading's stamp without one, or
        with camera ``None``)."""
        with self._state:
            stamp = None if camera is None else self._image_ts.get((snapshot.index, camera))
            if stamp is None:
                stamp = self._reading_ts.get(snapshot.index)
            if stamp is None:
                assert self._origin is not None
                stamp = (snapshot.step + self._origin) * self.config.step_s
            return stamp

    def _complete(self, snapshot: Snapshot) -> bool:
        waited = self.config.cameras
        cameras = self.camera_names if waited is None else waited
        return all(camera in snapshot.images for camera in cameras)

    def _complete_locked(self, snapshot: Snapshot) -> bool:
        with self._state:
            return self._complete(snapshot)

    def _latest(self) -> Snapshot:
        with self._state:
            if not self._snapshots:
                raise api.RobotError("the robot has not reported yet")
            return self._snapshots[-1]

    def _measured_at(self, stamp: float) -> Snapshot:
        """The snapshot of the reading stamped ``stamp`` (or a later one), with its pictures."""
        assert self._origin is not None
        step = self._step_of(stamp) - self._origin
        deadline = time.monotonic() + _PICTURES_WAIT_S
        with self._state:
            while True:
                latest = self._snapshots[-1] if self._snapshots else None
                if latest is not None and latest.step >= step and self._complete(latest):
                    return latest
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    if latest is not None and latest.step >= step:
                        logger.warning("Pictures of the last step did not arrive in time")
                        return latest
                    raise api.RobotError(
                        f"no reading at step {step} after {_PICTURES_WAIT_S:.0f} s"
                    )
                self._state.wait(remaining)

    def _on_task(self, task: RobotTask) -> None:
        with self._state:
            current = self._task
            if current is not None and current.episode == task.episode:
                if task.over and not current.over:
                    self._task = task
                    self._end_motions()
                return
            self._task = task
        if task.over:
            return
        self._begin(task)

    def _begin(self, task: RobotTask) -> None:
        self._warm.join()
        assert self._self_mask is not None and self._tf is not None
        arms = RobotArms(
            self._manipulation,
            self.config.arms,
            step_s=self.config.step_s,
            steps_used=self._steps,
            step_limit=lambda: task.step_limit,
            settled=self._measured_at,
            timeout_s=self.config.motion_timeout_s,
        )
        arms.begin()
        log_dir = Path(task.log_dir) if task.log_dir else self.config.log_dir
        log_dir.mkdir(parents=True, exist_ok=True)
        context = EpisodeContext(
            arms=arms,
            task=task,
            snapshots=lambda: self._snapshots,
            complete=self._complete_locked,
            log_dir=log_dir,
            events=lambda kind, data: append_event(log_dir, kind, dict(data), self._steps()),
            cameras=TfCameras(
                lambda: dict(self._infos),
                self._tf,
                self._stamp,
                # Half a step: a pose from another step never stands in.
                tolerance=self.config.step_s / 2,
                wait_s=self.config.tf_wait_s,
            ),
            scene=self._scene,
            table_z=self.config.table_z,
            keep_measurements=self.config.keep_measurements,
        )
        self._current = Episode(context, self._detector, self._self_mask)

    def _steps(self) -> int:
        with self._state:
            return self._snapshots[-1].step if self._snapshots else 0

    def _ready_episode(self) -> Episode:
        """The current episode; in standby the first call starts one. Waits up to 30 s."""
        if self._current is None and self.config.standby:
            with self._state:
                start = self._task is None
                if start:
                    log_dir = self.config.log_dir / f"{time.strftime('%Y%m%d-%H%M%S')}_standby"
                    self._task = RobotTask(instruction="", log_dir=str(log_dir), episode=0)
            if start:
                assert self._task is not None
                self._begin(self._task)
        deadline = time.monotonic() + _TASK_WAIT_S
        while self._current is None:
            if time.monotonic() > deadline:
                raise api.RobotError("no task has started")
            time.sleep(0.05)
        return self._current

    def _episode(self) -> Episode:
        """The episode the running robot API call works on (outside one, the current one)."""
        episode = _CALL_EPISODE.get() or self._current
        if episode is None:
            raise api.RobotError("no task has started")
        return episode

    # The robot API (profile/SKILL.md): each method is an RPC, run by ``robot_api``.

    def _snapshot(self, snapshot: int | None = None) -> Snapshot:
        return self._episode().pin(snapshot)

    def _camera(self, snapshot: Snapshot, cam: str) -> CameraView:
        """``cam`` posed by tf when it took ``snapshot``'s picture."""
        return self._episode().camera(snapshot, cam)

    @rpc
    @robot_api
    def task(self) -> dict[str, Any]:
        """The task: instruction, details, step limit and steps left."""
        ep = self._episode()
        task = ep.ctx.task
        return {
            "instruction": task.instruction,
            "details": task.detailed_instruction,
            "step_limit": task.step_limit,
            "steps_left": ep.arms.steps_left(),
        }

    @rpc
    @robot_api
    def state(self) -> api.State:
        """Every arm's grasp point, joints and gripper."""
        ep = self._episode()
        latest = ep.ctx.latest()
        with self._state:
            stamp = self._reading_ts.get(latest.index, -math.inf)
        arms = {}
        for side, arm in self.config.arms.items():
            group = ep.arms.group_state(side, after=stamp)
            pose, joints = group.end_effector_pose, group.joints
            if pose is None or joints is None or group.gripper_position is None:
                raise api.RobotError(f"the {side} arm's state is not available yet")
            jaw, pitch, _ = jaw_and_pitch(pose_to_matrix(pose)[:3, :3], arm)
            arms[side] = api.ArmState(
                tip=[
                    round(float(v), 4) for v in (pose.position.x, pose.position.y, pose.position.z)
                ],
                yaw_deg=round(jaw, 1),
                pitch_deg=round(pitch, 1),
                joints=[round(float(v), 3) for v in joints.position],
                gripper=round(group.gripper_position, 3),
                holding=group.gripper_holding,
            )
        return api.State(
            step=latest.step,
            steps_left=ep.arms.steps_left(),
            step_limit=ep.ctx.task.step_limit,
            arms=arms,
        )

    @rpc
    @robot_api
    def camera(self, cam: str | None = None) -> api.CameraInfo:
        """A camera's position, viewing direction, focal length and picture size."""
        name = self._cams(cam)[0]
        camera = self._camera(self._episode().ctx.latest(), name)
        return api.CameraInfo(
            name=name,
            position=[round(float(v), 4) for v in camera.position],
            forward=[round(float(v), 3) for v in camera.forward],
            focal_px=round(float(camera.K[0, 0]), 2),
            size=[camera.width, camera.height],
        )

    @rpc
    @robot_api
    def look(
        self,
        cams: str | Sequence[str] = "all",
        *,
        marks: dict[str, Any] | Sequence[Any] | None = None,
        masks: Sequence[int] | None = None,
        grid: bool = False,
        crop: Sequence[int] | None = None,
    ) -> api.Snapshot:
        """Take pictures now; they are shown after the cell, optionally marked up."""
        ep = self._episode()
        snap = self._snapshot()
        names = self._cams(cams)
        if marks is not None and not isinstance(marks, dict):
            marks = {str(i): m for i, m in enumerate(marks)}
        for cam in names:
            if cam not in snap.images:
                continue
            image = perception.annotate(ep, snap, cam, marks or {}, masks or [], grid)
            if crop is not None:
                image = perception.crop(image, crop)
            ep.attachments.append((f"snapshot {snap.index} {cam} step {snap.step}", image))
        return api.Snapshot(
            id=snap.index, step=snap.step, cameras=[c for c in names if c in snap.images]
        )

    @rpc
    @robot_api
    def image(self, cam: str | None = None, snapshot: int | None = None) -> NDArray[np.uint8]:
        """The RGB picture as an array (H x W x 3) for your own processing."""
        snap = self._snapshot(snapshot)
        return snap.images[self._cams(cam)[0]].copy()

    @rpc
    @robot_api
    def show(self, image: Any, label: str = "image") -> str:
        """Show an image you made (uint8 H x W x 3 RGB, or H x W) after the cell."""
        array = np.asarray(image)
        if array.dtype == bool:
            array = array.astype(np.uint8) * 255
        array = np.clip(array, 0, 255).astype(np.uint8)
        if array.ndim == 2:
            array = np.repeat(array[..., None], 3, axis=2)
        self._episode().attachments.append((str(label), array))
        return f"queued {label}"

    @rpc
    @robot_api
    def find(
        self,
        text: str,
        cams: str | Sequence[str] = "all",
        *,
        snapshot: int | None = None,
        threshold: float = 0.4,
        box: Sequence[float] | None = None,
    ) -> list[api.Mask]:
        """Outlines of every ``text`` instance in the pictures (SAM 3), best first.

        Outlines that are mostly the robot's own arm are left out; the arm's pixels are
        blind to ``measure``.
        """
        ep = self._episode()
        names = self._cams(cams)
        snap = self._with_depth(self._snapshot(snapshot), names)
        return perception.find(
            ep,
            snap,
            names,
            text,
            threshold=threshold,
            box=box,
            depth=self._uses_depth,
        )

    @rpc
    @robot_api
    def measure(
        self, masks: Any, *, on: float | None = None, height: float | None = None
    ) -> api.Thing:
        """One object in 3-D from its outlines (mask ids, ideally from 2-3 cameras).

        ``on``: height (z) of the surface it rests on; the table by default. ``height``: its
        height above that surface, when only one camera sees it (see ``height_policy``).
        """
        ep = self._episode()
        support_z = ep.ctx.table_z if on is None else float(on)
        thing, sighted = perception.measure(
            ep, perception.mask_ids(ep, masks), support_z, _height(height)
        )
        self._check_height([thing])
        perception.remember(ep, [sighted], replace=None)
        return thing

    @rpc
    @robot_api
    def locate(
        self,
        text: str,
        cams: str | Sequence[str] = "all",
        *,
        threshold: float = 0.4,
        height: float | None = None,
    ) -> list[api.Thing]:
        """Find ``text`` in every camera, match outlines across cameras, measure each object.

        ``height``: the objects' height above the table, for the ones only one camera sees
        (see ``height_policy``).
        """
        ep = self._episode()
        names = self._cams(cams)
        snap = self._with_depth(self._snapshot(), names)
        masks = perception.find(ep, snap, names, text, threshold=threshold, depth=self._uses_depth)
        if not masks:
            raise api.NotFound(f"no {text!r} in {names}")
        located = perception.locate(ep, masks, self._overview(), _height(height))
        located, beyond = perception.within_reach(ep, snap, located, self.config.arms)
        if not located and beyond:
            where = "; ".join(f"at {[round(v, 2) for v in t.center[:2]]}" for t in beyond)
            raise api.NotFound(
                f"no {text!r} within the arm's reach in {names}: {len(beyond)} seen beyond it "
                f"({where})"
            )
        things = [thing for thing, _ in located]
        self._check_height(things)
        perception.remember(ep, [sighted for _, sighted in located], replace=text)
        return things

    def _check_height(self, things: Sequence[api.Thing]) -> None:
        """Under the ``agent`` height policy, refuse what only one camera saw without a height."""
        if self.config.height_policy != "agent":
            return
        guessed = [thing for thing in things if thing.height_from == "guess"]
        if guessed:
            views = sorted({view for thing in guessed for view in thing.views})
            raise api.RobotError(
                f"{len(guessed)} {guessed[0].label!r} seen by one camera only "
                f"({', '.join(views)}): its height above the table is unknown, and its place "
                "depends on it. Call again with height=<its height in m>, judged from what it "
                "is (a puck about 0.006, a can about 0.12), or see it from a second camera"
            )

    @rpc
    @robot_api
    def to_world(
        self, cam: str, uv: Any, *, z: float | None = None, snapshot: int | None = None
    ) -> api.Spot | FloatArray:
        """Where a pixel's ray meets the horizontal plane at height ``z`` (the table by default).

        One pixel gives a Spot. An (N, 2) array of pixels gives an (N, 3) array in one call,
        with NaN rows for rays that miss the plane.
        """
        snap = self._snapshot(snapshot)
        camera = self._camera(snap, self._cams(cam)[0])
        height = self._episode().ctx.table_z if z is None else float(z)
        return geometry.to_world(camera, uv, height)

    @rpc
    @robot_api
    def to_pixel(self, xyz: Any, cam: str | None = None) -> list[float] | FloatArray | None:
        """Pixel ``[u, v]`` of a world point in a camera now (None when not in the picture).

        An (N, 3) array of points gives an (N, 2) array, with NaN rows for points not in view.
        """
        latest = self._episode().ctx.latest()
        return geometry.to_pixel(self._camera(latest, self._cams(cam)[0]), xyz)

    @rpc
    @robot_api
    def camera_models(self, snapshot: int | None = None) -> dict[str, Any]:
        """Every camera's model now and at ``snapshot``, and the table height.

        The agent's robot proxy computes ``to_world`` and ``to_pixel`` from these, so they
        need no robot call per point; :meth:`to_world` pins the snapshot it uses, and so
        does this.
        """
        snap = self._snapshot(snapshot)
        ep = self._episode()
        latest = ep.ctx.latest()
        return {
            "table_z": float(ep.ctx.table_z),
            "snapshot": {
                cam: geometry.camera_data(self._camera(snap, cam)) for cam in self.camera_names
            },
            "latest": {
                cam: geometry.camera_data(self._camera(latest, cam)) for cam in self.camera_names
            },
            "aliases": {
                **{name: name for name in self.camera_names},
                **self.config.camera_aliases,
            },
            "overview": self._overview(),
        }

    def _approach(self, side: str, position: FloatArray) -> None:
        """A move toward ``position``: the object there is the arm's grasp target, which
        must not be an obstacle to its own pick."""
        ep = self._episode()
        if ep.scene is None:
            return
        object_id = ep.scene_call("clear_object_at", [float(v) for v in position])
        if object_id:
            ep.approached[side] = str(object_id)
            box = ep.scene_call("object_box", object_id)
            if box is not None:
                ep.held_call("ignore_object", box)

    def _gripped(self, side: str, holding: bool) -> None:
        """After a gripper move: the target is held (the planner carries it on the arm's
        tip, and the scene memory forgets where it was), or let go."""
        ep = self._episode()
        if ep.scene is None:
            return
        if holding and side not in ep.held and side in ep.approached:
            object_id = ep.held[side] = ep.approached[side]
            box = ep.scene_call("object_box", object_id)
            if box is not None:
                ep.held_call("hold_object", side, box)
            ep.scene_call("forget", object_id)
        elif not holding and side in ep.held:
            del ep.held[side]
            ep.held_call("release_object", side)

    def _target(
        self,
        side: str,
        xyz: Any,
        by: Any,
        jaw: float | None,
        pitch: float | None,
        heading: float | None,
    ) -> list[FloatArray]:
        """Target poses to try: the gripper is symmetric, so both finger rolls are equivalent."""
        ep = self._episode()
        latest = ep.ctx.latest()
        arm = self.config.arms[side]
        current = ep.tips(latest)[side]
        position = current[:3, 3].copy() if xyz is None else _xyz(xyz, "xyz")
        if by is not None:
            position = position + _xyz(by, "by")
        now_jaw, now_pitch, now_heading = jaw_and_pitch(current[:3, :3], arm)
        pitch_deg = now_pitch if pitch is None else float(np.clip(pitch, -30.0, 90.0))
        if heading is None:
            if pitch is None:
                heading = now_heading
            else:
                base = ep.frames(latest, [arm.base_frame])[arm.base_frame][:3, 3]
                away = position[:2] - base[:2]
                heading = math.degrees(math.atan2(away[1], away[0]))
        if jaw is not None:
            jaw_deg = float(jaw)
        elif pitch is not None and pitch_deg < 89.0:
            jaw_deg = heading + 90.0  # fingers level, across the approach
        else:
            jaw_deg = now_jaw
        targets = []
        for roll in (0.0, 180.0):
            target = np.eye(4)
            target[:3, :3] = gripper_rotation(jaw_deg + roll, pitch_deg, float(heading), arm)
            target[:3, 3] = position
            targets.append(target)
        return targets

    def _plan(
        self,
        side: str,
        xyz: Any,
        by: Any,
        jaw: float | None,
        pitch: float | str | None,
        heading: float | None,
        move: Callable[[list[FloatArray]], MoveResult],
    ) -> tuple[MoveResult, float | None, FloatArray]:
        """Plan (and run, if ``move`` does) toward the first reachable tilt.

        ``pitch="auto"`` tries the steepest tilt first. Each tilt offers both finger rolls;
        ManipulationModule takes the quicker. Returns the result, the tilt it used and the
        grasp-point position it went for (the same for every tilt and roll).
        """
        if pitch == "auto":
            pitches: list[float | None] = [None] if xyz is None else list(AUTO_PITCHES)
        else:
            pitches = [None if pitch is None else float(pitch)]
        first: tuple[MoveResult, FloatArray] | None = None
        for value in pitches:
            targets = self._target(side, xyz, by, jaw, value, heading)
            position = targets[0][:3, 3].copy()
            self._approach(side, position)
            result = move(targets)
            if result.plan.status is not PlanStatus.FAILED:
                # Planned (and ran), or refused for a reason not a tilt's.
                return result, value, position
            first = first or (result, position)
        assert first is not None
        return first[0], None, first[1]

    @rpc
    @robot_api
    def check(
        self,
        arm: str,
        xyz: Any = None,
        *,
        by: Any = None,
        jaw: float | None = None,
        pitch: float | str | None = "auto",
        heading: float | None = None,
        path: str = "auto",
        gentle: bool = False,
        contact: bool = False,
        push: int = 0,
    ) -> api.DryRunResult:
        """Plan a goto without moving: reachable?, path, step cost, cost of going home after."""
        side = arm_name(arm, self.config.arms)
        arms = self._episode().arms
        result, chosen, position = self._plan(
            side,
            xyz,
            by,
            jaw,
            pitch,
            heading,
            lambda targets: arms.plan(side, targets, path=path, gentle=gentle),
        )
        reachable = result.plan.succeeded
        return api.DryRunResult(
            arm=side,
            reachable=reachable,
            path=PATH_NAMES[result.path] if reachable and result.path is not None else None,
            steps=arms.steps(result.duration) + max(0, int(push)) if reachable else 0,
            home_steps=arms.steps(result.home_duration or 0.0) if reachable else 0,
            reason="" if reachable else result.plan.message,
            gap_to_other_arm_m=self._gap_to_other_arm(side, position) if reachable else None,
            pitch=chosen,
        )

    def _gap_to_other_arm(self, side: str, end: FloatArray) -> float | None:
        """Grasp-point distance to the nearest other arm where the planned move ends: the
        moving arm's at ``end`` (where it was planned to), the others' where they are now (a
        move plans one arm only). None for a robot with one arm."""
        ep = self._episode()
        tips = ep.tips(ep.ctx.latest())
        gaps = [
            float(np.linalg.norm(end - tip[:3, 3])) for name, tip in tips.items() if name != side
        ]
        return round(min(gaps), 3) if gaps else None

    def _overview(self) -> str | None:
        """The camera ``locate`` matches the others' outlines to first."""
        names = self.camera_names
        return self.config.overview_camera or (names[0] if names else None)

    @rpc
    @robot_api
    def goto(
        self,
        arm: str,
        xyz: Any = None,
        *,
        by: Any = None,
        jaw: float | None = None,
        pitch: float | str | None = "auto",
        heading: float | None = None,
        path: str = "auto",
        gentle: bool = False,
        contact: bool = False,
        push: int = 0,
        final: bool = False,
    ) -> api.Move:
        """Move an arm's grasp point (between the finger pads) to ``xyz`` (or ``by`` an offset).

        ``push=N`` keeps pressing toward ``xyz`` for N more steps after the move (and implies
        ``contact``): for buttons, and for seating an object firmly.
        """
        side = arm_name(arm, self.config.arms)
        arms = self._episode().arms
        start = arms.steps_used()
        result, chosen, _ = self._plan(
            side,
            xyz,
            by,
            jaw,
            pitch,
            heading,
            lambda targets: arms.goto(
                side, targets, path=path, gentle=gentle, contact=contact, push=push, final=final
            ),
        )
        warnings = []
        if pitch == "auto" and chosen is not None and chosen < 89.0:
            warnings.append(f"straight down was out of reach; tilted to pitch {chosen:.0f}")
        return self._move(side, result, start, warnings, contact=contact or push > 0)

    def _move(
        self,
        side: str,
        result: MoveResult,
        start: int,
        warnings: list[str] | None = None,
        *,
        contact: bool = False,
    ) -> api.Move:
        """The agent's view of a move: raises when it did not move, stopped short or dropped.

        Stopping against something ends a move well only when the agent asked for contact.
        """
        arms = self._episode().arms
        if result.execution is None:
            raise api.NotExecuted(result.plan.message or result.plan.status.name.lower())
        if result.execution.status is ExecutionStatus.REJECTED:
            raise api.NotExecuted(result.execution.message or "the motion was refused")
        steps = arms.settle(side) - start
        stop = (
            result.stop.value if result.stop is not None else result.execution.status.name.lower()
        )
        ok = result.succeeded and (contact or result.stop is not StopReason.CONTACT)
        error_mm = 1000 * (result.position_error or 0.0)
        tip = result.end_pose
        move = api.Move(
            arm=side,
            ok=ok,
            stop=stop,
            blocked=stop not in {StopReason.REACHED.value, StopReason.COMPLETED.value},
            steps=steps,
            error_mm=round(error_mm, 1),
            error_deg=round(math.degrees(result.orientation_error or 0.0), 1),
            lag_mm=0.0,
            tip=[]
            if tip is None
            else [round(float(v), 4) for v in (tip.position.x, tip.position.y, tip.position.z)],
            steps_left=arms.steps_left(),
            warnings=warnings or [],
        )
        details = {"stop": stop, "steps": steps, "error_mm": move.error_mm, "tip": move.tip}
        if result.stop is StopReason.DROPPED:
            raise api.Dropped(f"the {side} gripper lost its object during the move", details)
        if not move.ok:
            raise api.Blocked(
                f"the {side} arm {stop} {error_mm:.0f} mm from the target after {steps} steps",
                details,
            )
        return move

    @rpc
    @robot_api
    def gripper(self, arm: str, opening: float) -> api.Grip:
        """Open (1.0) or close (0.0) a gripper, or anything between; waits until it settles."""
        side = arm_name(arm, self.config.arms)
        width, holding, steps = self._episode().arms.gripper(
            side, float(np.clip(opening, 0.0, 1.0))
        )
        self._gripped(side, holding)
        return api.Grip(arm=side, width=round(width, 3), holding=holding, steps=steps)

    @rpc
    @robot_api
    def grasp(
        self,
        arm: str,
        text: str,
        *,
        near: Any = None,
        z: float | None = None,
        height: float | None = None,
        jaw: float | str | None = "auto",
        pitch: float | str = "auto",
        opening: float = 1.0,
        hover: float = GRASP_HOVER_M,
        aligned_mm: float = GRASP_ALIGNED_MM,
        looks: int = GRASP_LOOKS,
        lift: float = 0.0,
    ) -> api.Grasp:
        """Pick up ``text`` with closed-loop centring: locate it, open, hover over it, look
        again from there (the wrist camera close) and move over what it sees until a look moves
        the arm less than ``aligned_mm`` (at most ``looks`` looks), then descend in a line,
        close and check the grip.

        ``near``: [x, y] of the one meant, when there are several (the nearest is taken).
        ``z``: the grasp point's height to close at; default 60% up the object. ``height``: the
        object's height, for looks only one camera sees. ``jaw``: "auto" grips a box across its
        width and keeps the current jaw for a round object. ``hover``: how far above the object
        to look from (m). ``pitch``: as ``goto``'s, chosen at the hover point and kept down
        to the grasp. ``lift``: lift this far after a good grip (m). A grip that closes on
        nothing opens again and returns to the hover point, with ``holding=False``.
        """
        side = arm_name(arm, self.config.arms)
        arms = self._episode().arms
        start = arms.steps_used()
        warnings: list[str] = []

        def nearest(xy: Sequence[float], heights: float | None) -> api.Thing:
            things = self.locate(text, height=heights)
            return min(things, key=lambda t: math.dist(t.center[:2], xy))

        first = self.locate(text, height=height)
        thing = (
            first[0] if near is None else min(first, key=lambda t: math.dist(t.center[:2], near))
        )
        tall = thing.top_z - thing.bottom_z
        # Looks from above may see it with one camera only: give them the height measured now.
        if height is None and not thing.single_view and tall > MIN_MEASURED_HEIGHT_M:
            height = tall
        tall = height if height is not None else max(tall, 0.0)
        bottom = thing.bottom_z
        grasp_z = bottom + GRASP_UP_SHARE * tall if z is None else float(z)
        hover_z = max(bottom + tall, grasp_z) + hover
        if jaw == "auto":
            grip_jaw = None if thing.shape == "round" else thing.yaw_deg + 90.0
        else:
            grip_jaw = None if jaw is None else float(jaw)
        xy = [float(v) for v in thing.center[:2]]

        self.gripper(side, opening)
        self.goto(side, [*xy, hover_z], jaw=grip_jaw, pitch=pitch)
        corrections: list[float] = []
        for _ in range(max(1, int(looks))):
            seen = nearest(xy, height)
            shift = math.dist(seen.center[:2], xy)
            if shift > GRASP_LOST_M:
                raise api.NotFound(
                    f"lost the {text!r} from above: the nearest is {1000 * shift:.0f} mm from "
                    f"where it was, at {[round(v, 3) for v in seen.center[:2]]}"
                )
            thing = seen
            corrections.append(round(1000 * shift, 1))
            xy = [float(v) for v in seen.center[:2]]
            if 1000 * shift < aligned_mm:
                break
            self.goto(side, [*xy, hover_z], jaw=None, pitch=None)
        else:
            warnings.append(
                f"still {corrections[-1]:.0f} mm off after {len(corrections)} looks; grasped "
                "where the last one saw it"
            )

        self.goto(side, [*xy, grasp_z], jaw=None, pitch=None, path="line", gentle=True)
        grip = self.gripper(side, 0.0)
        tip = [round(float(v), 4) for v in self.state().arms[side].tip]
        if not grip.holding:
            warnings.append("closed on nothing: opened again and went back up")
            self.gripper(side, opening)
            self.goto(side, [*xy, hover_z], jaw=None, pitch=None, path="line")
        elif lift > 0:
            self.goto(side, by=[0.0, 0.0, float(lift)], path="line", jaw=None, pitch=None)
        return api.Grasp(
            arm=side,
            holding=grip.holding,
            tip=tip,
            above_bottom_m=round(tip[2] - thing.bottom_z, 4),
            corrections_mm=corrections,
            thing=thing,
            steps=arms.steps_used() - start,
            steps_left=arms.steps_left(),
            warnings=warnings,
        )

    @rpc
    @robot_api
    def home(self, arm: str = "all", pose: str = "home") -> list[api.Move]:
        """Swing one arm, or all of them (``"all"`` or ``"both"``), to the start pose, or to
        another of the robot's named poses (``pose``; allowed even when few steps are left)."""
        arms = self._episode().arms
        every = arm in ("all", "both")
        sides = list(self.config.arms) if every else [arm_name(arm, self.config.arms)]
        moves = []
        for side in sides:
            start = arms.steps_used()
            moves.append(self._move(side, arms.home(side, pose), start))
        return moves

    @rpc
    @robot_api
    def wait(self, steps: int) -> int:
        """Hold still for ``steps`` control steps."""
        return self._episode().arms.wait(int(steps))

    @rpc
    def description(self) -> str:
        """The robot as the agent needs to know it (``RobotUseConfig.description``)."""
        return self.config.description

    @rpc
    def pictures(self) -> list[tuple[str, Any]]:
        """The pictures robot calls queued for the agent's next turn, and clears them."""
        episode = self._current
        if episode is None:
            return []
        pictures, episode.attachments = episode.attachments, []
        return pictures

    @rpc
    def status(self) -> dict[str, Any]:
        """Steps used and left, and whether the episode is over."""
        episode = self._current
        with self._state:
            task = self._task
            step = self._snapshots[-1].step if self._snapshots else 0
        left = None
        if episode is not None:
            left = episode.arms.steps_left()
        return {
            "step": step,
            "steps_left": left,
            "over": bool(task is not None and task.over)
            or bool(episode is not None and episode.arms.episode_over()),
        }

    @rpc
    def event(self, kind: str, data: dict[str, Any]) -> None:
        """Append to the current episode's event log."""
        task = self._task
        append_event(task.log_dir if task else None, kind, data, self._steps())
