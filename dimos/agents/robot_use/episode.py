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

"""One task's state in the robot API: its snapshots' cameras posed by tf, the outlines the
agent found, its pinned pictures, and the scene memory's grasp target and held objects.

``RobotUseModule`` makes an :class:`Episode` per task, so each one starts clean. The robot
API keeps no kinematics of its own: the cameras, the arms' grasp points and bases, and every
arm link are the poses ManipulationModule publishes on tf at every joint reading.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path
import time
from typing import TYPE_CHECKING, Any, Protocol

import numpy as np
from numpy.typing import NDArray

from dimos.agents.robot_use import types as api
from dimos.manipulation.manipulation_spec import ObjectBox
from dimos.models.segmentation.sam3_detector import Sam3Detector
from dimos.msgs.agent_msgs.RobotTask import RobotTask
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.perception.camera_view import CameraView
from dimos.perception.localize.rgb import Outline, Sighted
from dimos.perception.localize.rig import WORLD_FRAME
from dimos.perception.localize.self_mask import LinkHulls, link_poses
from dimos.protocol.tf.tf import TFLookup
from dimos.spec.utils import Spec
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:  # robot.py imports this module
    from dimos.agents.robot_use.robot import RobotArms

logger = setup_logger()

FloatArray = NDArray[np.float64]
#: How often a pose lookup asks tf again while it waits, seconds.
_TF_POLL_S = 0.01


@dataclass
class Snapshot:
    """One robot reading, as the robot API keeps it.

    Attributes:
        index: Position in the module's snapshot store.
        step: Steps the robot had taken when this was read.
        images: RGB images by camera name (only the newest ``LATEST_LOOKBACK`` snapshots and
            the pinned ones keep them).
        pinned: Keep the images after newer snapshots arrive (the agent refers to them).
        depths: Each depth camera's depth image aligned to its picture in ``images`` (as the
            camera publishes it: ``DEPTH16`` mm or float m); kept like ``images``.
    """

    index: int
    step: int
    images: dict[str, NDArray[np.uint8]]
    pinned: bool = False
    depths: dict[str, Image] = field(default_factory=dict)


class SnapshotCameras(Protocol):
    """The cameras and the arms' frames as they were at a snapshot."""

    def view(self, snapshot: Snapshot, cam: str) -> CameraView:
        """Camera ``cam`` (its stream's name) posed when it took ``snapshot``'s picture."""
        ...

    def stamp(self, snapshot: Snapshot, cam: str) -> float:
        """When ``cam`` took ``snapshot``'s picture, on the robot's clock."""
        ...

    def self_mask(
        self, snapshot: Snapshot, cam: str, camera: CameraView, links: LinkHulls
    ) -> NDArray[np.bool_]:
        """The pixels of ``camera`` the robot's ``links`` covered when it took ``snapshot``'s
        picture; links without a pose then are left out."""
        ...

    def frame_poses(self, snapshot: Snapshot, frames: Sequence[str]) -> dict[str, FloatArray]:
        """The world poses (4x4) of the robot's ``frames`` at ``snapshot``'s joint reading;
        raises ``RobotError`` when one has none."""
        ...


class TfCameras:
    """Each snapshot's cameras and arm frames: the cameras' calibration, everything posed by
    tf at the snapshot's stamp.

    ManipulationModule publishes the arms' tf at every joint-state reading, stamped with the
    reading's (robot) time, with the camera mounts, the grasp points (its planning groups'
    tips) and every arm link; a camera's (or a link's) pose at a snapshot is the one at its
    picture's stamp, an arm frame's the one at the joint reading's, within ``tolerance`` (half
    a step, so no other step's pose stands in). tf may trail the readings by a moment, so a
    camera or frame lookup waits up to ``wait_s``; the links come in the same tf message.

    Args:
        infos: Each camera's ``CameraInfo`` by its stream's name; its ``frame_id`` is the
            camera's optical frame.
        tf: The tf buffer.
        stamp: When a snapshot's picture from a camera was taken; with camera ``None``, when
            its joints were read.
        world_frame: The frame the robot API works in.
        tolerance: Seconds from the stamp within which a pose counts.
        wait_s: Longest wait for a pose not in tf yet.
    """

    def __init__(
        self,
        infos: Callable[[], Mapping[str, CameraInfo]],
        tf: TFLookup,
        stamp: Callable[[Snapshot, str | None], float],
        *,
        world_frame: str = WORLD_FRAME,
        tolerance: float = 0.02,
        wait_s: float = 2.0,
    ) -> None:
        self._infos = infos
        self._tf = tf
        self._stamp = stamp
        self._world = world_frame
        self._tolerance = tolerance
        self._wait_s = wait_s

    def stamp(self, snapshot: Snapshot, cam: str) -> float:
        return self._stamp(snapshot, cam)

    def self_mask(
        self, snapshot: Snapshot, cam: str, camera: CameraView, links: LinkHulls
    ) -> NDArray[np.bool_]:
        return links.tf_mask(
            camera,
            self._tf,
            self._stamp(snapshot, cam),
            world_frame=self._world,
            tolerance=self._tolerance,
        )

    def frame_poses(self, snapshot: Snapshot, frames: Sequence[str]) -> dict[str, FloatArray]:
        ts = self._stamp(snapshot, None)
        deadline = time.monotonic() + self._wait_s
        while True:
            poses = link_poses(self._tf, frames, self._world, ts, self._tolerance)
            missing = [frame for frame in frames if frame not in poses]
            if not missing:
                return poses
            if time.monotonic() > deadline:
                raise api.RobotError(
                    f"no pose of {', '.join(missing)} at step {snapshot.step} in tf"
                )
            time.sleep(_TF_POLL_S)

    def view(self, snapshot: Snapshot, cam: str) -> CameraView:
        info = self._infos().get(cam)
        if info is None:
            raise api.RobotError(f"no calibration (CameraInfo) from {cam} yet")
        ts = self._stamp(snapshot, cam)
        deadline = time.monotonic() + self._wait_s
        while (transform := self._tf.get(info.frame_id, self._world, ts, self._tolerance)) is None:
            if time.monotonic() > deadline:
                raise api.RobotError(
                    f"no pose of {cam} ({info.frame_id}) at step {snapshot.step} in tf"
                )
            time.sleep(_TF_POLL_S)
        return CameraView.from_transform(info, transform, cam)


class SceneMemorySpec(Spec, Protocol):
    """The planner's object memory (ManipulationLocalize): what the robot API measures is
    remembered there, as objects and (on an RGB rig) as planner boxes. The grasp target
    leaves the planner (``clear_object_at``), and a held one is carried by
    ManipulationModule (``object_box``, then ``hold_object``) and forgotten here."""

    def remember_objects(
        self, things: list[Sighted], replace_labels: list[str] | None = None
    ) -> list[str]: ...

    def clear_object_at(self, xyz: list[float], margin_m: float = 0.03) -> str: ...

    def object_box(self, target: str) -> ObjectBox: ...

    def forget(self, object_id: str) -> None: ...


#: How many of the newest snapshots ``EpisodeContext.latest`` looks back over for one with
#: every camera's picture.
LATEST_LOOKBACK = 5


@dataclass
class EpisodeContext:
    """What one episode's robot API works on: the arms, the snapshots and the task.

    Attributes:
        arms: The arms' motions.
        task: The task.
        snapshots: The module's snapshots so far, oldest first.
        log_dir: The episode's log folder.
        events: Appends a record to the episode's ``events.jsonl``.
        cameras: Poses the snapshots' cameras and arm frames.
        table_z: The table top's height.
        scene: The planner's object memory, when the stack has one.
        keep_measurements: Save each measurement's inputs under ``log_dir/measure``.
        complete: Whether a snapshot has every camera's picture; None: every snapshot does.
    """

    arms: RobotArms
    task: RobotTask
    snapshots: Callable[[], list[Snapshot]]
    log_dir: Path
    events: Callable[[str, dict[str, Any]], None]
    cameras: SnapshotCameras
    table_z: float
    scene: SceneMemorySpec | None = None
    keep_measurements: bool = False
    complete: Callable[[Snapshot], bool] | None = None

    def latest(self) -> Snapshot:
        """The newest snapshot with every camera's picture, among the last
        ``LATEST_LOOKBACK``; the newest when none of them has (a robot on the wall clock
        starts a step before its cameras' pictures of that step arrive, and a picture taken
        at a step's edge can land in the step before)."""
        snapshots = self.snapshots()
        newest = snapshots[-1]
        if self.complete is None:
            return newest
        for snapshot in reversed(snapshots[-LATEST_LOOKBACK:]):
            if self.complete(snapshot):
                return snapshot
        return newest


@dataclass
class Found:
    """An outline ``find`` found: what the agent sees, and the outline the lift measures."""

    mask: api.Mask
    outline: Outline


class EpisodeEndedError(Exception):
    """The episode is over: motions are refused."""


@dataclass
class Episode:
    """One episode of the robot API: what it works on (``ctx``), and what the agent's calls
    built up in it."""

    ctx: EpisodeContext
    detector: Sam3Detector | None
    #: The arms' links, whose pixels in a camera are blind to ``measure``.
    self_mask: LinkHulls
    #: The outlines ``find`` found, by mask id.
    masks: dict[int, Found] = field(default_factory=dict)
    #: The snapshots the agent's calls used, kept with their pictures, by index.
    pinned: dict[int, Snapshot] = field(default_factory=dict)
    #: Pictures for the agent's next turn: (label, RGB array).
    attachments: list[tuple[str, NDArray[np.uint8]]] = field(default_factory=list)
    #: Each (snapshot, camera)'s posed camera and its robot pixels.
    views: dict[tuple[int, str], CameraView] = field(default_factory=dict)
    blind: dict[tuple[int, str], NDArray[np.bool_]] = field(default_factory=dict)
    #: The scene object each arm last moved to (its grasp target), and the one it holds.
    approached: dict[str, str] = field(default_factory=dict)
    held: dict[str, str] = field(default_factory=dict)

    @property
    def arms(self) -> RobotArms:
        return self.ctx.arms

    @property
    def scene(self) -> SceneMemorySpec | None:
        return self.ctx.scene

    def pin(self, snapshot: int | None = None) -> Snapshot:
        """The snapshot the agent named, or the latest, which this pins (keeps its pictures)."""
        if snapshot is None:
            latest = self.ctx.latest()
            latest.pinned = True
            self.pinned[latest.index] = latest
            return latest
        if snapshot not in self.pinned:
            raise api.RobotError(f"no snapshot {snapshot}; known: {sorted(self.pinned)}")
        return self.pinned[snapshot]

    def camera(self, snapshot: Snapshot, cam: str) -> CameraView:
        """``cam`` posed by tf when it took ``snapshot``'s picture."""
        key = (snapshot.index, cam)
        if key not in self.views:
            self.views[key] = self.ctx.cameras.view(snapshot, cam)
        return self.views[key]

    def robot_pixels(self, snapshot: Snapshot, cam: str) -> NDArray[np.bool_]:
        """The pixels of ``cam``'s picture of ``snapshot`` that the arms cover."""
        key = (snapshot.index, cam)
        if key not in self.blind:
            camera = self.camera(snapshot, cam)
            self.blind[key] = self.ctx.cameras.self_mask(snapshot, cam, camera, self.self_mask)
        return self.blind[key]

    def frames(self, snapshot: Snapshot, frames: Sequence[str]) -> dict[str, FloatArray]:
        """World poses (4x4) of the arms' ``frames`` at ``snapshot``, from tf."""
        return self.ctx.cameras.frame_poses(snapshot, frames)

    def tips(self, snapshot: Snapshot) -> dict[str, FloatArray]:
        """Every arm's grasp-point pose (4x4, its tip frame) at ``snapshot``, by arm, from tf."""
        arms = self.arms.arms
        poses = self.frames(snapshot, [arm.tip_frame for arm in arms.values()])
        return {name: poses[arm.tip_frame] for name, arm in arms.items()}

    def scene_call(self, method: str, *args: Any) -> Any:
        """One call to the scene memory; a failure is logged, never the agent's error."""
        if self.scene is None:
            return None
        return self._quiet_call(self.scene, method, *args)

    def held_call(self, method: str, *args: Any) -> Any:
        """One held-object call to the arms' planner (``RobotArms.hold_object`` and the
        like); a failure is logged, never the agent's error."""
        return self._quiet_call(self.arms, method, *args)

    def _quiet_call(self, target: Any, method: str, *args: Any) -> Any:
        try:
            result = getattr(target, method)(*args)
        except Exception as error:
            logger.warning(
                "A scene memory or held-object call failed", call=method, error=repr(error)
            )
            self.ctx.events("scene_error", {"call": method, "error": repr(error)})
            return None
        self.ctx.events("scene", {"call": method, "result": repr(result)[:500]})
        return result


def camera_names(
    cams: str | Sequence[str], cameras: Sequence[str], aliases: Mapping[str, str]
) -> list[str]:
    """The stream names of the cameras the agent named: ``"all"``, names or ``aliases``."""
    if cams == "all":
        return list(cameras)
    names = [cams] if isinstance(cams, str) else list(cams)
    known = {**{name: name for name in cameras}, **aliases}
    try:
        return [known[name] for name in names]
    except KeyError as error:
        raise api.RobotError(
            f"unknown camera {error.args[0]!r}; use one of {', '.join(sorted(known))}"
        ) from None
