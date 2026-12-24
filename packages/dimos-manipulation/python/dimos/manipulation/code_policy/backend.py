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

"""Run a program's robot calls on a running DimOS stack: the ``Arm`` SDK for
motion and the gripper, the camera's object localizer for the scene, the
map's box filter for clearing objects, and the camera stream for keyframes.
``backend`` is the factory a runner names as ``LIVE_BACKEND``."""

from __future__ import annotations

import atexit
from collections.abc import Callable, Sequence
import json
import math
from pathlib import Path
import threading
import time
from typing import cast
from uuid import uuid4

from dimos.core.stream import RemoteOut
from dimos.manipulation.code_policy.api import (
    GRIPPER_CLOSED,
    GRIPPER_OPEN,
    GRIPPER_TIMEOUT_S,
    CallStatus,
    Observer,
    Pose,
    RobotBackend,
    RobotCallError,
    RunStoppedError,
    SceneObject,
)
from dimos.manipulation.code_policy.protocols.scene_spec import SCAN_WINDOW_S, ObjectSceneSpec
from dimos.manipulation.manipulation_spec import (
    CommandResult,
    ExecutionResult,
    ExecutionStatus,
    MoveResult,
    PlanResult,
)
from dimos.manipulation.sdk import Arm, MotionError, PlannedMotion
from dimos.mapping.pointclouds.box_filter_spec import PointCloudBoxFilterSpec
from dimos.msgs.geometry_msgs.Pose import Pose as PoseMsg
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.porcelain.dimos import Dimos
from dimos.porcelain.module_handle import ModuleHandle

# How long scene.clear and scene.restore wait for an obstacle map with their change, seconds.
MAP_TIMEOUT_S = 2.0
# How long the first camera frame may take to arrive, seconds.
FRAME_TIMEOUT_S = 10.0
# How long cancel waits for a motion command's reply before it stops the robot anyway, seconds.
DISPATCH_TIMEOUT_S = 1.0


PENDING_BOX_SUFFIX = ".pending-boxes.json"


def program_box(object_id: str, run_id: str | None = None) -> str:
    """Name a run's exclusion, or an older session's unscoped exclusion."""
    return f"program/{run_id}/{object_id}" if run_id else f"program/{object_id}"


def clear_program_boxes(box_filter: PointCloudBoxFilterSpec, boxes: set[str]) -> Exception | None:
    """Attempt every removal. Keep unresolved names and return the first error."""
    first_error: Exception | None = None
    for name in sorted(boxes):
        try:
            box_filter.clear_box(name)
        except Exception as exc:
            if first_error is None:
                first_error = exc
        else:
            boxes.remove(name)
    return first_error


class MapStamps:
    """The capture time of the newest obstacle map: feed ``on_map`` from the
    map stream, and ``wait_newer`` blocks until a map captured after a time
    arrives."""

    def __init__(self) -> None:
        self._newest = -math.inf
        self._changed = threading.Condition()

    def on_map(self, msg: PointCloud2) -> None:
        if msg.ts is None:
            return
        with self._changed:
            self._newest = max(self._newest, msg.ts)
            self._changed.notify_all()

    def wait_newer(self, than: float, timeout_s: float) -> bool:
        """True once a map captured after ``than`` (Unix time, seconds) has arrived; False after ``timeout_s``."""
        with self._changed:
            return self._changed.wait_for(lambda: self._newest > than, timeout_s)


class StreamObserver:
    """Keeps the newest frame of an image stream and writes it as a PNG on ``capture``."""

    def __init__(self, stream: RemoteOut[Image]) -> None:
        self._frame: Image | None = None
        self._arrived = threading.Event()
        self._unsubscribe = stream.subscribe(self._on_frame)

    def _on_frame(self, image: Image) -> None:
        self._frame = image
        self._arrived.set()

    def capture(self, path: Path) -> None:
        if not self._arrived.wait(FRAME_TIMEOUT_S):
            raise RuntimeError(f"no camera frame arrived within {FRAME_TIMEOUT_S} s")
        frame = self._frame
        assert frame is not None
        if not frame.save(str(path)):
            raise RuntimeError(f"could not write {path}")

    def close(self) -> None:
        self._unsubscribe()


class DimosBackend:
    """``RobotBackend`` over a running DimOS stack: the ``Arm`` SDK for motion
    and the gripper, the camera's object localizer for the scene, the map's
    box filter for clearing objects, and an ``Observer`` for camera frames.
    ``maps`` must be fed from the box filter's output: ``clear_object`` and
    ``restore`` return once a map captured after the change has arrived.
    Poses are the grasp point's, which the arm must report; raises
    ``RuntimeError`` if it does not."""

    def __init__(
        self,
        arm: Arm,
        scene: ObjectSceneSpec,
        box_filter: PointCloudBoxFilterSpec,
        observer: Observer,
        maps: MapStamps,
        run_dir: Path | None = None,
    ) -> None:
        if arm.info.grasp_point is None:
            raise RuntimeError(
                f"Arm {arm.info.id!r} does not report its grasp point; set grasp_frame "
                "in the robot's GripperConfig"
            )
        # Where the grasp point sits in the arm's tip frame, metres.
        self._grasp_point = Vector3(*arm.info.grasp_point)
        self._arm = arm
        self._scene = scene
        self._box_filter = box_filter
        self._observer = observer
        self._maps = maps
        # The objects scene.objects returned, by id, so clear_object can box them.
        self._seen: dict[str, SceneObject] = {}
        # The boxes this program set, so restore() clears them all.
        self._boxes: set[str] = set()
        # Cleared boxes still need a newer obstacle map if an earlier wait timed out.
        self._wait_restore_map = False
        self._run_id = uuid4().hex
        self._pending = (
            run_dir / f"{self._run_id}{PENDING_BOX_SUFFIX}" if run_dir is not None else None
        )
        # Serialize dispatch with stopping. Planning and completion waits run unlocked.
        self._stop_lock = threading.Lock()
        self._stopped = threading.Event()
        # A motion can still be running after an RPC times out or loses its response.
        self._motion_pending = False
        self._gripper_pending = False
        # Whether a call is waiting for the pending jaw to settle.
        self._gripper_watched = False

    def joints(self) -> list[float]:
        return [float(value) for value in self._arm.joints()]

    def pose(self) -> Pose:
        tip = self._arm.pose()
        # grasp = tip position + tip rotation applied to the grasp point's offset in the tip frame.
        grasp = tip.position + tip.orientation.normalize().rotate_vector(self._grasp_point)
        return Pose(grasp.to_tuple(), tip.orientation.to_tuple())

    def move_joints(self, positions: Sequence[float]) -> None:
        self._motion(lambda: self._arm.plan_joints(positions))

    def move_pose(
        self,
        position: tuple[float, float, float],
        orientation: tuple[float, float, float, float] | None,
    ) -> None:
        def prepare() -> PlannedMotion:
            rotation = (
                self._arm.pose().orientation if orientation is None else Quaternion(*orientation)
            )
            # Offset the tip so the grasp point lands on the target.
            tip = Vector3(*position) - rotation.normalize().rotate_vector(self._grasp_point)
            return self._arm.plan_pose(tip.to_tuple(), orientation=rotation.to_tuple())

        self._motion(prepare)

    def move_linear(self, dx: float, dy: float, dz: float) -> None:
        # A translation moves the tip and the grasp point by the same amount.
        self._motion(lambda: self._arm.plan_linear(dx, dy, dz))

    def home(self) -> None:
        self._motion(lambda: self._arm.plan_preset("home"))

    def open_gripper(self) -> None:
        self.set_gripper(GRIPPER_OPEN)

    def close_gripper(self) -> None:
        self.set_gripper(GRIPPER_CLOSED)

    def set_gripper(self, travel: float) -> None:
        try:
            with self._stop_lock:
                self._check_running()
                try:
                    wait = self._arm.start_gripper(
                        travel, timeout=GRIPPER_TIMEOUT_S, stop=self._stopped
                    )
                except TimeoutError:
                    # The controller may have latched the target before the reply was lost.
                    self._gripper_pending = True
                    raise
                self._gripper_pending = self._gripper_watched = True
            try:
                wait()
            finally:
                # A stop ends the wait while the jaw still moves.
                self._gripper_watched = self._stopped.is_set()
        except MotionError as error:
            raise RobotCallError(_status_of(error.result), str(error)) from error
        with self._stop_lock:
            # A jaw held short of its target settles like one that arrived.
            if self._stopped.is_set():
                raise RunStoppedError("the run was stopped during this call")
            self._gripper_pending = False

    def objects(self, words: Sequence[str]) -> list[SceneObject]:
        found = [
            SceneObject(
                id=str(entry["id"]),
                name=str(entry["label"]),
                position=(
                    float(entry["position"][0]),
                    float(entry["position"][1]),
                    float(entry["position"][2]),
                ),
                size=(float(entry["size"][0]), float(entry["size"][1]), float(entry["size"][2])),
            )
            for entry in self._scene.scan(list(words), SCAN_WINDOW_S)
        ]
        self._seen.update({obj.id: obj for obj in found})
        return found

    def clear_object(self, object_id: str, margin: float) -> None:
        obj = self._seen.get(object_id)
        if obj is None:
            raise ValueError(f"no object with id {object_id!r} in any scene.objects answer")
        name = program_box(object_id, self._run_id)
        # A lost RPC reply can still mean the filter applied the change.
        if self._pending is not None and name not in self._boxes:
            # Commit the intent before the RPC. A retry attempt uses a fresh directory.
            temp = self._pending.with_suffix(".tmp")
            try:
                temp.write_text(json.dumps(sorted(self._boxes | {name})))
                temp.replace(self._pending)
            except BaseException:
                temp.unlink(missing_ok=True)
                raise
        self._boxes.add(name)
        self._box_filter.set_box(
            name,
            PoseMsg(position=Vector3(*obj.position), orientation=Quaternion()),
            Vector3(*(extent + 2.0 * margin for extent in obj.size)),
            "world",
        )
        self._wait_for_map(f"a map without {object_id!r}")

    def restore(self) -> None:
        if not self._boxes and not self._wait_restore_map:
            return
        count = len(self._boxes)
        first_error = clear_program_boxes(self._box_filter, self._boxes)
        if len(self._boxes) < count:
            self._wait_restore_map = True
        if self._wait_restore_map:
            try:
                self._wait_for_map("a map with the cleared objects back")
            except RobotCallError as exc:
                if first_error is None:
                    first_error = exc
            else:
                self._wait_restore_map = False
        if first_error is not None:
            raise first_error
        if self._pending is not None:
            self._pending.unlink(missing_ok=True)

    def cancel(self) -> None:
        self._stopped.set()
        # A command whose reply is lost keeps the lock until its RPC times out.
        locked = self._stop_lock.acquire(timeout=DISPATCH_TIMEOUT_S)
        try:
            # The gripper has its own target. Hold it once, leaving a settled grasp alone.
            # A jaw that no call is watching may have closed on an object since.
            if self._gripper_pending:
                if self._gripper_watched or not self._arm.gripper_at_rest():
                    self._arm.hold_gripper()
                self._gripper_pending = False
        finally:
            if locked:
                self._stop_lock.release()
            # Once stopped, no motion can start or clear an unconfirmed command.
            if self._motion_pending:
                self._arm.cancel()

    def _wait_for_map(self, what: str) -> None:
        # Taken after the box filter changed, so any later capture reaches the planner with the change.
        changed = time.time()
        if not self._maps.wait_newer(changed, MAP_TIMEOUT_S):
            raise RobotCallError("TIMEOUT", f"waited {MAP_TIMEOUT_S} s for {what}")

    def capture(self, path: Path) -> None:
        self._observer.capture(path)

    def _check_running(self) -> None:
        if self._stopped.is_set():
            raise RunStoppedError("the run was stopped before this call moved the robot")

    def _motion(self, prepare: Callable[[], PlannedMotion]) -> None:
        with self._stop_lock:
            self._check_running()
            # The broker issues one call at a time. If an earlier call lost its
            # reply, cleanup must still cancel it even when this call succeeds.
            previous_motion_pending = self._motion_pending
            self._motion_pending = True
        try:
            plan = prepare()
            with self._stop_lock:
                if self._stopped.is_set():
                    # A preset read can outlast cancel(), leaving a new plan on the server.
                    cleared = self._arm.rpc.clear_planned_path()
                    if not cleared.succeeded:
                        raise MotionError("clear_planned_path", cleared)
                    raise RunStoppedError("the run was stopped before execution")
                result = self._arm.rpc.execute(blocking=False, plan_id=plan.plan_id)
            if result.status is ExecutionStatus.ACCEPTED:
                result = self._arm.rpc.wait_for_execution()
            plan.require_completed(result)
        except MotionError as error:
            raise RobotCallError(_status_of(error.result), str(error)) from error
        with self._stop_lock:
            if self._stopped.is_set():
                raise RunStoppedError("the run was stopped during this call")
            self._motion_pending = previous_motion_pending


def _status_of(result: PlanResult | ExecutionResult | MoveResult | CommandResult) -> CallStatus:
    if isinstance(result, MoveResult):
        if not result.plan.succeeded:
            return "PLANNING_FAILED"
        if result.execution is None:
            return "EXECUTION_FAILED"
        result = result.execution
    if isinstance(result, PlanResult):
        return "PLANNING_FAILED"
    if isinstance(result, ExecutionResult) and result.status is ExecutionStatus.TIMED_OUT:
        return "TIMEOUT"
    return "EXECUTION_FAILED"


def backend(run_dir: Path) -> RobotBackend:
    """Attach to the stack on this machine's bus and return its ``DimosBackend``:
    the one arm, the scene module, the map's box filter and the camera's
    ``color_image`` stream for keyframes. The scene module must report
    world-frame positions. The connection closes when the process exits."""
    app = Dimos.connect()
    atexit.register(app.stop)
    cameras = [
        info
        for info in app.list_streams()
        if info.name == "color_image" and info.direction == "out"
    ]
    if len(cameras) != 1 or cameras[0].module_name is None:
        raise RuntimeError(
            f"expected one color_image stream, found {[c.module_name for c in cameras]}"
        )
    observer = StreamObserver(app.get_module(cameras[0].module_name).get_stream("color_image"))
    atexit.register(observer.close)
    arm = Arm.from_app(app)
    scene = app.find_module_by_spec(ObjectSceneSpec)
    box_filter = app.find_module_by_spec(PointCloudBoxFilterSpec)
    maps = MapStamps()
    map_stream = cast("ModuleHandle", box_filter).get_stream("filtered_cloud")
    atexit.register(map_stream.subscribe(maps.on_map))
    return DimosBackend(arm, scene, box_filter, observer, maps, run_dir)
