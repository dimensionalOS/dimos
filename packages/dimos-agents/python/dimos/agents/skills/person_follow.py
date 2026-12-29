# Copyright 2025-2026 Dimensional Inc.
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

import base64
from threading import Event, Lock, RLock, Thread
import time
from typing import TYPE_CHECKING, Any, Literal

import numpy as np
from reactivex.disposable import Disposable
import simplejpeg

from dimos.agents.annotation import skill
from dimos.agents.capabilities import CAP_MOVEMENT
from dimos.agents.skills.visual_servoing.detection_navigation import DetectionNavigation
from dimos.agents.skills.visual_servoing.query import get_object_bbox_from_image
from dimos.agents.skills.visual_servoing.visual_servoing_2d import VisualServoing2D
from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.core.transport import ZenohTransport
from dimos.models.vl.base import VlModel
from dimos.models.vl.create import create
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.perception.detection.type.detection2d.bbox import Bbox
from dimos.protocol.pubsub.impl.zenohpubsub import raise_on_publish_error
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.models.segmentation.edge_tam import EdgeTAMProcessor

logger = setup_logger()


class Config(ModuleConfig):
    use_3d_navigation: bool = False


class PersonFollowSkillContainer(Module):
    """Skill container for following a person.

    This skill uses:
    - A VL model (QwenVlModel) to initially detect a person from a text description.
    - EdgeTAM for continuous tracking across frames.
    - Visual servoing OR 3D navigation to control robot movement towards the person.
    - The calibration that the camera publishes on camera_info.
    - Does not do obstacle avoidance; assumes a clear path.
    """

    config: Config

    color_image: In[Image]
    camera_info: In[CameraInfo]
    global_map: In[PointCloud2]
    cmd_vel: Out[Twist]
    tf: In[TFMessage]

    _frequency: float = 20.0  # Hz - control loop frequency
    _max_lost_frames: int = 15  # number of frames to wait before declaring person lost
    _max_image_age: float = 1.0  # seconds a tracked image may drive the robot

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._latest_image: Image | None = None
        self._image_received: float | None = None  # receipt time of the latest image
        self._latest_camera_info: CameraInfo | None = None
        self._latest_pointcloud: PointCloud2 | None = None
        self._vl_model: VlModel = create("qwen")
        self._tracker: EdgeTAMProcessor | None = None
        self._thread: Thread | None = None
        self._should_stop = Event()
        self._stop_status: Literal["idle", "watchdog", "failed", "retrying"] = "idle"
        self._request_id = 0
        self._tool_request = 0
        self._follow_tool_lock = Lock()
        self._stop_reason = ""
        self._motion_deadline = 0.0
        self._lock = RLock()

    @rpc
    def start(self) -> None:
        super().start()
        # The buffer collects from its first use on. The first follow needs past transforms.
        self._transforms = self.tfbuffer
        self.register_disposable(Disposable(self.color_image.subscribe(self._on_color_image)))
        self.register_disposable(Disposable(self.camera_info.subscribe(self._on_camera_info)))
        if self.config.use_3d_navigation:
            self.register_disposable(Disposable(self.global_map.subscribe(self._on_pointcloud)))

    @rpc
    def stop(self) -> None:
        self._stop_and_join()

        with self._lock:
            if self._tracker is not None:
                self._tracker.stop()
                self._tracker = None

        self._vl_model.stop()
        super().stop()

    @skill(uses=[CAP_MOVEMENT], lifecycle="background")
    def follow_person(
        self,
        query: str,
        initial_bbox: list[float] | None = None,
        initial_image: str | None = None,
    ) -> str:
        """Follow a person matching the given description using visual servoing.

        The robot will continuously track and follow the person, while keeping
        them centered in the camera view.

        Args:
            query: Description of the person to follow (e.g., "man with blue shirt")
            initial_bbox: Optional pre-computed bounding box [x1, y1, x2, y2].
                If provided, skips the initial VL model detection step. This is
                used by the continuation system to pass detection data directly
                from look_out_for, avoiding a redundant detection.
            initial_image: Optional base64-encoded JPEG of the frame on which
                initial_bbox was detected.

        Returns:
            Status message indicating the result of the following action.

        Example:
            follow_person("man with blue shirt")
            follow_person("person in the doorway")
        """

        request = self._stop_and_join()

        # A new invocation takes over the same movement stream. An older request
        # returning from a join or detection must neither reclaim nor close it.
        with self._follow_tool_lock:
            if request < self._tool_request:
                return "Following was cancelled."
            self.start_tool("follow_person")
            self._tool_request = request
            # A pending stop keeps the rebound movement token until it succeeds.
            with self._lock:
                if self._stop_status == "failed":
                    return "The previous stop failed. Retry stop_following before following again."
                if self._stop_status != "idle":
                    return "The previous tracker is still stopping."
        background_launched = False
        try:
            with self._lock:
                # Joining an old tracker and opening the tool can both take time.
                if request != self._request_id:
                    return "Following was cancelled."
                if self._thread is not None:
                    return "The previous tracker is still stopping."
                self._should_stop.clear()
                latest_image = self._latest_image
                camera_info = self._latest_camera_info

            if latest_image is None:
                return "No image available to detect person."
            if camera_info is None:
                return "No camera calibration available to follow a person."

            detection_image: Image | None = None
            if initial_bbox is not None:
                bbox: Bbox = (
                    initial_bbox[0],
                    initial_bbox[1],
                    initial_bbox[2],
                    initial_bbox[3],
                )
                if initial_image is not None:
                    detection_image = _decode_base64_image(initial_image)
            else:
                detected = get_object_bbox_from_image(
                    self._vl_model,
                    latest_image,
                    query,
                )
                if detected is None:
                    return f"Could not find '{query}' in the current view."
                bbox = detected

            result = self._follow_person(request, query, bbox, camera_info, detection_image)
            background_launched = self._thread is not None
            return result
        finally:
            if not background_launched:
                with self._follow_tool_lock:
                    if self._tool_request == request:
                        self.stop_tool("follow_person")

    @skill
    def stop_following(self) -> str:
        """Stop following the current person.

        Returns:
            Confirmation message.
        """
        request = self._stop_and_join()
        with self._lock:
            if request != self._request_id:
                return "A newer request superseded this stop."
            if self._stop_status in ("watchdog", "retrying"):
                return "Stop requested. Zero velocity publication is still pending."
            retry = self._stop_status == "failed"
            if retry:
                self._stop_status = "retrying"
        if retry:
            self._publish_stop()
            self._finish_stop()
        if isinstance(self.cmd_vel.transport, ZenohTransport):
            return "Following is off. Zenoh does not confirm delivery of the stop command."
        return "Stopped following."

    def _on_color_image(self, image: Image) -> None:
        received = self._tracking_time()
        with self._lock:
            if self._image_received is None or received >= self._image_received:
                self._latest_image = image
                self._image_received = received

    def _on_camera_info(self, camera_info: CameraInfo) -> None:
        with self._lock:
            self._latest_camera_info = camera_info

    def _on_pointcloud(self, pointcloud: PointCloud2) -> None:
        with self._lock:
            self._latest_pointcloud = pointcloud

    def _follow_person(
        self,
        request: int,
        query: str,
        initial_bbox: Bbox,
        camera_info: CameraInfo,
        detection_image: Image | None = None,
    ) -> str:
        x1, y1, x2, y2 = initial_bbox
        box = np.array([x1, y1, x2, y2], dtype=np.float32)

        with self._lock:
            if request != self._request_id:
                return "Following was cancelled."
            if self._tracker is None:
                # Here to prevent unwanted imports in the file.
                from dimos.models.segmentation.edge_tam import EdgeTAMProcessor

                self._tracker = EdgeTAMProcessor()
            tracker = self._tracker
            latest_image = self._latest_image
            if latest_image is None:
                return "No image available to start tracking."

        # Use the detection frame for tracker init when available, so the bbox
        # matches the image it was computed on.
        init_image = detection_image if detection_image is not None else latest_image
        initial_detections = tracker.init_track(
            image=init_image,
            box=box,
            obj_id=1,
        )

        # The tool-stream was opened in the parent `follow_person` skill;
        # leaving `self._thread` set is the signal the parent uses to keep it
        # open for the background loop instead of closing on early return.
        with self._lock:
            if request != self._request_id:
                return "Following was cancelled."
            if len(initial_detections) == 0:
                self.cmd_vel.publish(Twist.zero())
                return f"EdgeTAM failed to segment '{query}'."

            logger.info(f"EdgeTAM initialized with {len(initial_detections)} detections")
            self._thread = Thread(
                target=self._follow_loop, args=(tracker, query, camera_info), daemon=True
            )
            self._thread.start()
            self._stop_status = "watchdog"

        message = (
            "Found the person. Starting to follow. You can stop following by calling "
            "the 'stop_following' tool. You will receive streaming updates."
        )
        return message

    def _follow_loop(
        self, tracker: "EdgeTAMProcessor", query: str, camera_info: CameraInfo
    ) -> None:
        with self._lock:
            assert self._image_received is not None
            self._motion_deadline = self._image_received + self._max_image_age
        watchdog = Thread(target=self._watch_tracking, args=(query,), daemon=True)
        watchdog.start()
        try:
            self._track(tracker, camera_info)
        finally:
            self._stop_following("tracking failed")
            watchdog.join()

    def _tracking_time(self) -> float:
        return self.clock.now() if self.clock.simulated else time.monotonic()

    def _watch_tracking(self, query: str) -> None:
        # A tracker or a transform lookup can block indefinitely. Only a command based on
        # a newer frame can extend the deadline, even when the camera is still sending.
        while not self._should_stop.is_set():
            with self._lock:
                remaining = self._motion_deadline - self._tracking_time()
                if remaining <= 0:
                    self._stop_for_stale_image()
                    break
            if self.clock.sleep(remaining, self._should_stop):
                break

        with self._lock:
            reason = self._stop_reason
        self._send_stop_reason(query, reason)

    def _track(self, tracker: "EdgeTAMProcessor", camera_info: CameraInfo) -> None:
        visual_servo = VisualServoing2D(camera_info, bool(self.config.g.simulation))
        detection_navigation = DetectionNavigation(self._transforms, camera_info)
        lost_count = 0
        period = 1.0 / self._frequency
        next_time = self._tracking_time()

        while not self._should_stop.is_set():
            next_time += period

            with self._lock:
                latest_image = self._latest_image
                image_received = self._image_received
                assert latest_image is not None and image_received is not None

            detections = tracker.process_image(latest_image)

            if self._should_stop.is_set():
                return

            if len(detections) == 0:
                twist = Twist.zero()
                lost_count += 1
                if lost_count > self._max_lost_frames:
                    self._stop_following("lost track of the person")
                    return
            else:
                lost_count = 0
                best_detection = max(detections.detections, key=lambda d: d.bbox_2d_volume())

                if self.config.use_3d_navigation:
                    with self._lock:
                        pointcloud = self._latest_pointcloud
                    if pointcloud is None:
                        self._stop_following("no pointcloud available for 3D navigation")
                        return
                    navigation_twist = detection_navigation.compute_twist_for_detection_3d(
                        pointcloud,
                        best_detection,
                        latest_image,
                    )
                    if navigation_twist is None:
                        self._stop_following("3D navigation failed")
                        return
                    twist = navigation_twist
                else:
                    twist = visual_servo.compute_twist(
                        best_detection.bbox,
                        latest_image.width,
                    )
            with self._lock:
                if self._should_stop.is_set():
                    return
                deadline = image_received + self._max_image_age
                if self._tracking_time() >= deadline:
                    self._stop_for_stale_image()
                    return
                self._motion_deadline = deadline

            self.cmd_vel.publish(twist, cancelled=self._should_stop.is_set)

            if self.clock.sleep(max(0.0, next_time - self._tracking_time()), self._should_stop):
                return
            next_time = max(next_time, self._tracking_time())

    def _stop_for_stale_image(self) -> None:
        assert self._image_received is not None
        if self._tracking_time() - self._image_received >= self._max_image_age:
            self._stop_following("the camera stopped sending images")
        else:
            self._stop_following("the tracker fell behind the camera")

    def _stop_following(self, reason: str) -> None:
        with self._lock:
            if not self._should_stop.is_set():
                self._stop_reason = reason
                self._should_stop.set()
                self.clock.wake()

    def _stop_and_join(self) -> int:
        with self._lock:
            self._request_id += 1
            request = self._request_id
            self._stop_following("it was requested to stop following")
            thread = self._thread
        if thread is not None:
            thread.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
            with self._lock:
                if self._thread is thread and not thread.is_alive():
                    self._thread = None
        return request

    def _publish_stop(self) -> None:
        # Keep the tracker lock available to shutdown and camera callbacks.
        try:
            with raise_on_publish_error():
                if isinstance(self.cmd_vel.transport, ZenohTransport):
                    # The first put can fail or be silently dropped on congestion.
                    # Always make the second attempt on the next control tick.
                    try:
                        self.cmd_vel.publish(Twist.zero(), cancelled=lambda: False)
                    except Exception:
                        logger.warning("Retrying failed person follow stop", exc_info=True)
                    time.sleep(1.0 / self._frequency)
                self.cmd_vel.publish(Twist.zero(), cancelled=lambda: False)
        except Exception:
            with self._lock:
                self._stop_status = "failed"
            raise

    def _finish_stop(self) -> None:
        with self._follow_tool_lock:
            self.stop_tool("follow_person")
            with self._lock:
                self._stop_status = "idle"

    def _send_stop_reason(self, query: str, reason: str) -> None:
        try:
            self._publish_stop()
        except Exception:
            logger.exception("Could not publish zero velocity while stopping person follow")
            # Do not let another movement skill take over before a later retry.
            self.tool_update(
                "follow_person",
                f"Person follow stopped for '{query}'. Could not publish zero velocity. Retry stop_following.",
            )
            return
        try:
            self.tool_update(
                "follow_person",
                f"Person follow stopped for '{query}'. Reason: {reason}.",
            )
        finally:
            self._finish_stop()
        logger.info("Person follow stopped", query=query, reason=reason)


def _decode_base64_image(b64: str) -> Image:
    bgr_array = simplejpeg.decode_jpeg(base64.b64decode(b64), colorspace="BGR")
    return Image(data=bgr_array, format=ImageFormat.BGR)
