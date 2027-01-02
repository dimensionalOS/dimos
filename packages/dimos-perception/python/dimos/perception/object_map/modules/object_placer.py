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

from collections.abc import Callable
import math
import sys
from threading import Lock

from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.packages import name_missing_package
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseArray import PoseArray
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.vision_msgs.BoundingBox3D import BoundingBox3D
from dimos.msgs.raw.vision_msgs.Detection3D import Detection3D
from dimos.msgs.raw.vision_msgs.ObjectHypothesis import ObjectHypothesis
from dimos.msgs.raw.vision_msgs.ObjectHypothesisWithPose import ObjectHypothesisWithPose
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.Header import Header
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.msgs.vision_msgs.Detection3DArray import Detection3DArray
from dimos.perception.detection.detectors.base import Detector
from dimos.perception.object_map.map_correction import MapCorrection
from dimos.perception.object_map.object_map import MapObject, ObjectMap, Sighting
from dimos.perception.object_map.placement import place_box
from dimos.perception.object_map.point_groups import PointGroups
from dimos.perception.object_map.recent_lidar import RecentLidar
from dimos.perception.object_map.yaw import best_yaw

MOVING_LABELS = {"person"}
POSE_TOLERANCE = 0.2  # seconds
CAMERA_DELAY = 0.14  # seconds
SIMULATOR_DELAY = 0.04  # seconds
RETRY_EVERY = 0.5  # seconds
RETRY_FOR = 4.0  # seconds
SETTLE_FOR = 2.0  # seconds
LOOP_SCANS = 3  # old scans in a row


def default_detector() -> Detector:
    # Imports torch, which is slow.
    with name_missing_package("the default detector of ObjectPlacer"):
        from dimos.perception.detection.detectors.dfine import DFineDetector

    # The Mac GPU crashes in worker processes.
    if sys.platform == "darwin":
        return DFineDetector(autostart=True, device="cpu")
    return DFineDetector(autostart=True)


class ObjectPlacerConfig(ModuleConfig):
    detector: Callable[[], Detector] = default_detector


class ObjectPlacer(Module):
    """Finds objects and keeps a 3D map of them."""

    config: ObjectPlacerConfig

    color_image: In[Image]
    camera_info: In[CameraInfo]
    lidar: In[PointCloud2]
    pgo_keyframes: In[PoseArray]
    tf: In[TFMessage]
    placed_objects: Out[Detection3DArray]

    _detector: Detector
    _camera_info: CameraInfo | None = None

    @rpc
    def start(self) -> None:
        self._map = ObjectMap()
        self._start_over()
        self._lock = Lock()
        self._detector = self.config.detector()
        super().start()
        # Every message matters, so none are skipped.
        self.register_disposable(Disposable(self.lidar.subscribe(self._on_lidar)))
        self.register_disposable(Disposable(self.pgo_keyframes.subscribe(self._on_keyframes)))

    def _start_over(self) -> None:
        self._lidar = RecentLidar()
        self._cloud: PointCloud2 | None = None
        self._built = -math.inf
        self._newest_scan = -math.inf
        self._old_scans = 0
        self._map.clear()
        self._correction = MapCorrection()
        self._waiting: list[Sighting] = []

    async def handle_camera_info(self, camera_info: CameraInfo) -> None:
        first = self._camera_info is None
        self._camera_info = camera_info
        with self._lock:
            # A short replay may send nothing more.
            if first and self._cloud is not None:
                self._place(_recent(self._waiting, self._cloud.ts), self._cloud)

    async def handle_color_image(self, image: Image) -> None:
        delay = SIMULATOR_DELAY if self.config.g.simulation else CAMERA_DELAY
        taken = image.ts - delay
        world_to_optical = self.tfbuffer.get("camera_optical", "world", taken, POSE_TOLERANCE)
        if world_to_optical is None:
            return
        sightings = [
            Sighting(image.ts, found.name, found.confidence, found.bbox, world_to_optical)
            for found in self._detector.process_image(image)
            if found.name not in MOVING_LABELS
        ]
        with self._lock:
            self._waiting = _recent(self._waiting, image.ts) + sightings
            if self._cloud is not None and abs(image.ts - self._cloud.ts) < RETRY_FOR:
                self._place(sightings, self._cloud)

    def _on_lidar(self, scan: PointCloud2) -> None:
        with self._lock:
            if scan.ts < self._built - RETRY_FOR:
                self._old_scans += 1
                # The Go2 sometimes sends one wrong time.
                if self._old_scans < LOOP_SCANS:
                    return
                # A looped replay stays back in time.
                self._start_over()
                self._publish(scan)
            self._old_scans = 0
            self._lidar.add(scan)
            self._newest_scan = max(self._newest_scan, scan.ts)
            if scan.ts - self._built < RETRY_EVERY:
                return
            self._built = scan.ts
            self._waiting = _recent(self._waiting, scan.ts)
            cloud = self._lidar.cloud()
            if len(cloud) == 0:
                self._cloud = None
                return
            self._cloud = cloud
            self._groups = PointGroups(cloud.points_f32())
            # More lidar gives a better position.
            self._place(self._waiting, self._cloud)

    def _on_keyframes(self, keyframes: PoseArray) -> None:
        with self._lock:
            # Looped replays put the mapper ahead.
            self._correction.update(keyframes, min(keyframes.ts, self._newest_scan))
            self._map.move(self._correction)
            if self._cloud is not None:
                self._publish(self._cloud)

    def _place(self, sightings: list[Sighting], cloud: PointCloud2) -> None:
        """Place or re-place sightings, then publish the map."""
        if self._camera_info is None:
            return
        new = []
        for sighting in sightings:
            points = place_box(sighting.box, cloud, self._camera_info, sighting.world_to_optical)
            if points is None:
                continue
            if not sighting.placed:
                new.append(sighting)
            yaw = best_yaw(self._groups.surroundings(points))
            sighting.place(self._groups.whole_object(points), yaw)
            sighting.move(self._correction.at(sighting.ts))
        # Update known objects before adding to them.
        self._map.refresh()
        for sighting in new:
            self._map.add(sighting)
        self._publish(cloud)

    def _publish(self, cloud: PointCloud2) -> None:
        header = Header(cloud.ts, cloud.frame_id)
        # One photo alone is often a mistake.
        seen_twice = [found for found in self._map.objects if found.photos() > 1]
        detections = [_to_detection(found, header) for found in seen_twice]
        self.placed_objects.publish(
            Detection3DArray(
                detections_length=len(detections), header=header, detections=detections
            )
        )


def _recent(sightings: list[Sighting], now: float) -> list[Sighting]:
    """Placed ones settle, so passers-by can't move them."""
    return [
        sighting
        for sighting in sightings
        if abs(now - sighting.ts) < (SETTLE_FOR if sighting.placed else RETRY_FOR)
    ]


def _to_detection(found: MapObject, header: Header) -> Detection3D:
    label = ObjectHypothesis(class_id=found.label, score=found.score)
    return Detection3D(
        header=header,
        results_length=1,
        results=[ObjectHypothesisWithPose(hypothesis=label)],
        bbox=BoundingBox3D(
            center=Pose(Vector3(*found.center), Quaternion.from_euler(Vector3(0, 0, found.yaw))),
            size=Vector3(*found.size),
        ),
        id=str(found.id),
    )
