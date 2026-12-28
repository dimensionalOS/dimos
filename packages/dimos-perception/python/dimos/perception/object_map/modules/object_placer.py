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
RETRY_EVERY = 0.5  # seconds
RETRY_FOR = 4.0  # seconds


def default_detector() -> Detector:
    # Imports torch, which is slow.
    with name_missing_package("the default detector of ObjectPlacer"):
        from dimos.perception.detection.detectors.dfine import DFineDetector

    # The Mac GPU crashes in worker processes.
    if sys.platform == "darwin":
        return DFineDetector(autostart=True, device="cpu")
    return DFineDetector(autostart=True)


class ObjectPlacerConfig(ModuleConfig):
    camera_info: CameraInfo
    detector: Callable[[], Detector] = default_detector


class ObjectPlacer(Module):
    """Finds objects and keeps a 3D map of them."""

    config: ObjectPlacerConfig

    color_image: In[Image]
    lidar: In[PointCloud2]
    pgo_keyframes: In[PoseArray]
    tf: In[TFMessage]
    placed_objects: Out[Detection3DArray]

    _detector: Detector

    @rpc
    def start(self) -> None:
        self._lidar = RecentLidar()
        self._cloud: PointCloud2 | None = None
        self._map = ObjectMap()
        self._correction = MapCorrection()
        self._waiting: list[Sighting] = []
        self._lock = Lock()
        self._detector = self.config.detector()
        super().start()
        # Every message matters, so none are skipped.
        self.register_disposable(Disposable(self.lidar.subscribe(self._on_lidar)))
        self.register_disposable(Disposable(self.pgo_keyframes.subscribe(self._on_keyframes)))

    async def handle_color_image(self, image: Image) -> None:
        taken = image.ts - CAMERA_DELAY
        world_to_optical = self.tfbuffer.get("camera_optical", "world", taken, POSE_TOLERANCE)
        if world_to_optical is None:
            return
        sightings = [
            Sighting(image.ts, found.name, found.confidence, found.bbox, world_to_optical)
            for found in self._detector.process_image(image)
            if found.name not in MOVING_LABELS
        ]
        with self._lock:
            self._waiting += sightings
            if self._cloud is not None:
                self._place(sightings, self._cloud)

    def _on_lidar(self, scan: PointCloud2) -> None:
        with self._lock:
            self._lidar.add(scan)
            if self._cloud is not None and scan.ts - self._cloud.ts < RETRY_EVERY:
                return
            cloud = self._lidar.cloud()
            if len(cloud) == 0:
                return
            self._cloud = cloud
            self._groups = PointGroups(cloud.points_f32())
            # More lidar gives a better position.
            self._place(self._waiting, self._cloud)
            self._waiting = [s for s in self._waiting if scan.ts - s.ts < RETRY_FOR]

    def _on_keyframes(self, keyframes: PoseArray) -> None:
        with self._lock:
            self._correction.update(keyframes)
            self._map.move(self._correction)
            if self._cloud is not None:
                self._publish(self._cloud)

    def _place(self, sightings: list[Sighting], cloud: PointCloud2) -> None:
        """Place or re-place sightings, then publish the map."""
        for sighting in sightings:
            points = place_box(
                sighting.box, cloud, self.config.camera_info, sighting.world_to_optical
            )
            if points is None:
                continue
            is_new = not sighting.placed
            yaw = best_yaw(self._groups.surroundings(points))
            sighting.place(self._groups.whole_object(points), yaw)
            sighting.move(self._correction.at(sighting.ts))
            if is_new:
                self._map.add(sighting)
        self._map.refresh()
        self._publish(cloud)

    def _publish(self, cloud: PointCloud2) -> None:
        header = Header(cloud.ts, cloud.frame_id)
        # One sighting alone is often a mistake.
        seen_twice = [found for found in self._map.objects if len(found.sightings) > 1]
        detections = [_to_detection(found, header) for found in seen_twice]
        self.placed_objects.publish(
            Detection3DArray(
                detections_length=len(detections), header=header, detections=detections
            )
        )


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
