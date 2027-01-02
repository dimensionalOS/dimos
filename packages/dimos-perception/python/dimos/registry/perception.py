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

# This file is auto-generated. Do not edit manually.
# Run `pytest packages/app/python/dimos/robot/test_all_blueprints_generation.py` to regenerate.

all_blueprints: dict[str, str] = {}


all_modules: dict[str, str] = {
    "depth2-depth-cloud": "dimos.perception.depth2depth_cloud.module.Depth2DepthCloud",
    "detection2-d-module": "dimos.perception.detection.module2D.Detection2DModule",
    "detection3-d-module": "dimos.perception.detection.module3D.Detection3DModule",
    "fiducial-detector": "dimos.perception.fiducial.detector.FiducialDetector",
    "marker-detection-stream-module": "dimos.perception.fiducial.marker_detection_stream_module.MarkerDetectionStreamModule",
    "marker-tf-module": "dimos.perception.fiducial.marker_tf_module.MarkerTfModule",
    "object-db-module": "dimos.perception.experimental.moduleDB.ObjectDBModule",
    "object-finder": "dimos.perception.object_map.modules.object_finder.ObjectFinder",
    "object-placer": "dimos.perception.object_map.modules.object_placer.ObjectPlacer",
    "object-tracker2-d": "dimos.perception.experimental.object_tracker_2d.ObjectTracker2D",
    "object-tracking": "dimos.perception.experimental.object_tracker.ObjectTracking",
    "perceive-loop-skill": "dimos.perception.experimental.perceive_loop_skill.PerceiveLoopSkill",
    "perception-localize": "dimos.perception.localize.module.PerceptionLocalize",
    "person-tracker": "dimos.perception.detection.person_tracker.PersonTracker",
    "rgbd-mesh": "dimos.perception.stereo.rgbd_mesh.RgbdMesh",
    "spatial-memory": "dimos.perception.experimental.spatial_perception.SpatialMemory",
    "temporal-memory": "dimos.perception.experimental.temporal_memory.temporal_memory.TemporalMemory",
}


all_commands: dict[str, str] = {
    "apriltag": "dimos.perception.subcommands.apriltag",
    "cameracalibrate": "dimos.perception.subcommands.cameracalibrate",
}


# A module of a package that this one does not require, and that package.
optional_imports: dict[str, str] = {
    "dimos.models.embedding.clip": "dimos-models",
    "dimos.models.embedding.siglip": "dimos-models",
    "dimos.models.segmentation.edge_tam": "dimos-models",
    "dimos.models.segmentation.yoloe": "dimos-models",
    "dimos.models.vl.create": "dimos-models",
    "dimos.models.vl.openai": "dimos-models",
    "dimos.models.vl.qwen": "dimos-models",
    "dimos.perception.detection.detectors.dfine": "dimos-models",
    "dimos.perception.detection.detectors.grounding_dino": "dimos-models",
    "dimos.perception.detection.detectors.omdet": "dimos-models",
    "dimos.perception.detection.detectors.owlv2": "dimos-models",
}
