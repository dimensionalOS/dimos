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
# Run `pytest dimos/robot/test_all_blueprints_generation.py` to regenerate.

all_blueprints: dict[str, str] = {
    "desk-marker-tf": "dimos.perception.fiducial.blueprints.desk_marker_tf:desk_marker_tf",
    "xarm-feed": "dimos.perception.localize.demo_blueprints.xarm_feed:xarm_feed",
    "xarm-localize-live": "dimos.perception.localize.demo_blueprints.xarm_localize_live:xarm_localize_live",
}


all_modules: dict[str, str] = {
    "depth-camera-feed": "dimos.perception.localize.demo_blueprints.xarm_feed.DepthCameraFeed",
    "depth2-depth-cloud": "dimos.perception.depth2depth_cloud.module.Depth2DepthCloud",
    "desk-static-tf-module": "dimos.perception.fiducial.blueprints.desk_marker_tf.DeskStaticTfModule",
    "detection2-d-module": "dimos.perception.detection.module2D.Detection2DModule",
    "detection3-d-module": "dimos.perception.detection.module3D.Detection3DModule",
    "fiducial-detector": "dimos.perception.fiducial.detector.FiducialDetector",
    "marker-detection-stream-module": "dimos.perception.fiducial.marker_detection_stream_module.MarkerDetectionStreamModule",
    "marker-tf-module": "dimos.perception.fiducial.marker_tf_module.MarkerTfModule",
    "object-db-module": "dimos.perception.experimental.moduleDB.ObjectDBModule",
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
