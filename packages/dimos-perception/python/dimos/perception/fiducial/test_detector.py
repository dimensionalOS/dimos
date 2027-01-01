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


from pydantic import ValidationError
import pytest

from dimos.core.coordination.blueprints import BlueprintAtom
from dimos.perception.fiducial.detector import FiducialDetector, FiducialDetectorConfig


def test_it_publishes_no_tf_edges() -> None:
    kwargs = {
        "tf_frames_local": {"camera": "optical"},
        "tf_frames_global": {"tag_7": "door"},
    }
    config = FiducialDetectorConfig(tag_size_m=0.16, **kwargs)
    assert config.tf_edges == []
    atom = BlueprintAtom.create(FiducialDetector, {**kwargs, "instance_name": "front/fiducial"})
    assert FiducialDetector.edge_ids_of(atom) == set()


@pytest.mark.parametrize(
    "frames",
    [
        {"tf_frames_global": {"tag_7": "door"}},
        {"tf_frames_local": {"camera": "optical"}, "tf_frames_global": {"door": "door"}},
        {"tf_frames_local": {"camera": "optical"}, "tf_frames_global": {"tag_07": "door"}},
        {
            "tf_frames_local": {"camera": "optical"},
            "tf_frames_global": {"tag_7": "door"},
            "tf_edges": [("camera", "tag_7")],
        },
    ],
)
def test_frames_it_cannot_publish_are_refused(frames: dict) -> None:
    with pytest.raises(ValidationError):
        FiducialDetectorConfig(tag_size_m=0.16, **frames)
