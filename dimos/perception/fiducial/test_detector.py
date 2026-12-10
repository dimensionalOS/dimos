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


import re

from pydantic import ValidationError
import pytest

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.core.coordination.blueprints import BlueprintAtom
from dimos.core.tf_module import TfModuleConfig
from dimos.perception.fiducial.detector import FiducialDetector, FiducialDetectorConfig

RUST_MODULE = DIMOS_PROJECT_ROOT / "dimos/perception/fiducial/rust/src/module.rs"


def test_every_field_the_rust_config_requires_is_sent() -> None:
    # The Rust config has no defaults and rejects unknown keys, so the two field lists must match exactly.
    rust_config = RUST_MODULE.read_text().split("pub struct Config {")[1].split("\n}")[0]
    rust_fields = set(re.findall(r"^\s+(\w+):", rust_config, re.MULTILINE))
    config = FiducialDetectorConfig(tag_size_m=0.16, tf_frames_local={"camera": "optical"})
    # The tf fields go in the launch line's tf section, not the config.
    assert set(config.to_config_dict()) - set(TfModuleConfig.model_fields) == rust_fields


def test_each_tag_frame_hangs_off_the_camera() -> None:
    config = FiducialDetectorConfig(
        tag_size_m=0.16,
        tf_frames_local={"camera": "front/optical"},
        tf_frames_global={"tag_7": "door", "tag_3": "dock"},
    )
    assert config.tf_edges == [("camera", "tag_3"), ("camera", "tag_7")]


def test_the_blueprint_checks_see_the_tag_edges() -> None:
    kwargs = {
        "tf_frames_local": {"camera": "optical"},
        "tf_frames_global": {"tag_7": "door"},
        "tf_edges": [],
    }
    atom = BlueprintAtom.create(FiducialDetector, {**kwargs, "instance_name": "front/fiducial"})
    assert FiducialDetector.edge_ids_of(atom) == {("front/optical", "door")}


@pytest.mark.parametrize(
    "frames",
    [
        {"tf_frames_global": {"tag_7": "door"}},
        {"tf_frames_local": {"camera": "optical"}, "tf_frames_global": {"door": "door"}},
        {
            "tf_frames_local": {"camera": "optical"},
            "tf_frames_global": {"tag_7": "door"},
            "tf_edges": [("tag_7", "camera")],
        },
    ],
)
def test_frames_it_cannot_publish_are_refused(frames: dict) -> None:
    with pytest.raises(ValidationError):
        FiducialDetectorConfig(tag_size_m=0.16, **frames)
