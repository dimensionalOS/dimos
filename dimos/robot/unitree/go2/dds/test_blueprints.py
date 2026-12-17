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

"""One camera entity whichever encoding GO2DDS serves: jpeg `image` is redirected onto `video`."""

from typing import Any

import pytest

pytest.importorskip("dimos.registry.visualization", reason="dimos-visualization is not installed")

import rerun as rr

from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.global_config import GlobalConfig
from dimos.core.transport_factory import transport_topic
from dimos.hosted import machine
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.robot.unitree.go2.dds.blueprints import (
    CAMERA_ENTITY,
    HOST_ROUTER,
    go2_dds,
    go2_nav,
    go2_nav_viewer,
    host_router,
)


def _rerun_kwargs(blueprint: Any) -> dict[str, Any]:
    (atom,) = (a for a in blueprint.active_blueprints if a.name == "rerunbridgemodule")
    return atom.kwargs


def test_both_encodings_land_on_the_pane() -> None:
    kwargs = _rerun_kwargs(go2_nav_viewer.solidify())
    overrides = kwargs["visual_override"]
    assert kwargs["blueprint"]().root_container is not None
    info = CameraInfo(width=640, height=480, frame_id="camera_optical")
    [(pinhole_path, _)] = overrides["world/camera_info"](info)
    jpeg = CompressedImage(data=b"\xff\xd8", format="jpeg", frame_id="camera_optical")
    [(image_path, archetype)] = overrides["world/image"](jpeg)
    assert pinhole_path == image_path == CAMERA_ENTITY
    assert isinstance(archetype, rr.EncodedImage)


def test_viewer_subscribes_both_encodings() -> None:
    topics = _rerun_kwargs(go2_nav_viewer.solidify())["topics"]
    assert {"video", "image", "camera_info"} <= set(topics)


def test_go2_dds_blueprints_require_the_host_router(monkeypatch: pytest.MonkeyPatch) -> None:
    assert host_router in go2_dds.requirement_checks
    assert host_router in go2_nav.solidify().requirement_checks
    monkeypatch.setattr(machine, "local_host", lambda: None)
    assert host_router() == "no Host router on this machine: `dimos host start`"


def test_the_host_router_must_listen_where_go2_dds_dials(monkeypatch: pytest.MonkeyPatch) -> None:
    def record(endpoint: str) -> machine.HostRecord:
        return machine.HostRecord("host-1", "go2", 1, (endpoint,), endpoint)

    monkeypatch.setattr(machine, "local_host", lambda: record("tcp/127.0.0.1:7448"))
    assert HOST_ROUTER == "tcp/127.0.0.1:7447"
    assert host_router() == f"the Host router listens on tcp/127.0.0.1:7448, not {HOST_ROUTER}"
    monkeypatch.setattr(machine, "local_host", lambda: record("tcp/127.0.0.1:7447"))
    assert host_router() is None


def test_fixed_key_blueprints_pin_default_namespace_and_allow_override() -> None:
    for bp in (go2_dds, go2_nav, go2_nav_viewer):
        solid = bp.solidify() if hasattr(bp, "solidify") else bp
        parsed = BlueprintConfigParser(solid).parse([], environ={})
        assert parsed.global_config["domain_id"] == ""
        overridden = BlueprintConfigParser(solid).parse([], environ={"DIMOS_DOMAIN_ID": "go2-lab"})
        assert overridden.global_config["domain_id"] == "go2-lab"

    viewer_g = GlobalConfig.model_validate(
        BlueprintConfigParser(go2_nav_viewer.solidify()).parse([], environ={}).global_config
    )
    assert transport_topic("tf", viewer_g) == "dimos/tf"
