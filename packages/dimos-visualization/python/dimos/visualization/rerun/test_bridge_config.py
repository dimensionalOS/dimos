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

from typing import Any

import pytest

from dimos.core.coordination.blueprint_config.errors import BlueprintConfigError
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import _log_blueprint_graph
from dimos.core.module import Module
from dimos.protocol.encode.cbor import decode, encode
from dimos.visualization.rerun.bridge import Config, RerunBridgeModule, web_viewer_url
from dimos.visualization.rerun.constants import RerunOpenOption
from dimos.visualization.rerun.urdf_robot import (
    UrdfRobotJointStateRerunFactory,
    UrdfRobotStaticRerunFactory,
)


def _identity(value: Any) -> Any:
    return value


def test_parsed_bridge_config_preserves_callable_factories() -> None:
    root = "world/odometry/g1"
    joint_state = UrdfRobotJointStateRerunFactory("g1_urdf/g1.fixed.urdf", root)
    static_robot = UrdfRobotStaticRerunFactory("g1_urdf/g1.fixed.urdf", root)
    blueprint = RerunBridgeModule.blueprint(
        visual_override={"world/g1/joints": joint_state, "world/path": _identity, "hidden": None},
        static={root: static_robot},
        max_hz={"world/g1/joints": 20.0},
    )

    parsed = BlueprintConfigParser(blueprint).parse(environ={})
    # Worker deployment transports constructor kwargs over a multiprocessing pipe.
    kwargs = decode(encode(parsed.module_kwargs(RerunBridgeModule.name)))
    config = Config(**kwargs)

    assert config.visual_override == blueprint.blueprints[0].kwargs["visual_override"]
    assert config.static == blueprint.blueprints[0].kwargs["static"]
    assert callable(config.visual_override["world/g1/joints"])
    assert callable(config.static[root])
    assert config.visual_override["world/path"] is _identity
    assert config.visual_override["hidden"] is None
    assert config.max_hz == {"world/g1/joints": 20.0}


@pytest.mark.parametrize("field_name", ["visual_override", "static"])
def test_parsed_bridge_config_rejects_dictionary_callbacks(field_name: str) -> None:
    blueprint = RerunBridgeModule.blueprint(**{field_name: {"world/g1": {"root_path": "g1"}}})

    with pytest.raises(BlueprintConfigError, match="callable"):
        BlueprintConfigParser(blueprint).parse(environ={})


def test_graph_is_logged_only_to_the_builtin_bridge(mocker) -> None:
    other = type("RerunBridgeModule", (Module,), {})
    blueprint = autoconnect(
        other.blueprint(instance_name="other"),
        RerunBridgeModule.blueprint(instance_name="viewer"),
    ).solidify()
    coordinator = mocker.Mock()
    mocker.patch("shutil.which", return_value="/usr/bin/dot")

    _log_blueprint_graph(blueprint, coordinator)

    coordinator.get_instance.assert_called_once_with("viewer")
    coordinator.get_instance.return_value.log_blueprint_graph.assert_called_once()


def test_web_viewer_url_names_the_grpc_server_as_its_source() -> None:
    assert web_viewer_url("rerun+http://127.0.0.1:9877/proxy", 9878) == (
        "http://localhost:9878/?url=rerun%2Bhttp%3A%2F%2F127.0.0.1%3A9877%2Fproxy"
    )


@pytest.mark.parametrize(
    "rerun_open, opens", [("web", True), ("both", True), ("native", False), ("none", False)]
)
def test_the_bridge_says_whether_it_opens_the_web_viewer(
    rerun_open: RerunOpenOption, opens: bool
) -> None:
    bridge = RerunBridgeModule(pubsubs=[], rerun_open=rerun_open)
    try:
        assert bridge.opens_web_viewer() is opens
    finally:
        bridge.stop()
