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

"""The python config and the rust struct agree field for field."""

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.m20.modules.controller.module import M20Controller, M20ControllerConfig

_RUST = DIMOS_PROJECT_ROOT / "packages/dimos-m20/crates/dimos-m20-controller/src/module.rs"


def test_the_wire_config_has_every_rust_field() -> None:
    src = _RUST.read_text()
    struct = src.split("pub struct Config {", 1)[1].split("\n}", 1)[0]
    declared = {
        line.split(":")[0].strip().removeprefix("pub ")
        for line in struct.splitlines()
        if ": " in line and not line.strip().startswith(("//", "#"))
    }
    # a HardwareModule's USD and frames cross in the launch's tf and hardware sections, not its config
    launched = M20Controller._launch_section_fields()
    assert set(M20ControllerConfig().to_config_dict()) - launched == declared


def test_what_the_native_process_publishes_reaches_the_python_side(mocker) -> None:
    """The native publishes on its outputs' zenoh keys from another session; Out.subscribe() alone never sees that."""
    import json
    import threading

    from dimos.core.native_module import NativeModule
    from dimos.core.transport import ZenohTransport
    from dimos.m20.modules.controller.module import M20Controller
    from dimos.msgs.std_msgs.String import String

    mocker.patch.object(NativeModule, "start", lambda self: None)
    received = {"controller_state": threading.Event(), "controller_report": threading.Event()}
    for name, handler in (
        ("controller_state", "_on_controller_state"),
        ("controller_report", "_on_controller_report"),
    ):
        original = getattr(M20Controller, handler)

        def handled(self, msg, original=original, event=received[name]) -> None:  # type: ignore[no-untyped-def]
            original(self, msg)
            event.set()

        mocker.patch.object(M20Controller, handler, handled)
    keys = {name: f"test/m20_controller_watch/{name}" for name in received}
    with M20Controller() as module:
        for name, key in keys.items():
            module.set_transport(name, ZenohTransport(key, String))
        module.start()
        status = json.dumps({"state": "RlControl", "gait": "0x1001"})
        native = {name: ZenohTransport(key, String) for name, key in keys.items()}
        for transport in native.values():
            transport.start()
            # publish only once the module's subscriber is known, so the one message is not lost
            matched = threading.Event()
            probe = transport.zenoh.session.declare_publisher(transport.channel)
            listener = probe.declare_matching_listener(
                lambda status, matched=matched: status.matching and matched.set()
            )
            if probe.matching_status.matching:
                matched.set()
            matched.wait()
            listener.undeclare()
            probe.undeclare()
        native["controller_state"].publish(String("RlControl"))
        native["controller_report"].publish(String(status))
        for event in received.values():
            event.wait()
        assert module.controller_status() == "RlControl"
        assert module.status().get("gait") == "0x1001"
        for transport in native.values():
            transport.stop()


def test_its_usd_tree_offers_the_mounts_and_leaves_base_link_to_odometry() -> None:
    from dimos.m20.utils.usd import M20_BODY, M20_MOUNTS

    controller = M20Controller()
    try:
        edges = controller.tf_edge_ids
        frames = controller.tf_frames
    finally:
        controller.stop()
    # dimSLAM's estimate holds base_link, so no edge of the controller's may be its parent
    assert not any(child == "base_link" for _, child in edges)
    body = frames[M20_BODY]
    assert (frames[M20_BODY.partition("/")[0]], body) in edges
    # the links keep the names they had on tf, and every mount hangs off the body
    assert (body, "fl_hipx") in edges and ("fl_knee", "fl_wheel") in edges
    assert {(body, name) for name in M20_MOUNTS.roles()} <= edges
