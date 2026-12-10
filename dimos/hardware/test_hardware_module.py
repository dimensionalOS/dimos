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

import asyncio
from collections.abc import Callable
from concurrent.futures import Future
from dataclasses import replace
import math
from pathlib import Path
import re
import threading
from typing import Any, cast

import numpy as np
import pytest

# Its hardware is described in USD, built as the module is imported.
pytest.importorskip("pxr")

from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import (
    MetaBlueprint,
    autoconnect,
    config_defaults,
)
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.stream import Stream, Transport
from dimos.core.tf_module import TfModule, TfModuleConfig
from dimos.hardware import hardware_module
from dimos.hardware.hardware_files import HARDWARE_USD
from dimos.hardware.hardware_module import HardwareModule, HardwareModuleConfig, Mounts
from dimos.msgs.files.File import File
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.std_msgs.String import String
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.robot.assets.joint_transforms import joint_position
from dimos.robot.assets.model import UsdModel
from dimos.utils.safe_thread_map import ExceptionGroup
from dimos.utils.usd_utils.assets import asset_hash

_BODY = '(prepend apiSchemas = ["PhysicsRigidBodyAPI"])'

_ARM_USD = f"""#usda 1.0
(defaultPrim = "arm")
def Xform "arm" {{
    def Xform "base" {_BODY} {{
        def Xform "forearm" {_BODY} {{
            double3 xformOp:translate = (0, 0, 0.5)
            uniform token[] xformOpOrder = ["xformOp:translate"]
            def Xform "wrist" {{
                double3 xformOp:translate = (0, 0, 0.1)
                uniform token[] xformOpOrder = ["xformOp:translate"]
            }}
        }}
    }}
    def PhysicsRevoluteJoint "elbow" {{
        uniform token physics:axis = "Z"
        rel physics:body0 = </arm/base>
        rel physics:body1 = </arm/base/forearm>
        point3f physics:localPos0 = (0, 0, 0.5)
        float physics:lowerLimit = -171.88734
        float physics:upperLimit = 171.88734
    }}
}}
"""

_CAMERA_USD = f"""#usda 1.0
(defaultPrim = "camera")
def Xform "camera" {{
    def Xform "camera_link" {_BODY} {{
        def Xform "optical" {_BODY} {{
            double3 xformOp:translate = (0.02, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }}
    }}
    def PhysicsFixedJoint "optical_joint" {{
        rel physics:body0 = </camera/camera_link>
        rel physics:body1 = </camera/camera_link/optical>
        point3f physics:localPos0 = (0.02, 0, 0)
    }}
}}
"""


class ArmConfig(HardwareModuleConfig):
    usd: UsdModel = UsdModel.from_layer(_ARM_USD)


class Arm(HardwareModule):
    config: ArmConfig
    mounts = Mounts("arm/base/forearm/wrist")


class WristCameraConfig(HardwareModuleConfig):
    usd: UsdModel = UsdModel.from_layer(_CAMERA_USD)


class WristCamera(HardwareModule):
    config: WristCameraConfig


def _verify(blueprint: MetaBlueprint) -> None:
    HardwareModule.blueprint_checks(
        [
            replace(atom, kwargs={**config_defaults(atom.module), **atom.kwargs})
            for atom in blueprint.solidify().active_blueprints
        ]
    )


def test_mounts_are_named_on_the_class() -> None:
    assert Arm.mounts.wrist.frame == "arm/base/forearm/wrist"
    with pytest.raises(AttributeError, match="the mounts are \\['wrist'\\]"):
        Arm.mounts.elbow  # noqa: B018
    with pytest.raises(ValueError, match="are both named 'wrist'"):
        Mounts("arm/wrist", "leg/wrist")
    with pytest.raises(ValueError, match="'arm/wrist' is offered twice"):
        Mounts(left="arm/wrist", right="arm/wrist")


def test_mount_namespaces_under_the_mount_name() -> None:
    (atom,) = WristCamera.attach(Arm.mounts.wrist).active_blueprints
    assert atom.name == "wrist/wristcamera"
    assert atom.kwargs["attached_to"] == "wrist"


def test_attach_takes_a_mount_not_a_string() -> None:
    with pytest.raises(TypeError, match=r"attach takes a mount \(Robot.mounts.<name>\)"):
        WristCamera.attach("arm/base/forearm/wrist")  # type: ignore[arg-type]


def test_one_unmounted_with_mounted_hardware_passes() -> None:
    _verify(autoconnect(Arm.blueprint(), WristCamera.attach(Arm.mounts.wrist)))


def test_two_unmounted_in_one_namespace_is_refused() -> None:
    with pytest.raises(ValueError, match=r"the top level holds arm, wristcamera"):
        _verify(autoconnect(Arm.blueprint(), WristCamera.blueprint()))


def test_each_namespace_gets_its_own_unmounted_hardware() -> None:
    robot = autoconnect(Arm.blueprint(), WristCamera.attach(Arm.mounts.wrist))
    _verify(autoconnect(robot.namespace("left"), robot.namespace("right")))
    with pytest.raises(ValueError, match=r"left holds left/arm, left/wristcamera"):
        _verify(autoconnect(Arm.blueprint(), WristCamera.blueprint()).namespace("left"))


def test_a_mount_no_hardware_offers_is_refused() -> None:
    with pytest.raises(
        ValueError,
        match=r"wrist/wristcamera is mounted on 'wrist', which no other",
    ):
        _verify(autoconnect(WristCamera.attach(Arm.mounts.wrist)))


def test_a_sensor_namespaced_without_its_parent_is_refused() -> None:
    # The camera is under left/, the arm it mounts on is not: left/wrist is offered by nobody.
    with pytest.raises(
        ValueError,
        match=r"(?s)offered: 'wrist'.*left/wrist/wristcamera is mounted on 'left/wrist'",
    ):
        _verify(
            autoconnect(Arm.blueprint(), WristCamera.attach(Arm.mounts.wrist).namespace("left"))
        )


def _camera_with(frame: str) -> UsdModel:
    # The mount a plain prim on its camera_link, as a site is.
    site = f'def Xform "{frame}" {{\n}}\n        def Xform "optical"'
    return UsdModel.from_layer(_CAMERA_USD.replace('def Xform "optical"', site, 1))


class GripperConfig(HardwareModuleConfig):
    usd: UsdModel = _camera_with("palm")


class Gripper(HardwareModule):
    config: GripperConfig
    mounts = Mounts("camera/camera_link/palm")


class PalmConfig(HardwareModuleConfig):
    usd: UsdModel = _camera_with("finger")


class Palm(HardwareModule):
    config: PalmConfig
    mounts = Mounts("camera/camera_link/finger")


def test_hardware_mounted_on_each_other_in_a_loop_is_refused() -> None:
    # Each names the other's mount, but a mount namespaces under itself, so neither frame exists.
    with pytest.raises(
        ValueError,
        match=r"(?s)finger/gripper is mounted on 'finger'.*palm/palm is mounted on 'palm'",
    ):
        _verify(autoconnect(Gripper.attach(Palm.mounts.finger), Palm.attach(Gripper.mounts.palm)))


def test_two_hardware_on_one_mount_is_refused() -> None:
    with pytest.raises(
        ValueError,
        match=r"wrist holds wrist/gripper, wrist/wristcamera",
    ):
        _verify(
            autoconnect(
                Arm.blueprint(),
                WristCamera.attach(Arm.mounts.wrist),
                Gripper.attach(Arm.mounts.wrist),
            )
        )


def test_a_chain_of_mounts_under_a_namespace_passes() -> None:
    robot = autoconnect(
        Arm.blueprint(),
        Gripper.attach(Arm.mounts.wrist),
        # The camera mounts on the gripper, so it goes under the gripper's namespace.
        WristCamera.attach(Gripper.mounts.palm).namespace(Arm.mounts.wrist.name),
    )
    _verify(robot.namespace("left"))


def _build(blueprint: MetaBlueprint) -> ModuleCoordinator:
    solid = blueprint.solidify()
    parsed = BlueprintConfigParser(solid).parse(environ={}, overrides={"g": {"viewer": "none"}})
    return ModuleCoordinator.build(solid, parsed)


def test_build_refuses_two_unmounted() -> None:
    with pytest.raises(ValueError, match="hardware_file streams would answer each other"):
        _build(autoconnect(Arm.blueprint(), WristCamera.blueprint()))


def test_each_hardware_provides_its_own_usd_named_as_on_tf() -> None:
    pytest.importorskip("pxr")
    from dimos.utils.usd_utils.frames import usd_frame_names

    coordinator = _build(
        autoconnect(Arm.blueprint(), WristCamera.attach(Arm.mounts.wrist)).namespace("left")
    )
    try:
        arm = coordinator.get_instance("left/arm")
        camera = coordinator.get_instance(f"{_WRIST}/wristcamera")
        assert arm.attached_to() is None
        assert camera.attached_to() == _WRIST
        # Provided under the namespace: each prim's path under it is its tf frame, unless a role names it.
        assert usd_frame_names(arm.get_usd()) == {
            "left",
            "left/arm",
            "left/arm/base",
            "left/arm/base/forearm",
            "left/arm/base/forearm/wrist",
        }
        assert usd_frame_names(camera.get_usd()) == {
            "left",
            _WRIST,
            f"{_WRIST}/camera",
            f"{_WRIST}/camera/camera_link",
            f"{_WRIST}/camera/camera_link/optical",
        }
    finally:
        coordinator.stop()


def test_a_usd_with_no_source_path_is_provided_and_published() -> None:
    pytest.importorskip("pxr")
    from dimos.utils.usd_utils.frames import usd_frame_names

    # A layer handed over as text: no file it came from, so no folder its assets resolve from.
    usd = UsdModel.from_layer(_ARM_USD)
    assert usd.source_path is None
    coordinator = _build(autoconnect(Arm.blueprint(usd=usd)))
    try:
        arm = coordinator.get_instance("arm")
        assert usd_frame_names(arm.get_usd()) == {
            "arm",
            "arm/base",
            "arm/base/forearm",
            "arm/base/forearm/wrist",
        }
    finally:
        coordinator.stop()


def test_hardware_publishes_its_own_tf_and_its_mount() -> None:
    camera = WristCamera(
        attached_to="wrist",
        instance_name=f"{_WRIST}/wristcamera",
    )
    arm = Arm(instance_name="left/arm")
    try:
        edges = {
            (t.frame_id, t.child_frame_id): t for t in arm.moving_transforms({"elbow": math.pi / 2})
        }
        edges |= {(t.frame_id, t.child_frame_id): t for t in arm.static_transforms()}
        assert set(edges) == {
            ("left/arm", "left/arm/base"),
            ("left/arm/base", "left/arm/base/forearm"),
            ("left/arm/base/forearm", _WRIST),
        }
        elbow = edges["left/arm/base", "left/arm/base/forearm"].to_matrix()
        np.testing.assert_allclose(elbow[:3, 3], [0.0, 0.0, 0.5], atol=1e-9)
        np.testing.assert_allclose(elbow[:3, 0], [0.0, 1.0, 0.0], atol=1e-9)

        camera_edges = {
            (t.frame_id, t.child_frame_id)
            for t in [*camera.static_transforms(ts=1.0), *camera.moving_transforms(ts=1.0)]
        }
        assert camera_edges == _CAMERA_STATIC_EDGES
    finally:
        arm.stop()
        camera.stop()


def test_a_mount_holds_the_hardware_where_its_top_prim_sits() -> None:
    raised = _CAMERA_USD.replace(
        'def Xform "camera" {',
        'def Xform "camera" {\n    double3 xformOp:translate = (0, 0, 0.03)\n'
        '    uniform token[] xformOpOrder = ["xformOp:translate"]',
    )
    camera = WristCamera(
        usd=UsdModel.from_layer(raised), attached_to="wrist", instance_name=f"{_WRIST}/wristcamera"
    )
    try:
        (mount,) = [t for t in camera.static_transforms() if t.frame_id == _WRIST]
        np.testing.assert_allclose(mount.to_matrix()[:3, 3], [0.0, 0.0, 0.03], atol=1e-9)
    finally:
        camera.stop()


class _LoopConfig(TfModuleConfig):
    tf_frames_global: dict[str, str] = {"arm": "left/arm", "forearm": "left/arm/base/forearm"}
    tf_edges: list[tuple[str, str]] = [("arm", "forearm")]


class _Loop(TfModule):
    config: _LoopConfig


def test_declared_edges_closing_a_loop_through_hardware_edges_are_refused() -> None:
    atoms = [
        replace(atom, kwargs={**config_defaults(atom.module), **atom.kwargs})
        for atom in autoconnect(Arm.blueprint().namespace("left"), _Loop.blueprint())
        .solidify()
        .active_blueprints
    ]
    with pytest.raises(ValueError, match="'left/arm/base/forearm' has several parents"):
        TfModule.blueprint_checks(atoms)


class _Clock:
    """Wall time that moves only when slept on, and stops on its third sleep."""

    def __init__(self) -> None:
        self.now = 100.0
        self.slept: list[float] = []
        self.stopped = threading.Event()

    def time(self) -> float:
        return self.now

    async def sleep(self, seconds: float) -> None:
        self.slept.append(seconds)
        self.now += seconds
        if len(self.slept) == 3:
            self.stopped.set()
            await asyncio.Future()


@pytest.fixture
def clock(monkeypatch: pytest.MonkeyPatch) -> _Clock:
    """HardwareModule's time.time and asyncio.sleep, on a clock the test moves."""
    fake = _Clock()
    monkeypatch.setattr(hardware_module, "time", fake)
    monkeypatch.setattr(hardware_module, "asyncio", fake)
    return fake


class _Wire(Transport[Any]):
    """A stream's transport in a test: keeps what goes out on it, and hands what the test sends to its subscribers."""

    def __init__(self) -> None:
        self.sent: list[Any] = []
        self._subscribers: list[Callable[[Any], Any]] = []

    def broadcast(self, selfstream: Stream[Any] | None, value: Any) -> None:
        self.sent.append(value)

    def subscribe(
        self, callback: Callable[[Any], Any], selfstream: Stream[Any] | None = None
    ) -> Callable[[], None]:
        self._subscribers.append(callback)
        return lambda: self._subscribers.remove(callback)

    def send(self, value: Any) -> None:
        for callback in list(self._subscribers):
            callback(value)

    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass


def _listening(module: HardwareModule) -> tuple[list[TFMessage], list[TFMessage]]:
    """What ``module`` publishes on tf_static, and on tf."""
    on_static: list[TFMessage] = []
    module.tf_static.subscribe(on_static.append)
    tf = _Wire()
    module.set_transport("tf", tf)
    return on_static, tf.sent


# The mount "wrist" is the arm's frame left/wrist, and the namespace of the camera on it.
_WRIST = "left/wrist"
_CAMERA_STATIC_EDGES = {
    (_WRIST, f"{_WRIST}/camera"),
    (f"{_WRIST}/camera", f"{_WRIST}/camera/camera_link"),
    (f"{_WRIST}/camera/camera_link", f"{_WRIST}/camera/camera_link/optical"),
}


def test_static_edges_go_out_once_on_tf_static_then_on_tf_at_the_rate(clock: _Clock) -> None:
    camera = WristCamera(
        attached_to="wrist",
        instance_name=f"{_WRIST}/wristcamera",
    )
    try:
        on_static, on_tf = _listening(camera)
        camera.publish_static_tf()
        clock.stopped.wait()
    finally:
        camera.stop()

    (static,) = on_static
    assert {(t.frame_id, t.child_frame_id) for t in static.transforms} == _CAMERA_STATIC_EDGES
    assert {t.ts for t in static.transforms} == {100.0}
    period = 1 / camera.config.static_tf_rate_hz
    assert clock.slept == [period] * 3
    assert [{t.ts for t in published.transforms} for published in on_tf] == [
        {100.0},
        {100.0 + period},
        {100.0 + period + period},
    ]
    assert all(
        {(t.frame_id, t.child_frame_id) for t in published.transforms} == _CAMERA_STATIC_EDGES
        for published in on_tf
    )


def test_a_static_tf_rate_of_zero_publishes_static_edges_only_on_tf_static(clock: _Clock) -> None:
    camera = WristCamera(
        attached_to="wrist",
        instance_name=f"{_WRIST}/wristcamera",
        static_tf_rate_hz=0.0,
    )
    try:
        on_static, on_tf = _listening(camera)
        camera.publish_static_tf()
    finally:
        camera.stop()

    assert len(on_static) == 1
    assert on_tf == []
    assert clock.slept == []


def test_publishing_hardware_frames_does_not_subscribe_to_tf(clock, mocker):
    arm = Arm(instance_name="left/arm")
    wire = _Wire()
    arm.set_transport("tf", wire)
    subscribe = mocker.spy(wire, "subscribe")
    try:
        arm.publish_static_tf()
        assert clock.stopped.wait(timeout=2.0)
        arm.tf.publish(TFMessage(*arm.moving_transforms({"elbow": 1.0}, ts=2.0)))

        subscribe.assert_not_called()
        assert len(wire.sent) == 4
        assert wire.sent[-1].transforms[0].child_frame_id == "left/arm/base/forearm"
    finally:
        arm.stop()


def test_a_subclass_publishes_its_moving_edges_through_the_checked_tf_port() -> None:
    arm = Arm(instance_name="left/arm")
    _, sent = _listening(arm)
    try:
        arm.tf.publish(TFMessage(*arm.moving_transforms({"elbow": 1.0}, ts=2.0)))
        with pytest.raises(ValueError, match="undeclared tf edge"):
            arm.tf.publish(
                TFMessage(Transform(frame_id="left/arm/base", child_frame_id="elsewhere"))
            )
    finally:
        arm.stop()

    ((elbow,),) = [message.transforms for message in sent]
    assert (elbow.frame_id, elbow.child_frame_id, elbow.ts) == (
        "left/arm/base",
        "left/arm/base/forearm",
        2.0,
    )


_LINKAGE_USD = f"""#usda 1.0
(defaultPrim = "linkage")
def Xform "linkage" {{
    def Xform "base" {_BODY} {{
        def Xform "a" {_BODY} {{
            def Xform "b" {_BODY} {{
                def Xform "c" {_BODY} {{
                    def Xform "d" {_BODY} {{}}
                }}
            }}
        }}
    }}
    def PhysicsRevoluteJoint "hinge" {{
        uniform token physics:axis = "X"
        rel physics:body0 = </linkage/base>
        rel physics:body1 = </linkage/base/a>
        point3f physics:localPos0 = (0.1, -0.2, 0.3)
        quatf physics:localRot0 = (0.8, 0.4, -0.4, 0.2)
        float physics:lowerLimit = -171.88734
        float physics:upperLimit = 171.88734
    }}
    def PhysicsPrismaticJoint "slide" {{
        uniform token physics:axis = "Y"
        rel physics:body0 = </linkage/base/a>
        rel physics:body1 = </linkage/base/a/b>
        point3f physics:localPos0 = (0, 0.2, 0)
        quatf physics:localRot0 = (0.6, 0, 0.8, 0)
        float physics:lowerLimit = -1
        float physics:upperLimit = 1
    }}
    def PhysicsRevoluteJoint "follower" {{
        uniform token physics:axis = "Z"
        rel physics:body0 = </linkage/base/a/b>
        rel physics:body1 = </linkage/base/a/b/c>
        point3f physics:localPos0 = (0, 0, 0.1)
        quatf physics:localRot0 = (0, 1, 0, 0)
    }}
    def PhysicsFixedJoint "weld" {{
        rel physics:body0 = </linkage/base/a/b/c>
        rel physics:body1 = </linkage/base/a/b/c/d>
        point3f physics:localPos0 = (0.3, 0, 0)
        quatf physics:localRot0 = (0.8, 0, 0.6, 0)
    }}
}}
"""


class LinkageConfig(HardwareModuleConfig):
    usd: UsdModel = UsdModel.from_layer(_LINKAGE_USD)


class Linkage(HardwareModule):
    config: LinkageConfig


def test_every_edge_is_where_its_joint_puts_it_at_any_position() -> None:
    linkage = Linkage(instance_name="linkage_ns/linkage")
    try:
        for positions in ({}, {"hinge": 2.9, "slide": -0.7}, {"hinge": -1.3, "slide": 0.4}):
            edges = {
                t.child_frame_id: t.to_matrix()
                for t in [*linkage.static_transforms(), *linkage.moving_transforms(positions)]
            }
            for joint in linkage.config.usd.joints:
                expected = joint.parent_from_child(joint_position(joint, positions))
                np.testing.assert_allclose(
                    edges[f"linkage_ns/{joint.child_link}"], expected, atol=1e-9
                )
    finally:
        linkage.stop()


def test_a_frame_id_prefix_is_refused_since_tf_is_the_namespace_and_the_prim_path() -> None:
    with pytest.raises(ValueError, match="frame_id_prefix"):
        Arm(instance_name="left/arm", frame_id_prefix="spare")


def _checked_edges(blueprint: MetaBlueprint) -> dict[str, set[tuple[str, str]]]:
    """Each module's tf edges as the blueprint's tf check sees them, by module name."""
    return {
        atom.name: cast("type[TfModule]", atom.module).edge_ids_of(
            replace(atom, kwargs={**config_defaults(atom.module), **atom.kwargs})
        )
        for atom in blueprint.solidify().active_blueprints
    }


def test_the_tf_check_is_told_exactly_what_the_hardware_publishes_on_tf_and_tf_static(
    clock: _Clock,
) -> None:
    checked = _checked_edges(
        autoconnect(Arm.blueprint(), WristCamera.attach(Arm.mounts.wrist)).namespace("left")
    )
    arm = Arm(instance_name="left/arm")
    camera = WristCamera(
        attached_to="wrist",
        instance_name=f"{_WRIST}/wristcamera",
    )
    try:
        on_static, on_tf = _listening(camera)
        camera.publish_static_tf()
        clock.stopped.wait()
        published = {
            (t.frame_id, t.child_frame_id)
            for message in [*on_static, *on_tf]
            for t in message.transforms
        }
        published |= {(t.frame_id, t.child_frame_id) for t in camera.moving_transforms()}
        assert checked[f"{_WRIST}/wristcamera"] == published == _CAMERA_STATIC_EDGES

        arm_edges = {
            (t.frame_id, t.child_frame_id)
            for t in [*arm.static_transforms(), *arm.moving_transforms()]
        }
        assert checked["left/arm"] == arm_edges
    finally:
        arm.stop()
        camera.stop()


class AliasedArmConfig(ArmConfig):
    tf_frames_local: dict[str, str] = {"body": "arm/base", "elbow": "arm/base/forearm"}
    tf_edges: list[tuple[str, str]] = [("body", "elbow")]


class AliasedArm(HardwareModule):
    config: AliasedArmConfig


def test_a_subclass_may_name_its_usd_s_frames_and_edges_by_role() -> None:
    arm = AliasedArm(instance_name="left/arm")
    try:
        assert (arm.frame.body, arm.frame.elbow) == ("left/body", "left/elbow")
        _, sent = _listening(arm)
        arm.tf.publish(TFMessage(Transform(frame_id="left/body", child_frame_id="left/elbow")))
        assert len(sent) == 1
    finally:
        arm.stop()


@pytest.mark.parametrize(
    "estimate",
    [
        {"tf_frames_global": {"map": "map"}},
        {"tf_frames_local": {"body": "arm/base"}, "tf_edges": [("arm/base/forearm", "body")]},
    ],
)
def test_a_hardware_module_never_publishes_an_estimate(estimate: dict[str, Any]) -> None:
    with pytest.raises(
        ValueError, match="belongs in a separate module that is not a HardwareModule"
    ):
        Arm(instance_name="left/arm", **estimate)


def test_a_hardware_module_cannot_skip_the_check_that_keeps_it_to_its_usd() -> None:
    with pytest.raises(ValueError, match="cannot skip_tf_checks"):
        Arm(instance_name="left/arm", skip_tf_checks=True)


def test_a_hardware_module_publishes_no_edge_but_its_usd_s_and_its_mount() -> None:
    arm = Arm(instance_name="left/arm")
    _, sent = _listening(arm)
    try:
        estimate = Transform(frame_id="left/arm/base/forearm", child_frame_id="left/arm/base")
        with pytest.raises(ValueError, match="undeclared tf edge"):
            arm.tf.publish(TFMessage(estimate))
        with pytest.raises(ValueError, match="undeclared tf edge"):
            arm.tfbuffer.publish(estimate)
        assert sent == []
    finally:
        arm.stop()


def test_a_local_frame_its_usd_does_not_have_is_refused() -> None:
    with pytest.raises(
        ValueError, match=r"tf_frames_local\['odom'\] is 'odom', which is not a prim path"
    ):
        Arm(instance_name="arm", tf_frames_local={"odom": "odom"})


def test_a_mount_its_usd_does_not_have_is_refused_in_the_blueprint() -> None:
    class Elsewhere(HardwareModule):
        config: ArmConfig
        mounts = Mounts("arm/base/nowhere")

    with pytest.raises(ValueError, match="the mount 'arm/base/nowhere' is not a frame of the USD"):
        _build(autoconnect(Elsewhere.blueprint()))


def test_every_frame_on_tf_is_a_prim_of_the_composed_usd() -> None:
    """Each provided layer moved under its mount's prim: every frame published is a prim of the assembly, found from its tf frame."""
    pytest.importorskip("pxr")
    from pxr import Sdf, Usd

    from dimos.utils.usd_utils.frames import world_frame_prims
    from dimos.utils.usd_utils.layers import usd_moved_under
    from dimos.utils.usd_utils.pxr import open_stage

    arm = Arm(instance_name="left/arm")
    camera = WristCamera(attached_to="wrist", instance_name=f"{_WRIST}/wristcamera")
    try:
        arm_usd = arm.get_usd()
        mount = world_frame_prims(open_stage(arm_usd))[_WRIST]
        layers = []
        for usd in (arm_usd, usd_moved_under(camera.get_usd(), _WRIST, mount)):
            layer = Sdf.Layer.CreateAnonymous(".usda")
            assert layer.ImportFromString(usd)
            layers.append(layer)
        assembly = Usd.Stage.CreateInMemory()
        assembly.GetRootLayer().subLayerPaths = [layer.identifier for layer in layers]
        prims = world_frame_prims(assembly)
        published = {
            frame
            for module in (arm, camera)
            for t in [*module.static_transforms(), *module.moving_transforms()]
            for frame in (t.frame_id, t.child_frame_id)
        }
    finally:
        arm.stop()
        camera.stop()

    assert mount == "left/arm/base/forearm/wrist"
    assert prims[f"{_WRIST}/camera/camera_link/optical"] == f"{mount}/camera/camera_link/optical"
    assert published <= prims.keys()
    assert all(assembly.GetPrimAtPath(f"/{prims[frame]}") for frame in published)


def test_a_hardware_namespace_is_a_prim_name_so_it_cannot_start_with_a_digit() -> None:
    with pytest.raises(ValueError, match="'2nd' starts with '2'"):
        _build(autoconnect(Arm.blueprint().namespace("2nd")))


def test_hardware_without_a_usd_is_refused() -> None:
    class Bare(HardwareModule):
        config: HardwareModuleConfig

    with pytest.raises(ValueError, match="usd"):
        Bare(instance_name="bare")


def test_a_role_names_its_frame_on_tf_and_the_composed_usd_relates_it_to_its_prim() -> None:
    """A role's frame is <namespace>/<role> on tf, and DimosFramesAPI maps it back to its prim."""
    pytest.importorskip("pxr")
    from pxr import Sdf, Usd

    from dimos.utils.usd_utils.frames import world_frame_prims

    arm = AliasedArm(instance_name="left/arm")
    camera = WristCamera(attached_to="wrist", instance_name=f"{_WRIST}/wristcamera")
    try:
        published = {
            frame
            for module in (arm, camera)
            for t in [*module.static_transforms(), *module.moving_transforms()]
            for frame in (t.frame_id, t.child_frame_id)
        }
        layers = []
        for module in (arm, camera):
            layer = Sdf.Layer.CreateAnonymous(".usda")
            assert layer.ImportFromString(module.get_usd())
            layers.append(layer)
        assembly = Usd.Stage.CreateInMemory()
        assembly.GetRootLayer().subLayerPaths = [layer.identifier for layer in layers]
        prims = world_frame_prims(assembly)
    finally:
        arm.stop()
        camera.stop()

    assert {"left/body", "left/elbow", f"{_WRIST}/camera/camera_link"} <= published
    assert "left/arm/base" not in published
    assert (prims["left/body"], prims["left/elbow"]) == ("left/arm/base", "left/arm/base/forearm")
    assert "left/arm/base" not in prims


def test_a_second_role_on_a_named_frame_is_another_name_for_it() -> None:
    arm = AliasedArm(
        instance_name="left/arm",
        tf_frames_local={"body": "arm/base", "imu": "arm/base", "elbow": "arm/base/forearm"},
    )
    try:
        assert arm.frame.imu == arm.frame.body == "left/body"
    finally:
        arm.stop()


def test_a_role_on_a_mount_other_than_its_name_is_refused() -> None:
    with pytest.raises(ValueError, match="remove the role 'cuff'"):
        _build(autoconnect(Arm.blueprint(tf_frames_local={"cuff": "arm/base/forearm/wrist"})))
    # Two frames named 'wrist' also break the tf tree, so this is one of the errors raised together.
    with pytest.raises(ExceptionGroup) as raised:
        _build(autoconnect(Arm.blueprint(tf_frames_local={"wrist": "arm/base"})))
    assert any("rename the role 'wrist'" in str(error) for error in raised.value.exceptions)


class CuffArm(HardwareModule):
    config: ArmConfig
    mounts = Mounts(cuff="arm/base/forearm/wrist")


def test_a_mount_named_apart_from_its_prim_names_its_frame_and_what_mounts_on_it() -> None:
    blueprint = autoconnect(CuffArm.blueprint(), WristCamera.attach(CuffArm.mounts.cuff)).namespace(
        "left"
    )
    _verify(blueprint)
    checked = _checked_edges(blueprint)
    assert ("left/arm/base/forearm", "left/cuff") in checked["left/cuffarm"]
    assert ("left/base/forearm", "left/cuff") not in checked["left/cuffarm"]
    assert ("left/cuff", "left/cuff/camera") in checked["left/cuff/wristcamera"]
    arm = CuffArm(instance_name="left/cuffarm")
    try:
        assert arm.frame.cuff == "left/cuff"
    finally:
        arm.stop()


@pytest.mark.parametrize(
    ("role", "fix"), [("arm", "rename the role 'arm'"), ("base/forearm", "'base_forearm'")]
)
def test_a_role_that_could_be_called_like_a_prim_path_is_refused(role: str, fix: str) -> None:
    with pytest.raises(ValueError, match=fix):
        Arm(instance_name="left/arm", tf_frames_local={role: "arm/base"})


# The arm with a mesh's points in its own layer: not a skeleton USD.
_HEAVY_ARM_USD = _ARM_USD.replace(
    '    def PhysicsRevoluteJoint "elbow" {',
    '    def Mesh "shell" {\n        point3f[] points = [(0, 0, 0)]\n    }\n'
    '    def PhysicsRevoluteJoint "elbow" {',
)


def test_a_usd_that_is_not_a_skeleton_raises_saying_what_to_change(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    raised: list[BaseException | None] = []
    done = threading.Event()

    def on_thread_error(args: threading.ExceptHookArgs) -> None:
        raised.append(args.exc_value)
        done.set()

    monkeypatch.setattr(threading, "excepthook", on_thread_error)
    arm, _, replies = _providing(usd=UsdModel.from_layer(_HEAVY_ARM_USD))
    try:
        done.wait()
        (error,) = raised
        assert re.search(r"arm's USD must be fixed[\s\S]*points on /arm/shell", str(error))
        assert replies == []
    finally:
        arm.stop()


@pytest.fixture
def checks(monkeypatch: pytest.MonkeyPatch) -> list[tuple[Future[list[str]], Any]]:
    """Each skeleton check a module starts, as its future and on_fail, finished by the test."""
    started: list[tuple[Future[list[str]], Any]] = []

    def enforce(usd: UsdModel, on_fail: Any) -> Future[list[str]]:
        started.append((Future(), on_fail))
        return started[-1][0]

    monkeypatch.setattr(hardware_module, "enforce_usd_is_skeleton", enforce)
    return started


def _providing(**kwargs: Any) -> tuple[Arm, _Wire, list[File]]:
    """An arm providing its files: its request stream, and what it replies."""
    arm = Arm(instance_name="arm", **kwargs)
    requests = _Wire()
    arm.set_transport("hardware_file_request", requests)
    replies: list[File] = []
    arm.hardware_file_response.subscribe(replies.append)
    arm.provide_hardware_files()
    return arm, requests, replies


def test_its_files_are_held_back_until_its_usd_passes_the_check(
    checks: list[tuple[Future[list[str]], Any]],
) -> None:
    arm, requests, replies = _providing()
    try:
        requests.send(String(HARDWARE_USD))
        assert replies == []

        ((checked, _),) = checks
        checked.set_result([])
        (announced,) = replies
        assert announced.uri == HARDWARE_USD and announced.data
        requests.send(String(HARDWARE_USD))
        assert replies[-1].data == announced.data
    finally:
        arm.stop()


def test_a_failed_check_raises_and_nothing_is_provided(
    checks: list[tuple[Future[list[str]], Any]],
) -> None:
    arm, requests, replies = _providing()
    try:
        ((checked, on_fail),) = checks
        with pytest.raises(ValueError, match=r"arm's USD must be fixed[\s\S]*the report$"):
            on_fail("the report")
        checked.set_result(["a problem"])
        requests.send(String(HARDWARE_USD))
        assert replies == []
    finally:
        arm.stop()


def test_files_that_cannot_be_provided_after_the_check_raise(
    checks: list[tuple[Future[list[str]], Any]],
    tmp_path: Path,
    caplog: pytest.LogCaptureFixture,
) -> None:
    usd = _ARM_USD.replace(
        'def Xform "arm" {', 'def Xform "arm" (prepend references = @gone.usda@) {'
    )
    arm, _, replies = _providing(usd=UsdModel.from_layer(usd, tmp_path / "arm.usda"))
    try:
        ((checked, _),) = checks
        # The future runs its callback and logs what that raised.
        checked.set_result([])
        assert any(
            record.exc_info and "gone.usda" in str(record.exc_info[1]) for record in caplog.records
        )
        assert replies == []
    finally:
        arm.stop()


def test_with_the_check_off_its_files_are_provided_at_once(
    checks: list[tuple[Future[list[str]], Any]],
) -> None:
    arm, _, replies = _providing(check_usd_skeleton=False)
    try:
        assert checks == []
        assert [reply.uri for reply in replies] == [HARDWARE_USD]
    finally:
        arm.stop()


def test_given_usd_hashes_are_declared_on_the_prims_naming_those_files(tmp_path: Path) -> None:
    (tmp_path / "shell.usda").write_text(
        '#usda 1.0\n(defaultPrim = "shell")\ndef Mesh "shell" {}\n'
    )
    usd = _ARM_USD.replace(
        '    def PhysicsRevoluteJoint "elbow" {',
        '    def Mesh "shell" (prepend references = @shell.usda@) {}\n'
        '    def PhysicsRevoluteJoint "elbow" {',
    )
    given = asset_hash(b"what its generator hashed")
    arm = Arm(
        instance_name="arm",
        usd=UsdModel.from_layer(usd, tmp_path / "arm.usda"),
        usd_hashes={"shell.usda": given},
    )
    try:
        assert given in arm.get_usd()
    finally:
        arm.stop()


def test_a_check_that_finishes_after_stop_announces_nothing(
    checks: list[tuple[Future[list[str]], Any]],
) -> None:
    arm, _, replies = _providing()
    arm.stop()
    ((checked, _),) = checks
    checked.set_result([])
    assert replies == []


def test_a_usd_opened_by_a_relative_path_provides_its_referenced_files(
    checks: list[tuple[Future[list[str]], Any]],
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    (tmp_path / "robot").mkdir()
    (tmp_path / "robot" / "part.usda").write_text(
        '#usda 1.0\n(defaultPrim = "part")\ndef Xform "part" {}\n'
    )
    (tmp_path / "robot" / "arm.usda").write_text(
        _ARM_USD.replace(
            'def Xform "arm" {', 'def Xform "arm" (prepend references = @part.usda@) {'
        )
    )
    monkeypatch.chdir(tmp_path)
    arm, requests, replies = _providing(
        usd=UsdModel.from_file("robot/arm.usda"), check_usd_skeleton=False
    )
    try:
        (announced,) = replies
        assert b"part.usda" in announced.data
        uri = re.search(rb"@([^@]*part\.usda)@", announced.data).group(1).decode()  # type: ignore[union-attr]
        requests.send(String(uri))
        assert b'def Xform "part"' in replies[-1].data
    finally:
        arm.stop()
