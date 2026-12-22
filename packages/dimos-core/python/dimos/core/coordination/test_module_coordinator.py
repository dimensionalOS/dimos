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
from concurrent.futures import wait
import importlib
import sys
import threading
from types import MappingProxyType
from typing import Any, Protocol

from pydantic import BaseModel
import pytest
from pytest_mock import MockerFixture

from dimos.core._test_future_annotations_helper import (
    FutureModuleIn,
    FutureModuleOut,
)
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import (
    Blueprint,
    ChoiceAtom,
    ChoiceResolutionError,
    DisabledModuleProxy,
    MetaBlueprint,
    autoconnect,
)
from dimos.core.coordination.coordinator_rpc import CoordinatorRPC
from dimos.core.coordination.module_coordinator import (
    ModuleCoordinator,
    _check_requirements,
    _deploy_all_modules,
    _materialize_transports,
    _validate_zenoh_discovery,
    _verify_no_conflicts_with_existing,
    check_module_dependencies,
    resolve_module_refs,
    stream_name_types,
    verify_no_name_conflicts,
)
from dimos.core.coordination.worker_manager_python import WorkerManagerPython
from dimos.core.core import rpc
from dimos.core.global_config import GlobalConfig
from dimos.core.module import Module
from dimos.core.rpc_client import RPCClient
from dimos.core.stream import IO, In, Out, Stream
from dimos.core.transport import CloudflareTransport, PubSubTransport
from dimos.core.transport_factory import transport_topic
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.protocol.encode.cbor import decode, encode
import dimos.robot.get_all_blueprints as resolver
from dimos.spec.utils import Spec


class Data1:
    pass


class Data2:
    pass


class Data3:
    pass


class ModuleA(Module):
    data1: Out[Data1]
    data2: Out[Data2]

    @rpc
    def get_name(self) -> str:
        return "A, Module A"


class ModuleB(Module):
    data1: In[Data1]
    data2: In[Data2]
    data3: Out[Data3]

    module_a: ModuleA

    @rpc
    def what_is_as_name(self) -> str:
        return self.module_a.get_name()

    @rpc
    def module_a_rpc_name(self) -> str:
        return self.module_a.get_name.remote_name


class ModuleC(Module):
    data3: In[Data3]


class SourceModule(Module):
    color_image: Out[Data1]


class TargetModule(Module):
    remapped_data: In[Data1]


class ExternalNameLoadModule(Module):
    pass


class TransportCredentials(BaseModel):
    client_id: str
    client_secret: str


class NestedTransportConfig(BaseModel):
    credentials: TransportCredentials


class NestedConfiguredTransport(PubSubTransport[bytes]):
    _config_cls = NestedTransportConfig

    def __init__(
        self,
        topic: str,
        *,
        config: NestedTransportConfig | None = None,
        **config_kwargs: Any,
    ) -> None:
        super().__init__(topic)
        self._config = config or self._config_cls(**config_kwargs)

    def cbor_encode(self) -> dict[str, Any]:
        return {"topic": self.topic, "config": self._config}

    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass

    def broadcast(self, selfstream: Stream[bytes] | None, value: bytes) -> None:
        pass

    def subscribe(
        self,
        callback: Callable[[bytes], Any],
        selfstream: Stream[bytes] | None = None,
    ) -> Callable[[], None]:
        return lambda: None


# ModuleRef / RPC tests
class CalculatorSpec(Spec, Protocol):
    @rpc
    def compute1(self, a: int, b: int) -> int: ...

    @rpc
    def compute2(self, a: float, b: float) -> float: ...


class Calculator1(Module):
    @rpc
    def compute1(self, a: int, b: int) -> int:
        return a + b

    @rpc
    def compute2(self, a: float, b: float) -> float:
        return a + b

    @rpc
    def start(self) -> None: ...

    @rpc
    def stop(self) -> None: ...


class Calculator2(Module):
    @rpc
    def compute1(self, a: int, b: int) -> int:
        return a * b

    @rpc
    def compute2(self, a: float, b: float) -> float:
        return a * b

    @rpc
    def start(self) -> None: ...

    @rpc
    def stop(self) -> None: ...


# link to a specific module
class Mod1(Module):
    stream1: In[Image]
    calc: Calculator1

    @rpc
    def start(self) -> None:
        self.calc.compute1  # noqa: B018

    @rpc
    def stop(self) -> None: ...


# link to any module that implements a spec (Autoconnect will handle it)
class Mod2(Module):
    stream1: In[Image]
    calc: CalculatorSpec

    @rpc
    def start(self) -> None:
        self.calc.compute1  # noqa: B018

    @rpc
    def stop(self) -> None: ...


# How a deployment specializes a provider: extra I/O, same RPC surface.
class Calculator1WithPort(Calculator1):
    extra_in: In[Image]


def _build_without_rerun(blueprint: Blueprint | MetaBlueprint) -> ModuleCoordinator:
    """Build with a parsed viewer override so tests never spawn Rerun."""
    if isinstance(blueprint, MetaBlueprint):
        blueprint = blueprint.solidify()
    parsed = BlueprintConfigParser(blueprint).parse(
        environ={},
        overrides={"g": {"viewer": "none"}},
    )
    return ModuleCoordinator.build(blueprint, parsed)


def test_build_happy_path() -> None:
    blueprint_set = autoconnect(ModuleA.blueprint(), ModuleB.blueprint(), ModuleC.blueprint())

    coordinator = _build_without_rerun(blueprint_set)

    try:
        assert isinstance(coordinator, ModuleCoordinator)

        module_a_instance = coordinator.get_instance(ModuleA)
        module_b_instance = coordinator.get_instance(ModuleB)
        module_c_instance = coordinator.get_instance(ModuleC)

        assert module_a_instance is not None
        assert module_b_instance is not None
        assert module_c_instance is not None

        assert module_a_instance.data1.transport is not None
        assert module_a_instance.data2.transport is not None
        assert module_b_instance.data1.transport is not None
        assert module_b_instance.data2.transport is not None
        assert module_b_instance.data3.transport is not None
        assert module_c_instance.data3.transport is not None

        assert module_a_instance.data1.transport.topic == module_b_instance.data1.transport.topic
        assert module_a_instance.data2.transport.topic == module_b_instance.data2.transport.topic
        assert module_b_instance.data3.transport.topic == module_c_instance.data3.transport.topic

        assert module_b_instance.what_is_as_name() == "A, Module A"

    finally:
        coordinator.stop()


def test_build_does_not_mutate_parsed_config(mocker) -> None:
    blueprint = ModuleA.blueprint()
    parsed = BlueprintConfigParser(blueprint).parse(
        environ={},
        overrides={"g": {"viewer": "none"}},
    )
    module_values = parsed.module_kwargs(ModuleA.name)
    global_values = parsed.global_config_values()

    mocker.patch.object(ModuleCoordinator, "start")
    deploy = mocker.patch("dimos.core.coordination.module_coordinator._deploy_all_modules")
    mocker.patch.object(ModuleCoordinator, "_connect_streams")
    mocker.patch("dimos.core.coordination.module_coordinator._connect_module_refs")
    mocker.patch.object(ModuleCoordinator, "build_all_modules")
    mocker.patch.object(ModuleCoordinator, "start_all_modules", return_value={})
    mocker.patch("dimos.core.coordination.module_coordinator._log_blueprint_graph")

    coordinator = ModuleCoordinator.build(blueprint, parsed)

    assert parsed.module_kwargs(ModuleA.name) == module_values
    assert parsed.global_config_values() == global_values
    assert coordinator._global_config.viewer == "none"
    assert deploy.call_args.args[3] == {ModuleA.name: module_values}


def test_build_stops_the_coordinator_when_deploy_fails(mocker) -> None:
    blueprint = ModuleA.blueprint()
    parsed = BlueprintConfigParser(blueprint).parse(
        environ={},
        overrides={"g": {"viewer": "none"}},
    )
    mocker.patch.object(ModuleCoordinator, "start")
    stop = mocker.patch.object(ModuleCoordinator, "stop")
    mocker.patch(
        "dimos.core.coordination.module_coordinator._deploy_all_modules",
        side_effect=RuntimeError("deploy failed"),
    )

    with pytest.raises(RuntimeError, match="deploy failed"):
        ModuleCoordinator.build(blueprint, parsed)

    stop.assert_called_once()


def test_duplicate_run_is_rejected_before_workers_start(mocker) -> None:
    blueprint = ModuleA.blueprint().global_config(serve_coordinator_rpc=True)
    worker_start = mocker.patch.object(WorkerManagerPython, "start")
    owner = CoordinatorRPC.reserve(CoordinatorRPC.NAME)
    try:
        # Clients waiting for a fully built stack must not attach during deployment.
        with pytest.raises(TimeoutError):
            CoordinatorRPC.connect(timeout=0.2)
        with pytest.raises(RuntimeError, match="another Coordinator service is already running"):
            ModuleCoordinator.build(blueprint, reserve_rpc_name=CoordinatorRPC.NAME)
        worker_start.assert_not_called()
    finally:
        owner.stop()


def test_build_rejects_config_parsed_for_another_blueprint() -> None:
    source = ModuleA.blueprint()
    parsed = BlueprintConfigParser(source).parse(environ={})

    with pytest.raises(ValueError):
        ModuleCoordinator.build(ModuleC.blueprint(), parsed)


def test_build_rejects_raw_config_mapping() -> None:
    with pytest.raises(TypeError, match="ParsedBlueprintConfig"):
        ModuleCoordinator.build(  # type: ignore[arg-type]
            ModuleA.blueprint(),
            {"g": {"viewer": "none"}},
        )


def test_deploy_preserves_constructor_only_blueprint_kwargs(mocker) -> None:
    class ConstructorOnlyModule(Module):
        def __init__(self, resource_name: str, **kwargs: Any) -> None:
            self.resource_name = resource_name
            super().__init__(**kwargs)

    blueprint = ConstructorOnlyModule.blueprint(resource_name="camera")
    parsed = BlueprintConfigParser(blueprint).parse(environ={})
    coordinator = ModuleCoordinator(g=GlobalConfig(viewer="none"))
    deploy = mocker.patch.object(coordinator, "deploy_parallel", return_value=[])

    _deploy_all_modules(
        blueprint,
        coordinator,
        coordinator._global_config,
        {atom.name: parsed.module_kwargs(atom.name) for atom in blueprint.active_blueprints},
    )

    assert deploy.call_args.args[0][0][2]["resource_name"] == "camera"


def test_deploy_does_not_deepcopy_pinned_kwargs(mocker) -> None:
    class LockHolderModule(Module):
        def __init__(self, lock: Any, **kwargs: Any) -> None:
            self.lock = lock
            super().__init__(**kwargs)

    lock = threading.Lock()
    blueprint = LockHolderModule.blueprint(lock=lock)
    coordinator = ModuleCoordinator(g=GlobalConfig(viewer="none"))
    deploy = mocker.patch.object(coordinator, "deploy_parallel", return_value=[])

    _deploy_all_modules(blueprint, coordinator, coordinator._global_config, {})

    assert deploy.call_args.args[0][0][2]["lock"] is lock


def test_name_conflicts_are_reported() -> None:
    class ModuleA(Module):
        shared_data: Out[Data1]

    class ModuleB(Module):
        shared_data: In[Data2]

    blueprint_set = autoconnect(ModuleA.blueprint(), ModuleB.blueprint()).solidify()

    try:
        verify_no_name_conflicts(blueprint_set)
        pytest.fail("Expected ValueError to be raised")
    except ValueError as e:
        error_message = str(e)
        assert "Blueprint cannot start because there are conflicting streams" in error_message
        assert "'shared_data' has conflicting types" in error_message
        assert "Data1 in ModuleA" in error_message
        assert "Data2 in ModuleB" in error_message


def test_multiple_name_conflicts_are_reported() -> None:
    class Module1(Module):
        sensor_data: Out[Data1]
        control_signal: Out[Data2]

    class Module2(Module):
        sensor_data: In[Data2]
        control_signal: In[Data3]

    blueprint_set = autoconnect(Module1.blueprint(), Module2.blueprint()).solidify()

    try:
        verify_no_name_conflicts(blueprint_set)
        pytest.fail("Expected ValueError to be raised")
    except ValueError as e:
        error_message = str(e)
        assert "Blueprint cannot start because there are conflicting streams" in error_message
        assert "'sensor_data' has conflicting types" in error_message
        assert "'control_signal' has conflicting types" in error_message


def test_that_remapping_can_resolve_conflicts() -> None:
    class Module1(Module):
        data: Out[Data1]

    class Module2(Module):
        data: Out[Data2]  # Would conflict with Module1.data

    class Module3(Module):
        data1: In[Data1]
        data2: In[Data2]

    # Without remapping, should raise conflict error
    blueprint_set = autoconnect(
        Module1.blueprint(), Module2.blueprint(), Module3.blueprint()
    ).solidify()

    try:
        verify_no_name_conflicts(blueprint_set)
        pytest.fail("Expected ValueError due to conflict")
    except ValueError as e:
        assert "'data' has conflicting types" in str(e)

    # With remapping to resolve the conflict
    blueprint_set_remapped = (
        autoconnect(Module1.blueprint(), Module2.blueprint(), Module3.blueprint())
        .solidify()
        .remappings(
            [
                (Module1, "data", "data1"),
                (Module2, "data", "data2"),
            ]
        )
    )

    # Should not raise any exception after remapping
    verify_no_name_conflicts(blueprint_set_remapped)


def test_remapping() -> None:
    """Test that remapping streams works correctly."""

    # Create blueprint with remapping
    blueprint_set = (
        autoconnect(
            SourceModule.blueprint(),
            TargetModule.blueprint(),
        )
        .solidify()
        .remappings(
            [
                (SourceModule, "color_image", "remapped_data"),
            ]
        )
    )

    # Verify remappings are stored correctly, keyed by instance name.
    assert (SourceModule.name, "color_image") in blueprint_set.remapping_map
    assert blueprint_set.remapping_map[(SourceModule.name, "color_image")] == "remapped_data"

    # Verify that remapped names are used in name resolution
    all_names = stream_name_types(blueprint_set)
    assert ("remapped_data", Data1) in all_names
    # The original name shouldn't be in the name types since it's remapped
    assert ("color_image", Data1) not in all_names

    # Build and verify streams work
    coordinator = _build_without_rerun(blueprint_set)

    try:
        source_instance = coordinator.get_instance(SourceModule)
        target_instance = coordinator.get_instance(TargetModule)

        assert source_instance is not None
        assert target_instance is not None

        # Both should have transports set
        assert source_instance.color_image.transport is not None
        assert target_instance.remapped_data.transport is not None

        # They should be using the same transport (connected)
        assert (
            source_instance.color_image.transport.topic
            == target_instance.remapped_data.transport.topic
        )

        # The topic should be the remapped name, spelled for the active backend.
        assert target_instance.remapped_data.transport.topic == transport_topic("/remapped_data")

    finally:
        coordinator.stop()


def test_future_annotations_autoconnect() -> None:
    """Test that autoconnect works with modules using `from __future__ import annotations`."""

    blueprint_set = autoconnect(FutureModuleOut.blueprint(), FutureModuleIn.blueprint())

    coordinator = _build_without_rerun(blueprint_set)

    try:
        out_instance = coordinator.get_instance(FutureModuleOut)
        in_instance = coordinator.get_instance(FutureModuleIn)

        assert out_instance is not None
        assert in_instance is not None

        # Both should have transports set
        assert out_instance.data.transport is not None
        assert in_instance.data.transport is not None

        # They should be connected via the same transport
        assert out_instance.data.transport.topic == in_instance.data.transport.topic

    finally:
        coordinator.stop()


def test_module_ref_direct() -> None:
    coordinator = _build_without_rerun(
        autoconnect(
            Calculator1.blueprint(),
            Mod1.blueprint(),
        )
    )

    try:
        mod1 = coordinator.get_instance(Mod1)
        assert mod1 is not None
        assert mod1.calc.compute1(2, 3) == 5
        assert mod1.calc.compute2(1.5, 2.5) == 4.0
    finally:
        coordinator.stop()


def test_module_ref_direct_accepts_a_subclass_provider() -> None:
    # A deployment may swap in a subclass to add per-instance ports. Matching
    # the ref by exact class identity would leave Mod1.calc set to None, with
    # no error at wiring time and an AttributeError at first use.
    coordinator = _build_without_rerun(
        autoconnect(
            Calculator1WithPort.blueprint(),
            Mod1.blueprint(),
        )
    )

    try:
        mod1 = coordinator.get_instance(Mod1)
        assert mod1 is not None
        assert mod1.calc is not None
        assert mod1.calc.compute1(2, 3) == 5
        assert mod1.calc.compute2(1.5, 2.5) == 4.0
    finally:
        coordinator.stop()


def test_module_ref_spec() -> None:
    coordinator = _build_without_rerun(
        autoconnect(
            Calculator1.blueprint(),
            Mod2.blueprint(),
        )
    )

    try:
        mod2 = coordinator.get_instance(Mod2)
        assert mod2 is not None
        assert mod2.calc.compute1(4, 5) == 9
        assert mod2.calc.compute2(3.0, 0.5) == 3.5
    finally:
        coordinator.stop()


def test_disabled_modules_are_skipped_during_build() -> None:
    blueprint_set = autoconnect(
        ModuleA.blueprint(), ModuleB.blueprint(), ModuleC.blueprint()
    ).disabled_modules(ModuleC)

    coordinator = _build_without_rerun(blueprint_set)

    try:
        assert coordinator.get_instance(ModuleA) is not None
        assert coordinator.get_instance(ModuleB) is not None

        assert coordinator.get_instance(ModuleC) is None
    finally:
        coordinator.stop()


def test_disabled_module_ref_gets_noop_proxy() -> None:
    blueprint_set = autoconnect(
        Calculator1.blueprint(),
        Mod2.blueprint(),
    ).disabled_modules(Calculator1)

    coordinator = _build_without_rerun(blueprint_set)

    try:
        mod2 = coordinator.get_instance(Mod2)
        assert mod2 is not None
        # The proxy should be a _DisabledModuleProxy, not a real Calculator.
        assert isinstance(mod2.calc, DisabledModuleProxy)
        # Calling methods on it should return None (no-op).
        assert mod2.calc.compute1(1, 2) is None
    finally:
        coordinator.stop()


def test_module_ref_remap_ambiguous() -> None:
    coordinator = _build_without_rerun(
        autoconnect(
            Calculator1.blueprint(),
            Calculator2.blueprint(),
            Mod2.blueprint(),
        ).remappings(
            [
                (Mod2, "calc", Calculator1),
            ]
        )
    )

    try:
        mod2 = coordinator.get_instance(Mod2)
        assert mod2 is not None
        assert mod2.calc.compute1(2, 3) == 5
        assert mod2.calc.compute2(2.0, 3.0) == 5.0
    finally:
        coordinator.stop()


def test_load_blueprint_basic(dynamic_coordinator) -> None:
    """load_blueprint deploys, wires and starts modules the same way build() does."""
    bp = autoconnect(
        ModuleA.blueprint(),
        ChoiceAtom(
            name="Consumers",
            default="enabled",
            choices={
                "enabled": autoconnect(ModuleB.blueprint(), ModuleC.blueprint()),
                "disabled": autoconnect(),
            },
        ),
    )
    dynamic_coordinator.load_blueprint(bp)

    assert dynamic_coordinator.get_instance(ModuleA) is not None
    assert dynamic_coordinator.get_instance(ModuleB) is not None
    assert dynamic_coordinator.get_instance(ModuleC) is not None

    a = dynamic_coordinator.get_instance(ModuleA)
    b = dynamic_coordinator.get_instance(ModuleB)
    c = dynamic_coordinator.get_instance(ModuleC)

    # Streams wired.
    assert a.data1.transport is not None
    assert b.data1.transport is not None
    assert a.data1.transport.topic == b.data1.transport.topic
    assert b.data3.transport.topic == c.data3.transport.topic

    # Module ref wired.
    assert b.what_is_as_name() == "A, Module A"


def test_load_blueprint_twice(dynamic_coordinator) -> None:
    """Two sequential load_blueprint calls share transports for matching streams."""
    dynamic_coordinator.load_blueprint(ModuleA.blueprint())
    dynamic_coordinator.load_blueprint(autoconnect(ModuleB.blueprint(), ModuleC.blueprint()))

    a = dynamic_coordinator.get_instance(ModuleA)
    b = dynamic_coordinator.get_instance(ModuleB)
    c = dynamic_coordinator.get_instance(ModuleC)

    assert a is not None
    assert b is not None
    assert c is not None

    # A's Out[Data1] and B's In[Data1] should share a transport.
    assert a.data1.transport.topic == b.data1.transport.topic
    assert a.data2.transport.topic == b.data2.transport.topic
    assert b.data3.transport.topic == c.data3.transport.topic


def test_transport_observer_visits_existing_and_new_streams_once(dynamic_coordinator) -> None:
    dynamic_coordinator.load_module(ModuleA)
    seen: list[str] = []
    with pytest.raises(RuntimeError, match="leave recording"):
        with dynamic_coordinator.observe_transports(
            lambda name, stream_type, transport: seen.append(name)
        ):
            dynamic_coordinator.load_module(ModuleB)
            raise RuntimeError("leave recording")

    dynamic_coordinator.load_module(SourceModule)
    assert sorted(seen) == ["data1", "data2", "data3"]


def test_load_module_convenience(dynamic_coordinator) -> None:
    """load_module is a shorthand for load_blueprint(cls.blueprint())."""
    dynamic_coordinator.load_module(ModuleA)
    assert dynamic_coordinator.get_instance(ModuleA) is not None
    assert dynamic_coordinator.get_instance(ModuleA).data1.transport is not None


def test_load_blueprint_module_ref_to_existing(dynamic_coordinator) -> None:
    """A module loaded in a second blueprint can reference one from the first."""
    dynamic_coordinator.load_blueprint(Calculator1.blueprint())
    dynamic_coordinator.load_blueprint(Mod2.blueprint())

    mod2 = dynamic_coordinator.get_instance(Mod2)
    assert mod2 is not None
    assert mod2.calc.compute1(2, 3) == 5
    assert mod2.calc.compute2(1.5, 2.5) == 4.0


def test_load_blueprint_conflict_with_existing() -> None:
    """Loading a blueprint whose stream name clashes (different type) raises ValueError."""
    from dimos.core.transport import pLCMTransport

    registry: dict[tuple[str, type], object] = {("data1", Data1): pLCMTransport("/data1")}

    class ConflictModule(Module):
        data1: In[Data2]  # same name, different type

    bp = ConflictModule.blueprint()
    with pytest.raises(ValueError, match="data1"):
        _verify_no_conflicts_with_existing(bp, registry)


def test_load_blueprint_duplicate_module_raises(dynamic_coordinator) -> None:
    """Loading a module that is already deployed raises ValueError."""
    dynamic_coordinator.load_blueprint(ModuleA.blueprint())
    with pytest.raises(ValueError, match="already deployed"):
        dynamic_coordinator.load_blueprint(ModuleA.blueprint())


class ModWithOptionalRef(Module):
    stream1: In[Image]
    calc: CalculatorSpec | None = None

    @rpc
    def start(self) -> None: ...

    @rpc
    def stop(self) -> None: ...


@pytest.fixture
def build_coordinator():
    coordinators = []

    def _build(blueprint):
        c = _build_without_rerun(blueprint)
        coordinators.append(c)
        return c

    yield _build

    for c in reversed(coordinators):
        c.stop()


@pytest.fixture
def dynamic_coordinator():
    mc = ModuleCoordinator(g=GlobalConfig(n_workers=0, viewer="none"))
    mc.start()
    yield mc
    mc.stop()


@pytest.fixture
def default_choice_coordinator():
    blueprint = autoconnect(
        ModuleA.blueprint().global_config(n_workers=1, viewer="none"),
        ChoiceAtom(
            name="Consumer",
            default="with_rpc",
            choices={"with_rpc": ModuleB.blueprint(), "without_rpc": ModuleC.blueprint()},
        ),
    )
    coordinator = ModuleCoordinator.build(blueprint)
    yield coordinator
    coordinator.stop()


def test_build_resolves_metablueprint_defaults(default_choice_coordinator) -> None:
    assert set(default_choice_coordinator.list_module_names()) == {"ModuleA", "ModuleB"}
    assert default_choice_coordinator.get_instance(ModuleB).what_is_as_name() == "A, Module A"


def test_build_rejects_missing_choices_before_starting(mocker) -> None:
    start = mocker.patch.object(ModuleCoordinator, "start")
    blueprint = autoconnect(ChoiceAtom(name="Required", choices={"a": ModuleA.blueprint()}))

    with pytest.raises(ChoiceResolutionError, match="Required.*required"):
        ModuleCoordinator.build(blueprint)

    start.assert_not_called()


def test_optional_module_ref_with_provider(build_coordinator) -> None:
    """An optional ref resolves normally when a provider is present."""
    coordinator = build_coordinator(
        autoconnect(
            Calculator1.blueprint(),
            ModWithOptionalRef.blueprint(),
        ),
    )

    mod = coordinator.get_instance(ModWithOptionalRef)
    assert mod is not None
    assert mod.calc.compute1(2, 3) == 5


def test_optional_module_ref_without_provider(build_coordinator) -> None:
    """An optional ref is silently skipped when no provider is in the blueprint."""
    coordinator = build_coordinator(ModWithOptionalRef.blueprint())

    mod = coordinator.get_instance(ModWithOptionalRef)
    assert mod is not None


def test_build_with_explicit_instance_name(build_coordinator) -> None:
    """A blueprint-supplied instance_name is used for deployment and wiring."""
    coordinator = build_coordinator(
        autoconnect(
            ModuleA.blueprint(instance_name="custom/modulea"),
            ModuleB.blueprint(),
        )
    )

    module_a = coordinator.get_instance("custom/modulea")
    module_b = coordinator.get_instance(ModuleB)
    assert module_a is not None
    assert module_b is not None
    assert module_a.data1.transport.topic == module_b.data1.transport.topic
    assert module_b.what_is_as_name() == "A, Module A"


def test_build_calls_remote_module_reference_over_zenoh() -> None:
    rpc_name = "runs/run-1/hosts/host-a/modules/modulea"
    provider_blueprint = ModuleA.blueprint(rpc_name=rpc_name)
    provider_config = BlueprintConfigParser(provider_blueprint).parse(
        environ={},
        overrides={"g": {"n_workers": 1, "transport": "zenoh", "viewer": "none"}},
    )
    consumer_blueprint = ModuleB.blueprint()
    consumer_config = BlueprintConfigParser(consumer_blueprint).parse(
        environ={},
        overrides={"g": {"n_workers": 1, "transport": "zenoh", "viewer": "none"}},
    )

    provider = ModuleCoordinator.build(
        provider_blueprint, provider_config, module_rpc_namespace="runs/run-1/hosts/host-a/modules"
    )
    consumer = ModuleCoordinator.build(
        consumer_blueprint,
        consumer_config,
        remote_module_refs={("moduleb", "module_a"): (ModuleA, rpc_name)},
    )

    try:
        module_b = consumer.get_instance(ModuleB)
        assert module_b is not None
        assert module_b.module_a_rpc_name() == rpc_name
        assert module_b.what_is_as_name() == "A, Module A"
    finally:
        consumer.stop()
        provider.stop()


def test_load_blueprint_auto_scales_empty_pool(dynamic_coordinator) -> None:
    """A coordinator with 0 initial workers auto-adds workers on load_blueprint."""
    dynamic_coordinator.load_blueprint(ModuleA.blueprint())
    assert dynamic_coordinator.get_instance(ModuleA) is not None
    assert dynamic_coordinator.get_instance(ModuleA).data1.transport is not None


def test_check_requirements_failure(mocker) -> None:
    """A failing requirement check causes sys.exit."""
    mocker.patch("dimos.core.coordination.module_coordinator.sys.exit", side_effect=SystemExit(1))

    bp = ModuleA.blueprint().requirements(lambda: "missing GPU driver")

    with pytest.raises(SystemExit):
        _check_requirements(bp)


def test_missing_dependency_prevents_worker_and_transport_startup(mocker) -> None:
    mocker.patch.object(ModuleB, "check_dependencies", side_effect=ImportError("install extra"))
    start = mocker.patch.object(ModuleCoordinator, "start")
    transports = mocker.patch("dimos.core.coordination.module_coordinator._materialize_transports")

    with pytest.raises(ImportError, match="install extra"):
        ModuleCoordinator.build(autoconnect(ModuleA.blueprint(), ModuleB.blueprint()))

    start.assert_not_called()
    transports.assert_not_called()


def test_dependency_checks_receive_resolved_config_and_skip_disabled_modules(mocker) -> None:
    check_a = mocker.patch.object(ModuleA, "check_dependencies")
    check_b = mocker.patch.object(ModuleB, "check_dependencies")
    blueprint = (
        autoconnect(ModuleA.blueprint(frame_id="pinned"), ModuleB.blueprint())
        .solidify()
        .disabled_modules(ModuleB)
    )
    parsed = BlueprintConfigParser(blueprint).parse(
        overrides={ModuleA.name: {"frame_id": "overridden"}}, environ={}
    )

    check_module_dependencies(blueprint, parsed)

    assert check_a.call_args.kwargs["frame_id"] == "overridden"
    check_b.assert_not_called()


def test_dynamic_load_checks_dependencies_before_adding_workers(
    dynamic_coordinator, mocker
) -> None:
    mocker.patch.object(ModuleA, "check_dependencies", side_effect=ImportError("install extra"))
    add_workers = mocker.patch.object(WorkerManagerPython, "add_workers")
    transports = mocker.patch("dimos.core.coordination.module_coordinator._materialize_transports")

    with pytest.raises(ImportError, match="install extra"):
        dynamic_coordinator.load_blueprint(ModuleA.blueprint().global_config(n_workers=1))

    add_workers.assert_not_called()
    transports.assert_not_called()


@pytest.mark.parametrize("dedicated", [False, True], ids=["pool-worker", "dedicated-worker"])
def test_module_saved_in_modules_dir_after_start_loads(
    dedicated: bool, tmp_path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr("dimos.core.coordination.module_coordinator.RUNTIME_MODULES_DIR", tmp_path)
    monkeypatch.setattr(sys, "path", list(sys.path))
    coordinator = ModuleCoordinator(g=GlobalConfig(n_workers=1, viewer="none"))
    coordinator.start()
    try:
        package = f"saved_after_start_{'dedicated' if dedicated else 'pool'}"
        (tmp_path / package).mkdir()
        (tmp_path / package / "__init__.py").write_text("")
        (tmp_path / package / "greeter.py").write_text(
            "from dimos.core.core import rpc\n"
            "from dimos.core.module import Module\n\n\n"
            "class Greeter(Module):\n"
            f"    dedicated_worker = {dedicated}\n\n"
            "    @rpc\n"
            "    def greet(self) -> str:\n"
            "        return 'hello from RUNTIME_MODULES_DIR'\n"
        )
        importlib.invalidate_caches()
        greeter = importlib.import_module(f"{package}.greeter").Greeter

        coordinator.load_module(greeter)

        assert coordinator.get_instance(greeter).greet() == "hello from RUNTIME_MODULES_DIR"
    finally:
        coordinator.stop()


@pytest.mark.parametrize("worker_exited", [False, True], ids=["running-worker", "dead-worker"])
def test_restart_module_basic(dynamic_coordinator, worker_exited) -> None:
    """restart_module replaces the deployed proxy with a fresh one."""
    dynamic_coordinator.load_module(ModuleA)
    old_proxy = dynamic_coordinator.get_instance(ModuleA)
    assert old_proxy is not None

    worker = dynamic_coordinator._managers["python"].workers[0]
    if worker_exited:
        worker._process.terminate()
        worker._process.join(timeout=5)
    assert worker.has_exited is worker_exited

    new_proxy = dynamic_coordinator.restart_module(ModuleA, reload_source=False)

    assert new_proxy is not None
    assert new_proxy is not old_proxy
    assert dynamic_coordinator.get_instance(ModuleA) is new_proxy
    assert new_proxy.get_name() == "A, Module A"


def test_restart_module_aborts_when_undeploy_fails(
    dynamic_coordinator: ModuleCoordinator, mocker: MockerFixture
) -> None:
    dynamic_coordinator.load_blueprint(autoconnect(ModuleA.blueprint(), ModuleB.blueprint()))
    old_proxy = dynamic_coordinator.get_instance(ModuleA)
    consumer = dynamic_coordinator.get_instance(ModuleB)
    assert old_proxy is not None
    assert consumer is not None
    undeploy = mocker.patch.object(
        WorkerManagerPython, "undeploy", side_effect=RuntimeError("stop failed")
    )
    deploy_fresh = mocker.spy(WorkerManagerPython, "deploy_fresh")
    close_client = mocker.spy(old_proxy, "stop_rpc_client")

    with pytest.raises(RuntimeError, match="stop failed"):
        dynamic_coordinator.restart_module(ModuleA, reload_source=False)

    deploy_fresh.assert_not_called()
    close_client.assert_not_called()
    assert dynamic_coordinator.get_instance(ModuleA) is old_proxy
    assert consumer.what_is_as_name() == "A, Module A"

    mocker.stop(undeploy)
    new_proxy = dynamic_coordinator.restart_module(ModuleA, reload_source=False)

    assert new_proxy is not old_proxy
    assert dynamic_coordinator.get_instance(ModuleA) is new_proxy
    assert consumer.module_a is new_proxy
    assert consumer.data1.transport.topic == new_proxy.data1.transport.topic
    assert consumer.what_is_as_name() == "A, Module A"


def test_restart_module_preserves_stream_wiring(dynamic_coordinator) -> None:
    """Streams stay on the same transport after restart so consumers keep receiving data."""
    dynamic_coordinator.load_blueprint(autoconnect(ModuleA.blueprint(), ModuleC.blueprint()))

    c = dynamic_coordinator.get_instance(ModuleC)
    assert c is not None
    topic_before = c.data3.transport.topic
    registry_before = dynamic_coordinator._transport_registry[("data3", Data3)]

    dynamic_coordinator.restart_module(ModuleC, reload_source=False)

    # Transport in the registry is the same parent-side object.
    assert dynamic_coordinator._transport_registry[("data3", Data3)] is registry_before

    c_after = dynamic_coordinator.get_instance(ModuleC)
    assert c_after is not None
    assert c_after is not c
    # The restarted module's stream is wired to the same topic.
    assert c_after.data3.transport.topic == topic_before


def test_restart_module_rewires_module_refs(dynamic_coordinator) -> None:
    """After restart, modules that reference the restarted class see the new proxy."""
    dynamic_coordinator.load_blueprint(autoconnect(ModuleA.blueprint(), ModuleB.blueprint()))

    b = dynamic_coordinator.get_instance(ModuleB)
    assert b is not None
    assert b.what_is_as_name() == "A, Module A"

    dynamic_coordinator.restart_module(ModuleA, reload_source=False)

    assert b.what_is_as_name() == "A, Module A"


def test_restart_consumer_rewires_outbound_refs(dynamic_coordinator) -> None:
    """Restarting a consumer re-injects its refs to existing target modules."""
    dynamic_coordinator.load_blueprint(autoconnect(ModuleA.blueprint(), ModuleB.blueprint()))

    dynamic_coordinator.restart_module(ModuleB, reload_source=False)

    b_after = dynamic_coordinator.get_instance(ModuleB)
    assert b_after is not None
    # The new ModuleB must still reach ModuleA through its outbound module_ref.
    assert b_after.what_is_as_name() == "A, Module A"


def test_restart_module_shuts_down_empty_worker(dynamic_coordinator) -> None:
    """Restart shuts down the old worker (when empty) and spawns a new one."""

    dynamic_coordinator.load_module(ModuleA)
    python_wm = dynamic_coordinator._managers["python"]
    assert isinstance(python_wm, WorkerManagerPython)

    old_worker_ids = {w.worker_id for w in python_wm.workers}
    assert len(old_worker_ids) == 1

    dynamic_coordinator.restart_module(ModuleA, reload_source=False)

    new_worker_ids = {w.worker_id for w in python_wm.workers}
    assert len(new_worker_ids) == 1
    assert new_worker_ids.isdisjoint(old_worker_ids)


def test_restart_module_calls_importlib_reload(dynamic_coordinator, mocker) -> None:
    """reload_source=True invokes importlib.reload on the module's source file."""
    dynamic_coordinator.load_module(ModuleA)

    # Stub reload so it's a no-op. Actually reloading this test module would
    # re-execute test definitions and corrupt later tests.
    mock_reload = mocker.patch(
        "dimos.core.coordination.module_coordinator.importlib.reload",
        side_effect=lambda m: m,
    )

    dynamic_coordinator.restart_module(ModuleA, reload_source=True)

    mock_reload.assert_called_once()
    reloaded_module = mock_reload.call_args.args[0]
    assert reloaded_module.__name__ == ModuleA.__module__


def _mock_reload_producing_new_class(original_class):
    """Return a reload side-effect that replaces the original class with a fresh copy."""
    new_class = type(
        original_class.__name__, original_class.__bases__, dict(original_class.__dict__)
    )
    new_class.__module__ = original_class.__module__
    new_class.__qualname__ = original_class.__qualname__

    def side_effect(mod):
        setattr(mod, original_class.__name__, new_class)
        return mod

    return side_effect, new_class


def test_get_instance_after_reload_restart(dynamic_coordinator, mocker) -> None:
    """get_instance with the original class still works after a reload restart."""
    dynamic_coordinator.load_module(ModuleA)

    side_effect, _new_class = _mock_reload_producing_new_class(ModuleA)
    mocker.patch(
        "dimos.core.coordination.module_coordinator.importlib.reload",
        side_effect=side_effect,
    )

    new_proxy = dynamic_coordinator.restart_module(ModuleA, reload_source=True)

    assert dynamic_coordinator.get_instance(ModuleA) is new_proxy


def test_double_restart_with_reload(dynamic_coordinator, mocker) -> None:
    """A second restart via the original class works after a reload restart."""
    dynamic_coordinator.load_module(ModuleA)

    side_effect1, new_class1 = _mock_reload_producing_new_class(ModuleA)
    mocker.patch(
        "dimos.core.coordination.module_coordinator.importlib.reload",
        side_effect=side_effect1,
    )
    proxy1 = dynamic_coordinator.restart_module(ModuleA, reload_source=True)

    side_effect2, _new_class2 = _mock_reload_producing_new_class(new_class1)
    mocker.patch(
        "dimos.core.coordination.module_coordinator.importlib.reload",
        side_effect=side_effect2,
    )
    proxy2 = dynamic_coordinator.restart_module(ModuleA, reload_source=True)

    assert proxy2 is not proxy1
    assert dynamic_coordinator.get_instance(ModuleA) is proxy2


def test_unload_after_reload_restart(dynamic_coordinator, mocker) -> None:
    """unload_module with the original class works after a reload restart."""
    dynamic_coordinator.load_module(ModuleA)

    side_effect, _new_class = _mock_reload_producing_new_class(ModuleA)
    mocker.patch(
        "dimos.core.coordination.module_coordinator.importlib.reload",
        side_effect=side_effect,
    )
    dynamic_coordinator.restart_module(ModuleA, reload_source=True)

    dynamic_coordinator.unload_module(ModuleA)
    assert dynamic_coordinator.get_instance(ModuleA) is None


class SystemModulesRecorder(Module):
    """Records each module list that the coordinator sends to `on_system_modules`."""

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._lists: list[list[str]] = []

    @rpc
    def on_system_modules(self, modules: list[RPCClient]) -> None:
        self._lists.append(sorted(module.instance_name for module in modules))

    @rpc
    def module_lists(self) -> list[list[str]]:
        return self._lists


def test_unload_module_sends_the_remaining_modules(dynamic_coordinator) -> None:
    """Modules that track the system, such as McpServer, stop seeing an unloaded module."""
    dynamic_coordinator.load_module(SystemModulesRecorder)
    dynamic_coordinator.load_module(ModuleA)
    recorder = dynamic_coordinator.get_instance(SystemModulesRecorder)
    assert recorder.module_lists()[-1] == ["ModuleA", "SystemModulesRecorder"]

    dynamic_coordinator.unload_module(ModuleA)

    assert recorder.module_lists()[-1] == ["SystemModulesRecorder"]


def test_restart_sends_the_module_list_once_the_module_is_back(dynamic_coordinator) -> None:
    dynamic_coordinator.load_module(SystemModulesRecorder)
    dynamic_coordinator.load_module(ModuleA)
    recorder = dynamic_coordinator.get_instance(SystemModulesRecorder)
    sent = len(recorder.module_lists())

    dynamic_coordinator.restart_module(ModuleA, reload_source=False)

    assert recorder.module_lists()[sent:] == [["ModuleA", "SystemModulesRecorder"]]


def test_restart_preserves_remapped_streams(dynamic_coordinator) -> None:
    """Restart reconnects streams that were remapped during initial load."""
    bp = autoconnect(
        SourceModule.blueprint(),
        TargetModule.blueprint(),
    ).remappings(
        [(SourceModule, "color_image", "remapped_data")],
    )
    dynamic_coordinator.load_blueprint(bp)

    target = dynamic_coordinator.get_instance(TargetModule)
    registry_before = dynamic_coordinator._transport_registry[("remapped_data", Data1)]

    dynamic_coordinator.restart_module(SourceModule, reload_source=False)

    # The coordinator-side transport object in the registry is unchanged.
    assert dynamic_coordinator._transport_registry[("remapped_data", Data1)] is registry_before
    # The restarted proxy sees the same topic as the target.
    source_after = dynamic_coordinator.get_instance(SourceModule)
    assert source_after.color_image.transport.topic == target.remapped_data.transport.topic


def test_start_rpc_service_responds_to_ping(dynamic_coordinator) -> None:
    dynamic_coordinator.start_rpc_service()
    client = CoordinatorRPC.connect(timeout=2.0)
    try:
        assert client.call("ping") == "pong"
    finally:
        client.stop()


def test_builds_in_one_process_keep_their_own_rpc_service_setting(build_coordinator) -> None:
    owner = build_coordinator(ModuleA.blueprint().global_config(serve_coordinator_rpc=True))
    companion = build_coordinator(ModuleC.blueprint().global_config(serve_coordinator_rpc=False))

    owner.start_rpc_service()
    companion.start_rpc_service()
    client = CoordinatorRPC.connect(timeout=2.0)
    try:
        assert [module.class_name for module in client.call("list_modules")] == ["ModuleA"]
    finally:
        client.stop()

    # An explicit update to this coordinator still takes effect.
    companion.load_blueprint(Calculator1.blueprint().global_config(serve_coordinator_rpc=True))
    with pytest.raises(RuntimeError, match="another Coordinator service is already running"):
        companion.start_rpc_service()


def test_start_rpc_service_is_idempotent(dynamic_coordinator) -> None:
    dynamic_coordinator.start_rpc_service()
    first_service = dynamic_coordinator._coordinator_rpc

    dynamic_coordinator.start_rpc_service()

    assert dynamic_coordinator._coordinator_rpc is first_service


def test_start_rpc_service_rejects_a_different_name_after_start(dynamic_coordinator) -> None:
    dynamic_coordinator.start_rpc_service(name="test-coordinator")

    with pytest.raises(RuntimeError, match="already running as 'test-coordinator'"):
        dynamic_coordinator.start_rpc_service(name="another-coordinator")


def test_loop_starts_rpc_service_and_stops_on_interrupt(dynamic_coordinator, mocker) -> None:
    start_rpc = mocker.patch.object(dynamic_coordinator, "start_rpc_service")
    stop = mocker.patch.object(dynamic_coordinator, "stop")
    wait = mocker.patch.object(dynamic_coordinator._shutdown_event, "wait")
    wait.side_effect = KeyboardInterrupt

    dynamic_coordinator.loop()

    start_rpc.assert_called_once_with()
    wait.assert_called_once_with()
    stop.assert_called_once_with()


def test_loop_cleans_up_when_a_python_stack_cannot_serve(dynamic_coordinator, mocker) -> None:
    mocker.patch.object(
        dynamic_coordinator, "start_rpc_service", side_effect=RuntimeError("already running")
    )
    stop = mocker.spy(dynamic_coordinator, "stop")

    with pytest.raises(RuntimeError, match="already running"):
        dynamic_coordinator.loop()

    stop.assert_called_once()


def test_list_module_names(dynamic_coordinator) -> None:
    assert dynamic_coordinator.list_module_names() == []
    dynamic_coordinator.load_module(ModuleA)
    dynamic_coordinator.load_module(ModuleC)
    assert set(dynamic_coordinator.list_module_names()) == {"ModuleA", "ModuleC"}


def test_load_blueprint_by_name_uses_shared_resolver(
    monkeypatch: pytest.MonkeyPatch, mocker
) -> None:
    expected_blueprint = ExternalNameLoadModule.blueprint()

    def fake_get_by_name(name: str):
        assert name == "my-test-stack.demo"
        return expected_blueprint

    coordinator = ModuleCoordinator()
    load_blueprint = mocker.patch.object(ModuleCoordinator, "load_blueprint")
    monkeypatch.setattr(resolver, "get_by_name", fake_get_by_name)

    coordinator.load_blueprint_by_name("my-test-stack.demo")

    load_blueprint.assert_called_once_with(expected_blueprint)


class NamedModule(Module):
    @rpc
    def whoami(self) -> str:
        return self.config.instance_name or "default"


def test_deploy_two_instances_of_same_class(dynamic_coordinator) -> None:
    """Two instances of one class get separate RPC topics and coordinator entries."""
    p0 = dynamic_coordinator.deploy(NamedModule, instance_name="robot0/namedmodule")
    p1 = dynamic_coordinator.deploy(NamedModule, instance_name="robot1/namedmodule")

    assert dynamic_coordinator.get_instance("robot0/namedmodule") is p0
    assert dynamic_coordinator.get_instance("robot1/namedmodule") is p1
    with pytest.raises(ValueError, match="Multiple instances"):
        dynamic_coordinator.get_instance(NamedModule)

    assert p0.instance_name == "robot0/namedmodule"
    assert p0.whoami() == "robot0/namedmodule"
    assert p1.whoami() == "robot1/namedmodule"

    assert set(dynamic_coordinator.list_module_names()) == {
        "robot0/namedmodule",
        "robot1/namedmodule",
    }
    descriptors = {d.display_name: d for d in dynamic_coordinator.list_modules()}
    assert descriptors["robot0/namedmodule"].rpc_name == p0.remote_name
    assert descriptors["robot0/namedmodule"].class_name == "NamedModule"


def test_rpc_client_roundtrip_preserves_remote_name(dynamic_coordinator) -> None:
    """Proxies sent into workers (set_module_ref) must keep the instance RPC name."""
    proxy = dynamic_coordinator.deploy(NamedModule, instance_name="robot0/namedmodule")
    restored = decode(encode(proxy))
    try:
        assert restored.actor_instance is None
        assert restored.remote_name == proxy.remote_name
        assert restored.instance_name == "robot0/namedmodule"
        assert restored.whoami() == "robot0/namedmodule"
    finally:
        restored.stop_rpc_client()


def test_spec_config_kwarg_reaches_provider_config() -> None:
    """A config-field kwarg pinned on a WebRTC spec (e.g. robot_type in a hosted
    blueprint) must survive materialization. Regression: the coordinator builds a
    provider config from CLI/env overrides and passes it as config=, which the
    transport's `config or config_cls(**kwargs)` guard would otherwise let win
    unconditionally — silently dropping the spec kwarg."""
    spec = CloudflareTransport.spec("state_reliable", robot_type="go2")
    bp = Blueprint(blueprints=(), transport_map=MappingProxyType({("s", bytes): spec}))
    t = _materialize_transports(bp, {})[("s", bytes)]
    assert t._config.robot_type == "go2"


def test_materialize_transports_deep_merges_sparse_nested_overrides() -> None:
    pinned_credentials = {
        "client_id": "blueprint-client",
        "client_secret": "blueprint-secret",
    }
    spec = NestedConfiguredTransport.spec("events", credentials=pinned_credentials)
    bp = Blueprint(blueprints=(), transport_map=MappingProxyType({("s", bytes): spec}))
    parsed = BlueprintConfigParser(bp).parse(
        [
            "--transports.nestedtransport.credentials.client-id",
            "cli-client",
        ],
        environ={},
    )
    overrides = parsed.transport_overrides()

    transport = _materialize_transports(bp, overrides)[("s", bytes)]

    assert isinstance(transport, NestedConfiguredTransport)
    assert transport._config == NestedTransportConfig(
        credentials=TransportCredentials(
            client_id="cli-client",
            client_secret="blueprint-secret",
        )
    )
    assert pinned_credentials == {
        "client_id": "blueprint-client",
        "client_secret": "blueprint-secret",
    }
    assert overrides == {
        "nestedtransport": {
            "credentials": {
                "client_id": "cli-client",
            }
        }
    }


class IoTfPublisher(Module):
    tf: Out[TFMessage]

    @rpc
    def send(self, child: str) -> None:
        self.tf.publish(TFMessage(Transform(frame_id="world", child_frame_id=child)))


class IoTfEcho(Module):
    tf: IO[TFMessage]
    _seen: list[str] | None = None

    @rpc
    def start(self) -> None:
        self._seen = []
        super().start()

    async def handle_tf(self, msg: TFMessage) -> None:
        assert self._seen is not None
        self._seen.extend(t.child_frame_id for t in msg.transforms)

    @rpc
    def send(self, child: str) -> None:
        self.tf.publish(TFMessage(Transform(frame_id="world", child_frame_id=child)))

    @rpc
    def seen(self) -> list[str]:
        return list(self._seen or [])


class IoTfConsumer(Module):
    tf: In[TFMessage]
    _seen: list[str] | None = None

    @rpc
    def start(self) -> None:
        self._seen = []
        super().start()

    async def handle_tf(self, msg: TFMessage) -> None:
        assert self._seen is not None
        self._seen.extend(t.child_frame_id for t in msg.transforms)

    @rpc
    def seen(self) -> list[str]:
        return list(self._seen or [])


def test_io_port_autoconnects_and_flows_both_ways(wait_until) -> None:
    """An IO port shares the topic with same-named In/Out ports: it hears the
    publisher, its own publishes reach the consumer, and loopback feeds it back
    its own messages."""
    blueprint_set = autoconnect(
        IoTfPublisher.blueprint(), IoTfEcho.blueprint(), IoTfConsumer.blueprint()
    )

    coordinator = _build_without_rerun(blueprint_set)
    try:
        publisher = coordinator.get_instance(IoTfPublisher)
        echo = coordinator.get_instance(IoTfEcho)
        consumer = coordinator.get_instance(IoTfConsumer)

        assert publisher.tf.transport.topic == echo.tf.transport.topic
        assert echo.tf.transport.topic == consumer.tf.transport.topic
        assert "tf" in str(echo.tf.transport.topic)

        publisher.send("from_pub")
        wait_until(lambda: "from_pub" in echo.seen(), timeout=10.0)
        wait_until(lambda: "from_pub" in consumer.seen(), timeout=10.0)

        echo.send("from_echo")
        wait_until(lambda: "from_echo" in consumer.seen(), timeout=10.0)
        wait_until(lambda: "from_echo" in echo.seen(), timeout=10.0)
    finally:
        coordinator.stop()


def test_module_shutdown_only_stops_its_own_coordinator(dynamic_coordinator) -> None:
    module = dynamic_coordinator.deploy(ModuleA)
    with pytest.raises(ValueError, match="different coordinator"):
        dynamic_coordinator.shutdown(requesting_module="runs/other/modules/ModuleA")
    assert not dynamic_coordinator._shutdown_event.is_set()

    dynamic_coordinator.shutdown(requesting_module=module.remote_name)
    assert dynamic_coordinator._shutdown_event.is_set()


def test_shutdown_unblocks_loop(monkeypatch: pytest.MonkeyPatch) -> None:
    """shutdown() (the RPC handler) releases loop(), which stops everything."""
    coordinator = ModuleCoordinator(g=GlobalConfig())
    monkeypatch.setattr(coordinator, "start_rpc_service", lambda: None)
    stopped = threading.Event()
    monkeypatch.setattr(coordinator, "stop", stopped.set)

    looper = threading.Thread(target=coordinator.loop, daemon=True)
    looper.start()
    assert not stopped.wait(0.1)

    coordinator.shutdown()
    looper.join(timeout=5)
    assert not looper.is_alive()
    assert stopped.is_set()


class PlainPingSpec(Spec, Protocol):
    def ping(self) -> str: ...


class PlainPingProvider(Module):
    def ping(self) -> str:  # satisfies the spec structurally, but a proxy cannot call it
        return "pong"


class PlainPingConsumer(Module):
    _provider: PlainPingSpec


def test_spec_provider_without_rpc_fails_to_resolve() -> None:
    blueprint = autoconnect(PlainPingProvider.blueprint(), PlainPingConsumer.blueprint()).solidify()

    with pytest.raises(Exception, match="PlainPingProvider has ping without @rpc"):
        resolve_module_refs(blueprint)


def test_list_streams_keeps_healthy_modules_when_one_is_silent_or_closed() -> None:
    from dimos.core.introspection.module.info import StreamDescriptor

    class Query:
        def __init__(self, answer: Any) -> None:
            self.answer = answer

        def call_with_timeout(self, rpc_timeout: float | None) -> Any:
            if isinstance(self.answer, Exception):
                raise self.answer
            return self.answer

    class Proxy:
        def __init__(self, name: str, answer: Any) -> None:
            self.instance_name = name
            self.get_stream_descriptors = Query(answer)

    healthy = StreamDescriptor("Healthy", "odom", "out", "Odometry", "odom", None, None)
    coordinator = ModuleCoordinator()
    # no public way to deploy a module that never answers, so the fakes go straight in
    coordinator._deployed_modules = {
        "silent": Proxy("silent", TimeoutError("never answered")),
        # a client closed by an unload or restart answers None
        "closed": Proxy("closed", None),
        "healthy": Proxy("healthy", [healthy]),
    }

    assert coordinator.list_streams() == [healthy._replace(module="healthy")]


def test_list_streams_waits_only_once_for_a_module_that_missed_its_answer(
    mocker: MockerFixture,
) -> None:
    from dimos.core.introspection.module.info import StreamDescriptor

    late = StreamDescriptor("Late", "map", "out", "Map", "map", None, None)
    # a listing that waited on the retry would block here for good, so returning at all shows it didn't wait
    mocker.patch("dimos.core.coordination.module_coordinator.STREAM_QUERY_TIMEOUT_S", 3600.0)

    class Query:
        def __init__(self) -> None:
            self.asked = 0
            self.answering = False
            self.retry_held = threading.Event()

        def call_with_timeout(self, rpc_timeout: float | None) -> Any:
            self.asked += 1
            if self.asked == 2:
                self.retry_held.wait()
            if not self.answering:
                raise TimeoutError("never answered")
            return [late]

    class Proxy:
        def __init__(self) -> None:
            self.instance_name = "late"
            self.get_stream_descriptors = Query()

    proxy = Proxy()
    query = proxy.get_stream_descriptors
    coordinator = ModuleCoordinator()
    # no public way to deploy a module that never answers, so the fake goes straight in
    coordinator._deployed_modules = {"late": proxy}

    # the first listing waits for it and it misses
    assert coordinator.list_streams() == []
    # the next asks again and returns while that retry is still held
    assert coordinator.list_streams() == []
    # once it answers, a later listing includes the retry's answer without waiting again
    query.answering = True
    query.retry_held.set()
    wait([coordinator._stream_queries[proxy]])
    assert coordinator.list_streams() == [late._replace(module="late")]
    assert query.asked == 2


def test_overlapping_listings_both_wait_for_a_module_still_within_its_deadline(
    mocker: MockerFixture,
) -> None:
    from dimos.core.coordination import module_coordinator
    from dimos.core.introspection.module.info import StreamDescriptor

    slow = StreamDescriptor("Slow", "map", "out", "Map", "map", None, None)
    asked = threading.Event()
    release = threading.Event()
    second_waiting = threading.Event()
    # a deadline no listing reaches, so both can only return once the query answers
    mocker.patch.object(module_coordinator, "STREAM_QUERY_TIMEOUT_S", 3600.0)
    real_wait = module_coordinator.wait
    waits: list[object] = []

    def noted_wait(futures: Any, timeout: float | None = None) -> Any:
        waits.append(set(futures))
        if len(waits) == 2:
            second_waiting.set()
        return real_wait(futures, timeout=timeout)

    mocker.patch.object(module_coordinator, "wait", noted_wait)

    class Query:
        def __init__(self) -> None:
            self.calls = 0

        def call_with_timeout(self, rpc_timeout: float | None) -> Any:
            self.calls += 1
            asked.set()
            release.wait()
            return [slow]

    class Proxy:
        def __init__(self) -> None:
            self.instance_name = "slow"
            self.get_stream_descriptors = Query()

    proxy = Proxy()
    coordinator = ModuleCoordinator()
    # no public way to deploy a module that answers on cue, so the fake goes straight in
    coordinator._deployed_modules = {"slow": proxy}
    listings: list[list[StreamDescriptor]] = []
    first = threading.Thread(target=lambda: listings.append(coordinator.list_streams()))
    first.start()
    asked.wait()
    second = threading.Thread(target=lambda: listings.append(coordinator.list_streams()))
    second.start()
    # the second listing is waiting, on the very query the first one started
    second_waiting.wait()
    release.set()
    first.join()
    second.join()
    assert waits[0] == waits[1]
    assert proxy.get_stream_descriptors.calls == 1
    assert listings == [[slow._replace(module="slow")]] * 2


@pytest.mark.parametrize(
    ("n_workers", "zenoh_connect"),
    [(2, ""), (2, " , "), (0, "")],
    ids=["multi-worker", "blank-connect", "zero-workers-with-module"],
)
def test_build_rejects_unreachable_zenoh_peer_discovery_before_starting(
    mocker: MockerFixture, n_workers: int, zenoh_connect: str
) -> None:
    from dimos.core.global_config import global_config

    start = mocker.patch.object(ModuleCoordinator, "start")
    previous_multicast = global_config.zenoh_multicast
    blueprint = autoconnect(ModuleA.blueprint()).global_config(
        transport="zenoh",
        n_workers=n_workers,
        zenoh_mode="peer",
        zenoh_multicast=False,
        zenoh_gossip=True,
        zenoh_connect=zenoh_connect,
        robot_ip=None,
        robot_ips=None,
    )

    with pytest.raises(ValueError, match="zenoh_multicast=False"):
        ModuleCoordinator.build(blueprint)

    start.assert_not_called()
    assert global_config.zenoh_multicast is previous_multicast


def test_start_allows_idle_pool_and_deploy_rejects_unreachable_zenoh_peer_discovery(
    mocker: MockerFixture,
) -> None:
    coordinator = ModuleCoordinator(
        g=GlobalConfig(
            transport="zenoh",
            n_workers=1,
            zenoh_mode="peer",
            zenoh_multicast=False,
            zenoh_gossip=True,
            zenoh_connect="",
            robot_ip=None,
            robot_ips=None,
            viewer="none",
        )
    )
    manager_start = mocker.patch.object(coordinator._managers["python"], "start")
    manager_deploy = mocker.patch.object(coordinator._managers["python"], "deploy")

    coordinator.start()
    manager_start.assert_called_once()

    with pytest.raises(ValueError, match="zenoh_multicast=False"):
        coordinator.deploy(ModuleA, coordinator._global_config)

    manager_deploy.assert_not_called()


def test_load_blueprint_rejects_unreachable_zenoh_peer_discovery_without_mutating_config(
    mocker: MockerFixture,
) -> None:
    coordinator = ModuleCoordinator(
        g=GlobalConfig(
            n_workers=0,
            viewer="none",
            zenoh_multicast=True,
            serve_coordinator_rpc=True,
        )
    )
    coordinator.start()
    add_workers = mocker.patch.object(coordinator._managers["python"], "add_workers")
    blueprint = autoconnect(ModuleA.blueprint()).global_config(
        transport="zenoh",
        n_workers=1,
        zenoh_mode="peer",
        zenoh_multicast=False,
        zenoh_gossip=True,
        zenoh_connect="",
        serve_coordinator_rpc=False,
        robot_ip=None,
        robot_ips=None,
    )

    try:
        with pytest.raises(ValueError, match="zenoh_multicast=False"):
            coordinator.load_blueprint(blueprint)
        add_workers.assert_not_called()
        assert coordinator._global_config.zenoh_multicast is True
        assert coordinator._serve_coordinator_rpc is True
    finally:
        coordinator.stop()


def test_load_empty_blueprint_allows_multicast_off_with_negative_workers() -> None:
    coordinator = ModuleCoordinator(g=GlobalConfig(n_workers=0, viewer="none"))
    coordinator.start()
    empty_blueprint = autoconnect().global_config(
        transport="zenoh",
        n_workers=-1,
        zenoh_mode="peer",
        zenoh_multicast=False,
        zenoh_connect="",
        robot_ip=None,
        robot_ips=None,
    )

    try:
        coordinator.load_blueprint(empty_blueprint)
    finally:
        coordinator.stop()


def test_empty_blueprint_rejects_unreachable_zenoh_when_modules_are_deployed() -> None:
    coordinator = ModuleCoordinator(
        g=GlobalConfig(n_workers=0, viewer="none", zenoh_multicast=True)
    )
    coordinator.start()
    coordinator._deployed_modules["ModuleA"] = mocker_proxy = object()  # type: ignore[assignment]
    empty_blueprint = autoconnect().global_config(
        transport="zenoh",
        zenoh_mode="peer",
        zenoh_multicast=False,
        zenoh_connect="",
        robot_ip=None,
        robot_ips=None,
    )

    try:
        with pytest.raises(ValueError, match="zenoh_multicast=False"):
            coordinator.load_blueprint(empty_blueprint)
        assert coordinator._global_config.zenoh_multicast is True
        assert coordinator._deployed_modules["ModuleA"] is mocker_proxy
    finally:
        coordinator._deployed_modules.clear()
        coordinator.stop()


def test_restart_module_rejects_unreachable_zenoh_before_unloading(mocker: MockerFixture) -> None:
    coordinator = ModuleCoordinator(
        g=GlobalConfig(
            transport="zenoh",
            n_workers=0,
            zenoh_mode="peer",
            zenoh_multicast=False,
            zenoh_connect="",
            robot_ip=None,
            robot_ips=None,
            viewer="none",
        )
    )
    coordinator._deployed_modules["ModuleA"] = object()  # type: ignore[assignment]
    coordinator._instance_classes["ModuleA"] = ModuleA
    unload = mocker.patch.object(coordinator, "_unload_module")

    with pytest.raises(ValueError, match="zenoh_multicast=False"):
        coordinator.restart_module("ModuleA", reload_source=False)

    unload.assert_not_called()


@pytest.mark.parametrize(
    ("kwargs", "has_modules"),
    [
        ({"transport": "zenoh", "zenoh_multicast": True, "zenoh_connect": ""}, True),
        (
            {
                "transport": "zenoh",
                "zenoh_multicast": False,
                "zenoh_connect": "tcp/127.0.0.1:7447",
            },
            True,
        ),
        (
            {
                "transport": "zenoh",
                "zenoh_multicast": False,
                "zenoh_connect": "",
                "robot_ip": "192.168.1.10",
            },
            True,
        ),
        (
            {
                "transport": "zenoh",
                "zenoh_multicast": False,
                "zenoh_connect": "",
                "robot_ips": "192.168.1.10,192.168.1.11",
            },
            True,
        ),
        (
            {
                "transport": "zenoh",
                "zenoh_mode": "client",
                "zenoh_multicast": False,
                "zenoh_connect": "",
            },
            True,
        ),
        ({"transport": "lcm", "zenoh_multicast": False, "zenoh_connect": ""}, True),
        ({"transport": "zenoh", "zenoh_multicast": False, "zenoh_connect": ""}, False),
    ],
    ids=[
        "multicast-enabled",
        "explicit-connect",
        "robot-ip",
        "robot-ips",
        "client-mode",
        "lcm-transport",
        "no-modules",
    ],
)
def test_validate_zenoh_discovery_allows_reachable_or_empty_configs(
    kwargs: dict[str, Any], has_modules: bool
) -> None:
    defaults: dict[str, Any] = {"viewer": "none", "robot_ip": None, "robot_ips": None}
    cfg = GlobalConfig(**(defaults | kwargs))
    _validate_zenoh_discovery(cfg, has_modules=has_modules)
