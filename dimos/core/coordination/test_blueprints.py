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


from types import MappingProxyType
from typing import Any, Protocol

import pytest

from dimos.core._test_future_annotations_helper import (
    FutureData,
    FutureModuleIn,
    FutureModuleOut,
)
from dimos.core.coordination.blueprint_config.errors import BlueprintConfigError
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import (
    Blueprint,
    BlueprintAtom,
    DisabledModuleProxy,
    HostedPlacement,
    ModuleRef,
    StreamRef,
    autoconnect,
)
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.core.transport import LCMTransport
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.protocol.encode.cbor import decode, encode
from dimos.protocol.service.system_configurator.clock_sync import ClockSyncConfigurator
from dimos.spec.utils import Spec


class Scratch:
    pass


class Petting:
    pass


class CatModule(Module):
    pet_cat: In[Petting]
    scratches: Out[Scratch]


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


def test_get_connection_set() -> None:
    assert BlueprintAtom.create(CatModule, kwargs={"k": "v"}) == BlueprintAtom(
        module=CatModule,
        streams=(
            StreamRef(name="pet_cat", type=Petting, direction="in"),
            StreamRef(name="scratches", type=Scratch, direction="out"),
        ),
        module_refs=(),
        kwargs={"k": "v"},
    )


def test_autoconnect() -> None:
    blueprint_set = autoconnect(ModuleA.blueprint(), ModuleB.blueprint()).solidify()

    assert blueprint_set == Blueprint(
        blueprints=(
            BlueprintAtom(
                module=ModuleA,
                streams=(
                    StreamRef(name="data1", type=Data1, direction="out"),
                    StreamRef(name="data2", type=Data2, direction="out"),
                ),
                module_refs=(),
                kwargs={},
            ),
            BlueprintAtom(
                module=ModuleB,
                streams=(
                    StreamRef(name="data1", type=Data1, direction="in"),
                    StreamRef(name="data2", type=Data2, direction="in"),
                    StreamRef(name="data3", type=Data3, direction="out"),
                ),
                module_refs=(ModuleRef(name="module_a", spec=ModuleA),),
                kwargs={},
            ),
        )
    )


def test_config_rejects_unknown_fields_and_sections() -> None:
    blueprint = autoconnect(ModuleA.blueprint(), ModuleB.blueprint()).solidify()
    parser = BlueprintConfigParser(blueprint)

    with pytest.raises(BlueprintConfigError, match="invalid_key"):
        parser.parse(environ={}, overrides={"modulea": {"invalid_key": 5}})
    with pytest.raises(BlueprintConfigError, match="Unknown configuration section"):
        parser.parse(environ={}, overrides={"nosuchmodule": {"x": 1}})


def test_transports() -> None:
    custom_transport = LCMTransport("/custom_topic", Data1)
    blueprint_set = (
        autoconnect(ModuleA.blueprint(), ModuleB.blueprint())
        .solidify()
        .transports({("data1", Data1): custom_transport})
    )

    assert ("data1", Data1) in blueprint_set.transport_map
    assert blueprint_set.transport_map[("data1", Data1)] == custom_transport


def test_global_config() -> None:
    blueprint_set = (
        autoconnect(ModuleA.blueprint(), ModuleB.blueprint())
        .solidify()
        .global_config(option1=True, option2=42)
    )

    assert "option1" in blueprint_set.global_config_overrides
    assert blueprint_set.global_config_overrides["option1"] is True
    assert "option2" in blueprint_set.global_config_overrides
    assert blueprint_set.global_config_overrides["option2"] == 42


def test_hosted_marks_a_composed_fragment_without_forwarding_module_kwargs() -> None:
    blueprint = (
        autoconnect(ModuleA.blueprint(), ModuleB.blueprint()).solidify().hosted(tags={"gpu": True})
    )

    assert blueprint.hosted_placements == (
        HostedPlacement(
            module_names=("modulea", "moduleb"),
            tags={"gpu": True},
        ),
    )
    assert all("hosted" not in atom.kwargs for atom in blueprint.blueprints)


def test_autoconnect_preserves_independent_hosted_units() -> None:
    blueprint = autoconnect(
        ModuleA.blueprint().hosted(host="robot-1"),
        ModuleB.blueprint().hosted(),
    ).solidify()

    assert blueprint.hosted_placements == (
        HostedPlacement(module_names=("modulea",), host="robot-1"),
        HostedPlacement(module_names=("moduleb",)),
    )


@pytest.mark.parametrize(
    "minimum", ({"gpu_mem_gb": "11"}, {"gpu_mem_gb": True}, {"": 1}, [("a", 1)])
)
def test_hosted_rejects_a_minimum_that_is_not_numbers(minimum: Any) -> None:
    with pytest.raises(TypeError, match="minimum maps numeric tag names"):
        ModuleA.blueprint().hosted(minimum=minimum)


def test_hosted_keeps_a_minimum_and_refuses_it_with_local() -> None:
    placement = ModuleA.blueprint().hosted(minimum={"bla": 22}).hosted_placements[0]
    assert placement.minimum == {"bla": 22}
    with pytest.raises(ValueError):
        ModuleA.blueprint().hosted(local=True, minimum={"bla": 22})


def test_hosted_tags_are_kept_as_given() -> None:
    placement = (
        ModuleA.blueprint().hosted(tags={"gpu": True, "site": "athens"}).hosted_placements[0]
    )
    assert placement.tags == {"gpu": True, "site": "athens"}


def test_namespace_updates_hosted_placement_names() -> None:
    blueprint = ModuleA.blueprint().hosted(tags={"gpu": True}).namespace("robot0")

    assert blueprint.hosted_placements == (
        HostedPlacement(module_names=("robot0/modulea",), tags={"gpu": True}),
    )


def test_autoconnect_drops_hosted_metadata_from_overridden_module() -> None:
    blueprint = autoconnect(
        ModuleA.blueprint().hosted(tags={"old": True}),
        ModuleA.blueprint(key1="new"),
    ).solidify()

    assert blueprint.hosted_placements == ()


@pytest.mark.parametrize(
    ("module_names", "message"),
    (
        ((), "at least one module"),
        (("modulea", "modulea"), "must be unique"),
    ),
)
def test_hosted_placement_rejects_invalid_module_names(
    module_names: tuple[str, ...],
    message: str,
) -> None:
    with pytest.raises(ValueError, match=message):
        HostedPlacement(module_names=module_names)


def test_blueprint_rejects_hosted_placement_for_unknown_module() -> None:
    atom = ModuleA.blueprint().blueprints[0]

    with pytest.raises(ValueError, match="unknown modules: missing"):
        Blueprint(
            blueprints=(atom,),
            hosted_placements=(HostedPlacement(module_names=("missing",)),),
        )


@pytest.mark.parametrize(
    "kwargs",
    (
        {"host": ""},
        {"local": True, "tags": {"gpu": True}},
        {"local": True, "host": "robot"},
    ),
)
def test_hosted_rejects_invalid_constraints(kwargs: dict[str, Any]) -> None:
    with pytest.raises(ValueError):
        ModuleA.blueprint().hosted(**kwargs)


@pytest.mark.parametrize("tags", ("gpu", {"gpu"}, {"": True}, {"gpu": False}, {"gpu": 1}))
def test_hosted_rejects_tags_that_are_not_true_or_a_value(tags: Any) -> None:
    with pytest.raises(TypeError, match="tags maps tag names"):
        ModuleA.blueprint().hosted(tags=tags)


def test_future_annotations_support() -> None:
    """Test that modules using `from __future__ import annotations` work correctly.

    PEP 563 (future annotations) stores annotations as strings instead of actual types.
    This test verifies that BlueprintAtom.create properly resolves string annotations
    to the actual In/Out types.
    """

    # Test that streams are properly extracted from modules with future annotations
    out_blueprint = BlueprintAtom.create(FutureModuleOut, kwargs={})
    assert len(out_blueprint.streams) == 1
    assert out_blueprint.streams[0] == StreamRef(name="data", type=FutureData, direction="out")

    in_blueprint = BlueprintAtom.create(FutureModuleIn, kwargs={})
    assert len(in_blueprint.streams) == 1
    assert in_blueprint.streams[0] == StreamRef(name="data", type=FutureData, direction="in")


def test_autoconnect_merges_disabled_modules() -> None:
    bp_a = Blueprint(
        blueprints=ModuleA.blueprint().blueprints,
        disabled_modules_tuple=(ModuleA,),
    )
    bp_b = Blueprint(
        blueprints=ModuleB.blueprint().blueprints,
        disabled_modules_tuple=(ModuleB,),
    )

    merged = autoconnect(bp_a, bp_b).solidify()
    assert merged.disabled_modules_tuple == (ModuleA, ModuleB)


class CalcSpec(Spec, Protocol):
    @rpc
    def compute(self, a: int, b: int) -> int: ...


class ModuleWithOptionalRef(Module):
    data1: In[Data1]
    calc: CalcSpec | None = None


def test_optional_module_ref_detected() -> None:
    atom = BlueprintAtom.create(ModuleWithOptionalRef, kwargs={})
    assert len(atom.module_refs) == 1
    ref = atom.module_refs[0]
    assert ref.name == "calc"
    assert ref.optional is True


def test_autoconnect_eliminates_duplicates_keeps_newer() -> None:
    bp1 = Blueprint.create(ModuleA, key1="old")
    bp2 = Blueprint.create(ModuleA, key1="new")

    merged = autoconnect(bp1, bp2).solidify()

    module_a_atoms = [a for a in merged.blueprints if a.module is ModuleA]
    assert len(module_a_atoms) == 1
    assert module_a_atoms[0].kwargs == {"key1": "new"}


def test_disabled_module_proxy_roundtrip() -> None:
    proxy = DisabledModuleProxy("SomeSpec")
    restored = decode(encode(proxy))

    assert repr(restored) == "<DisabledModuleProxy spec=SomeSpec>"
    assert restored.any_method(1, 2, 3) is None


def test_blueprint_roundtrip() -> None:
    blueprint = (
        autoconnect(ModuleA.blueprint(), ModuleB.blueprint())
        .solidify()
        .global_config(option1=True, option2=42)
        .remappings([(ModuleA, "module_a", ModuleB)])
    )

    restored = decode(encode(blueprint))

    assert restored == blueprint
    for name in ("transport_map", "global_config_overrides", "remapping_map"):
        assert isinstance(getattr(restored, name), MappingProxyType)
    assert dict(restored.global_config_overrides) == {"option1": True, "option2": 42}
    assert restored.remapping_map[(ModuleA.name, "module_a")] is ModuleB
    with pytest.raises(TypeError):
        restored.global_config_overrides["x"] = 1


def test_active_blueprints_filters_disabled() -> None:
    blueprint = (
        autoconnect(ModuleA.blueprint(), ModuleB.blueprint()).solidify().disabled_modules(ModuleA)
    )

    active_modules = {bp.module for bp in blueprint.active_blueprints}
    assert ModuleA not in active_modules
    assert ModuleB in active_modules


def test_namespace_prefixes_names_streams_and_frames() -> None:
    blueprint = autoconnect(ModuleA.blueprint(), ModuleB.blueprint()).solidify().namespace("robot0")

    atom_a = next(a for a in blueprint.blueprints if a.module is ModuleA)
    assert atom_a.name == "robot0/modulea"
    assert atom_a.kwargs["instance_name"] == "robot0/modulea"
    # Every stream is remapped under the prefix.
    assert blueprint.remapping_map[("robot0/modulea", "data1")] == "robot0/data1"
    assert blueprint.remapping_map[("robot0/moduleb", "data3")] == "robot0/data3"


def test_namespace_shared_keeps_names_global() -> None:
    blueprint = ModuleA.blueprint().namespace("robot0", shared={"data1"})

    assert ("robot0/modulea", "data1") not in blueprint.remapping_map
    assert blueprint.remapping_map[("robot0/modulea", "data2")] == "robot0/data2"


class TfPublisher(Module):
    tf: Out[TFMessage]
    detected_tf: Out[TFMessage]


def test_namespace_keeps_only_the_tf_stream_global() -> None:
    blueprint = TfPublisher.blueprint().namespace("robot0").namespace("fleet")

    assert ("fleet/robot0/tfpublisher", "tf") not in blueprint.remapping_map
    assert (
        blueprint.remapping_map[("fleet/robot0/tfpublisher", "detected_tf")]
        == "fleet/robot0/detected_tf"
    )

    with_detected = TfPublisher.blueprint().namespace("robot0", shared={"detected_tf"})
    assert ("robot0/tfpublisher", "tf") not in with_detected.remapping_map
    assert ("robot0/tfpublisher", "detected_tf") not in with_detected.remapping_map

    private = TfPublisher.blueprint().namespace("robot0", share_tf=False)
    assert private.remapping_map[("robot0/tfpublisher", "tf")] == "robot0/tf"

    with pytest.raises(ValueError, match="share_tf=False"):
        TfPublisher.blueprint().namespace("robot0", shared={"tf"}, share_tf=False)


def test_namespace_shared_typo_raises() -> None:
    with pytest.raises(ValueError, match="data_typo"):
        ModuleA.blueprint().namespace("robot0", shared={"data_typo"})


def test_namespace_invalid_prefix_raises() -> None:
    with pytest.raises(ValueError, match="Invalid namespace prefix"):
        ModuleA.blueprint().namespace("a/b")


def test_namespace_nesting_composes() -> None:
    blueprint = ModuleA.blueprint().namespace("robot0").namespace("fleet")

    atom = blueprint.blueprints[0]
    assert atom.name == "fleet/robot0/modulea"
    assert blueprint.remapping_map[("fleet/robot0/modulea", "data1")] == "fleet/robot0/data1"


def test_namespace_stacks_user_frame_id_prefix() -> None:
    blueprint = ModuleA.blueprint(frame_id_prefix="custom").namespace("robot0")

    module = ModuleA(**blueprint.blueprints[0].kwargs)
    try:
        assert (module.namespace, module.frame_id_prefix) == ("robot0", "robot0/custom")
    finally:
        module.stop()


def test_namespace_allows_duplicate_module_classes() -> None:
    blueprint = autoconnect(
        ModuleA.blueprint(key1="a").namespace("robot0"),
        ModuleA.blueprint(key1="b").namespace("robot1"),
    ).solidify()

    atoms = [a for a in blueprint.blueprints if a.module is ModuleA]
    assert {a.name for a in atoms} == {"robot0/modulea", "robot1/modulea"}
    # Later-wins dedup still applies per instance name.
    merged = autoconnect(blueprint, ModuleA.blueprint(key1="c").namespace("robot1")).solidify()
    robot1 = next(a for a in merged.blueprints if a.name == "robot1/modulea")
    assert robot1.kwargs["key1"] == "c"


def test_namespace_config_keys_escaped() -> None:
    blueprint = autoconnect(
        ModuleA.blueprint().namespace("robot0"),
        ModuleA.blueprint().namespace("robot1"),
    ).solidify()
    parser = BlueprintConfigParser(blueprint)
    parser.parse(environ={}, overrides={"robot0_modulea": {}, "robot1_modulea": {}})
    with pytest.raises(BlueprintConfigError, match="Unknown configuration section"):
        parser.parse(environ={}, overrides={"robot2_modulea": {}})


def test_explicit_instance_name_sets_blueprint_identity() -> None:
    blueprint = ModuleA.blueprint(instance_name="custom/modulea")

    atom = blueprint.blueprints[0]
    assert atom.name == "custom/modulea"
    assert atom.instance_name == "custom/modulea"


def test_namespace_prefixes_pinned_transports() -> None:
    blueprint = (
        autoconnect(ModuleA.blueprint(), ModuleB.blueprint())
        .solidify()
        .transports({("data1", Data1): LCMTransport("/custom_topic", Data1)})
        .namespace("robot0")
    )

    transport = blueprint.transport_map[("robot0/data1", Data1)]
    assert transport.topic.pattern == "/robot0/custom_topic"
    assert ("data1", Data1) not in blueprint.transport_map


def test_namespace_remappings_by_instance_name() -> None:
    # A remapping added after namespacing can target an instance by name.
    blueprint = (
        autoconnect(
            ModuleA.blueprint().namespace("robot0"),
            ModuleA.blueprint().namespace("robot1"),
        )
        .solidify()
        .remappings([("robot0/modulea", "data1", "special_data")])
    )

    assert blueprint.remapping_map[("robot0/modulea", "data1")] == "special_data"
    # Targeting the class is ambiguous with two instances.
    with pytest.raises(ValueError, match="multiple instances"):
        autoconnect(
            ModuleA.blueprint().namespace("robot0"),
            ModuleA.blueprint().namespace("robot1"),
        ).solidify().remappings([(ModuleA, "data1", "other")])


def _always_ok() -> str | None:
    return None


def test_blueprint_roundtrip_keeps_checks_and_pinned_transports() -> None:
    pinned = LCMTransport("/pinned", Data1)
    try:
        blueprint = (
            autoconnect(ModuleA.blueprint(), ModuleB.blueprint())
            .solidify()
            .transports({("module_a", Data1): pinned})
            .requirements(_always_ok)
            .configurators(ClockSyncConfigurator())
        )

        restored = decode(encode(blueprint))

        assert restored.requirement_checks == (_always_ok,)
        assert type(restored.configurator_checks[0]) is ClockSyncConfigurator
        transport = restored.transport_map[("module_a", Data1)]
        assert type(transport) is LCMTransport
        assert transport.topic.topic == "/pinned"
        assert transport.topic.lcm_type is Data1
        assert [atom.module for atom in restored.blueprints] == [ModuleA, ModuleB]
    finally:
        pinned.stop()


@pytest.mark.parametrize(
    "first, second", [("DIMOS_TRANSPORT", "transport"), ("transport", "DIMOS_TRANSPORT")]
)
def test_later_global_pin_wins_across_aliases(first: str, second: str) -> None:
    base = ModuleA.blueprint().global_config(**{first: "lcm"})
    later = {second: "zenoh"}
    composed = autoconnect(base, ModuleB.blueprint().global_config(**later)).solidify()
    for blueprint in (base.global_config(**later), composed):
        assert dict(blueprint.global_config_overrides) == {"transport": "zenoh"}
        assert (
            BlueprintConfigParser(blueprint).parse(environ={}).global_config["transport"] == "zenoh"
        )


def test_direct_build_uses_restored_global_pins(monkeypatch: pytest.MonkeyPatch) -> None:
    from dimos.core.coordination import module_coordinator
    from dimos.core.global_config import GlobalConfig

    state = ModuleA.blueprint().cbor_encode()
    state["global_config_overrides"] = {"DIMOS_TRANSPORT": "lcm"}
    blueprint = Blueprint.cbor_decode(state)
    monkeypatch.setattr(module_coordinator, "global_config", GlobalConfig())

    class ReachedConstructorError(Exception):
        pass

    def before_runtime(self, *, g, **kwargs):
        assert g.transport == "lcm"
        raise ReachedConstructorError

    monkeypatch.setattr(module_coordinator.ModuleCoordinator, "__init__", before_runtime)
    with pytest.raises(ReachedConstructorError):
        module_coordinator.ModuleCoordinator.build(blueprint)
