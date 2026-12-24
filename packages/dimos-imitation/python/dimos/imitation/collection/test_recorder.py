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

from pathlib import Path
import sys

import pytest

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.worker_manager_python import WorkerManagerPython
from dimos.core.global_config import GlobalConfig, global_config
from dimos.core.module import Module
from dimos.core.native_module import NativeModule
from dimos.core.stream import Out, RemoteIn
from dimos.imitation.collection import recorder as recorder_module
from dimos.imitation.collection.profile import CollectionProfile
from dimos.imitation.collection.recorder import CollectionModuleConfig, collect
from dimos.imitation.dataprep.build import _open_recording
from dimos.imitation.dataprep.schema import FeatureSpec, OutputConfig, RecordingSchema
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.String import String
from dimos.robot.get_all_blueprints import get_by_name
from dimos.utils.data import get_project_root


class _CameraPublisher(Module):
    color_image: Out[Image]


def _profile(camera_count):
    return CollectionProfile(
        metadata={"name": "test", "robot_type": "test"},
        observations={
            **{
                f"images.{i}": FeatureSpec(
                    stream=f"camera_{i}",
                    message_type=Image,
                    field="data",
                    dtype="video",
                    shape=(8, 8, 3),
                    names=["height", "width", "channels"],
                )
                for i in range(camera_count)
            },
            "state": FeatureSpec(
                stream="measured",
                message_type=JointState,
                field="position",
                dtype="float32",
                shape=(1,),
                names=["joint"],
            ),
        },
        actions={
            "action": FeatureSpec(
                stream="measured",
                message_type=JointState,
                field="position",
                dtype="float32",
                shape=(1,),
                names=["joint"],
            )
        },
    )


@pytest.fixture
def recorder(tmp_path):
    profile = _profile(2)
    profile.actions["action"].stream = "commanded"
    atom = collect(
        profile=profile,
        recording=tmp_path / "collection.mcap",
    ).active_blueprints[0]
    instance = atom.module(**atom.kwargs)
    yield instance
    instance.stop()


@pytest.mark.parametrize("count", [1, 2, 4])
def test_factory_exposes_all_typed_inputs_before_autoconnect(count, tmp_path):
    blueprint = collect(profile=_profile(count), recording=tmp_path / "test.mcap")
    stack = (
        autoconnect(
            blueprint,
            *[_CameraPublisher.blueprint(instance_name=f"publisher_{i}") for i in range(count)],
        )
        .solidify()
        .remappings([(f"publisher_{i}", "color_image", f"camera_{i}") for i in range(count)])
    )
    atom = stack.active_blueprints[0]
    assert {s.name: s.type for s in atom.streams if s.name != "tf"} == {
        **{f"camera_{i}": Image for i in range(count)},
        "measured": JointState,
        "status": String,
    }
    assert len([s for s in atom.streams if s.name == "measured"]) == 1
    # Autoconnect groups remapped ports by (name, message type).
    for i in range(count):
        peers = [
            (peer.name, port.direction)
            for peer in stack.active_blueprints
            for port in peer.streams
            if stack.remapping_map.get((peer.name, port.name), port.name) == f"camera_{i}"
            and port.type is Image
        ]
        assert peers == [(atom.name, "in"), (f"publisher_{i}", "out")]


def test_two_shapes_and_recording_paths_have_independent_configuration(tmp_path):
    first = collect(profile=_profile(1), recording=tmp_path / "one.mcap", instance_name="one")
    second = collect(profile=_profile(4), recording=tmp_path / "four.mcap", instance_name="four")
    same_shape = collect(profile=_profile(1), recording=tmp_path / "other.mcap")
    one, four = autoconnect(first, second).solidify().active_blueprints
    assert one.module is same_shape.active_blueprints[0].module
    assert one.module is four.module
    assert {p.name for p in one.streams} != {p.name for p in four.streams}
    assert one.kwargs["recording"] == tmp_path / "one.mcap"
    assert four.kwargs["recording"] == tmp_path / "four.mcap"


def test_recorder_resolves_every_connected_stream(recorder, mocker):
    for name in (
        "camera_0",
        "camera_1",
        "measured",
        "commanded",
        "status",
    ):
        getattr(recorder, name).transport = mocker.MagicMock(channel=f"dimos/{name}")
    assert {s.name: s.codec for s in recorder._stream_specs()} == {
        "camera_0": "jpeg",
        "camera_1": "jpeg",
        "measured": "lcm",
        "commanded": "lcm",
        "status": "json",
    }


def test_missing_input_fails_before_native_process_builds(recorder, mocker):
    build = mocker.patch("dimos.experimental.memory.rust_recorder.NativeModule.build")
    with pytest.raises(ValueError, match="Missing required collection inputs"):
        recorder.build()
    build.assert_not_called()


@pytest.mark.parametrize(
    "stream",
    [
        "status",
        "tf",
        "start",
        "config",
        "rpc",
        "ref",
        "input_types",
        "class",
        "bad-name",
        "_private",
    ],
)
def test_invalid_ports_fail_at_factory_boundary(stream, tmp_path):
    profile = _profile(1)
    profile.observations["images.0"].stream = stream
    with pytest.raises(ValueError, match="reserved"):
        collect(profile=profile, recording=tmp_path / "invalid.mcap")


def test_native_collection_uses_the_recorder_build_directory(recorder, monkeypatch):
    monkeypatch.delenv("DIMOS_NATIVE_DIR", raising=False)
    root = DIMOS_PROJECT_ROOT / "packages/dimos-core/crates/dimos-memory-recorder"
    cwd, executable = recorder.config.resolve_paths()
    assert Path(cwd) == root
    assert Path(executable) == root / "result-streams/bin/dimos-memory-recorder"


@pytest.fixture
def worker_manager():
    manager = WorkerManagerPython(g=GlobalConfig(n_workers=1))
    manager.start()
    yield manager
    manager.stop()


@pytest.fixture
def deployed_recorders(worker_manager):
    proxies = []
    yield proxies
    for proxy in reversed(proxies):
        proxy.stop()


def test_generated_inputs_survive_forkserver_and_fresh_deployment(
    worker_manager,
    deployed_recorders,
    tmp_path,
):
    # Workers predate the class; fork inheritance cannot make this pass.
    assert worker_manager.workers[0].pid is not None
    atom = collect(profile=_profile(3), recording=tmp_path / "worker.mcap").active_blueprints[0]
    first = worker_manager.deploy(
        atom.module, global_config, {**atom.kwargs, "instance_name": "first"}
    )
    deployed_recorders.append(first)
    reloaded = recorder_module.CollectionModule
    fresh = worker_manager.deploy_fresh(
        reloaded, global_config, {**atom.kwargs, "instance_name": "fresh"}
    )
    deployed_recorders.append(fresh)
    for proxy in (first, fresh):
        for name, kind in atom.kwargs["input_types"].items():
            port = getattr(proxy, name)
            assert isinstance(port, RemoteIn)
            assert port.type is kind
    pids = [worker.pid for worker in worker_manager.workers]
    assert len(set(pids)) == 2


def test_unsupported_message_type_is_rejected(tmp_path):
    profile = _profile(1)
    profile.observations["images.0"].message_type = str
    with pytest.raises(TypeError, match="native recording"):
        collect(profile=profile, recording=tmp_path / "invalid.mcap")


def test_local_message_type_is_rejected(tmp_path):
    class LocalMessage:
        pass

    profile = _profile(1)
    profile.observations["images.0"].message_type = LocalMessage
    with pytest.raises(ValueError, match="importable at module level"):
        collect(profile=profile, recording=tmp_path / "invalid.mcap")


def test_run_config_resolves_collection_destination(tmp_path):
    blueprint = collect(profile=_profile(1))
    parser = BlueprintConfigParser(blueprint)
    help_text = parser.format_help()
    assert "--recorder.recording" in help_text
    assert "--recorder.format" in help_text
    assert "recording-schema" not in help_text
    assert "store.path" in help_text
    parsed = parser.parse(
        ["--recorder.recording", str(tmp_path / "session"), "--recorder.format", "sqlite"],
        environ={},
    )
    atom = blueprint.active_blueprints[0]
    recorder = atom.module(**{**atom.kwargs, **parsed.module_kwargs(atom.name)})
    try:
        assert recorder.config.store.path == str(tmp_path / "session" / "recording.db")
        assert recorder._recording_schema.observation["images.0"].stream == "camera_0"
    finally:
        recorder.stop()


def test_default_collection_store_reaches_worker(tmp_path, worker_manager, deployed_recorders):
    directory = tmp_path / "session"
    blueprint = collect(profile=_profile(1))
    parsed = BlueprintConfigParser(blueprint).parse(
        ["--recorder.recording", str(directory)], environ={}
    )
    atom = blueprint.active_blueprints[0]
    proxy = worker_manager.deploy(
        atom.module, global_config, {**atom.kwargs, **parsed.module_kwargs(atom.name)}
    )
    deployed_recorders.append(proxy)
    store = proxy.get_config()["store"]
    assert store["kind"] == "mcap"
    assert store["path"] == str(directory / "recording.mcap")
    assert store["attachments"][0]["path"] == str(directory / "schema.json")


def test_same_ports_keep_independent_dataset_projections(tmp_path):
    first_profile = _profile(1)
    second_profile = _profile(1)
    second_profile.observations["state"].names = ["other_joint"]
    first = collect(profile=first_profile, recording=tmp_path / "first").active_blueprints[0]
    second = collect(profile=second_profile, recording=tmp_path / "second").active_blueprints[0]
    assert first.module is second.module
    assert first.kwargs["recording_schema"].observation["state"].names == ["joint"]
    assert second.kwargs["recording_schema"].observation["state"].names == ["other_joint"]


# bin/native-modules builds the test binary under result.
_RECORDER_DIR = "packages/dimos-core/crates/dimos-memory-recorder"
_RECORDER = "result/bin/dimos-memory-recorder"


@pytest.fixture
def connected_recorder(tmp_path, mocker, monkeypatch):
    # An installed recorder would otherwise run instead of the one built here.
    monkeypatch.delenv("DIMOS_NATIVE_DIR", raising=False)
    if not (get_project_root() / _RECORDER_DIR / _RECORDER).is_file():
        pytest.skip(f"build {_RECORDER} in {_RECORDER_DIR} as described in the recorder README")

    def make(format="mcap", **kwargs):
        atom = collect(
            profile=_profile(2), recording=tmp_path / "session", format=format
        ).active_blueprints[0]
        instance = atom.module(
            **atom.kwargs,
            # The real recorder: build() launches it.
            **{
                "source_dir": _RECORDER_DIR,
                "build_command": None,
                "executable": _RECORDER,
                **kwargs,
            },
        )
        for port, _ in instance.recording_inputs:
            getattr(instance, port).transport = mocker.MagicMock(channel=f"dimos/{port}")
        recorders.append(instance)
        return instance

    recorders = []
    yield make
    for instance in recorders:
        instance.stop()


@pytest.mark.parametrize(
    ("format", "payload"), [("mcap", "recording.mcap"), ("sqlite", "recording.db")]
)
def test_build_saves_portable_schema_before_native_capture(connected_recorder, format, payload):
    recorder = connected_recorder(
        format,
        stream_remapping={"camera_0": "wrist", "status": "episodes"},
    )
    recorder.build()
    directory = recorder.config.recording
    schema = RecordingSchema.model_validate_json((directory / "schema.json").read_text())
    assert schema.payload == payload
    assert schema.observation["images.0"].stream == "wrist"
    assert schema.episodes.status_stream == "episodes"
    assert schema.action["action"].names == ["joint"]
    config = schema.dataprep_config(directory, OutputConfig(path=directory.parent / "dataset"))
    assert config.source == str(directory / payload)
    recorder.start()
    native_config = recorder.config.to_config_dict()
    assert set(native_config) == {"store", "encoding_threads", "streams"}
    store: dict[str, object] = {"kind": format, "path": str(directory / payload)}
    if format == "mcap":
        store["attachments"] = [
            {
                "name": "schema.json",
                "media_type": "application/json",
                "path": str(directory / "schema.json"),
            }
        ]
    assert native_config["store"] == store
    assert native_config["streams"] == [spec.model_dump() for spec in recorder._stream_specs()]

    recorder.stop()
    # Nothing was published, so neither camera gets a stream.
    with _open_recording(directory / payload) as store:
        assert store.list_streams() == []


def test_existing_directory_is_never_overwritten(connected_recorder):
    recorder = connected_recorder()
    recorder.config.recording.mkdir()
    marker = recorder.config.recording / "schema.json"
    marker.write_text("existing")
    with pytest.raises(FileExistsError):
        recorder.build()
    assert marker.read_text() == "existing"


def test_missing_connections_fail_before_build_or_directory_creation(recorder, mocker):
    native_build = mocker.patch.object(NativeModule, "build")
    with pytest.raises(ValueError, match="Missing required collection inputs"):
        recorder.build()
    native_build.assert_not_called()
    assert not recorder.config.recording.exists()


def test_schema_write_failure_prevents_capture(connected_recorder, mocker):
    recorder = connected_recorder()
    mocker.patch.object(Path, "open", side_effect=PermissionError("not writable"))
    with pytest.raises(PermissionError, match="not writable"):
        recorder.build()
    assert not (recorder.config.recording / "schema.json").exists()


def test_external_package_uses_standard_blueprint_entrypoint(tmp_path, monkeypatch):
    package = tmp_path / "vendor_robot"
    package.mkdir()
    (package / "__init__.py").write_text("")
    (package / "collection.py").write_text(
        "from dimos.core.coordination.blueprints import autoconnect\n"
        "from dimos.imitation.collection.recorder import CollectionModuleConfig, collect\n"
        "from dimos.imitation.collection.profile import CollectionProfile\nfrom dimos.imitation.dataprep.schema import FeatureSpec\n"
        "from dimos.imitation.dataprep.core import SyncConfig\n"
        "from dimos.msgs.sensor_msgs.JointState import JointState\n"
        "feature = FeatureSpec(stream='joints', message_type=JointState, field='position', dtype='float32', shape=(1,), names=['joint'])\n"
        "profile = CollectionProfile(metadata={'robot_type': 'vendor'}, observations={'state': feature}, actions={'action': feature})\n"
        "collect = autoconnect(collect(profile=profile))\n"
    )
    metadata = tmp_path / "vendor_robot-1.0.dist-info"
    metadata.mkdir()
    (metadata / "METADATA").write_text("Metadata-Version: 2.1\nName: vendor-robot\nVersion: 1.0\n")
    (metadata / "entry_points.txt").write_text(
        "[dimos.blueprints]\ncollect = vendor_robot.collection:collect\n"
    )
    monkeypatch.syspath_prepend(str(tmp_path))
    try:
        blueprint = autoconnect(get_by_name("vendor-robot.collect")).solidify()
        parsed = BlueprintConfigParser(blueprint).parse(
            ["--recording", str(tmp_path / "session")], environ={}
        )
        assert parsed.module_kwargs("recorder")["recording"] == tmp_path / "session"
        assert blueprint.active_blueprints[0].kwargs["recording_schema"].robot_type == "vendor"
        assert {port.name for port in blueprint.active_blueprints[0].streams} >= {
            "joints",
            "status",
        }
    finally:
        sys.modules.pop("vendor_robot.collection", None)
        sys.modules.pop("vendor_robot", None)


@pytest.mark.parametrize("format,payload", [("mcap", "recording.mcap"), ("sqlite", "recording.db")])
def test_collection_config_roundtrip_keeps_derived_store(tmp_path, format, payload):
    config = CollectionModuleConfig(recording=tmp_path / "session", format=format)
    restored = CollectionModuleConfig.model_validate(config.model_dump())
    assert restored.store.path == str(tmp_path / "session" / payload)
    assert restored.to_config_dict() == config.to_config_dict()


@pytest.mark.parametrize(
    "kwargs",
    [
        {"store": {"kind": "sqlite", "path": "other.db"}},
        {"store": {"kind": "mcap", "path": "other.mcap"}},
        {"on_existing": "overwrite"},
        {"on_existing": "backup"},
        {"on_existing": "append"},
        {"backup_keep_last": 10},
    ],
)
def test_collection_rejects_conflicting_file_settings_before_creating_directory(tmp_path, kwargs):
    directory = tmp_path / "session"
    with pytest.raises(ValueError):
        CollectionModuleConfig(recording=directory, **kwargs)
    assert not directory.exists()


def test_replay_does_not_prepare_collection(connected_recorder):
    recorder = connected_recorder(g=GlobalConfig(replay=True))
    recorder.build()
    recorder.start()
    recorder.stop()
    assert not recorder.config.recording.exists()
