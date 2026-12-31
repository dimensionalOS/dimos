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

from collections.abc import Callable, Iterator
from contextlib import contextmanager
from pathlib import Path
import threading
import uuid

import pytest

# Its hardware fixtures are described in USD.
pytest.importorskip("pxr")

from dimos.core.transport_factory import make_transport
from dimos.hardware import hardware_file_client
from dimos.hardware.hardware_file_client import (
    fetch_hardware_files,
    hardware_file_topics,
)
from dimos.hardware.hardware_files import HARDWARE_USD, HardwareFiles
from dimos.hardware.test_hardware_files import _FOREARM, _HULL, _robot
from dimos.msgs.files.File import File
from dimos.msgs.std_msgs.String import String
from dimos.utils.usd_utils.assets import asset_hash, resolve_usd_assets
from dimos.utils.usd_utils.layers import usd_under_namespace
from dimos.utils.usd_utils.pxr import layer_from, load_pxr

pytest.importorskip("pxr")


@contextmanager
def _providing(
    robot: Path, namespace: str
) -> Iterator[tuple[HardwareFiles, Callable[[], None], threading.Event]]:
    """``robot`` provided as a HardwareModule in ``namespace`` would provide it, over the same two topics; what announces it, and an event set once it is asked."""
    root = str(robot.parent)
    files = HardwareFiles(
        usd_under_namespace(resolve_usd_assets(robot.read_text(), root), namespace, root)
    )
    request_topic, response_topic = hardware_file_topics(namespace)
    requests, responses = (
        make_transport(request_topic, String),
        make_transport(response_topic, File),
    )
    requests.start()
    responses.start()

    asked, announced = threading.Event(), threading.Event()

    # Replies are held back until the announcement, as a module that cannot answer yet would.
    def reply(request: String) -> None:
        asked.set()
        announced.wait()
        responses.publish(files.reply(request.data))

    def announce() -> None:
        announced.set()
        responses.publish(files.announcement())

    unsubscribe = requests.subscribe(reply)
    try:
        yield files, announce, asked
    finally:
        unsubscribe()
        requests.stop()
        responses.stop()


def test_a_client_lays_the_files_out_so_its_layers_resolve_and_fetches_a_kept_file_once(
    tmp_path: Path,
) -> None:
    namespace = f"files_{uuid.uuid4().hex[:8]}"
    cache = tmp_path / "cache"
    fetched: list[str] = []
    with _providing(_robot(tmp_path / "robot"), namespace) as (files, announce, asked):
        # The root announcement satisfies a request made before the module was ready.
        result: list[Path] = []
        fetching = threading.Thread(
            target=lambda: result.append(fetch_hardware_files(namespace, cache))
        )
        fetching.start()
        asked.wait()
        announce()
        fetching.join()
        (usd,) = result
        assert usd.read_text() == files.usd

        from pxr import Usd, UsdUtils

        assert UsdUtils.ComputeAllDependencies(str(usd))[2] == [], "every reference resolves"
        stage = Usd.Stage.Open(str(usd))
        # Provided under the namespace, so the prim path is the tf frame.
        forearm = stage.GetPrimAtPath(f"/{namespace}/robot/arm/forearm")
        assert forearm, "the part layer resolved from the cache"
        skin = forearm.GetChild("skin").GetAttribute("inputs:file").Get().resolvedPath
        assert Path(skin).read_bytes() == b"png"

        listening = make_transport(f"/{namespace}/hardware_file_response", File)
        listening.start()
        unsubscribe = listening.subscribe(
            lambda reply: fetched.append(reply.uri) if reply.data else None
        )
        try:
            assert fetch_hardware_files(namespace, cache) == usd
        finally:
            unsubscribe()
            listening.stop()
    # Each mesh is kept by the sha256 in its assetInfo; the part layer declares none, so it comes again.
    assert sorted(fetched) == ["files/parts/arm.usda", HARDWARE_USD]


def test_a_client_fetches_a_binary_layer_the_robot_references(tmp_path: Path) -> None:
    from pxr import Sdf, Usd

    root = tmp_path / "robot"
    root.mkdir()
    crate = Sdf.Layer.CreateNew(str(root / "base.usdc"))
    Sdf.CreatePrimInLayer(crate, "/base").specifier = Sdf.SpecifierDef
    crate.defaultPrim = "base"
    crate.Save()
    robot = root / "robot.usda"
    robot.write_text(
        """#usda 1.0
(
    defaultPrim = "robot"
)

def Xform "robot"
{
    def Xform "base" (
        prepend references = @base.usdc@
    )
    {
    }
}
"""
    )
    namespace = f"files_{uuid.uuid4().hex[:8]}"
    with _providing(robot, namespace) as (files, announce, _):
        announce()
        usd = fetch_hardware_files(namespace, tmp_path / "cache")
        stage = Usd.Stage.Open(str(usd))
        assert stage.GetPrimAtPath(f"/{namespace}/robot/base")


def test_a_layer_also_called_root_usda_is_fetched_as_itself(tmp_path: Path) -> None:
    from pxr import Usd

    root = tmp_path / "robot"
    (root / "base").mkdir(parents=True)
    (root / "base" / HARDWARE_USD).write_text(
        '#usda 1.0\n(\n    defaultPrim = "base"\n)\n\ndef Xform "base"\n{\n    def Xform "plate"\n    {\n    }\n}\n'
    )
    robot = root / "robot.usda"
    robot.write_text(
        '#usda 1.0\n\ndef Xform "robot" (\n    prepend references = @base/root.usda@\n)\n{\n}\n'
    )
    namespace = f"files_{uuid.uuid4().hex[:8]}"
    with _providing(robot, namespace) as (_files, announce, _):
        announce()
        usd = fetch_hardware_files(namespace, tmp_path / "cache")
        stage = Usd.Stage.Open(str(usd))
        assert stage.GetPrimAtPath(f"/{namespace}/robot/plate")


def test_a_relative_cache_still_links_to_its_files(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    from pxr import Usd

    namespace = f"files_{uuid.uuid4().hex[:8]}"
    monkeypatch.chdir(tmp_path)
    with _providing(_robot(tmp_path / "robot"), namespace) as (_files, announce, _):
        announce()
        usd = fetch_hardware_files(namespace, Path("cache"))
        stage = Usd.Stage.Open(str(usd))
        assert stage.GetPrimAtPath(f"/{namespace}/robot/arm/forearm")


def _answering(namespace: str, files: dict[str, bytes], cache: Path) -> list[str]:
    """Fetch from a module in ``namespace`` that answers with ``files`` as they are; the uris asked for."""
    request_topic, response_topic = hardware_file_topics(namespace)
    requests, responses = (
        make_transport(request_topic, String),
        make_transport(response_topic, File),
    )
    requests.start()
    responses.start()
    asked: list[str] = []

    def answer(request: String) -> None:
        asked.append(request.data)
        responses.publish(File(request.data, files.get(request.data, b"")))

    unsubscribe = requests.subscribe(answer)
    try:
        fetch_hardware_files(namespace, cache)
    finally:
        unsubscribe()
        requests.stop()
        responses.stop()
    return asked


def test_a_layer_that_names_itself_is_fetched_once(tmp_path: Path) -> None:
    layers = {
        HARDWARE_USD: b'#usda 1.0\n\ndef Xform "robot" (\n    prepend references = @a.usda@\n)\n{\n}\n',
        "a.usda": b'#usda 1.0\n\ndef Xform "a" (\n    prepend references = @a.usda@\n)\n{\n}\n',
    }
    asked = _answering(f"files_{uuid.uuid4().hex[:8]}", layers, tmp_path / "cache")
    assert sorted(asked) == sorted([HARDWARE_USD, "a.usda"])


def test_a_file_the_module_cannot_provide_fails_the_fetch(tmp_path: Path) -> None:
    layers = {
        HARDWARE_USD: b'#usda 1.0\n\ndef Xform "robot" (\n    prepend references = @gone.usda@\n)\n{\n}\n'
    }
    with pytest.raises(RuntimeError, match="cannot provide 'gone.usda'"):
        _answering(f"files_{uuid.uuid4().hex[:8]}", layers, tmp_path / "cache")


def test_a_file_that_does_not_hash_to_its_declared_sha256_fails_the_fetch(tmp_path: Path) -> None:
    files = {HARDWARE_USD: _part(_HULL).encode(), "mesh.obj": _FOREARM}
    with pytest.raises(ValueError, match="does not hash to"):
        _answering(f"files_{uuid.uuid4().hex[:8]}", files, tmp_path / "cache")
    assert not list((tmp_path / "cache").rglob("mesh.obj"))


def test_a_module_that_cannot_provide_its_usd_fails_the_fetch(tmp_path: Path) -> None:
    with pytest.raises(RuntimeError, match="cannot provide 'root.usda'"):
        _answering(f"files_{uuid.uuid4().hex[:8]}", {}, tmp_path / "cache")


def _part(mesh: bytes, prim: str = "part") -> str:
    return (
        f'#usda 1.0\n(\n    defaultPrim = "{prim}"\n)\n\ndef Mesh "{prim}" (\n    assetInfo = {{\n'
        f'        asset identifier = @mesh.obj@\n        string version = "{asset_hash(mesh)}"\n'
        f"    }}\n)\n{{\n}}\n"
    )


def _replay_files(mocker, cache: Path, replies: list[File]) -> tuple[Path, list[str]]:
    """Deliver replies in a fixed order while the normal client requests each dependency."""
    requests, responses = mocker.Mock(), mocker.Mock()
    mocker.patch.object(hardware_file_client, "make_transport", side_effect=[requests, responses])
    asked = []

    def publish(request: String) -> None:
        asked.append(request.data)
        if request.data == HARDWARE_USD:
            deliver = responses.subscribe.call_args.args[0]
            for reply in replies:
                deliver(reply)

    requests.publish.side_effect = publish
    return fetch_hardware_files("arm", cache), asked


@pytest.mark.parametrize(
    "order",
    [
        ("plain.usda", "mesh.obj", "versioned.usda"),
        ("plain.usda", "versioned.usda", "mesh.obj"),
        ("versioned.usda", "plain.usda", "mesh.obj"),
    ],
)
def test_a_shared_mesh_is_requested_once_and_checked_in_any_reply_order(mocker, tmp_path, order):
    root = File(HARDWARE_USD, b"#usda 1.0\n(subLayers = [@plain.usda@, @versioned.usda@])\n")
    files = {
        "plain.usda": b'#usda 1.0\ndef Mesh "plain" (assetInfo = {asset identifier = @mesh.obj@}) {}\n',
        "versioned.usda": _part(_HULL).encode(),
        "mesh.obj": _HULL,
    }

    def replies():
        return [root, *(File(uri, files[uri]) for uri in order)]

    path, asked = _replay_files(mocker, tmp_path / "good", replies())
    assert sorted(asked) == sorted([HARDWARE_USD, *files])
    assert (path.parent / "mesh.obj").read_bytes() == _HULL

    files["mesh.obj"] = _FOREARM
    with pytest.raises(ValueError, match="mesh.obj"):
        _replay_files(mocker, tmp_path / "bad", replies())


def test_repeated_announcement_keeps_outstanding_requests_but_rejects_a_changed_root(
    mocker, tmp_path
):
    root = File(HARDWARE_USD, _part(_HULL).encode())
    path, asked = _replay_files(mocker, tmp_path, [root, root, File("mesh.obj", _HULL)])
    assert path.read_bytes() == root.data
    assert asked == [HARDWARE_USD, "mesh.obj"]

    changed = File(HARDWARE_USD, _part(_FOREARM).encode())
    with pytest.raises(RuntimeError, match="description changed"):
        _replay_files(mocker, tmp_path / "changed", [root, changed])


def test_each_copy_of_a_part_gets_its_own_files_even_when_declared_or_alike(
    tmp_path: Path,
) -> None:
    from pxr import Usd

    root = tmp_path / "robot"
    meshes = {"a": _HULL, "b": _HULL, "c": _FOREARM}
    for directory, mesh in meshes.items():
        (root / directory).mkdir(parents=True)
        (root / directory / "mesh.obj").write_bytes(mesh)
        (root / directory / "part.usda").write_text(_part(mesh))
    declared = asset_hash((root / "a" / "part.usda").read_bytes())
    # left and right are alike once rewritten; extra shares right's prim but not its mesh; left declares its layer's sha256.
    (root / "robot.usda").write_text(
        '#usda 1.0\n(\n    defaultPrim = "robot"\n)\n\ndef Xform "robot"\n{\n'
        f'    def Xform "left" (\n        assetInfo = {{\n            asset identifier = @a/part.usda@\n'
        f'            string version = "{declared}"\n        }}\n'
        "        prepend references = @a/part.usda@\n    )\n    {\n    }\n"
        '    def Xform "right" (\n        prepend references = [@b/part.usda@, @c/part.usda@]\n    )\n'
        "    {\n    }\n}\n"
    )
    namespace = f"files_{uuid.uuid4().hex[:8]}"
    with _providing(root / "robot.usda", namespace) as (_files, announce, _):
        announce()
        usd = fetch_hardware_files(namespace, tmp_path / "cache")
    # One mesh link per part copy, each beside the layer that names it.
    linked = sorted(path.read_bytes() for path in usd.parent.rglob("*.obj"))
    assert linked == sorted([_HULL, _HULL, _FOREARM])
    stage = Usd.Stage.Open(str(usd))
    assert stage.GetPrimAtPath(f"/{namespace}/robot/right")


def test_a_prim_naming_several_files_declares_each_one_ordered_by_path() -> None:
    from dimos.utils.usd_utils.assets import files_version

    version = files_version({"/r/b.usdc": asset_hash(_FOREARM), "/r/a.obj": asset_hash(_HULL)})
    usd = f"""#usda 1.0
def Mesh "hull" (
    assetInfo = {{
        asset identifier = @b.usdc@
        string version = "{version}"
    }}
    prepend references = @a.obj@
)
{{
}}
def Mesh "stale" (
    assetInfo = {{
        string version = "{asset_hash(_HULL)}"
    }}
    prepend references = [@a.obj@, @b.usdc@]
)
{{
}}
"""
    pxr = load_pxr()

    def declared_hashes(usd: str, resolve: Callable[[str], str]) -> dict[str, str | None]:
        return hardware_file_client.declared_hashes(
            pxr, layer_from(pxr, usd, "a test layer", None), resolve
        )

    declared = declared_hashes(usd, lambda name: f"/r/{name}")
    assert declared == {"a.obj": asset_hash(_HULL), "b.usdc": asset_hash(_FOREARM)}
    only_stale = usd.replace('def Mesh "hull"', 'def Mesh "hull_gone"').split("def Mesh")[2]
    assert declared_hashes("#usda 1.0\ndef Mesh" + only_stale, str) == {
        "a.obj": None,
        "b.usdc": None,
    }


def test_unversioned_files_do_not_change_an_earlier_tree(tmp_path: Path) -> None:
    root = tmp_path / "robot"
    root.mkdir()
    robot = root / "robot.usda"
    robot.write_text('#usda 1.0\n def Xform "robot" (prepend references = @part.usda@) {}\n')
    part = root / "part.usda"
    namespace = f"files_{uuid.uuid4().hex[:8]}"
    paths = []
    for name in ("first", "second"):
        part.write_text(f'#usda 1.0\n(defaultPrim = "{name}")\ndef Xform "{name}" {{}}\n')
        with _providing(robot, namespace) as (_, announce, _):
            announce()
            paths.append(fetch_hardware_files(namespace, tmp_path / "cache"))
    assert paths[0].read_bytes() == paths[1].read_bytes()
    assert paths[0] != paths[1]
    assert "first" in (paths[0].parent / "files/part.usda").read_text()


def test_fetch_stops_both_transports_if_response_start_fails(mocker, tmp_path):
    requests, responses = mocker.Mock(), mocker.Mock()
    responses.start.side_effect = TimeoutError("partial start")
    mocker.patch.object(hardware_file_client, "make_transport", side_effect=[requests, responses])
    with pytest.raises(TimeoutError, match="partial start"):
        fetch_hardware_files("robot", tmp_path)
    requests.stop.assert_called_once()
    responses.stop.assert_called_once()


@pytest.mark.parametrize("backend,available", [("zenoh", True), ("zenoh", False), ("lcm", True)])
def test_late_scene_readers_share_the_announcement_on_zenoh(
    backend, available, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    from contextlib import ExitStack

    from dimos.core.global_config import global_config
    from dimos.hardware.hardware_module import HardwareModule
    from dimos.robot.assets.model import UsdModel

    monkeypatch.setattr(global_config, "transport", backend)
    namespace = f"files_{uuid.uuid4().hex[:8]}"
    module = HardwareModule(
        instance_name=f"{namespace}/arm",
        usd=UsdModel.from_layer('#usda 1.0\n(defaultPrim = "arm")\ndef Xform "arm" {}\n'),
        check_usd_skeleton=False,
    )
    replies: list[str] = []
    request, response = hardware_file_topics(namespace)
    with ExitStack() as cleanup:
        for name, key, kind in (
            ("hardware_file_request", request, String),
            ("hardware_file_response", response, File),
        ):
            transport = make_transport(key, kind)
            cleanup.callback(transport.stop)
            transport.start()
            module.set_transport(name, transport)
        cleanup.callback(module.stop)
        cleanup.callback(
            module.hardware_file_response.subscribe(lambda msg: replies.append(msg.uri))
        )
        if not available:

            def no_usd(self):
                raise ImportError("pxr unavailable")

            monkeypatch.setattr(HardwareModule, "_hardware_files", property(no_usd))
        module.provide_hardware_files()
        module.hardware_file_response.publish(File("files/hand.obj", b"mesh"))
        if not available:
            with pytest.raises(RuntimeError, match="cannot provide 'root.usda'"):
                fetch_hardware_files(namespace, tmp_path, latched_root=True)
            assert replies.count(HARDWARE_USD) == 1
            return
        for _ in range(2):
            root = fetch_hardware_files(namespace, tmp_path, latched_root=True)
            assert root.read_text() == module.get_usd()
        assert replies.count(HARDWARE_USD) == {"zenoh": 1, "lcm": 3}[backend]
