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

from collections.abc import Callable, Iterator
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
import math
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

# No give-up time, so a slow machine never fails a fetch; a lost message is asked for again each second.
_UNHURRIED = {"timeout": math.inf, "reask_interval": 1.0}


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
        # Asked before the files are announced: the request is sent again when they are.
        with ThreadPoolExecutor(max_workers=1) as pool:
            fetching = pool.submit(fetch_hardware_files, namespace, cache, **_UNHURRIED)
            # A fetch that fails before asking ends the wait too, and result() raises its error.
            fetching.add_done_callback(lambda _: asked.set())
            asked.wait()
            announce()
            usd = fetching.result()
        assert usd.read_bytes() == files.announcement().data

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
        drained, marker = threading.Event(), f"drained_{uuid.uuid4().hex}"

        def listen(reply: File) -> None:
            if reply.uri == marker:
                drained.set()
            elif reply.data:
                fetched.append(reply.uri)

        unsubscribe = listening.subscribe(listen)
        try:
            assert fetch_hardware_files(namespace, cache, **_UNHURRIED) == usd
            # The listener runs on its own thread, behind the client's: it has seen every reply once it sees one sent after them.
            listening.publish(File(marker, b""))
            drained.wait()
        finally:
            unsubscribe()
            listening.stop()
    # Meshes are kept by their declared sha256 and the undeclared part layer comes again (a set: a re-ask can repeat a reply).
    assert sorted(set(fetched)) == ["files/parts/arm.usda", HARDWARE_USD]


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
        usd = fetch_hardware_files(namespace, tmp_path / "cache", **_UNHURRIED)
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
        usd = fetch_hardware_files(namespace, tmp_path / "cache", **_UNHURRIED)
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
        usd = fetch_hardware_files(namespace, Path("cache"), **_UNHURRIED)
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
        fetch_hardware_files(namespace, cache, **_UNHURRIED)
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
        usd = fetch_hardware_files(namespace, tmp_path / "cache", **_UNHURRIED)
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
            paths.append(fetch_hardware_files(namespace, tmp_path / "cache", **_UNHURRIED))
    assert paths[0].read_bytes() == paths[1].read_bytes()
    assert paths[0] != paths[1]
    assert "first" in (paths[0].parent / "files/part.usda").read_text()


def test_fetch_stops_both_transports_if_response_start_fails(mocker, tmp_path):
    requests, responses = mocker.Mock(), mocker.Mock()
    responses.start.side_effect = TimeoutError("partial start")
    mocker.patch.object(hardware_file_client, "make_transport", side_effect=[requests, responses])
    with pytest.raises(TimeoutError, match="partial start"):
        fetch_hardware_files("robot", tmp_path, **_UNHURRIED)
    requests.stop.assert_called_once()
    responses.stop.assert_called_once()


class _Bus:
    """Both hardware file topics in-process: a request is answered (or dropped) as it is published."""

    def __init__(self, files: dict[str, bytes], drop_first: set[str] = frozenset()) -> None:
        self.files, self.unanswered = files, set(drop_first)
        self.listeners: list[Callable[[File], None]] = []
        self.asked: list[str] = []

    def transports(self, mocker) -> list:
        requests, responses = mocker.Mock(), mocker.Mock()
        requests.publish.side_effect = self.answer
        responses.subscribe.side_effect = lambda callback: (
            self.listeners.append(callback) or (lambda: None)
        )
        return [requests, responses]

    def answer(self, request: String) -> None:
        self.asked.append(request.data)
        if request.data in self.unanswered:
            self.unanswered.discard(request.data)
            return
        self.reply(File(request.data, self.files.get(request.data, b"")))

    def reply(self, reply: File) -> None:
        for listener in list(self.listeners):
            listener(reply)


_REFERENCING_PART = (
    b'#usda 1.0\n\ndef Xform "robot" (\n    prepend references = @part.usda@\n)\n{\n}\n'
)
_PART = b'#usda 1.0\n(\n    defaultPrim = "part"\n)\n\ndef Xform "part"\n{\n}\n'


def test_a_lost_request_is_asked_again(mocker, tmp_path: Path) -> None:
    bus = _Bus({HARDWARE_USD: _REFERENCING_PART, "part.usda": _PART}, drop_first={"part.usda"})
    mocker.patch.object(hardware_file_client, "make_transport", side_effect=bus.transports(mocker))
    usd = fetch_hardware_files("robot", tmp_path / "cache", timeout=math.inf, reask_interval=0)
    assert (usd.parent / "part.usda").read_bytes() == _PART
    assert bus.asked.count("part.usda") == 2


def test_a_reply_after_the_fetch_gave_up_writes_nothing(mocker, tmp_path: Path) -> None:
    bus = _Bus({}, drop_first={HARDWARE_USD})
    mocker.patch.object(hardware_file_client, "make_transport", side_effect=bus.transports(mocker))
    with pytest.raises(TimeoutError):
        fetch_hardware_files("robot", tmp_path / "cache", timeout=0, reask_interval=0)
    # LCM can still be running a callback after unsubscribe returns.
    bus.reply(File(HARDWARE_USD, _REFERENCING_PART))
    assert [path for path in (tmp_path / "cache").rglob("*") if path.is_file()] == []


def test_a_url_a_layer_names_is_not_asked_for(mocker, tmp_path: Path) -> None:
    root = b'#usda 1.0\n\ndef Xform "robot" (\n    prepend references = @omniverse://localhost/Robots/arm.usd@\n)\n{\n}\n'
    bus = _Bus({HARDWARE_USD: root})
    mocker.patch.object(hardware_file_client, "make_transport", side_effect=bus.transports(mocker))
    fetch_hardware_files("robot", tmp_path / "cache", **_UNHURRIED)
    assert bus.asked == [HARDWARE_USD]


def test_a_failed_write_leaves_no_partial_file(mocker, tmp_path: Path) -> None:
    mocker.patch.object(hardware_file_client.os, "replace", side_effect=OSError("disk full"))
    with pytest.raises(OSError, match="disk full"):
        hardware_file_client._write(tmp_path / "kept" / "mesh.obj", b"mesh")
    assert list((tmp_path / "kept").iterdir()) == []


def test_a_fetch_gives_up_at_its_timeout_even_when_the_reask_interval_is_longer(
    mocker, tmp_path: Path
) -> None:
    bus = _Bus({}, drop_first={HARDWARE_USD})
    mocker.patch.object(hardware_file_client, "make_transport", side_effect=bus.transports(mocker))
    with pytest.raises(TimeoutError):
        fetch_hardware_files("robot", tmp_path / "cache", timeout=0, reask_interval=math.inf)
