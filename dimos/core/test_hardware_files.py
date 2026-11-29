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
import posixpath

import pytest

from dimos.core import hardware_files
from dimos.core.hardware_files import HARDWARE_USD, HardwareFiles
from dimos.msgs.files.File import File
from dimos.robot.assets.usd_utils.assets import asset_hash, referenced_asset_paths

pytest.importorskip("pxr")

_HULL = b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n"
_FOREARM = b"v 0 0 0\nv 0 1 0\nv 0 0 1\nf 1 2 3\n"
_SKIN = b"png"


def _robot(root: Path) -> Path:
    """A robot whose layer references a part layer, which names a mesh above it and a texture."""
    (root / "meshes").mkdir(parents=True)
    (root / "parts").mkdir()
    (root / "textures").mkdir()
    (root / "meshes" / "hull.obj").write_bytes(_HULL)
    (root / "meshes" / "forearm.obj").write_bytes(_FOREARM)
    (root / "textures" / "skin.png").write_bytes(_SKIN)
    (root / "parts" / "arm.usda").write_text(
        f"""#usda 1.0
(
    defaultPrim = "arm"
)

def Xform "arm"
{{
    def Mesh "forearm" (
        assetInfo = {{
            asset identifier = @../meshes/forearm.obj@
            string version = "{asset_hash(_FOREARM)}"
        }}
    )
    {{
        def Shader "skin" (
            assetInfo = {{
                asset identifier = @../textures/skin.png@
                string version = "{asset_hash(_SKIN)}"
            }}
        )
        {{
            asset inputs:file = @../textures/skin.png@
        }}
    }}
}}
"""
    )
    robot = root / "robot.usda"
    robot.write_text(
        f"""#usda 1.0
(
    defaultPrim = "robot"
)

def Xform "robot"
{{
    def Xform "arm" (
        prepend references = @parts/arm.usda@
    )
    {{
    }}

    def Mesh "hull" (
        assetInfo = {{
            asset identifier = @meshes/hull.obj@
            string version = "{asset_hash(_HULL)}"
        }}
    )
    {{
    }}
}}
"""
    )
    return robot


def _files(tmp_path: Path) -> HardwareFiles:
    from dimos.robot.assets.usd_utils.assets import resolve_usd_assets

    robot = _robot(tmp_path / "robot")
    return HardwareFiles(resolve_usd_assets(robot.read_text(), str(robot.parent)))


def _uris(files: HardwareFiles) -> list[str]:
    return [HARDWARE_USD, *sorted(files._files)]


def _provided(files: HardwareFiles) -> dict[str, bytes]:
    provided = {}
    for uri in _uris(files):
        reply = files.reply(File(uri))
        assert reply.data is not None, uri
        provided[uri] = reply.data
    return provided


def test_a_request_holding_the_current_sha256_gets_only_the_header(tmp_path: Path) -> None:
    files = _files(tmp_path)
    for uri in _uris(files):
        full = files.reply(File(uri))
        assert full.data is not None
        assert full.sha256 == asset_hash(full.data)

        header = files.reply(File(uri, sha256=full.sha256))
        assert (header.uri, header.sha256, header.data) == (uri, full.sha256, None)

        stale = files.reply(File(uri, sha256="sha256:" + "0" * 64))
        assert stale.data == full.data


@pytest.mark.parametrize(
    "uri", ["/etc/passwd", "../robot.usda", "robot/../../robot.usda", "", "not/provided.obj"]
)
def test_a_uri_it_did_not_publish_gets_a_header_with_no_sha256(tmp_path: Path, uri: str) -> None:
    files = _files(tmp_path)
    absolute = str(tmp_path / "robot" / "meshes" / "hull.obj")

    for asked in (uri, absolute):
        reply = files.reply(File(asked))
        assert (reply.uri, reply.sha256, reply.data) == (asked, None, None)


def test_no_provided_file_or_uri_holds_a_host_path_nested_layers_included(tmp_path: Path) -> None:
    provided = _provided(_files(tmp_path))

    host = str(tmp_path.resolve())
    for uri, content in provided.items():
        assert not uri.startswith("/") and ".." not in uri.split("/")
        assert host not in uri
        assert host.encode() not in content and str(tmp_path).encode() not in content, uri
    layers = {uri: content for uri, content in provided.items() if uri.endswith(".usda")}
    assert len(layers) == 2, "the part layer is provided rewritten too"
    for uri, content in layers.items():
        for name in referenced_asset_paths(content.decode()):
            reached = posixpath.normpath(posixpath.join(posixpath.dirname(uri), name))
            assert reached in provided, f"{uri} names {name}, which is not provided"
    assert sorted(content for uri, content in provided.items() if uri.endswith(".obj")) == sorted(
        [_HULL, _FOREARM]
    )


def test_every_file_is_hashed_when_built_never_on_a_request(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    hashed: list[bytes] = []

    def counted(data: bytes) -> str:
        hashed.append(data)
        return asset_hash(data)

    monkeypatch.setattr(hardware_files, "asset_hash", counted)
    files = _files(tmp_path)
    built = list(hashed)
    provided = _provided(files)

    assert sorted(built) == sorted(provided.values())
    assert hashed == built


def test_a_url_is_neither_served_nor_a_failure(tmp_path: Path) -> None:
    (tmp_path / "hull.obj").write_bytes(_HULL)
    usd = f"""#usda 1.0
def Xform "robot" (
    prepend references = @omniverse://localhost/Robots/arm.usd@
)
{{
    def Mesh "hull"
    {{
        asset mesh = @{tmp_path / "hull.obj"}@
    }}
}}
"""
    assert sorted(HardwareFiles(usd)._files) == ["hull.obj"]


def test_a_file_whose_prim_declares_no_sha256_is_still_provided_with_its_own(
    tmp_path: Path,
) -> None:
    (tmp_path / "hull.obj").write_bytes(_HULL)
    usd = f"""#usda 1.0
def Xform "robot"
{{
    def Mesh "hull"
    {{
        asset mesh = @{tmp_path / "hull.obj"}@
    }}
}}
"""
    reply = HardwareFiles(usd).reply(File("hull.obj"))
    assert (reply.data, reply.sha256) == (_HULL, asset_hash(_HULL))


def test_a_prim_naming_several_files_declares_each_one_ordered_by_path() -> None:
    from dimos.robot.assets.usd_utils.assets import files_version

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
    declared = hardware_files.declared_hashes(usd, lambda name: f"/r/{name}")
    assert declared == {"a.obj": asset_hash(_HULL), "b.usdc": asset_hash(_FOREARM)}
    only_stale = usd.replace('def Mesh "hull"', 'def Mesh "hull_gone"').split("def Mesh")[2]
    assert hardware_files.declared_hashes("#usda 1.0\ndef Mesh" + only_stale, str) == {
        "a.obj": None,
        "b.usdc": None,
    }
