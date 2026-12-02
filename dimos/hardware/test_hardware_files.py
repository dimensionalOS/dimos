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

from pathlib import Path, PurePosixPath
import posixpath

import pytest

from dimos.hardware.hardware_files import HARDWARE_USD, HardwareFiles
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
    """root.usda and every file it reaches, walked through the layers it provides."""
    uris, layers = [HARDWARE_USD], [HARDWARE_USD]
    while layers:
        layer = layers.pop()
        for name in referenced_asset_paths(files.reply(layer).data.decode()):
            uri = posixpath.normpath(str(PurePosixPath(layer).parent / name))
            if uri not in uris:
                uris.append(uri)
                if uri.endswith(".usda"):
                    layers.append(uri)
    return uris


def _provided(files: HardwareFiles) -> dict[str, bytes]:
    provided = {}
    for uri in _uris(files):
        reply = files.reply(uri)
        assert reply.data, uri
        provided[uri] = reply.data
    return provided


def test_every_file_comes_whole_however_often_it_is_asked_for(tmp_path: Path) -> None:
    files = _files(tmp_path)
    for uri in _uris(files):
        assert files.reply(uri).data == files.reply(uri).data != b""
    assert files.announcement().data == files.reply(HARDWARE_USD).data


@pytest.mark.parametrize(
    "uri",
    [
        "/etc/passwd",
        "../robot.usda",
        "robot/../../robot.usda",
        "",
        "not/provided.obj",
        "meshes/hull.obj",
        "files/../meshes/hull.obj",
    ],
)
def test_a_uri_it_did_not_publish_gets_empty_data(tmp_path: Path, uri: str) -> None:
    files = _files(tmp_path)
    absolute = str(tmp_path / "robot" / "meshes" / "hull.obj")

    for asked in (uri, absolute):
        reply = files.reply(asked)
        assert (reply.uri, reply.data) == (asked, b"")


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
            reached = posixpath.normpath(str(PurePosixPath(uri).parent / name))
            assert reached in provided, f"{uri} names {name}, which is not provided"
    assert sorted(content for uri, content in provided.items() if uri.endswith(".obj")) == sorted(
        [_HULL, _FOREARM]
    )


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
    files = HardwareFiles(usd)
    assert files.reply("files/hull.obj").data == _HULL
    assert files.reply("omniverse://localhost/Robots/arm.usd").data == b""


def test_a_file_whose_prim_declares_no_sha256_is_still_provided(tmp_path: Path) -> None:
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
    assert HardwareFiles(usd).reply("files/hull.obj").data == _HULL


def test_an_empty_file_is_refused_since_empty_means_cannot_provide(tmp_path: Path) -> None:
    (tmp_path / "hull.obj").write_bytes(b"")
    usd = f"""#usda 1.0
def Mesh "hull"
{{
    asset mesh = @{tmp_path / "hull.obj"}@
}}
"""
    with pytest.raises(ValueError, match="empty"):
        HardwareFiles(usd)


def test_every_file_but_the_root_is_under_files_and_one_called_root_usda_is_not_the_root(
    tmp_path: Path,
) -> None:
    (tmp_path / "base").mkdir()
    (tmp_path / "base" / HARDWARE_USD).write_text('#usda 1.0\ndef Xform "plate"\n{\n}\n')
    usd = f"""#usda 1.0
def Xform "robot" (
    prepend references = @{tmp_path / "base" / HARDWARE_USD}@
)
{{
}}
"""
    files = HardwareFiles(usd)
    assert files.reply("files/root.usda").data.startswith(b"#usda 1.0")
    assert b"@files/root.usda@" in files.reply(HARDWARE_USD).data
    assert all(uri == HARDWARE_USD or uri.startswith("files/") for uri in _uris(files))


def test_the_provided_files_laid_out_by_uri_open_with_every_reference_resolving(
    tmp_path: Path,
) -> None:
    from pxr import Usd, UsdUtils

    provided = _provided(_files(tmp_path))
    served = tmp_path / "served"
    for uri, content in provided.items():
        (served / uri).parent.mkdir(parents=True, exist_ok=True)
        (served / uri).write_bytes(content)

    root = str(served / HARDWARE_USD)
    _, _, unresolved = UsdUtils.ComputeAllDependencies(root)
    assert unresolved == []
    assert Usd.Stage.Open(root).GetPrimAtPath("/robot/arm/forearm")


def test_a_nested_layer_left_an_lfs_pointer_is_pulled_before_it_is_opened(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    from dimos.robot.assets.usd_utils import lfs

    robot = _robot(tmp_path / "robot")
    arm = tmp_path / "robot" / "parts" / "arm.usda"
    arm.write_text(
        arm.read_text().replace(
            'def Xform "arm"\n{\n',
            'def Xform "arm"\n{\n    def Xform "inner" (\n        prepend references = @inner.usda@\n    )\n    {\n    }\n',
        )
    )
    part = tmp_path / "robot" / "parts" / "inner.usda"
    content = b'#usda 1.0\n(\n    defaultPrim = "inner"\n)\n\ndef Xform "inner"\n{\n}\n'
    # Reached only through arm.usda, so the root's own names do not include it.
    part.write_text(
        f"version https://git-lfs.github.com/spec/v1\noid sha256:{asset_hash(content).partition(':')[2]}\nsize {len(content)}\n"
    )

    def pull(paths: object) -> None:
        for path in paths:  # type: ignore[attr-defined]
            if Path(path) == part and lfs._is_lfs_pointer_file(part):
                part.write_bytes(content)

    monkeypatch.setattr(lfs, "pull_lfs_files", pull)
    from dimos.robot.assets.usd_utils.assets import resolve_usd_assets

    files = HardwareFiles(resolve_usd_assets(robot.read_text(), str(robot.parent)))
    assert files.reply("files/parts/inner.usda").data == content
