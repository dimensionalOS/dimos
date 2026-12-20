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
from pathlib import Path
import posixpath
from typing import Any

import pytest

pytest.importorskip("pxr")

from dimos.packages.sim2.protocols.world_files import WorldFiles


def test_a_usd_request_is_the_world_with_its_assets_and_textures_under_names_answered_too(
    tmp_path: Path,
) -> None:
    scene = tmp_path / "scene"
    (scene / "deeper").mkdir(parents=True)
    (scene / "wood.png").write_bytes(b"wood")
    (scene / "deeper" / "grain.png").write_bytes(b"grain")
    (tmp_path / "outside.png").write_bytes(b"not the scene's")
    (scene / "deeper" / "more.usda").write_text(
        '#usda 1.0\ndef Shader "grain"\n{\n    asset inputs:file = @grain.png@\n}\n'
    )
    mesh = scene / "mesh.usda"
    mesh.write_text(
        "#usda 1.0\n(\n    subLayers = [@./deeper/more.usda@]\n)\n"
        'def Shader "wood"\n{\n    asset inputs:file = @wood.png@\n'
        "    asset inputs:other = @../outside.png@\n}\n"
    )
    files = WorldFiles(
        f'#usda 1.0\n(\n    defaultPrim = "room"\n)\ndef Xform "room" {{\n'
        f'    def Xform "desk" (prepend references = @{mesh}@) {{}}\n}}\n'
    )

    async def ask() -> tuple[bytes, str, dict[str, bytes | None]]:
        layer = await files.file("*.usd")
        assert layer is not None
        published = next(line for line in layer.decode().splitlines() if "references" in line)
        published = published.split("@")[1]
        folder = published.rsplit("/", 1)[0]
        asked = [
            published,
            f"{folder}/wood.png",
            f"{folder}/deeper/grain.png",
            posixpath.normpath(f"{folder}/../outside.png"),
            str(tmp_path / "outside.png"),
        ]
        return layer, folder, {name: await files.file(name) for name in asked}

    layer, folder, answers = asyncio.run(ask())
    assert layer.startswith(b"#usda")
    assert str(tmp_path).encode() not in layer, "a viewer cannot open this machine's paths"
    assert list(answers.values()) == [mesh.read_bytes(), b"wood", b"grain", None, None], (
        "a sublayer's texture is answered at depth, and only names the world published"
    )


def test_a_request_repeated_while_its_reply_is_on_the_way_gets_that_one_reply() -> None:
    files = WorldFiles('#usda 1.0\ndef Xform "room"\n{\n}\n')
    published: list[Any] = []

    async def ask_three_times() -> None:
        await asyncio.gather(*(files.answer("*.usd", published.append) for _ in range(3)))

    asyncio.run(ask_three_times())
    assert [reply.uri for reply in published] == ["*.usd"]


def test_a_layer_reached_under_two_names_has_its_files_served_under_both(tmp_path: Path) -> None:
    from dimos.packages.sim2.protocols.world_files import published_world

    shared = tmp_path.resolve() / "shared"
    shared.mkdir()
    (tmp_path / "alias").symlink_to(shared)
    (shared / "tex.png").write_bytes(b"tex")
    (shared / "part.usda").write_text(
        '#usda 1.0\ndef Shader "tex"\n{\n    asset inputs:file = @tex.png@\n}\n'
    )
    (tmp_path / "one.usda").write_text(
        '#usda 1.0\ndef Xform "one" (prepend references = [@shared/part.usda@, @alias/part.usda@]) {}\n'
    )
    _, published = published_world(
        f'#usda 1.0\ndef Xform "room" (prepend references = @{tmp_path / "one.usda"}@) {{}}\n'
    )
    part_names = [name for name, real in published.items() if real == str(shared / "part.usda")]
    assert len(part_names) == 2
    for part in part_names:
        texture = posixpath.join(posixpath.dirname(part), "tex.png")
        assert published[texture] == str(shared / "tex.png")


def test_the_served_root_carries_each_files_version_which_changes_only_with_its_bytes(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    import hashlib
    import os

    from pxr import Sdf

    from dimos.packages.sim2.protocols import world_files
    from dimos.utils.usd_utils.assets import asset_hash

    (tmp_path / "deeper").mkdir()
    more = tmp_path / "deeper" / "more.usda"
    more.write_text('#usda 1.0\ndef Xform "more"\n{\n}\n')
    base = tmp_path / "base.usda"
    base.write_text(
        '#usda 1.0\n(\n    subLayers = [@./deeper/more.usda@]\n)\ndef Xform "base"\n{\n}\n'
    )
    files = WorldFiles(f'#usda 1.0\n(\n    subLayers = [@{base}@]\n)\ndef Xform "room"\n{{\n}}\n')
    hashed: list[str] = []
    digest = hashlib.file_digest
    monkeypatch.setattr(
        world_files.hashlib,
        "file_digest",
        lambda file, algorithm: hashed.append(file.name) or digest(file, algorithm),
    )

    async def served() -> tuple[dict[str, str], dict[str, bytes | None]]:
        layer = Sdf.Layer.CreateAnonymous(".usda")
        layer.ImportFromString((await files.file("*.usd")).decode())
        versions = dict(layer.customLayerData[world_files.VERSIONS_KEY])
        return versions, {name: await files.file(name) for name in versions}

    async def scenario() -> None:
        first, answers = await served()
        assert len(first) == 2, "the root's sublayer and that sublayer's own sublayer"
        assert first == {
            name: asset_hash(data) for name, data in answers.items() if data is not None
        }
        count = len(hashed)
        assert (await served())[0] == first and len(hashed) == count, (
            "unchanged files aren't hashed again"
        )
        nested = next(name for name in first if name.endswith("more.usda"))
        more.write_text('#usda 1.0\ndef Xform "changed"\n{\n}\n')
        os.utime(more, ns=(1, 1))
        second, _ = await served()
        assert second[nested] == asset_hash(more.read_bytes()) != first[nested], (
            "a changed file has a new version"
        )
        assert {k: v for k, v in second.items() if k != nested} == {
            k: v for k, v in first.items() if k != nested
        }

    asyncio.run(scenario())
