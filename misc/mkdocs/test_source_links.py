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


from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from misc.mkdocs import hooks


class TestSourceLinks(unittest.TestCase):
    def test_new_source_directory(self) -> None:
        with TemporaryDirectory() as folder:
            root = Path(folder)
            guide = root / "new-source" / "guide.md"
            guide.parent.mkdir()
            guide.touch()
            readme = root / "README.md"
            readme.write_text(
                '[guide](new-source/guide.md#use) <a href="new-source/guide.md#use">guide</a>'
                ' <a href="new-source">source</a>'
            )
            with patch.object(hooks, "REPO_ROOT", root), patch.object(hooks, "README", readme):
                link = "[guide](/new-source/guide.md#use)"
                expected = f"{hooks.GITHUB_BLOB}/new-source/guide.md#use"
                rewritten = hooks._LINK.sub(lambda m: hooks._rewrite_link(m, "guide.md"), link)
                self.assertEqual(rewritten, f"[guide]({expected})")
                home = hooks._readme_as_home()
                self.assertEqual(home.count(expected), 2)
                folder_url = "https://github.com/dimensionalOS/dimos/tree/main/new-source"
                self.assertIn(f'href="{folder_url}"', home)
                self.assertEqual(hooks._source_url("/new-source/#use"), f"{folder_url}/#use")

    def test_readme_assets_stay_on_the_site(self) -> None:
        with TemporaryDirectory() as folder:
            root = Path(folder)
            shot = root / "assets" / "readme" / "shot.gif"
            shot.parent.mkdir(parents=True)
            shot.touch()
            with patch.object(hooks, "REPO_ROOT", root):
                image = "![shot](/assets/readme/shot.gif)"
                rewritten = hooks._LINK.sub(lambda m: hooks._rewrite_link(m, "guide.md"), image)
                self.assertEqual(rewritten, image)
