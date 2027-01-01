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
from shutil import copyfile
from tempfile import TemporaryDirectory
import unittest

from mkdocs.commands.build import build
from mkdocs.config import load_config
from mkdocs.exceptions import Abort
from selectolax.lexbor import LexborHTMLParser

EDIT = "https://github.com/example/repo/edit/main"


def _write(path: Path, text: str = "") -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)


def _build(root: Path) -> None:
    hook = root / "misc" / "mkdocs" / "hooks.py"
    hook.parent.mkdir(parents=True, exist_ok=True)
    copyfile(Path(__file__).with_name("hooks.py"), hook)
    (hook.parent / "theme.css").touch()
    config = root / "mkdocs.yml"
    config.write_text(
        "site_name: Docs\n"
        "site_url: https://example.org/\n"
        "repo_url: https://github.com/example/repo\n"
        "edit_uri: edit/main/docs/\n"
        "exclude_docs: |\n  *.db\n"
    )
    build(
        load_config(
            config_file=str(config),
            strict=True,
            theme={
                "name": "material",
                "custom_dir": str(Path(__file__).with_name("overrides").resolve()),
                "features": ["content.action.edit"],
            },
            plugins=["awesome-nav"],
            hooks=[str(hook)],
        )
    )


def _links(page: Path) -> set[str | None]:
    """The links of the page's own content. The navigation links every page."""
    return {a.attributes.get("href") for a in LexborHTMLParser(page.read_text()).css("article a")}


class TestPackageDocs(unittest.TestCase):
    def test_package_pages_are_laid_over_docs(self) -> None:
        with TemporaryDirectory() as folder:
            root = Path(folder)
            package = root / "packages" / "dimos-example" / "docs"
            _write(root / "README.md", "[Moved](packages/dimos-example/docs/usage/moved.md)")
            _write(
                root / "docs" / "usage" / "stayed.md",
                "[Moved](/packages/dimos-example/docs/usage/moved.md)",
            )
            _write(package / "usage" / "moved.md", "[Stayed](/docs/usage/stayed.md)")
            _write(package / "usage" / "image.svg", "<svg/>")
            _write(package / "usage" / "run.db")
            _write(package / "usage" / ".nav.yml", "title: Handbook\n")
            # Excluded from the site in both folders, so the two do not collide.
            _write(root / "docs" / "usage" / ".DS_Store")
            _write(package / "usage" / ".DS_Store")
            _build(root)

            site = root / "site"
            moved = site / "usage" / "moved" / "index.html"
            self.assertIn("../stayed/", _links(moved))
            self.assertIn(f"{EDIT}/packages/dimos-example/docs/usage/moved.md", _links(moved))
            stayed = site / "usage" / "stayed" / "index.html"
            self.assertIn("../moved/", _links(stayed))
            self.assertIn(f"{EDIT}/docs/usage/stayed.md", _links(stayed))
            self.assertIn("usage/moved/", _links(site / "index.html"))
            self.assertTrue((site / "usage" / "moved.md").is_file())
            self.assertTrue((site / "usage" / "image.svg").is_file())
            self.assertFalse((site / "usage" / "run.db").exists())
            self.assertIn("Handbook", stayed.read_text())

    def test_same_site_path_in_two_folders_fails(self) -> None:
        with TemporaryDirectory() as folder:
            root = Path(folder)
            _write(root / "README.md", "Home page.")
            _write(root / "docs" / "usage" / "page.md", "One.")
            _write(root / "packages" / "dimos-example" / "docs" / "usage" / "page.md", "Two.")
            with self.assertLogs("mkdocs", "ERROR") as logs, self.assertRaises(Abort):
                _build(root)
            self.assertIn("usage/page/index.html has two sources", logs.output[0])

    def test_two_navigation_files_for_one_folder_fail(self) -> None:
        with TemporaryDirectory() as folder:
            root = Path(folder)
            package = root / "packages" / "dimos-example" / "docs"
            _write(root / "README.md", "Home page.")
            _write(root / "docs" / "usage" / "stayed.md", "One.")
            _write(root / "docs" / "usage" / ".nav.yml", "nav:\n  - stayed.md\n")
            _write(package / "usage" / "moved.md", "Two.")
            _write(package / "usage" / ".nav.yml", "nav:\n  - stayed.md\n  - moved.md\n")
            with self.assertLogs("mkdocs", "ERROR") as logs, self.assertRaises(Abort):
                _build(root)
            self.assertIn("usage/.nav.yml has two sources", logs.output[0])
