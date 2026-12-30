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


import gzip
from pathlib import Path
from shutil import copyfile
from subprocess import CompletedProcess
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

from mkdocs.commands.build import build
from mkdocs.config import load_config
from mkdocs.exceptions import Abort
from selectolax.lexbor import LexborHTMLParser

EDIT = "https://github.com/example/repo/edit/main"
SITEMAP_NS = {"sm": "http://www.sitemaps.org/schemas/sitemap/0.9"}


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


def _sitemap_dates(site: Path) -> dict[str, str | None]:
    xml_bytes = (site / "sitemap.xml").read_bytes()
    assert gzip.decompress((site / "sitemap.xml.gz").read_bytes()) == xml_bytes
    root = ET.fromstring(xml_bytes)
    return {
        loc: url.findtext("sm:lastmod", namespaces=SITEMAP_NS)
        for url in root.findall("sm:url", SITEMAP_NS)
        if (loc := url.findtext("sm:loc", namespaces=SITEMAP_NS)) is not None
    }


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
            self.assertEqual(
                _sitemap_dates(site),
                {
                    "https://example.org/": None,
                    "https://example.org/usage/moved/": None,
                    "https://example.org/usage/stayed/": None,
                },
            )

    def test_sitemap_lastmod_uses_git_dates_per_source(self) -> None:
        with TemporaryDirectory() as folder:
            root = Path(folder)
            _write(root / "README.md", "Home page.")
            _write(root / "docs" / "usage" / "stayed.md", "Stayed.")
            _write(root / "docs" / "usage" / "draft.md", "Untracked.")
            _write(root / "packages" / "dimos-example" / "docs" / "usage" / "moved.md", "Moved.")

            log_output = (
                b"\x1e1768116600\x00\nM\x00README.md\x00"
                b"\x1e1770000000\x00\nA\x00docs/usage/stayed.md\x00"
                b"\x1e1771156800\x00\nA\x00packages/dimos-example/docs/usage/moved.md\x00"
            )

            def fake_git(cmd, **_kwargs):
                if "rev-parse" in cmd:
                    return CompletedProcess(cmd, 0, f"{root.resolve()}\nfalse\n".encode(), b"")
                return CompletedProcess(cmd, 0, log_output, b"")

            with patch("subprocess.run", side_effect=fake_git):
                _build(root)

            self.assertEqual(
                _sitemap_dates(root / "site"),
                {
                    "https://example.org/": "2026-01-11",
                    "https://example.org/usage/stayed/": "2026-02-02",
                    "https://example.org/usage/moved/": "2026-02-15",
                    "https://example.org/usage/draft/": None,
                },
            )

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
