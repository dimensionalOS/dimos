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


from datetime import datetime, timezone
import gzip
import os
from pathlib import Path
from shutil import copyfile
import subprocess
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


def _git(root: Path, *args: str, date: str = "") -> None:
    env = os.environ | {"GIT_COMMITTER_DATE": date}
    subprocess.run(["git", "-C", str(root), *args], check=True, capture_output=True, env=env)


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
        env = {
            "PATH": os.environ["PATH"],
            "GIT_CONFIG_NOSYSTEM": "1",
            # A build date in 2033, after every commit below.
            "SOURCE_DATE_EPOCH": "2000000000",
        }
        with TemporaryDirectory() as folder, patch.dict(os.environ, env, clear=True, HOME=folder):
            # The only Git config in play. Under it, `git log -m` lists no files for a merge
            # or for the root commit.
            _write(
                Path(folder, ".gitconfig"),
                "[user]\nname = Test\nemail = test@example.org\n"
                "[log]\ndiffMerges = off\nshowRoot = false\n",
            )
            root = Path(folder, "repo")
            readme = root / "README.md"
            stayed = root / "docs" / "usage" / "stayed.md"
            moved = root / "packages" / "dimos-example" / "docs" / "usage" / "moved.md"
            restored = root / "docs" / "usage" / "restored.md"
            for page in (readme, stayed, moved, restored):
                _write(page, "First.")
            _git(root, "init", "-b", "main")
            _git(root, "add", ".")
            _git(root, "commit", "-m", "Add pages", date="2026-01-01T12:00:00Z")
            _git(root, "switch", "-c", "side")
            _write(stayed, "Edited.")
            _write(moved, "Edited.")
            _git(root, "commit", "-am", "Edit two pages", date="2026-01-02T12:00:00Z")
            _write(moved, "First.")
            _git(root, "commit", "-am", "Undo the moved.md edit", date="2026-01-03T12:00:00Z")
            _git(root, "switch", "main")
            _git(root, "merge", "--no-ff", "-m", "Merge side", "side", date="2026-01-05T12:00:00Z")
            _write(readme, "Edited.")
            # Already 8 January in UTC.
            _git(root, "commit", "-am", "Edit README", date="2026-01-07T20:00:00-08:00")
            restored.unlink()
            _git(root, "commit", "-am", "Delete restored.md", date="2026-01-09T12:00:00Z")
            _write(restored, "Back, but not committed.")
            _write(root / "docs" / "usage" / "draft.md", "Untracked.")
            _build(root)
            self.assertEqual(
                _sitemap_dates(root / "site"),
                {
                    "https://example.org/": "2026-01-08",
                    "https://example.org/usage/stayed/": "2026-01-05",
                    "https://example.org/usage/moved/": "2026-01-01",
                    "https://example.org/usage/restored/": None,
                    "https://example.org/usage/draft/": None,
                },
            )
            # The gzip header has the date of the newest page, not of the build or the last commit.
            with gzip.open(root / "site" / "sitemap.xml.gz") as archive:
                archive.read(1)  # mtime is None until the header is read.
                newest = datetime(2026, 1, 8, tzinfo=timezone.utc)
                self.assertEqual(archive.mtime, newest.timestamp())

            # A depth-one clone has a single commit, which would date every page.
            shallow = Path(folder, "shallow")
            _git(root, "clone", "--depth=1", root.as_uri(), str(shallow))
            _build(shallow)
            self.assertEqual(set(_sitemap_dates(shallow / "site").values()), {None})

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
