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
from selectolax.lexbor import LexborHTMLParser


class TestPageDescription(unittest.TestCase):
    def test_descriptions_in_built_pages(self) -> None:
        cases = {
            "authored": (
                "---\ndescription: 'A \"quoted\" & <exact> summary.'\n---\n\nBody.",
                'A "quoted" & <exact> summary.',
            ),
            "markup": (
                '![badge](https://example.org/badge.svg)\n\n**Read** [this](#guide) with <em>care</em> & use `"fast"`.',
                'Read this with care & use "fast".',
            ),
            "notes": ("# Title\n\n> A note.\n\nAn introduction.", "Site summary."),
            "branded": ("# dimOS overview\n\nAn introduction.", "An introduction."),
            "admonition": ("!!! note\n    A note.\n\nAn introduction.", "Site summary."),
            "linked": ("[An opening sentence.](#details)\n\nLater.", "An opening sentence."),
            "section": ("# Title\n\n## Instructions\n\nA later paragraph.", "Site summary."),
            "code": ("```py\ncode\n```\n\nA later paragraph.", "Site summary."),
            "list": ("- An item\n\nA later paragraph.", "Site summary."),
            "reference": ('<div class="doc"><p>A docstring.</p></div>\n\nLater.', "Site summary."),
            "directory": ("├── one.md\n└── two.md", "Site summary."),
            "fields": (
                "**Status:** Ready\n**Stack:** Examples\n\nOpening prose.",
                "Opening prose.",
            ),
            "sentences": ("One. Two. " + "further " * 25 + "detail.", "One. Two."),
            "long-first": ("long " * 40 + "end. Next sentence.", "long " * 40 + "end."),
            "no-end": ("word " * 39 + "word", "word " * 39 + "word"),
        }
        with TemporaryDirectory() as folder:
            root = Path(folder)
            docs = root / "docs"
            docs.mkdir()
            for slug, (source, _) in cases.items():
                (docs / f"{slug}.md").write_text(source)
            hook = root / "misc" / "mkdocs" / "hooks.py"
            hook.parent.mkdir(parents=True)
            copyfile(Path(__file__).with_name("hooks.py"), hook)
            (hook.parent / "theme.css").touch()
            (root / "README.md").write_text("Home page.")
            config = root / "mkdocs.yml"
            config.write_text(
                "site_name: Docs\nsite_url: https://example.org/\nsite_description: Site summary.\n"
            )
            build(
                load_config(
                    config_file=str(config),
                    theme={
                        "name": "material",
                        "custom_dir": str(Path(__file__).with_name("overrides").resolve()),
                        "static_templates": ["llms.txt"],
                    },
                    hooks=[str(hook)],
                    markdown_extensions=["admonition", "fenced_code"],
                )
            )
            titles = {"notes": "Title - dimOS (Docs)", "branded": "dimOS overview - Docs"}
            for slug, (_, expected) in cases.items():
                with self.subTest(page=slug):
                    html = LexborHTMLParser((root / "site" / slug / "index.html").read_bytes())
                    if slug in titles:
                        title = html.css_first("title")
                        share = html.css_first('meta[property="og:title"]')
                        assert title is not None and share is not None
                        self.assertEqual(title.text(), titles[slug])
                        self.assertEqual(share.attributes["content"], titles[slug])
                    description = html.css_first('meta[name="description"]')
                    assert description is not None
                    self.assertEqual(description.attributes["content"], expected)
                    entry = next(
                        line
                        for line in (root / "site/llms.txt").read_text().splitlines()
                        if f"/{slug}.md)" in line
                    )
                    self.assertEqual(
                        entry.partition("): ")[2], "" if expected == "Site summary." else expected
                    )
