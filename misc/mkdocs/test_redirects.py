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
from tempfile import TemporaryDirectory
import unittest
from urllib.parse import urljoin

from mkdocs.commands.build import build
from mkdocs.config import load_config
from mkdocs.utils import yaml_load
from selectolax.lexbor import LexborHTMLParser


class TestRedirects(unittest.TestCase):
    def test_article_redirects(self) -> None:
        cases = {
            "introduction/": "/",
            "usage/web_sdk/": "/web/web_sdk/",
            "usage/relay_hosting/": "/web/relay_hosting/",
            "capabilities/navigation/relocalization/": "/capabilities/navigation/go2/",
            "robots/unitree-go2/": "/platforms/quadruped/go2/",
            "platforms/safety/galaxea-r1-pro/": "/platforms/safety/r1pro/",
        }
        config = yaml_load((Path(__file__).resolve().parents[2] / "mkdocs.yml").read_text())
        redirects = next(plugin for plugin in config["plugins"] if "redirects" in plugin)
        with TemporaryDirectory() as folder:
            root = Path(folder)
            # The plugin only generates internal redirects to pages in the build.
            for target in redirects["redirects"]["redirect_maps"].values():
                path = Path(target.partition("#")[0])
                if "://" in target or path.is_absolute() or ".." in path.parts:
                    continue
                page = root / "docs" / path
                page.parent.mkdir(parents=True, exist_ok=True)
                page.write_text("# Target")
            fixture = root / "mkdocs.yml"
            fixture.write_text("site_name: Docs\n")
            build(
                load_config(
                    config_file=str(fixture),
                    plugins=[redirects],
                    use_directory_urls=config.get("use_directory_urls"),
                )
            )
            for source, expected in cases.items():
                with self.subTest(source=source):
                    page = root / "site" / source / "index.html"
                    self.assertTrue(page.is_file(), f"Missing redirect for {source}")
                    html = LexborHTMLParser(page.read_bytes())
                    refresh = html.css_first('meta[http-equiv="refresh"]')
                    assert refresh is not None
                    content = refresh.attributes["content"]
                    assert content is not None
                    destination = content.partition("url=")[2]
                    self.assertEqual(urljoin(f"/{source}", destination), expected)
