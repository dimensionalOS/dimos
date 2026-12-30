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
from urllib.parse import urljoin, urlsplit
import xml.etree.ElementTree as ET

from mkdocs.commands.build import build
from mkdocs.config import load_config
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
        config = Path(__file__).resolve().parents[2] / "mkdocs.yml"
        with TemporaryDirectory() as folder:
            build(load_config(config_file=str(config), site_dir=folder))
            site = Path(folder)
            # The sitemap lists every page of the site and none of the redirects.
            sitemap = ET.fromstring((site / "sitemap.xml").read_bytes())
            published = {urlsplit(url.findtext("{*}loc", "")).path for url in sitemap}
            for source, expected in cases.items():
                with self.subTest(source=source):
                    # The plugin overwrites a page at the old route without a warning.
                    self.assertNotIn(f"/{source}", published, f"Redirect hides a page at {source}")
                    self.assertIn(expected, published)
                    page = site / source / "index.html"
                    self.assertTrue(page.is_file(), f"Missing redirect for {source}")
                    html = LexborHTMLParser(page.read_bytes())
                    refresh = html.css_first('meta[http-equiv="refresh"]')
                    assert refresh is not None
                    content = refresh.attributes["content"]
                    assert content is not None
                    destination = content.partition("url=")[2]
                    self.assertEqual(urljoin(f"/{source}", destination), expected)
