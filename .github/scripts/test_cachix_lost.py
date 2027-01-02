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

from email.message import Message
from http.client import IncompleteRead
from io import BytesIO
import unittest
from unittest.mock import patch
from urllib.error import HTTPError

from cachix_lost import CACHIX, NIXOS, ask, lost

MODULE, LIBRARY, GLIBC = (
    letter * 32 + name
    for letter, name in zip("abc", ("-module", "-library", "-glibc"), strict=True)
)


def address(cache: str, name: str) -> str:
    return f"{cache}/{name[:32]}.narinfo"


# The module needs a library that only Cachix has, and the library needs glibc from cache.nixos.org.
PAGES = {
    address(CACHIX, MODULE): f"StorePath: /nix/store/{MODULE}\nReferences: {MODULE} {LIBRARY}\n",
    address(CACHIX, LIBRARY): f"StorePath: /nix/store/{LIBRARY}\nReferences: {GLIBC}\n",
    address(NIXOS, GLIBC): f"StorePath: /nix/store/{GLIBC}\nReferences: \n",
}


def answer(code: int) -> HTTPError:
    return HTTPError(CACHIX, code, "", Message(), None)


class TestCachixLost(unittest.TestCase):
    def test_nothing_is_lost(self) -> None:
        with patch("cachix_lost.fetch", PAGES.get):
            self.assertEqual(lost([MODULE]), [])

    def test_names_whatever_is_gone(self) -> None:
        for gone, cache in ((MODULE, CACHIX), (LIBRARY, CACHIX), (GLIBC, NIXOS)):
            pages = {url: text for url, text in PAGES.items() if url != address(cache, gone)}
            with self.subTest(gone=gone), patch("cachix_lost.fetch", pages.get):
                self.assertEqual(lost([MODULE]), [gone])

    @patch("cachix_lost.time.sleep")
    def test_only_a_404_means_gone(self, _: object) -> None:
        with patch("cachix_lost.urlopen", side_effect=answer(404)):
            self.assertIsNone(ask(CACHIX, MODULE))
        hiccups = [answer(503), IncompleteRead(b"Store")]
        with patch("cachix_lost.urlopen", side_effect=[*hiccups, BytesIO(b"StorePath: x")]):
            self.assertEqual(ask(CACHIX, MODULE), "StorePath: x")
        for problem in (answer(403), answer(429), answer(503), TimeoutError()):
            with self.subTest(problem=problem), patch("cachix_lost.urlopen", side_effect=problem):
                with self.assertRaises(OSError):
                    lost([MODULE])
        # Cachix doesn't have it, and cache.nixos.org can't be asked.
        with patch("cachix_lost.urlopen", side_effect=[answer(404), *[answer(503)] * 3]):
            with self.assertRaises(OSError):
                lost([MODULE])


if __name__ == "__main__":
    unittest.main()
