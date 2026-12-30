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

"""Name the modules in a publish marker, and anything they need, that Nix can't download any more.

usage: cachix_lost.py links.txt
"""

from concurrent.futures import ThreadPoolExecutor
from http.client import HTTPException
from pathlib import Path
import sys
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

CACHIX = "https://dimensionalos.cachix.org"
NIXOS = "https://cache.nixos.org"
# Cachix answers Python's default agent with a 403, see bin/native-modules.
AGENT = "nix/2.28 (dimos cachix_lost.py)"


def fetch(url: str) -> str | None:
    """The text at this address, or None after a 404. Any other failure says nothing, so it raises."""
    try:
        with urlopen(Request(url, headers={"User-Agent": AGENT}), timeout=15) as reply:
            return str(reply.read(), "utf-8")
    except HTTPError as error:
        if error.code == 404:
            return None
        raise


def ask(cache: str, name: str) -> str | None:
    """This cache's entry for a store path, or None if it has none."""
    url = f"{cache}/{name[:32]}.narinfo"
    for wait in (1, 4):
        try:
            return fetch(url)
        except (OSError, HTTPException):
            time.sleep(wait)
    return fetch(url)


def lost(names: list[str]) -> list[str]:
    """The store paths among these, and among everything they need, that neither cache has."""
    missing: list[str] = []
    seen: set[str] = set()
    todo = sorted(set(names))
    with ThreadPoolExecutor(32) as pool:
        while todo:
            seen.update(todo)
            entries = list(pool.map(lambda name: ask(CACHIX, name), todo))
            # cache.nixos.org also has everything its own files need, so only follow what Cachix has.
            others = [name for name, entry in zip(todo, entries, strict=True) if entry is None]
            found = pool.map(lambda name: ask(NIXOS, name), others)
            missing += [name for name, entry in zip(others, found, strict=True) if entry is None]
            lines = [line for entry in entries if entry for line in entry.splitlines()]
            references = [line.split()[1:] for line in lines if line.startswith("References:")]
            todo = sorted({name for names in references for name in names} - seen)
    return missing


if __name__ == "__main__":
    links = Path(sys.argv[1]).read_text().splitlines()
    print(", ".join(lost([link.split("/nix/store/")[1] for link in links])))
