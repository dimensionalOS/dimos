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

"""Puts the Deno relay, with the built cockpit and SDK, into the wheel and the sdist.

An installed dimos-web runs the relay without a checkout. An editable install gets no
copy: locate.find_web_dir() finds web/ of the checkout.
"""

import os
from pathlib import Path
from typing import Any

from hatchling.builders.hooks.plugin.interface import BuildHookInterface

# Below web/. cockpit/ and sdk/ need deno.json and package.json even without their sources:
# the Deno workspace lists both as members and refuses to run the relay without them.
SOURCES = (
    "deno.json",
    "deno.lock",
    "relay",
    "shared",
    "cockpit/deno.json",
    "cockpit/package.json",
    "cockpit/dist",
    "sdk/deno.json",
    "sdk/package.json",
    "sdk/dist",
    # The gateway bundles the decoders it generates against this one source.
    "sdk/src/decoders/lcm.ts",
)
RELAY = "relay/main.ts"
BUNDLES = ("cockpit/dist/index.html", "sdk/dist/sdk.js")
IN_WHEEL = "dimos/web/relay_bridge/_relay_dist"
IN_SDIST = "web"
ALLOW_MISSING = "DIMOS_ALLOW_MISSING_COCKPIT"


class Relay(BuildHookInterface):
    def initialize(self, version: str, build_data: dict[str, Any]) -> None:
        if version == "editable":
            return
        root = Path(self.root)
        # An sdist holds the files in web/, a checkout at the repository root.
        web = root / IN_SDIST if (root / IN_SDIST).is_dir() else root.parents[2] / "web"
        if not (web / RELAY).is_file():
            raise RuntimeError(f"relay sources missing at {web}. Refusing to build dimos-web")
        missing = [bundle for bundle in BUNDLES if not (web / bundle).is_file()]
        if missing:
            # There is no fallback page: without the bundles the relay serves no UI, and
            # /sdk.js only a build hint. So a build without them has to be asked for.
            if os.environ.get(ALLOW_MISSING) != "1":
                raise RuntimeError(
                    f"web dist missing ({', '.join(missing)}). From the checkout root, run "
                    "`(cd web && deno task -r build)` (a blueprint run with --local-relay also "
                    f"builds the bundles), or set {ALLOW_MISSING}=1 to build without a UI"
                )
            self.app.display_warning(
                f"web dist missing ({', '.join(missing)}): the relay of this build has no UI"
            )
        files = relay_files(web)
        # A filter that drops too much would otherwise ship a relay that cannot start.
        if RELAY not in files:
            raise RuntimeError(f"the relay files of {web} do not include {RELAY}")
        target = IN_SDIST if self.target_name == "sdist" else IN_WHEEL
        for name in files:
            build_data["force_include"][str(web / name)] = f"{target}/{name}"


def relay_files(web: Path) -> list[str]:
    """The files of SOURCES below `web`, without the tests of the relay."""
    found = []
    for source in SOURCES:
        entry = web / source
        # Only the bundles may be absent, and initialize() has asked about them.
        for path in sorted(entry.rglob("*")) if entry.is_dir() else [entry]:
            # Below web: the path to a checkout may itself hold a folder named testdata.
            name = path.relative_to(web)
            if (
                path.is_file()
                and not path.name.endswith("_test.ts")
                and "testdata" not in name.parts
            ):
                found.append(name.as_posix())
    return found
