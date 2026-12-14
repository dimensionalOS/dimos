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

"""Reproduce the exact November chain and prop grids in a scratch directory."""

from hashlib import sha256
import json
from math import ceil, sqrt
from pathlib import Path

PROP = """    <body name="prop{i}/box" pos="{x:g} {y:g} 0.055">
      <inertial pos="0 0 0" mass="0.2" diaginertia="0.000333333 0.000333333 0.000333333" />
      <joint name="prop{i}/box/free" type="free" />
      <geom name="prop{i}/prop{i}/box/visual/0" size="0.05 0.05 0.05" type="box" contype="0" conaffinity="0" group="1" density="0" />
      <geom name="prop{i}/prop{i}/box/collision/0" size="0.05 0.05 0.05" type="box" />
    </body>
"""


def main() -> None:
    here = Path(__file__).parent
    template = (here / "chain.xml").read_text()
    expected = {
        row["case"]: row["info"]["revision"]
        for row in map(json.loads, (here / "state.jsonl").read_text().splitlines())
    }
    folder = Path("scenes")
    folder.mkdir(exist_ok=True)
    for count in (0, 32, 128, 512, 2048):
        cols = ceil(sqrt(count))
        props = "".join(
            PROP.format(i=i, x=0.18 * (i % cols), y=2 + 0.18 * (i // cols)) for i in range(count)
        )
        text = template.replace("  </worldbody>", props + "  </worldbody>")
        (folder / f"{count}.xml").write_text(text)
        assert sha256(text.encode()).hexdigest() == expected[str(count)], count


if __name__ == "__main__":
    main()
