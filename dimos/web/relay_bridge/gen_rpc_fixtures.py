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

"""Golden module RPC values: the CBOR both ends must agree on.

Writes web/shared/fixtures/rpc_values.json. Each vector holds a value and
its CBOR bytes as rpc_codec.dumps writes them. pytest (test_rpc_codec.py)
re-encodes and decodes every vector, and vitest (rpc.test.ts) does the same
with the SDK's codec, so the page and the bridge cannot drift apart. A vector
marked oneWay is one the page decodes but would encode differently: it has no
float that holds an integer.

JSON cannot hold every value, so a vector spells some of them out:
{"$bytes": base64}, {"$array": [dtype, values]} for a typed array (64-bit
integers as strings), {"$float": "nan" | "inf" | "-inf"} and {"$int": digits}
for an integer past 2**53.

Regenerate with:  uv run python -m dimos.web.relay_bridge.gen_rpc_fixtures
"""

from __future__ import annotations

import base64
import json
from typing import Any

import numpy as np

from dimos.web.relay_bridge.locate import find_web_dir
from dimos.web.relay_bridge.rpc_codec import dumps


def array(dtype: str, values: list[Any]) -> dict[str, Any]:
    return {"$array": [dtype, values]}


# name -> (value as the fixture spells it, oneWay)
CASES: dict[str, tuple[Any, bool]] = {
    "scalars": (
        {"none": None, "yes": True, "no": False, "int": 7, "float": 1.5, "text": "Go2 β"},
        False,
    ),
    "integer_widths": (
        [0, 23, 24, 255, 256, 65535, 65536, 4294967295, 4294967296, 9007199254740991],
        False,
    ),
    "negative_integers": ([-1, -24, -25, -256, -257, -65537, -4294967297], False),
    "integers_past_2_53": (
        [{"$int": "18446744073709551615"}, {"$int": "-9223372036854775808"}],
        False,
    ),
    "floats": ([0.5, -2.25, 1e300, 1.1], False),
    "floats_not_finite": ([{"$float": "nan"}, {"$float": "inf"}, {"$float": "-inf"}], False),
    "floats_holding_integers": ([2.0, -3.0, 1e21], True),
    "bytes": ({"empty": {"$bytes": ""}, "data": {"$bytes": "AAECA/8="}}, False),
    "containers": ({"list": [[], [1, [2, "x"]]], "map": {}, "nested": {"a": {"b": [None]}}}, False),
    "typed_arrays": (
        [
            array("uint16", [0, 65535]),
            array("uint32", [0, 4294967295]),
            array("uint64", ["0", "18446744073709551615"]),
            array("int8", [-128, 127]),
            array("int16", [-32768, 32767]),
            array("int32", [-2147483648, 2147483647]),
            array("int64", ["-9223372036854775808", "9223372036854775807"]),
            array("float32", [0.5, -1.25]),
            array("float64", [0.1, -1e300]),
        ],
        False,
    ),
    "image_shape": (
        {
            "header": {"seq": 0, "stamp": {"sec": 12, "nsec": 500000000}, "frame_id": "cam"},
            "height": 1,
            "width": 2,
            "encoding": "rgb8",
            "is_bigendian": 0,
            "step": 6,
            "data": {"$bytes": "AQIDBAUG"},
        },
        False,
    ),
    "array_with_shape": ({"shape": [2, 2], "data": array("float32", [1.5, 2.5, 3.5, 4.5])}, False),
}


def native(value: Any) -> Any:
    """The Python value a fixture value stands for."""
    if isinstance(value, list):
        return [native(item) for item in value]
    if not isinstance(value, dict):
        return value
    if "$bytes" in value:
        return base64.b64decode(value["$bytes"])
    if "$float" in value:
        return float(value["$float"])
    if "$int" in value:
        return int(value["$int"])
    if "$array" in value:
        dtype, values = value["$array"]
        return np.array([int(v) if isinstance(v, str) else v for v in values], dtype=dtype)
    return {key: native(item) for key, item in value.items()}


def build_vectors() -> list[dict[str, Any]]:
    return [
        {
            "name": name,
            "value": value,
            "oneWay": one_way,
            "b64": base64.b64encode(dumps(native(value))).decode(),
        }
        for name, (value, one_way) in CASES.items()
    ]


def main() -> None:
    path = find_web_dir() / "shared" / "fixtures" / "rpc_values.json"
    path.write_text(json.dumps({"vectors": build_vectors()}, indent=2, ensure_ascii=False) + "\n")
    print(f"wrote {path}")


if __name__ == "__main__":
    main()
