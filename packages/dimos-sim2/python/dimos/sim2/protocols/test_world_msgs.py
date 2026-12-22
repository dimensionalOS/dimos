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

from concurrent.futures import ProcessPoolExecutor
import importlib
import multiprocessing
import os
from pathlib import Path
import pickle
import subprocess
import sys
from typing import Any

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.messages.generate_python import emit, parse
from dimos.sim2.protocols.world_msgs.BodyState import BodyState
from dimos.sim2.protocols.world_msgs.CborKeyValue import CborKeyValue
from dimos.sim2.protocols.world_msgs.JointState import JointState
from dimos.sim2.protocols.world_msgs.WorldObservations import WorldObservations

WORLD_MSGS = DIMOS_PROJECT_ROOT / "packages/dimos-sim2/msgs/world_msgs"
TYPES = sorted(path.stem for path in WORLD_MSGS.glob("*.lcm"))
PACKAGE = "dimos.sim2.protocols.world_msgs"


def observations() -> WorldObservations:
    return WorldObservations(
        ts=12,
        frame=3,
        cbor_key_values_length=1,
        cbor_key_values=[
            CborKeyValue(entity_id=1, key="name", value_length=3, value=b"\xa1\x01\x02")
        ],
        body_states_length=1,
        body_states=[
            BodyState(
                entity_id=2, pose=[1, 2, 3, 0, 0, 0, 1], velocity=[0.5] * 6, acceleration=[0.0] * 6
            )
        ],
        joint_states_length=1,
        joint_states=[JointState(entity_id=4, position=0.25, velocity=-1.0, effort=2.0)],
    )


def assert_same(decoded: WorldObservations) -> None:
    assert (decoded.ts, decoded.frame) == (12, 3)
    assert decoded.cbor_key_values[0].value == b"\xa1\x01\x02"
    assert list(decoded.body_states[0].pose) == [1, 2, 3, 0, 0, 0, 1]
    assert decoded.joint_states[0].effort == 2.0


def test_every_type_imports_from_a_clean_tree_and_cache(tmp_path: Path) -> None:
    # A fresh interpreter and an empty cache: nothing generated beforehand, and nothing written into the tree.
    script = "import importlib\n" + "".join(
        f"importlib.import_module('{PACKAGE}.{name}').{name}()\n" for name in TYPES
    )
    environment = {**os.environ, "LCM_LOADER_CACHE_DIR": str(tmp_path / "cache")}
    subprocess.run([sys.executable, "-c", script], check=True, env=environment)
    assert not list(WORLD_MSGS.glob("[A-Z]*.py"))


def test_fingerprints_match_dimos_generator() -> None:
    for name in TYPES:
        source = emit(parse((WORLD_MSGS / f"{name}.lcm").read_text()))
        # The reference's own relative imports resolve against the loaded package.
        reference: dict[str, Any] = {"__name__": f"{PACKAGE}._reference", "__package__": PACKAGE}
        exec(compile(source, name, "exec"), reference)
        loaded = getattr(importlib.import_module(f"{PACKAGE}.{name}"), name)
        assert loaded._get_packed_fingerprint() == reference[name]._get_packed_fingerprint()


def test_lcm_round_trip() -> None:
    assert_same(WorldObservations.lcm_decode(observations().lcm_encode()))


def test_unpickles_in_a_spawned_process() -> None:
    assert WorldObservations.__module__ == f"{PACKAGE}.WorldObservations"
    with ProcessPoolExecutor(1, mp_context=multiprocessing.get_context("spawn")) as pool:
        # The child imports the class to unpickle it, then pickles it back.
        echoed = pool.submit(pickle.loads, pickle.dumps(observations())).result()
    assert type(echoed) is WorldObservations
    assert_same(echoed)
