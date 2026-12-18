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

"""Use the existing DimOS candidate container for sensor policies on a frozen program."""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import contextmanager
import json
from pathlib import Path
import tempfile

from dimos.autoresearch.artifact import RuntimeRequirements, digest, open_candidate, pack_candidate

RUNTIME = "examples.g1_pickup/v4"
CONTRACT = b"""Selected Dex1. SONIC packing in Sim2 at 50 Hz. Source table in calibrated odometry.
During lower every tenth tick after computing the nominal reference, predict the
horizontal displacement for the next command in odometry X,Y, centimeters.
depth float32[1,64,64] max modeled height above table from 640x480 raw head depth,
in 2.5 mm cells centered on measured 154 mm pinch, X then Y, divided by .18 m.
history float32[1,2,9] oldest first. Reference minus measured pinch XYZ in cm,
roll, pitch minus 33 deg, yaw in 0.1 rad, height above .093 m in dm, previous XY command cm.
First history duplicated. Proprioception control sees zero crop.
Original action float32[1,2] smoothed at 50 Hz with gain .2 and held through lift.
The adaptive graph also receives grasp float32[1,5] containing segment progress,
available aperture, measured shaft radians (minimum seen on this closure while
closing), current effort, and close-stage flag.
Every 200 ms during lower and close it emits command float32[1,4] in XY cm,
signed descent time ratio and normalized jaw opening. Approach is measured.
The wrist variant pairs adaptive.onnx with wrist.onnx. The additional observation
is the selected wrist RGB uint8[480,640,3] image at the same 5 Hz stepped capture.
The wrist optical frame is +X right, +Y down, +Z forward. The graph takes
area-resized rgb uint8[1,60,80,3] and attitude float32[1,2], roll and pitch
relative to 33 degrees in 0.1 rad, and reports offset_cm float32[1,2] in
the horizontal axes of the wrist's yaw. Simulator object poses,
contacts and projected centres are restricted to training and evaluation.
Training uses simulated left-hand pickups. Both arms share the same CAD camera convention.
"""


def package(root: Path, fit: Path, method: str, out: Path, revision: str) -> None:
    with tempfile.TemporaryDirectory() as temp:
        meta = Path(temp) / "policy.json"
        meta.write_text(json.dumps({"method": method}))
        contract = Path(temp) / "contract.txt"
        contract.write_bytes(CONTRACT)
        base = root / "input/base.zip"
        files = {"policy.json": meta, "contract.txt": contract, "base.zip": base}
        if method in ("vision", "proprio", "adaptive"):
            files[method + ".onnx"] = fit / (method + ".onnx")
        if method == "wrist":
            files["adaptive.onnx"] = fit / "adaptive.onnx"
            files["wrist.onnx"] = fit / "wrist.onnx"
        if method == "fixed":
            files["fixed.json"] = root / "input/fixed.json"
        pack_candidate(
            out,
            files,
            runtime=RUNTIME,
            entrypoint="policy.json",
            contract="contract.txt",
            requirements=RuntimeRequirements.installed(
                "numpy", "scipy", "onnxruntime", "opencv-contrib-python"
            ),
            source_revision=revision,
            parents=(digest(base),),
        )


@contextmanager
def resolve(path: Path) -> Iterator[tuple[str, Path]]:
    with open_candidate(path, runtime=RUNTIME, contract=CONTRACT) as candidate:
        yield json.loads(candidate.entrypoint.read_text())["method"], candidate.root
