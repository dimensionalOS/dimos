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

"""Independent score from solved contacts and poses, never a controller receipt."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.evals.environments.lib.packing_score import _Force, _pickup_forces, _tilt


def grade(
    phase: np.ndarray[Any, Any],
    loads: np.ndarray[Any, Any],
    force: np.ndarray[Any, Any],
    surface: float,
    outside: np.ndarray[Any, Any],
) -> dict[str, Any]:
    """The final 500 ms of lift must show one continuous, upright, two-pad pinch."""
    airborne = force[:, _Force.BOTTLE_SOURCE] < 0.5
    normal, help_force, hand = _pickup_forces(
        force[:, _Force.BOTTLE : _Force.TOTE], force[:, _Force.BOTTLE_OTHER], airborne
    )
    height = loads[:, 2] - surface
    tilt = _tilt(loads)
    phases = np.repeat(phase, 10)
    lifted = (
        (phases == "lift")
        & airborne
        & (height >= 0.12)
        & (tilt <= 20)
        & (normal >= 1)
        & (help_force < 1)
        & outside
    )
    end = int(np.flatnonzero(phases == "move")[0]) if "move" in phase else len(phases)
    final = slice(max(0, end - 250), end)
    lower = phases == "lower"
    drift = np.linalg.norm(loads[:, :2] - loads[0, :2], axis=1)
    return dict(
        pickup=bool("move" in phase and end >= 250 and lifted[final].all()),
        entered=bool(lower.any()),
        hand=hand,
        closed=bool("close" in phase),
        airborne_s=float(lifted.sum() * 0.002),
        peak_mm=float(height.max() * 1000),
        final_min_mm=float(height[final].min() * 1000),
        final_tilt_deg=float(tilt[final].max()),
        final_min_pad_n=float(normal[final].min()),
        final_help_n=float(help_force[final].max()),
        before_close_mm=float(drift[lower].max(initial=0) * 1000),
        before_close_n=float(force[lower, _Force.BOTTLE : _Force.TOTE].max(initial=0)),
        before_close_deg=float(tilt[lower].max(initial=0)),
    )


def score(path: Path, site: dict[str, Any]) -> dict[str, Any]:
    with np.load(path) as a:
        tote, bottle = a["tote"], a["loads"]
        rotated = (
            Rotation.from_quat(tote[:, 3:], scalar_first=True)
            .inv()
            .apply(bottle[:, :3] - tote[:, :3])
        )
        outside = (np.abs(rotated[:, :2]) >= np.array(site["tote_m"][:2]) * 0.5 - 0.005).any(axis=1)
        result = grade(a["phase"], bottle, a["contact"], site["source"]["height"], outside)
        result.update(
            case=str(a["case"]),
            method=str(a["method"]),
            failure=str(a["fail"]),
            actor=str(a["actor"]),
            candidate=str(a["candidate"]),
        )
        return result
