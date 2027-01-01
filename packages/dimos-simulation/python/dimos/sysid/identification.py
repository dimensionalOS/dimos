# Copyright 2027 Dimensional Inc.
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

"""Estimate physical properties from measured responses to known inputs."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Protocol

import numpy as np
from numpy.typing import NDArray
from scipy.optimize import least_squares

from dimos.sysid.calibration import Calibration, Property, Value

Array = NDArray[np.float64]


@dataclass(frozen=True)
class Parameter:
    """One bounded quantity, optionally shared by multiple named targets."""

    targets: tuple[str, ...]
    property: Property
    initial: float
    lower: float
    upper: float


class Replay(Protocol):
    """One motion, replayable from its measured start with different physical values."""

    capture_sha256: str
    model_revision: int

    def residuals(self, values: tuple[Value, ...]) -> Mapping[str, Array]:
        """Predicted minus measured samples, by channel. Empty values use the nominal plant."""
        ...


@dataclass(frozen=True)
class Fit:
    calibration: Calibration
    # In parameter order. A bound or weak sensitivity merits another experiment.
    active_bounds: tuple[int, ...]
    sensitivity: tuple[float, ...]
    singular_values: tuple[float, ...]
    rank: int


def _revision(windows: Sequence[Replay]) -> int:
    if not windows or len({w.model_revision for w in windows}) != 1:
        raise ValueError("Expected motions for one model revision")
    return windows[0].model_revision


def identify(
    windows: Sequence[Replay],
    parameters: Sequence[Parameter],
    *,
    unit: str,
    diff_step: float | None = None,
) -> Fit:
    """Minimize the sum of squared sample errors. Use commensurate channels."""
    revision = _revision(windows)
    if not parameters or any(not p.targets for p in parameters):
        raise ValueError("Specify the physical properties to fit")

    def values(x: Array) -> tuple[Value, ...]:
        return tuple(
            Value(target=name, property=p.property, value=v)
            for p, v in zip(parameters, x, strict=True)
            for name in p.targets
        )

    def residual(x: Array) -> Array:
        trial = values(x)
        return np.concatenate(
            [error for window in windows for error in window.residuals(trial).values()]
        )

    result = least_squares(
        residual,
        [p.initial for p in parameters],
        bounds=([p.lower for p in parameters], [p.upper for p in parameters]),
        x_scale="jac",
        diff_step=diff_step,
    )
    if not result.success:
        raise RuntimeError(result.message)
    profile = Calibration(
        schema_version=1,
        unit=unit,
        model_revision=revision,
        fit_sha256=tuple(sorted({w.capture_sha256 for w in windows})),
        values=values(result.x),
    )
    return Fit(
        profile,
        tuple(int(b) for b in result.active_mask),
        tuple(np.linalg.norm(result.jac, axis=0)),
        tuple(np.linalg.svd(result.jac, compute_uv=False)),
        int(np.linalg.matrix_rank(result.jac)),
    )


def score(windows: Sequence[Replay], calibration: Calibration | None = None) -> dict[str, float]:
    """Per-channel held-out RMSE, in the original measurement units."""
    revision = _revision(windows)
    values: tuple[Value, ...] = ()
    if calibration is not None:
        if calibration.model_revision != revision:
            raise ValueError("Calibration belongs to a different model")
        if any(w.capture_sha256 in calibration.fit_sha256 for w in windows):
            raise ValueError("Validation uses a fit capture")
        values = calibration.values
    errors: dict[str, list[Array]] = {}
    for window in windows:
        for name, series in window.residuals(values).items():
            errors.setdefault(name, []).append(series)
    return {
        name: float(np.sqrt(np.mean(np.square(np.concatenate(series)))))
        for name, series in errors.items()
    }
