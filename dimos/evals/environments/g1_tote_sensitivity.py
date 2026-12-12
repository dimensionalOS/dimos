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

"""Post-selection sensitivity probes, separate from the frozen acceptance suite.

These scenarios are declared engineering assumptions, not measured real-world
ranges or additional reserved seeds. They challenge the frozen candidate only;
they must not be pooled into its held-out score or used to retune that artifact.
"""

from collections.abc import Sequence
import json

import mujoco
import numpy as np
from pydantic import Field

from dimos.evals.environments.g1_tote import OBJECT_BODY, ToteConfig, ToteEnvironment, ToteRun
from dimos.evals.environments.lib.model_snapshot import save_model_snapshot


class ToteSensitivityConfig(ToteConfig):
    mass_factor: float = Field(default=1.0, ge=1.0, le=2.0)
    grip_friction: float = Field(default=1.0, ge=0.2, le=1.0)


class ToteSensitivityEnvironment(ToteEnvironment):
    config: ToteSensitivityConfig

    def start(self, modules: Sequence[str], *, requires_mcp: bool = False) -> ToteRun:
        env = super().start(modules, requires_mcp=requires_mcp)
        model, data = env.plant.backend.model, env.plant.backend.data
        body = model.body(OBJECT_BODY).id
        original_mass = float(model.body_mass[body])
        model.body_mass[body] *= self.config.mass_factor
        model.body_inertia[body] *= self.config.mass_factor
        fingers = {
            model.body(f"main/{side}_hand/finger_{finger}").id
            for side in ("left", "right")
            for finger in (1, 2)
        }
        geoms = np.flatnonzero(
            np.isin(model.geom_bodyid, [body, *fingers])
            & ((model.geom_contype != 0) | (model.geom_conaffinity != 0))
        )
        if model.npair or np.any(model.geom_priority[geoms] != 0):
            raise ValueError(
                "Sensitivity assumes default-priority geom contacts, without explicit pairs"
            )
        original_friction = model.geom_friction[geoms, 0].copy()
        # MuJoCo uses the larger sliding coefficient at equal priority. Lower
        # both contacting surfaces; changing only the tote would do nothing
        # while the finger's coefficient remains 1.0.
        model.geom_friction[geoms, 0] = np.minimum(
            model.geom_friction[geoms, 0], self.config.grip_friction
        )
        mujoco.mj_setConst(model, data)  # type: ignore[attr-defined]
        manifest_path = env.artifacts["manifest"]
        manifest = json.loads(manifest_path.read_text())
        snapshot = env.artifacts["model"]
        # Preserve the original immutable hardlink and make a distinct snapshot.
        snapshot.rename(snapshot.with_name("nominal-plant.mjb"))
        manifest["nominal_plant_sha256"] = manifest["plant_sha256"]
        manifest["plant_sha256"] = save_model_snapshot(
            model, snapshot, self.config.output_root / "models"
        )
        manifest["sensitivity"] = {
            "scope": "post-selection assumed-property challenge; not heldout acceptance or real calibration",
            "mass_before_kg": original_mass,
            "mass_after_kg": float(model.body_mass[body]),
            "inertia_scale": self.config.mass_factor,
            "grip_sliding_friction": self.config.grip_friction,
            "geoms": [model.geom(int(g)).name for g in geoms],
            "sliding_friction_before": original_friction.tolist(),
            "sliding_friction_after": model.geom_friction[geoms, 0].tolist(),
            "torsional_and_rolling_friction": "unchanged",
            "candidate": "frozen tilted-transfer; no tuning in this probe",
        }
        manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
        return env
