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

from pydantic import Field

from dimos.control.calibration.contact import LoadDynamics
from dimos.evals.environments.g1_tote import OBJECT_BODY, ToteConfig, ToteEnvironment, ToteRun
from dimos.evals.environments.lib.g1_plant import DEX1_PADS
from dimos.evals.environments.lib.load_dynamics import apply_load
from dimos.evals.environments.lib.model_snapshot import save_model_snapshot


class ToteSensitivityConfig(ToteConfig):
    mass_factor: float = Field(default=1.0, ge=1.0, le=2.0)
    grip_friction: float = Field(default=1.0, ge=0.2, le=1.0)


class ToteSensitivityEnvironment(ToteEnvironment):
    config: ToteSensitivityConfig

    def start(self, modules: Sequence[str], *, requires_mcp: bool = False) -> ToteRun:
        env = super().start(modules, requires_mcp=requires_mcp)
        model, data = env.plant.backend.model, env.plant.backend.data
        material = LoadDynamics(
            mass_kg=float(model.body_mass[model.body(OBJECT_BODY).id]) * self.config.mass_factor,
            sliding_coefficient=self.config.grip_friction,
        )
        applied = apply_load(model, data, OBJECT_BODY, DEX1_PADS, material, cap_friction=True)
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
            **applied,
            "candidate": "frozen tilted-transfer; no tuning in this probe",
        }
        manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
        return env
