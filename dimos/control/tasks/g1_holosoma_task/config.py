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

"""Configuration and limits shared by manual and programmatic Holosoma control."""

from pathlib import Path
from typing import Literal

import numpy as np
from pydantic import Field, model_validator

from dimos.control.holosoma.models import MODEL_DIR, Variant
from dimos.control.holosoma.policy import CONTROL_RATE, Backend, FloatArray
from dimos.control.sonic.models import sonic_model_directory
from dimos.protocol.service.spec import BaseConfig
from dimos.robot.unitree.g1.commissioning import CommissioningMode


class HolosomaConfig(BaseConfig):
    model_directory: Path = MODEL_DIR
    motion_directory: Path = MODEL_DIR / "motions"
    variant: Variant = "local"
    backend: Backend = "cpu"
    simulation: bool = False
    commissioning: CommissioningMode | None = None
    source: str = "g1"
    learned_reference: bool = False
    reference_planner_path: Path = Field(
        default_factory=lambda: sonic_model_directory() / "planner_sonic.onnx"
    )
    root_source: Literal["simulator_truth", "pointlio", "workspace"] = "simulator_truth"
    root_alignment_source: Literal[
        "simulator_truth", "simulator_truth_once", "survey", "premap", "odometry"
    ] = "simulator_truth"
    root_frame: str = ""
    pelvis_frame: str = ""
    root_timeout: float = Field(default=0.15, gt=0.0)
    root_future_tolerance: float = Field(default=0.01, ge=0.0)
    root_position_innovation: float = Field(default=0.08, gt=0.0)
    root_orientation_innovation: float = Field(default=0.15, gt=0.0)
    tick_rate: float = Field(default=CONTROL_RATE, gt=0.0)
    auto_arm: bool = False
    auto_dry_run: bool = True
    default_ramp_seconds: float = Field(default=3.0, ge=0.0)
    clip_entry_tolerance: float = Field(default=0.15, gt=0.0)
    command_timeout: float = Field(default=0.15, gt=0.0)
    max_forward_speed: float = Field(default=0.2, gt=0.0)
    max_lateral_speed: float = Field(default=0.2, gt=0.0)
    max_yaw_speed: float = Field(default=0.25, gt=0.0)
    world_target_linear_speed: float = Field(default=0.25, gt=0.0)
    world_target_angular_speed: float = Field(default=1.0, gt=0.0)
    gripper_sources: tuple[str, str] | None = None
    interactive_kitchen: bool = False
    tote_action_bundle: Path | None = None
    tote_candidates: Path = Path(__file__).parents[3] / "evals/suites/g1_tote_candidates"

    @property
    def surveyed_workspace(self) -> bool:
        """Manipulation consumes a measured object in a registered workspace."""
        return self.root_alignment_source in ("survey", "premap")

    @model_validator(mode="after")
    def root_contract(self) -> "HolosomaConfig":
        if self.tote_action_bundle and not self.interactive_kitchen:
            raise ValueError("A tote bundle requires interactive actions")
        if self.interactive_kitchen and not (
            self.simulation
            and self.variant == "global_mocap"
            and (self.root_source == "simulator_truth" or self.surveyed_workspace)
        ):
            raise ValueError(
                "GlobalMocap interaction requires simulator truth or a tracked workspace in simulation"
            )
        onboard = (
            self.root_source == "pointlio" and not self.simulation and bool(self.commissioning)
        )
        expected = {
            "pointlio": "odometry"
            if onboard
            else "premap"
            if self.root_alignment_source == "premap"
            else "simulator_truth_once",
            "workspace": "survey",
            "simulator_truth": "simulator_truth",
        }[self.root_source]
        if self.surveyed_workspace and (
            self.variant != "global_mocap"
            or not self.root_frame
            or not self.pelvis_frame
            or (not self.simulation and self.root_frame != "workspace")
        ):
            raise ValueError("Expected GlobalMocap with a surveyed workspace and named pelvis")
        if self.root_alignment_source != expected:
            raise ValueError(f"{self.root_source} requires root_alignment_source={expected}")
        if (
            self.root_source == "pointlio"
            and not onboard
            and (not self.simulation or self.variant == "local")
        ):
            raise ValueError("Point-LIO control is currently a Global simulation qualification")
        if self.commissioning and (
            self.simulation
            or self.variant != "global_mocap"
            or (not onboard and self.root_source != "workspace")
            or (self.commissioning == "operator" and not onboard)
            or (self.commissioning == "supported_stand" and onboard)
            or (onboard and (not self.root_frame or not self.pelvis_frame))
            or self.auto_arm
            or not self.auto_dry_run
            or self.learned_reference != onboard
            or self.default_ramp_seconds < 3
            or self.root_timeout > (0.15 if onboard else 0.075)
        ):
            raise ValueError(
                "Commissioning requires GlobalMocap, measured pelvis localization, a bounded "
                "root deadline, operator activation, dry run and at least a three-second ramp"
            )
        return self

    def bounded_drive(self, values: FloatArray) -> FloatArray:
        # Match the bounded speeds exercised in the sparse movement qualification.
        limits = np.array(
            [
                self.max_forward_speed,
                self.max_lateral_speed,
                self.max_yaw_speed,
            ]
        )
        return np.clip(values, -limits, limits)
