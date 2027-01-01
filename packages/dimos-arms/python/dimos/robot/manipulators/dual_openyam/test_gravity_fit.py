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

"""The gravity fit of the calibration, on the model of a real arm."""

from collections.abc import Mapping

import numpy as np
from numpy.typing import NDArray
import pinocchio as pin

from dimos.control.calibration.gravity_fit import Compensation, Measurement, fit_gravity, totals
from dimos.control.calibration.gravity_poses import ArmModel, generate_poses
from dimos.control.calibration.spec import WorkspaceGuard, specs_from_robot
from dimos.robot.manipulators._offline_model_test_helpers import (
    offline_robot_assets,
    require_model,
)
from dimos.robot.manipulators.dual_openyam.config import DUAL_OPENYAM

# A table 30 mm below the bases, the fingertip 150 mm in front of them.
BENCH = WorkspaceGuard.for_bench(floor_z_m=-0.03, min_x_m=0.15)
# A camera and bracket on the gripper, a heavier forearm: what the rig likely has.
# Link: (d mass kg, d(m*c) kg m).
PERTURBATION: dict[str, tuple[float, NDArray[np.float64]]] = {
    "left_link6": (0.25, np.array([-0.02, 0.0, -0.01])),
    "left_link3": (0.15, np.array([0.0, 0.0, -0.02])),
}


def perturbed_model(
    arm: ArmModel, perturbation: Mapping[str, tuple[float, NDArray[np.float64]]]
) -> pin.Model:
    """``arm``'s model with masses and first moments added to the named links: the "true" arm."""
    model = arm.model.copy()
    for link, (d_mass, d_moment) in perturbation.items():
        joint_id = int(model.frames[model.getFrameId(link, pin.FrameType.BODY)].parentJoint)
        inertia = model.inertias[joint_id]
        mass = inertia.mass + d_mass
        com = (inertia.mass * inertia.lever + d_moment) / mass
        model.inertias[joint_id] = pin.Inertia(mass, com, inertia.inertia)
    return model


def test_the_left_openyam_fit_is_not_held_by_its_joint1_and_finds_the_truth() -> None:
    with offline_robot_assets():
        require_model(DUAL_OPENYAM.gravity_model, "Dual OpenYAM")
        arm = ArmModel(specs_from_robot(DUAL_OPENYAM, workspace=BENCH)[0])
    arm.clearance_m = 0.02
    poses = generate_poses(arm, count=12, margin_rad=0.05, grid_points=200).identification[:-1]
    truth, dithered = perturbed_model(arm, PERTURBATION), arm.joint_names[1:]
    measurements = []
    for pose in poses:
        joint_positions = np.asarray(pose.joints_rad)
        left_over = pin.computeGeneralizedGravity(
            truth, truth.createData(), joint_positions
        ) - arm.gravity(joint_positions)
        measurements += [
            Measurement(
                pose.name, joint, 40.0, 1.0, pose.as_targets(), float(left_over[joint_index]), 0.0
            )
            for joint_index, joint in enumerate(arm.joint_names)
            if joint in dithered
        ]
    fit = fit_gravity(arm, measurements, Compensation(True), dithered)

    assert fit.held_joints == {} and fit.rank == 10
    assert totals(fit)["held_out"] < 1e-6 < 0.1 < totals(fit)["urdf"]
