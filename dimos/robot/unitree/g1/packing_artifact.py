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

"""Bind a SONIC packing program to its pinned runtime and model digests."""

from collections.abc import Iterator
from contextlib import contextmanager
import json
from pathlib import Path
import tempfile

from dimos.autoresearch.artifact import RuntimeRequirements, digest, open_candidate, pack_candidate
from dimos.control.sonic import models as sonic_models
from dimos.robot.unitree.g1.motion_reference import CONTROL_RATE, JOINT_NAMES, KEYPOINT_NAMES
from dimos.robot.unitree.g1.packing import PackingCandidate, PackingSite

PACKING_RUNTIME = "dimos.robot.unitree.g1.packing/v2"


def packing_contract() -> bytes:
    """Bind the policy to the sensor and reference implementation, never to the evaluator."""
    semantics = dict(
        joint_names=list(JOINT_NAMES),
        keypoint_names=list(KEYPOINT_NAMES),
        control_rate_hz=CONTROL_RATE,
        pose="Metres and WXYZ in the registered workspace",
        reference="SONIC v1.1 planner with 17 ONNX-order waist and arm references, encoder, decoder",
        gripper="Dex1-1 calibrated opening commands and measured shaft feedback",
        schema=PackingCandidate.model_json_schema(),
        site=PackingSite.model_json_schema(),
        frames="Register pelvis attitude to the surveyed room. X across aisle, Z up. Stance faces -X.",
        observations=[
            "Synchronized 25 Hz MID-360 cloud, pelvis IMU and waist encoders in registered survey",
            "50 Hz joint states, pelvis IMU, left and right shaft position and effort",
            "Registered head RGB-D at observation gates and measured opposing support patches",
        ],
        routine=["load observed bottle into measured tote", "deliver observed loaded tote"],
        approach=(
            "SONIC walking uses the onboard state. An empty-handed turn or approach "
            "requires a new inventory before reaching. Use the bottle-side hand for pickup."
        ),
        root="Survey odometry, inertial propagation from calibrated pelvis IMU. Preserve capture age.",
        privileged_inputs=[],
        lifecycle=(
            "One simulated episode. No automatic retries. Operator or stale feedback cancels. "
            "Home returns empty arms at the current stance. Only a verified supported pickup may open in place."
        ),
        assets={
            "repo": sonic_models.MODEL_REPOSITORY,
            "revision": sonic_models.MODEL_REVISION,
            "sha256": sonic_models.MODEL_FILES,
        },
        sources={
            path: digest(Path(__file__).parents[3] / path)
            for path in (
                "robot/unitree/g1/packing.py",
                "robot/unitree/g1/packing_actions.py",
                "robot/unitree/g1/packing_coordinator.py",
                "robot/unitree/g1/packing_sensors.py",
                "sim2/clock.py",
                "robot/unitree/g1/packing_support.py",
                "robot/unitree/g1/commissioning.py",
                "robot/unitree/g1/policy_commands.py",
                "robot/unitree/g1/manip_config.py",
                "robot/unitree/g1/g1.urdf",
                "manipulation/planning/kinematics/pinocchio_ik.py",
                "robot/unitree/g1/manipulation.py",
                "robot/unitree/g1/tote_walk.py",
                "robot/unitree/g1/kitchen_workspace.py",
                "robot/unitree/g1/whole_body_coordinator.py",
                "robot/unitree/g1/survey_tracking.py",
                "robot/unitree/g1/lio.py",
                "robot/unitree/g1/keypoint_kinematics.py",
                "robot/unitree/g1/motion_trajectory.py",
                "robot/unitree/g1/motion_reference.py",
                "robot/unitree/g1/root_pose.py",
                "control/tasks/g1_sonic_wbc_task/g1_sonic_wbc_task.py",
                "control/tasks/g1_sonic_wbc_task/packing.py",
                "control/tasks/g1_sonic_wbc_task/_registry.py",
                "control/sonic/sonic_pipeline.py",
                "hardware/end_effectors/unitree/dex1/gripper_target.py",
                "hardware/end_effectors/unitree/dex1/kinematics.py",
                "mapping/relocalization/position_icp.py",
                "perception/localize/rim.py",
                "perception/localize/pump_bottles.py",
                "perception/localize/support_plane.py",
                "orchestration/action_routine.py",
                "orchestration/engine.py",
                "agents/skills/contextual.py",
            )
        },
    )
    return json.dumps(semantics, sort_keys=True, separators=(",", ":")).encode()


def pack_packing_candidate(
    candidate: PackingCandidate, destination: Path, *, source_revision: str, lockfile: Path
) -> None:
    """Bind the frozen model digests without duplicating weights per trial."""
    sonic_models.setup_models(sonic_models.sonic_model_directory(), motions=False, check=True)
    with tempfile.TemporaryDirectory(prefix="dimos-sonic-pack-") as temporary:
        config, contract = Path(temporary) / "program.json", Path(temporary) / "contract.json"
        config.write_text(candidate.model_dump_json(indent=2))
        contract.write_bytes(packing_contract())
        pack_candidate(
            destination,
            {"program.json": config, "contract.json": contract, "environment.lock": lockfile},
            runtime=PACKING_RUNTIME,
            entrypoint="program.json",
            contract="contract.json",
            requirements=RuntimeRequirements.installed(
                "dimos",
                "pydantic",
                "numpy",
                "scipy",
                "onnxruntime",
                "mujoco",
                "pin",
                "opencv-contrib-python",
            ),
            source_revision=source_revision,
        )


@contextmanager
def open_packing_candidate(path: Path) -> Iterator[tuple[PackingCandidate, Path]]:
    """Validate the full portable artifact before constructing the normal policy owner."""
    with open_candidate(path, runtime=PACKING_RUNTIME, contract=packing_contract()) as resolved:
        policy = PackingCandidate.model_validate_json(resolved.entrypoint.read_bytes())
        directory = sonic_models.sonic_model_directory()
        sonic_models.setup_models(directory, motions=False, check=True)
        yield policy, directory
