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

"""Portable tote candidates bound to the existing G1 controller and installed assets.

The archive is the opaque file stored by autoresearch. Loading never imports
candidate code, changes the installed controller, arms the robot or creates an
execution. Source JSON remains a development input; deployment bundles declare
and verify the controller model, input semantics and package environment.
"""

import argparse
from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import dataclass
import json
from pathlib import Path
import tempfile

from dimos.autoresearch.artifact import RuntimeRequirements, digest, open_candidate, pack_candidate
from dimos.control.holosoma import models
from dimos.control.sonic import models as sonic_models
from dimos.robot.unitree.g1.motion_reference import CONTROL_RATE, JOINT_NAMES, KEYPOINT_NAMES
from dimos.robot.unitree.g1.packing import PackingCandidate, PackingSite
from dimos.robot.unitree.g1.tote_program import ToteCandidate

RUNTIME = "dimos.robot.unitree.g1.tote_program/v1"
PACKING_RUNTIME = "dimos.robot.unitree.g1.packing/v2"


def tote_contract() -> bytes:
    """Owner-generated semantics; a different binding requires a new candidate."""
    assets = json.loads(models.MANIFEST.read_text())
    contract = {
        "schema": ToteCandidate.model_json_schema(),
        "joint_names": JOINT_NAMES,
        "keypoint_names": KEYPOINT_NAMES,
        "control_rate_hz": CONTROL_RATE,
        "frame": "one gravity-aligned odometry frame; task frame explicitly transformed",
        "pose": "xyz metres, quaternion WXYZ",
        "joint_position": "radians",
        "joint_velocity": "radians/second",
        "root_velocity": "world metres/second; odometry twist is child-frame",
        "reference": "three_point wrists/torso; optional five_point carry adds both ankles at 50 Hz",
        "observations": ["joint state", "IMU", "root odometry", "both grippers", "fresh tote pose"],
        "capabilities": ["GlobalMocap", "Dex1-1 left", "Dex1-1 right", "simulation"],
        "gripper": "normalized opening: 0 closed, 1 open; existing Dex calibration",
        "lifecycle": (
            "Explicit activation. A verified interactive lift can continue through manual driving. "
            "Stop, gripper takeover or a competing control mode interrupts the transfer."
        ),
        "reset": (
            "An episode reset is explicit. Confirmed separation can free the hands in the same "
            "episode. Every retry requires a new request."
        ),
        "privileged_inputs": [
            "simulator object pose and velocity",
            "simulator root odometry",
            "authored object geometry and support patches",
            "simulator neighboring bodies and bounds",
            "solved pad, robot and world contact forces",
        ],
        "feedback_inputs": {
            "workspace": [
                "Registered RGB-D and paired torso and load tags",
                "Pelvis IMU and waist encoders in a surveyed frame",
                "Dex1 jaw feedback and force calibration",
                "Observed level supports and reviewed approach corridor",
            ],
            "simulator_truth": "Privileged inputs for legacy comparisons only",
        },
        "model": assets["models"]["global_mocap"],
        "source_files": {
            name: digest(Path(__file__).with_name(name))
            for name in (
                "manipulation.py",
                "tote_program.py",
                "tote_execution.py",
                "tote_walk.py",
                "tote_actions.py",
                "kitchen_actions.py",
                "kitchen_workspace.py",
                "workspace.py",
                "workspace_localizer.py",
                "whole_body_coordinator.py",
            )
        },
        "geometry_sources": {
            name: digest(Path(__file__).parents[3] / name)
            for name in (
                "robot/unitree/g1/motion_trajectory.py",
                "robot/unitree/g1/root_pose.py",
                "robot/unitree/g1/keypoint_kinematics.py",
                "hardware/end_effectors/unitree/dex1/gripper_target.py",
                "manipulation/surfaces.py",
                "manipulation/grasping/rim.py",
                "manipulation/grasping/tote.py",
                "perception/fiducial/registration.py",
                "perception/fiducial/rgbd.py",
                "perception/localize/support_plane.py",
                "simulation/scenes/kitchen_living/observations.py",
                "simulation/scenes/kitchen_living/room.py",
                "simulation/scenes/kitchen_living/table.py",
            )
        },
        "controller_sources": {
            name: digest(Path(__file__).parents[3] / "control" / name)
            for name in (
                "holosoma/policy.py",
                "holosoma/reference.py",
                "tasks/g1_holosoma_task/config.py",
                "tasks/g1_holosoma_task/g1_holosoma_task.py",
                "tasks/g1_holosoma_task/localization.py",
                "tasks/g1_holosoma_task/diagnostics.py",
            )
        },
    }
    return json.dumps(contract, sort_keys=True, separators=(",", ":")).encode()


def pack_tote_candidate(
    source: Path, destination: Path, *, source_revision: str, lockfile: Path
) -> None:
    """Package validated parameters, owner contract and released learned weights."""
    candidate = ToteCandidate.model_validate_json(source.read_bytes())
    _pack_reference(candidate, destination, source_revision, lockfile, RUNTIME, tote_contract())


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


def _pack_reference(
    candidate: ToteCandidate,
    destination: Path,
    source_revision: str,
    lockfile: Path,
    runtime: str,
    semantics: bytes,
) -> None:
    models.setup_models(variants=[candidate.variant], check=True)
    model = models.model_path(candidate.variant)
    with tempfile.TemporaryDirectory(prefix="dimos-tote-pack-") as temporary:
        directory = Path(temporary)
        config, contract = directory / "program.json", directory / "contract.json"
        config.write_text(candidate.model_dump_json(indent=2))
        contract.write_bytes(semantics)
        pack_candidate(
            destination,
            {
                "program.json": config,
                "contract.json": contract,
                model.name: model,
                "environment.lock": lockfile,
            },
            runtime=runtime,
            entrypoint="program.json",
            contract="contract.json",
            requirements=RuntimeRequirements.installed(
                "dimos",
                "pydantic",
                "numpy",
                "scipy",
                "holosoma-inference",
                "onnxruntime",
                "mujoco",
            ),
            source_revision=source_revision,
        )


@dataclass(frozen=True)
class ToteArtifact:
    candidate: ToteCandidate
    model_directory: Path


@contextmanager
def open_tote_candidate(path: Path) -> Iterator[ToteArtifact]:
    """Keep archive assets alive for the existing controller's execution lifetime."""
    if path.suffix == ".json":
        candidate = ToteCandidate.model_validate_json(path.read_bytes())
        models.setup_models(variants=[candidate.variant], check=True)
        yield ToteArtifact(candidate, models.MODEL_DIR)
    elif path.suffix == ".zip":
        with open_candidate(path, runtime=RUNTIME, contract=tote_contract()) as resolved:
            candidate = ToteCandidate.model_validate_json(resolved.entrypoint.read_bytes())
            models.setup_models(resolved.root, variants=[candidate.variant], check=True)
            yield ToteArtifact(candidate, resolved.root)
    else:
        raise ValueError("Tote candidate must be a development JSON or validated ZIP bundle")


@contextmanager
def open_packing_candidate(path: Path) -> Iterator[tuple[PackingCandidate, Path]]:
    """Validate the full portable artifact before constructing the normal policy owner."""
    with open_candidate(path, runtime=PACKING_RUNTIME, contract=packing_contract()) as resolved:
        policy = PackingCandidate.model_validate_json(resolved.entrypoint.read_bytes())
        directory = sonic_models.sonic_model_directory()
        sonic_models.setup_models(directory, motions=False, check=True)
        yield policy, directory


def load_tote_candidate(path: Path, *, model_directory: Path = models.MODEL_DIR) -> ToteCandidate:
    """Bind to an already loaded controller without replacing its model or state."""
    if path.suffix == ".json":
        return ToteCandidate.model_validate_json(path.read_bytes())
    with open_tote_candidate(path) as artifact:
        model = models.model_path(artifact.candidate.variant, model_directory)
        packaged = models.model_path(artifact.candidate.variant, artifact.model_directory)
        if digest(model) != digest(packaged):
            raise ValueError("Candidate model differs from the installed controller model")
        return artifact.candidate


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("destination", type=Path)
    parser.add_argument("--source-revision", required=True)
    parser.add_argument("--lockfile", type=Path, required=True)
    args = parser.parse_args()
    pack_tote_candidate(
        args.source, args.destination, source_revision=args.source_revision, lockfile=args.lockfile
    )
    print(f"Validated candidate: {load_tote_candidate(args.destination).name}")


if __name__ == "__main__":
    main()
