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

"""Bind a G1 packing program to its pinned runtime and model digests."""

from collections.abc import Iterator
from contextlib import contextmanager
import json
from pathlib import Path
import tempfile

from dimos.autoresearch.artifact import RuntimeRequirements, digest, open_candidate, pack_candidate
from dimos.control.sonic import models as sonic_models
from dimos.control.tasks.g1_anchor_task import profile as anchor
from dimos.robot.unitree.g1.motion_reference import CONTROL_RATE, JOINT_NAMES, KEYPOINT_NAMES
from dimos.robot.unitree.g1.packing import PackingCandidate, PackingSite

PACKING_RUNTIME = "dimos.robot.unitree.g1.packing/v2"


def resolve_scene_model(directory: Path, perception_sha256: str | None) -> Path | None:
    """Resolve the scene network pinned by the packing program."""
    if perception_sha256 is None:
        return None
    model = directory / "scene.onnx"
    if digest(model) != perception_sha256:
        raise ValueError("Scene network differs from the selected perception model")
    return model


def packing_contract(*, anchor_runtime: Path | None = None) -> bytes:
    """Bind the policy to the sensor and reference implementation, never to the evaluator."""
    policy_paths: tuple[str, ...]
    if anchor_runtime is not None:
        controller = "Anchor 1 sparse wrist, pelvis and ankle references with MotionBricks"
        assets = dict(
            repo=anchor.MODEL_REPOSITORY,
            revision=anchor.MODEL_REVISION,
            sha256=anchor.MODEL_FILES,
            native={
                f: digest(anchor_runtime / f) for f in ("anchor-offline-policy", "anchor-planner")
            },
        )
        policy_paths = (
            "control/tasks/g1_anchor_task/task.py",
            "control/tasks/g1_anchor_task/packing.py",
            "control/tasks/g1_anchor_task/native.py",
            "control/tasks/g1_anchor_task/profile.py",
            "control/tasks/g1_anchor_task/_registry.py",
        )
    else:
        controller = (
            "SONIC v1.1 planner with 17 ONNX-order waist and arm references, encoder, decoder"
        )
        assets = dict(
            repo=sonic_models.MODEL_REPOSITORY,
            revision=sonic_models.MODEL_REVISION,
            sha256=sonic_models.MODEL_FILES,
        )
        policy_paths = (
            "control/tasks/g1_sonic_wbc_task/g1_sonic_wbc_task.py",
            "control/tasks/g1_sonic_wbc_task/dex1.py",
            "control/tasks/g1_sonic_wbc_task/_registry.py",
            "control/sonic/sonic_pipeline.py",
            "robot/unitree/g1/pickup_policy.py",
            "robot/unitree/g1/pickup_observation.py",
            "robot/unitree/g1/wrist_policy.py",
        )
    semantics = dict(
        joint_names=list(JOINT_NAMES),
        keypoint_names=list(KEYPOINT_NAMES),
        control_rate_hz=CONTROL_RATE,
        pose="Metres and WXYZ in the registered workspace",
        reference=controller,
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
            "Walking uses the onboard state. An empty-handed turn or approach "
            "requires a new inventory before reaching. Use the bottle-side hand for pickup."
        ),
        root="Survey odometry, inertial propagation from calibrated pelvis IMU. Preserve capture age.",
        privileged_inputs=[],
        lifecycle=(
            "Observed transfer. The hardware SONIC selection exposes only the bottle step. Operator or stale feedback cancels. "
            "Home returns empty arms at the current stance. Only a verified supported pickup may open in place."
        ),
        assets=assets,
        sources={
            path: digest(Path(__file__).parents[3] / path)
            for path in (
                "robot/unitree/g1/carry.py",
                "robot/unitree/g1/reach.py",
                "robot/unitree/g1/visual_motion.py",
                "robot/unitree/g1/packing.py",
                "robot/unitree/g1/packing_actions.py",
                "robot/unitree/g1/packing_skills.py",
                "robot/unitree/g1/body_reference.py",
                "robot/unitree/g1/onboard_workspace.py",
                "robot/unitree/g1/pickup_worker.py",
                "robot/unitree/g1/packing_sensors.py",
                "sim2/clock.py",
                "sim2/projection.py",
                "hardware/end_effectors/unitree/dex1/sim.py",
                "robot/unitree/g1/gravity_support.py",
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
                "robot/unitree/g1/packing_control.py",
                *policy_paths,
                "hardware/end_effectors/unitree/dex1/gripper_target.py",
                "hardware/end_effectors/unitree/dex1/kinematics.py",
                "mapping/relocalization/position_icp.py",
                "perception/localize/rim.py",
                "perception/localize/pump_bottles.py",
                "perception/localize/scene_centers.py",
                "perception/localize/support_plane.py",
                "orchestration/action_routine.py",
                "orchestration/engine.py",
                "agents/skills/contextual.py",
            )
        },
    )
    return json.dumps(semantics, sort_keys=True, separators=(",", ":")).encode()


def pack_packing_candidate(
    candidate: PackingCandidate,
    destination: Path,
    *,
    source_revision: str,
    lockfile: Path,
    anchor_runtime: Path | None = None,
) -> None:
    """Bind the frozen model digests without duplicating weights per trial."""
    _check_controller(candidate, anchor_runtime)
    with tempfile.TemporaryDirectory(prefix="dimos-g1-pack-") as temporary:
        config, contract = Path(temporary) / "program.json", Path(temporary) / "contract.json"
        config.write_text(candidate.model_dump_json(indent=2))
        contract.write_bytes(packing_contract(anchor_runtime=anchor_runtime))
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


def _check_controller(policy: PackingCandidate, anchor_runtime: Path | None) -> Path:
    if policy.variant == "sonic_v1_1" and anchor_runtime is None:
        directory = sonic_models.sonic_model_directory()
        sonic_models.setup_models(directory, motions=False, check=True)
        return directory
    if policy.variant == "anchor_1_release_v0" and anchor_runtime is not None:
        for name, expected in anchor.MODEL_FILES.items():
            if digest(anchor_runtime / name) != expected:
                raise ValueError(f"Unexpected Anchor model file {name}")
        return anchor_runtime
    raise ValueError("The controller and packing program must match")


@contextmanager
def open_packing_candidate(
    path: Path, *, anchor_runtime: Path | None = None
) -> Iterator[tuple[PackingCandidate, Path]]:
    """Validate the program, installed controller, model and command contract."""
    contract = packing_contract(anchor_runtime=anchor_runtime)
    with open_candidate(path, runtime=PACKING_RUNTIME, contract=contract) as resolved:
        policy = PackingCandidate.model_validate_json(resolved.entrypoint.read_bytes())
        yield policy, _check_controller(policy, anchor_runtime)
