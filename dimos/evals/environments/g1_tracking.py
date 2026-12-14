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

"""Deterministic tracker fidelity in the existing sim2 apartment/Dex plant.

This environment owns physics and recording. It starts no module workers and
never connects to a robot. Live operator/camera acceptance is a separate suite.
"""

import argparse
from collections.abc import Sequence
from dataclasses import dataclass
import hashlib
import importlib.metadata
import json
import math
from pathlib import Path
import shutil
import tempfile
from typing import Any, Literal

from holosoma_inference.tracking.reference import forward_difference_joint_velocity
import mujoco
import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, Field, model_validator
import requests
from scipy.spatial.transform import Rotation

from dimos.constants import CACHE_DIR, STATE_DIR
from dimos.control.holosoma.policy import JOINT_NAMES, KEYPOINT_NAMES, SparseReference
from dimos.evals.agents.base import EvalSubject
from dimos.evals.environments.base import Environment, EnvironmentConfig
from dimos.evals.environments.lib.arrival import ArrivalLimits
from dimos.evals.environments.lib.g1_plant import apartment_plant, hold_grippers
from dimos.evals.environments.lib.model_snapshot import save_model_snapshot
from dimos.evals.types import Outcome, RunningEnvironment
from dimos.memory.store.sqlite import SqliteStore
from dimos.robot.unitree.g1.policy_handover import HANDOVER_LIMITS
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.projection import JointTargets

MOTION_REVISION = "caf7fe462e21672b9ef68ed53682c7ec291a2236"
MOTION_NAME = "sub3_largebox_003_mj.npz"
MOTION_SHA256 = "296303f225a70013e719be9e594d1f528366df405753422a59bbea12deb392bf"
MOTION_PATH = CACHE_DIR / "holosoma" / "motions" / MOTION_NAME
MOTION_URL = (
    f"https://raw.githubusercontent.com/amazon-far/holosoma/{MOTION_REVISION}/"
    f"src/holosoma/holosoma/data/motions/g1_29dof/whole_body_tracking/{MOTION_NAME}"
)

# Declared before candidate scoring. These are dense imitation gates, not tote
# placement tolerances or evidence of operator acceptance.
DENSE_LIMITS = {
    "pelvis_height_min_m": 0.45,
    "joint_velocity_max_rad_s": 35.0,
    "joint_rmse_rad": 0.35,
    "root_rmse_m": 0.25,
    "wrist_rmse_m": 0.15,
}


def sha256(path: Path) -> str:
    with path.open("rb") as source:
        return hashlib.file_digest(source, "sha256").hexdigest()


def install_motion(path: Path = MOTION_PATH) -> None:
    """Explicit, atomic download from the pinned upstream revision."""
    if path.is_file() and sha256(path) == MOTION_SHA256:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as target:
        temporary = Path(target.name)
        try:
            with requests.get(MOTION_URL, stream=True, timeout=(10, 120)) as response:
                response.raise_for_status()
                for block in response.iter_content(chunk_size=1024 * 1024):
                    target.write(block)
            target.close()
            if sha256(temporary) != MOTION_SHA256:
                raise ValueError("Downloaded comparison reference failed SHA256 verification")
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)


@dataclass(frozen=True)
class DenseMotion:
    path: Path
    joints: NDArray[np.float64]
    velocities: NDArray[np.float64]
    positions: NDArray[np.float64]
    orientations: NDArray[np.float64]
    body_names: tuple[str, ...]

    @classmethod
    def load(
        cls,
        path: Path,
        spawn: NDArray[np.float64],
        *,
        expected_sha256: str | None = None,
        heading_rad: float = 0.0,
    ) -> "DenseMotion":
        if sha256(path) != (expected_sha256 or MOTION_SHA256):
            raise ValueError(f"Reference checksum mismatch: {path}")
        if spawn.shape != (3,) or not np.isfinite(spawn).all() or not np.isfinite(heading_rad):
            raise ValueError("Reference spawn and heading must be finite")
        with np.load(path, allow_pickle=False) as data:
            if float(data["fps"].item()) != 50:
                raise ValueError("The matched tracker reference must be 50 Hz")
            names = list(map(str, data["joint_names"]))
            if len(names) != 29 or len(set(names)) != 29 or set(names) != set(JOINT_NAMES):
                raise ValueError("Reference requires the 29 distinct G1 joint names")
            order = [names.index(name) for name in JOINT_NAMES]
            recorded_joints = np.asarray(data["joint_pos"], dtype=np.float64)
            if (
                recorded_joints.ndim != 2
                or recorded_joints.shape[1] != 36
                or not len(recorded_joints)
            ):
                raise ValueError("Reference joint_pos must contain root pose plus 29 joints")
            joints = recorded_joints[:, 7:][:, order]
            velocities = forward_difference_joint_velocity(joints.astype(np.float32), 50).astype(
                np.float64
            )
            velocities[-1] = 0  # terminal reference holds, as ReferenceMotion.joint_vel does
            positions = np.asarray(data["body_pos_w"], dtype=np.float64)
            orientations = np.asarray(data["body_quat_w"], dtype=np.float64)
            body_names = tuple(map(str, data["body_names"]))
        frames, bodies = len(joints), len(body_names)
        if (
            len(set(body_names)) != bodies
            or "pelvis" not in body_names
            or positions.shape != (frames, bodies, 3)
            or orientations.shape != (frames, bodies, 4)
        ):
            raise ValueError("Reference body names and pose arrays must have matching shapes")
        if not all(
            np.isfinite(values).all() for values in (joints, positions, orientations)
        ) or not np.allclose(np.linalg.norm(orientations, axis=-1), 1.0, atol=1e-5, rtol=0):
            raise ValueError("Reference poses must be finite with unit WXYZ quaternions")
        pelvis = body_names.index("pelvis")
        initial = positions[0, pelvis]
        matrix = Rotation.from_quat(orientations[0, pelvis], scalar_first=True).as_matrix()
        correction = Rotation.from_euler("z", heading_rad - np.arctan2(matrix[1, 0], matrix[0, 0]))
        offset = np.array([initial[0], initial[1], 0.0])
        positions = correction.apply((positions - offset).reshape(-1, 3)).reshape(positions.shape)
        positions += [spawn[0], spawn[1], 0.0]  # apartment floor is z=0
        orientations = (
            (correction * Rotation.from_quat(orientations.reshape(-1, 4), scalar_first=True))
            .as_quat(scalar_first=True)
            .reshape(orientations.shape)
        )
        return cls(path, joints, velocities, positions, orientations, body_names)

    def qpos(self, frame: int) -> NDArray[np.float64]:
        frame = min(max(frame, 0), len(self.joints) - 1)
        pelvis = self.body_names.index("pelvis")
        return np.asarray(
            np.r_[
                self.positions[frame, pelvis], self.orientations[frame, pelvis], self.joints[frame]
            ],
            dtype=np.float64,
        )

    def sparse(
        self,
        frame: int,
        offsets: Sequence[int],
        mode: Literal["three_point", "five_point"] = "three_point",
    ) -> SparseReference:
        """The same reference with native sparse visibility; five-point includes ankles.

        Preserve native lookahead order and hold the final pose past the motion
        end. Pelvis/feet arrays are present but masked by the native mode.
        These targets come from the recorded robot motion, not invented XR data.
        """
        if frame < 0 or len(offsets) == 0 or any(offset < 0 for offset in offsets):
            raise ValueError("Sparse motion requires nonnegative frames and a lookahead")
        indices = np.minimum(frame + np.asarray(offsets), len(self.joints) - 1)
        bodies = [self.body_names.index(name) for name in KEYPOINT_NAMES]
        return SparseReference(
            mode,
            self.positions[indices][:, bodies].copy(),
            self.orientations[indices][:, bodies].copy(),
        )


@dataclass(frozen=True)
class TrackingArrival:
    """Fixed physical endpoints in the aligned simulation world, not reference errors.

    Use task tolerances declared before scoring. The normal fidelity metrics
    remain required; reaching an endpoint does not establish grasp success.
    """

    body_names: tuple[str, ...]
    positions: tuple[tuple[float, float, float], ...]
    orientations: tuple[tuple[float, float, float, float], ...]  # WXYZ
    start_frame: int
    reference_finished_frame: int
    limits: ArrivalLimits

    def __post_init__(self) -> None:
        count = len(self.body_names)
        positions = np.asarray(self.positions)
        rotations = np.asarray(self.orientations)
        if (
            not count
            or len(set(self.body_names)) != count
            or not set(self.body_names).issubset(KEYPOINT_NAMES)
            or positions.shape != (count, 3)
            or rotations.shape != (count, 4)
            or not np.isfinite(positions).all()
            or not np.isfinite(rotations).all()
            or not np.allclose(np.linalg.norm(rotations, axis=1), 1.0, atol=1e-6, rtol=0)
        ):
            raise ValueError("Arrival requires distinct G1 bodies and finite unit world poses")
        if (
            self.start_frame < 0
            or self.reference_finished_frame < self.start_frame
            or (self.reference_finished_frame - self.start_frame) / 50 + self.limits.dwell
            > self.limits.timeout
        ):
            raise ValueError("Arrival window must include reference completion and settling")


class RootErrorConfig(BaseModel):
    """Controlled sensor errors, not an estimator or a runtime fallback contract.

    All conditions share an unmodified prefix. Bias/drift remain after onset;
    dropout lasts duration_frames and then restores current measurements.
    Relocalization transforms the estimated world about the onset root while
    references remain fixed. Heading bias changes only reported orientation.
    """

    kind: Literal["none", "bias", "drift", "heading", "dropout", "relocalization"] = "none"
    start_frame: int = Field(default=100, gt=0)
    duration_frames: int = Field(default=50, gt=0)
    translation_m: tuple[float, float, float] = (0.05, 0.0, 0.0)
    heading_rad: float = Field(default=0.1, allow_inf_nan=False)

    @model_validator(mode="after")
    def finite_translation(self) -> "RootErrorConfig":
        if not np.isfinite(self.translation_m).all():
            raise ValueError("Root error translation must be finite")
        return self


class TrackingConfig(EnvironmentConfig):
    plant_policy: Literal["holosoma_local", "humanoid_gpt"] = "holosoma_local"
    contact_rate_hz: float = Field(default=0.0, ge=0.0, allow_inf_nan=False)
    seed: int = Field(default=0, ge=0)
    initial_joint_noise_rad: float = Field(default=0.003, ge=0)
    root_delay_frames: int = Field(default=0, ge=0, le=2)
    root_error: RootErrorConfig = Field(default_factory=RootErrorConfig)
    frames: int = Field(default=325, gt=0)
    motion: Path = MOTION_PATH
    motion_sha256: str = Field(default=MOTION_SHA256, pattern=r"^[0-9a-f]{64}$")
    motion_provenance: dict[str, Any] = Field(default_factory=dict)
    spawn_xy: tuple[float, float] | None = None
    heading_rad: float = Field(default=0.0, allow_inf_nan=False)
    gripper_opening: float | None = Field(default=None, ge=0, le=1, allow_inf_nan=False)
    arrival: TrackingArrival | None = None
    output_root: Path = STATE_DIR / "evals" / "tracker-artifacts"
    agent_artifacts: tuple[str, ...] = ("recording", "manifest", "model", "metrics")

    @model_validator(mode="after")
    def arrival_deadline(self) -> "TrackingConfig":
        if self.root_error.kind != "none":
            if self.root_delay_frames or self.arrival is not None:
                raise ValueError("Root error cases exclude delay and arrival protocols")
            if self.root_error.start_frame + self.root_error.duration_frames >= self.frames:
                raise ValueError("Root error protocol requires a post-event observation interval")
        if self.arrival is not None:
            deadline = self.arrival.start_frame + math.ceil(50 * self.arrival.limits.timeout)
            if deadline >= self.frames:
                raise ValueError("Evaluation must include the complete arrival deadline")
        return self


@dataclass(frozen=True, kw_only=True)
class TrackingRun(RunningEnvironment):
    """In-process physics capabilities, owned and closed by TrackingEnvironment."""

    backend: MujocoBackend
    motion: DenseMotion
    store: SqliteStore
    settings: TrackingConfig
    joint_q: NDArray[np.int32]
    joint_v: NDArray[np.int32]
    body_ids: tuple[int, ...]
    velocity_bounds: NDArray[np.float64]
    gripper_commands: tuple[JointTargets, ...] = ()


class TrackingEnvironment(Environment):
    config: TrackingConfig

    def preflight(self, agent: EvalSubject) -> None:
        if agent.config.modules:
            raise ValueError("Dense fidelity runs in isolated physics; no live modules are started")
        if not self.config.motion.is_file():
            raise FileNotFoundError(
                f"Missing reference {self.config.motion}; expected SHA256 {self.config.motion_sha256}"
            )
        if sha256(self.config.motion) != self.config.motion_sha256:
            raise ValueError("The comparison motion is not the pinned reference")

    def start(self, modules: Sequence[str], *, requires_mcp: bool = False) -> TrackingRun:
        if modules or requires_mcp:
            raise ValueError("Dense tracker fidelity does not expose live modules or MCP")
        self.config.output_root.mkdir(parents=True, exist_ok=True)
        directory = Path(tempfile.mkdtemp(prefix="g1-dense-", dir=self.config.output_root))
        plant = apartment_plant(
            self._resources,
            contact_rate_hz=self.config.contact_rate_hz,
            policy=self.config.plant_policy,
        )
        backend = plant.backend
        model, data = backend.model, backend.data
        body_ids = plant.body_ids
        root = body_ids[0]
        spawn = data.xpos[root].copy()
        if self.config.spawn_xy is not None:
            spawn[:2] = self.config.spawn_xy
        motion_path = directory / "motion.npz"
        shutil.copyfile(self.config.motion, motion_path)
        motion = DenseMotion.load(
            motion_path,
            spawn,
            expected_sha256=self.config.motion_sha256,
            heading_rad=self.config.heading_rad,
        )
        if self.config.frames > len(motion.joints):
            raise ValueError("Evaluation frames exceed the declared reference length")
        joint_q, joint_v = plant.joint_q, plant.joint_v
        root_adr = model.jnt_qposadr[model.body_jntadr[root]]
        data.qpos[root_adr : root_adr + 7] = motion.qpos(0)[:7]
        noise = np.random.default_rng(self.config.seed).normal(
            0, self.config.initial_joint_noise_rad, 29
        )
        data.qpos[joint_q] = motion.joints[0] + noise
        data.qvel[:] = 0
        grippers = (
            hold_grippers(model, data, self.config.gripper_opening)
            if self.config.gripper_opening is not None
            else ()
        )
        mujoco.mj_forward(model, data)
        model_path = directory / "plant.mjb"
        model_sha256 = save_model_snapshot(model, model_path, self.config.output_root / "models")
        manifest = {
            "track": "dense-reference fidelity; not live controls/cameras or tote success",
            "scene": "kitchen_living",
            "composition": "unitree-g1-sonic-wbc",
            "plant": "model15" if self.config.plant_policy == "holosoma_local" else "hgpt_5010",
            "root_measurement_source": "simulator_truth"
            if self.config.root_error.kind == "none"
            else "controlled_error_on_simulator_truth; not estimated localization",
            "root_error_scope": "native checkpoint response without coordinator guards; dropout holds last position for sparse FK, keeps current orientation, and marks root invalid; no runtime fallback qualification",
            "scene_sha256": plant.scene_sha256,
            "plant_sha256": model_sha256,
            "motion_sha256": sha256(motion.path),
            "motion_url": MOTION_URL if self.config.motion_sha256 == MOTION_SHA256 else None,
            "motion_path": str(motion.path),
            "motion_provenance": self.config.motion_provenance,
            "gripper_control": "constant physical fixture using declared Dex calibration/gains; not driver or button acceptance"
            if grippers
            else "composed plant initial fingers",
            "native_install": json.loads(
                importlib.metadata.distribution("holosoma-inference").read_text("direct_url.json")
                or "null"
            ),
            "physics_dt": float(model.opt.timestep),
            "velocity_command_limit_source": "composed G1 coordinator connection declaration",
            "velocity_command_bounds": plant.velocity_bounds.tolist(),
            "policy_dt": 0.02,
            "initial_qpos": data.qpos.tolist(),
            "initial_qvel": data.qvel.tolist(),
            "config": self.config.model_dump(mode="json"),
            "limits": DENSE_LIMITS,
            "versions": {
                name: importlib.metadata.version(name)
                for name in (
                    "dimos",
                    "mujoco",
                    "numpy",
                    "scipy",
                    "onnxruntime",
                    "holosoma-inference",
                )
            },
        }
        manifest_path = directory / "manifest.json"
        manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
        store = SqliteStore(path=directory / "recording.db")
        self._resources.callback(store.stop)
        return TrackingRun(
            mcp_url="",
            streams=(),
            artifacts={
                "recording": directory / "recording.db",
                "manifest": manifest_path,
                "model": model_path,
                "metrics": directory / "metrics.json",
            },
            backend=backend,
            motion=motion,
            store=store,
            settings=self.config,
            joint_q=joint_q,
            joint_v=joint_v,
            body_ids=body_ids,
            velocity_bounds=plant.velocity_bounds,
            gripper_commands=grippers,
        )


def grade_dense(outcome: Outcome) -> float:
    """All gates must pass; a fall/early termination cannot earn partial success."""
    metrics = json.loads(outcome.artifacts["metrics"].read_text())
    arrival_required = metrics.get("arrival_required", False)
    if "manifest" in outcome.artifacts:
        manifest = json.loads(outcome.artifacts["manifest"].read_text())
        arrival_required |= manifest.get("config", {}).get("arrival") is not None
    return float(
        not metrics["failure"]
        and metrics["frames"] == metrics["required_frames"]
        and metrics["min_pelvis_height_m"] >= DENSE_LIMITS["pelvis_height_min_m"]
        and metrics["peak_joint_velocity_rad_s"] <= DENSE_LIMITS["joint_velocity_max_rad_s"]
        and metrics["joint_rmse_rad"] <= DENSE_LIMITS["joint_rmse_rad"]
        and metrics["root_rmse_m"] <= DENSE_LIMITS["root_rmse_m"]
        and metrics["wrist_rmse_m"] <= DENSE_LIMITS["wrist_rmse_m"]
        and (not arrival_required or (metrics.get("arrival") or {}).get("state") == "arrived")
    )


def grade_handover(outcome: Outcome) -> float:
    """Native transfer screening, additional to the full fidelity gates.

    A missing transfer, short destination run, contact, or large PD discontinuity
    cannot pass just because the robot remained upright. This is intentionally
    separate from the live coordinator/lease/estop and operator acceptance.
    """
    metrics = json.loads(outcome.artifacts["metrics"].read_text())
    transfer = metrics.get("handover")
    return float(
        bool(transfer)
        and grade_dense(outcome) == 1.0
        and metrics["frames"] - transfer["frame"] >= 50
        and metrics["peak_arm_contact_force_n"] <= 1.0
        and all(
            np.isfinite(transfer[key]) and 0 <= transfer[key] <= bound
            for key, bound in HANDOVER_LIMITS.items()
        )
    )


def grade_walk_transition(outcome: Outcome) -> float:
    """HGPT tracking-to-walking physics, not Desktop/headset acceptance.

    The historical defect exceeded the unchanged 35 rad/s stop threshold.
    Also require a complete post-transfer interval and actual forward travel;
    standing in place cannot pass a walking transition case.
    """
    metrics = json.loads(outcome.artifacts["metrics"].read_text())
    transfer = metrics.get("walk_transition")
    return float(
        bool(transfer)
        and not metrics["failure"]
        and metrics["frames"] == metrics["required_frames"]
        and metrics["min_pelvis_height_m"] >= DENSE_LIMITS["pelvis_height_min_m"]
        and metrics["peak_joint_velocity_rad_s"] <= DENSE_LIMITS["joint_velocity_max_rad_s"]
        and metrics["frames"] - transfer["frame"] >= 150
        and transfer["forward_distance_m"] >= 0.15
        and transfer["tracking_joint_rmse_rad"] <= DENSE_LIMITS["joint_rmse_rad"]
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description="Install the pinned tracker-comparison motion; no inference or robot IO"
    )
    parser.add_argument("--destination", type=Path, default=MOTION_PATH)
    args = parser.parse_args()
    install_motion(args.destination)
    print(f"Verified {args.destination}")
