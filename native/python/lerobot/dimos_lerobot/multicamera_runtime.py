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

"""LeRobot rollout over the three dual OpenYAM cameras."""

from __future__ import annotations

from contextlib import nullcontext
from functools import partial
import time
from typing import Any

from dimos_lerobot.runtime import (
    _ACTION_FEATURE,
    _STATE_FEATURE,
    LeRobotPolicyRuntime,
    RawObservation,
    _LoadedPolicy,
)
from lerobot.configs.policies import PreTrainedConfig
from lerobot.policies.utils import prepare_observation_for_inference
import numpy as np
from numpy.typing import NDArray
from reactivex.disposable import Disposable
import torch

from dimos.core.core import rpc
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.robot.manipulators.dual_openyam.policy import (
    DUAL_OPENYAM_POLICY_CAMERAS,
    DualOpenYamLeRobotPolicyModule,
)
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

_IMAGE_FEATURES = {camera: f"observation.images.{camera}" for camera in DUAL_OPENYAM_POLICY_CAMERAS}


class DualOpenYamLeRobotPolicyRuntime(LeRobotPolicyRuntime, DualOpenYamLeRobotPolicyModule):
    """The single-camera runtime's rollout loop, fed one frame per camera."""

    _latest_images: dict[str, tuple[NDArray[np.uint8], float]]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._latest_images = {}

    @rpc
    def start(self) -> None:
        super().start()
        for camera in DUAL_OPENYAM_POLICY_CAMERAS:
            port = getattr(self, f"{camera}_color_image")
            self.register_disposable(
                Disposable(port.subscribe(partial(self._on_camera_image, camera)))
            )

    def _on_camera_image(self, camera: str, image: Image) -> None:
        if image.format != ImageFormat.RGB or image.data.dtype != np.uint8:
            logger.warning("Ignoring non-uint8 RGB policy image", camera=camera, image=str(image))
            return
        expected_shape = (self.config.image_height, self.config.image_width, 3)
        if image.data.shape != expected_shape:
            logger.warning(
                "Ignoring policy image with unexpected shape",
                camera=camera,
                shape=image.data.shape,
                expected=expected_shape,
            )
            return
        with self._lock:
            self._latest_images[camera] = (np.ascontiguousarray(image.data), image.ts)

    def _snapshot_observation(
        self, now: float
    ) -> tuple[NDArray[np.uint8], NDArray[np.float32], float]:
        """Return the frames stacked in DUAL_OPENYAM_POLICY_CAMERAS order, and the joints."""
        frames = []
        max_age = self.config.max_observation_age_s
        for camera in DUAL_OPENYAM_POLICY_CAMERAS:
            latest = self._latest_images.get(camera)
            if latest is None:
                raise RuntimeError(f"no {camera} camera image has been received")
            frame, frame_ts = latest
            if now - frame_ts > max_age:
                raise RuntimeError(f"{camera} camera image is stale by {now - frame_ts:.2f}s")
            frames.append(frame)
        # The inherited check reads one image; it then validates the joint state.
        self._latest_image = self._latest_images[DUAL_OPENYAM_POLICY_CAMERAS[0]]
        _first, vector, state_ts = super()._snapshot_observation(now)
        return np.stack(frames), vector, state_ts

    def _validate_features(self, policy_config: PreTrainedConfig) -> None:
        inputs = policy_config.input_features or {}
        outputs = policy_config.output_features or {}
        policy_images = {name for name in inputs if name.startswith("observation.images.")}
        if policy_images != set(_IMAGE_FEATURES.values()) or _STATE_FEATURE not in inputs:
            raise ValueError(
                "Policy is incompatible with the dual OpenYAM runtime; it needs "
                f"{sorted(_IMAGE_FEATURES.values())} and {_STATE_FEATURE!r}, "
                f"and has {sorted(inputs)}"
            )
        if _ACTION_FEATURE not in outputs:
            raise ValueError(f"Policy has no {_ACTION_FEATURE!r} output feature")
        if getattr(policy_config, "temporal_ensemble_coeff", None) is not None:
            raise ValueError("Policies using temporal ensembling are not supported")

        expected_image_shape = (3, self.config.image_height, self.config.image_width)
        for feature in _IMAGE_FEATURES.values():
            image_shape = tuple(inputs[feature].shape)
            if image_shape != expected_image_shape:
                raise ValueError(
                    f"Policy {feature} shape {image_shape} does not match {expected_image_shape}"
                )
        joint_count = len(self.config.joint_names)
        state_shape = tuple(inputs[_STATE_FEATURE].shape)
        action_shape = tuple(outputs[_ACTION_FEATURE].shape)
        if not state_shape or state_shape[0] != joint_count:
            raise ValueError(
                f"Policy state dimension {state_shape} does not match {joint_count} configured joints"
            )
        if not action_shape or action_shape[0] != joint_count:
            raise ValueError(
                f"Policy action dimension {action_shape} does not match {joint_count} configured joints"
            )

    def _predict(
        self,
        loaded_policy: _LoadedPolicy,
        image: NDArray[np.uint8],
        state: NDArray[np.float32],
        *,
        task: str,
    ) -> NDArray[np.float32]:
        observation: RawObservation = {
            _IMAGE_FEATURES[camera]: image[index]
            for index, camera in enumerate(DUAL_OPENYAM_POLICY_CAMERAS)
        }
        observation[_STATE_FEATURE] = state
        with (
            torch.inference_mode(),
            torch.autocast(device_type="cuda")
            if loaded_policy.device.type == "cuda" and loaded_policy.use_amp
            else nullcontext(),
        ):
            prepared = prepare_observation_for_inference(
                observation,
                loaded_policy.device,
                task=task,
                robot_type=self.config.robot_type,
            )
            prepared = loaded_policy.preprocessor(prepared)
            predict = getattr(loaded_policy.policy, "predict_action_chunk", None)
            if not callable(predict):
                raise TypeError("Policy does not provide predict_action_chunk()")
            action_chunk = loaded_policy.postprocessor(predict(prepared))
        return np.asarray(action_chunk.to("cpu").numpy(), dtype=np.float32)


def check_checkpoint(policy_path: str, device: str | None = None) -> dict[str, Any]:
    """Load a checkpoint as the rollout would and predict once from blank frames.

    Nothing is commanded; this only shows the checkpoint fits the runtime.
    """
    from dimos.robot.manipulators.dual_openyam.joints import DUAL_OPENYAM_JOINTS

    runtime = DualOpenYamLeRobotPolicyRuntime(
        _isolated_python_runtime=True,
        policy_path=policy_path,
        task="offline checkpoint check",
        device=device,
        joint_names=[f"arm/{name}" for name in DUAL_OPENYAM_JOINTS],
        robot_type="dual_openyam",
    )
    try:
        loaded = runtime._load_policy()
        frames = np.zeros(
            (
                len(DUAL_OPENYAM_POLICY_CAMERAS),
                runtime.config.image_height,
                runtime.config.image_width,
                3,
            ),
            dtype=np.uint8,
        )
        middle = ((loaded.action_lower + loaded.action_upper) / 2).astype(np.float32)
        started = time.perf_counter()
        chunk = runtime._predict(loaded, frames, middle, task=runtime.config.task)
        return {
            "device": str(loaded.device),
            "chunk_shape": list(chunk.shape),
            "n_action_steps": loaded.n_action_steps,
            "finite": bool(np.all(np.isfinite(chunk))),
            "first_inference_s": round(time.perf_counter() - started, 3),
            "action_lower": [round(float(value), 3) for value in loaded.action_lower],
            "action_upper": [round(float(value), 3) for value in loaded.action_upper],
        }
    finally:
        runtime.stop()


if __name__ == "__main__":
    import json
    import sys

    print(json.dumps(check_checkpoint(*sys.argv[1:3]), indent=2))
