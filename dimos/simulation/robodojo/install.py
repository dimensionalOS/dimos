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

"""Put the dimos policy and its env_cfg in a RoboDojo checkout.

    python -m dimos.simulation.robodojo.install /path/to/RoboDojo

Two things are added, and nothing of RoboDojo's is changed:

- ``XPolicyLab/policy/dimos_agent``: the policy (runner/dimos_agent), with the three
  launch scripts every XPolicyLab policy has, copied from RoboDojo's own ``demo_policy``.
- ``env_cfg/dimos_arx_x5.yml`` and ``env_cfg/camera/dimos_camera.yml``: RoboDojo's
  ``arx_x5`` setup with depth and the camera matrices switched on for the cameras dimos
  reads. They are written from RoboDojo's own files, so they follow its version. The
  ``config_name`` stays ``arx_x5``: the layouts and the result path are RoboDojo's.
"""

from __future__ import annotations

from collections.abc import Sequence
from pathlib import Path
import sys
from typing import Any

import yaml

from dimos.simulation.robodojo.protocol import DEFAULT_CAMERA

POLICY_NAME = "dimos_agent"
ENV_CFG = "dimos_arx_x5"
CAMERA_CFG = "dimos_camera"
_POLICY_SOURCE = Path(__file__).parent / "runner" / POLICY_NAME
_POLICY_FILES = ("bridge.py", "deploy.py", "deploy.yml", "model.py")
# The launch scripts name their policy after their own folder, so demo_policy's work as is.
_LAUNCH_SCRIPTS = ("eval.sh", "setup_eval_env_client.sh", "setup_eval_policy_server.sh")
_DEPTH_CAPTURE = {"type": "distance_to_image_plane", "device": "cpu"}


def depth_camera_config(camera: dict[str, Any], cameras: Sequence[str]) -> dict[str, Any]:
    """RoboDojo's camera config, with a depth capture on each of ``cameras``."""
    annotators = camera.get("annotator") or {}
    missing = [name for name in cameras if name not in annotators]
    if missing:
        raise ValueError(f"RoboDojo's camera config has no camera {', '.join(missing)}")
    return {
        **camera,
        "annotator": {
            name: (
                {**annotator, "distance_to_image_plane_capture": dict(_DEPTH_CAPTURE)}
                if name in cameras
                else annotator
            )
            for name, annotator in annotators.items()
        },
    }


def depth_env_config(env: dict[str, Any]) -> dict[str, Any]:
    """RoboDojo's top-level env config, reading the depth camera config, with depth and the
    camera matrices in each observation."""
    observation = env.get("observation") or {}
    return {
        **env,
        "config": {**env["config"], "camera": CAMERA_CFG},
        "observation": {
            **observation,
            "vision": {
                **(observation.get("vision") or {}),
                "depth": True,
                "intrinsic_matrix": True,
                "extrinsic_matrix": True,
            },
        },
    }


def _write(path: Path, content: bytes) -> None:
    """Write ``path`` unless it already has ``content``, so a second install changes nothing."""
    if not path.is_file() or path.read_bytes() != content:
        path.write_bytes(content)


def install(robodojo_dir: Path | str, cameras: Sequence[str] = (DEFAULT_CAMERA,)) -> None:
    """Add the dimos policy and env_cfg to the RoboDojo checkout at ``robodojo_dir``."""
    root = Path(robodojo_dir)
    policies = root / "XPolicyLab" / "policy"
    env_cfg = root / "env_cfg"
    if not policies.is_dir() or not env_cfg.is_dir():
        raise FileNotFoundError(f"{root} is not a RoboDojo checkout with its XPolicyLab submodule")
    policy = policies / POLICY_NAME
    policy.mkdir(exist_ok=True)
    # XPolicyLab imports the policy as the package XPolicyLab.policy.dimos_agent.
    _write(policy / "__init__.py", b"")
    for name in _POLICY_FILES:
        _write(policy / name, (_POLICY_SOURCE / name).read_bytes())
    for name in _LAUNCH_SCRIPTS:
        _write(policy / name, (policies / "demo_policy" / name).read_bytes())

    env = yaml.safe_load((env_cfg / "arx_x5.yml").read_text())
    camera = yaml.safe_load((env_cfg / "camera" / f"{env['config']['camera']}.yml").read_text())
    _write(
        env_cfg / "camera" / f"{CAMERA_CFG}.yml",
        yaml.safe_dump(depth_camera_config(camera, cameras), sort_keys=False).encode(),
    )
    _write(
        env_cfg / f"{ENV_CFG}.yml", yaml.safe_dump(depth_env_config(env), sort_keys=False).encode()
    )


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    install(sys.argv[1])
