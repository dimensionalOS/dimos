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

"""The M20's model, from the vendor's MJCF, and its standing pose for robots that do not report joint angles."""

from pathlib import Path
import threading
import time
from typing import Any

import mujoco
from pydantic import Field
from reactivex.disposable import Disposable

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.files.File import File
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.String import String
from dimos.robot.assets.mjcf import mjcf_to_urdf
from dimos.robot.deeprobotics.m20.assets.description import SparseDescriptionSource

_SDK = "src/M20_sdk_deploy"
_MJCF_DIR = f"{_SDK}/M20_description/m20_mjcf"
# The vendor's deploy repo: its MJCF (what the walking policy runs with), its meshes and the policy itself.
M20_SDK_SOURCE = SparseDescriptionSource(
    url="https://github.com/DeepRoboticsLab/sdk_deploy",
    ref="2367375f922f2a739f7b578849ae2affd4d8660d",
    sparse_paths=(
        f"{_MJCF_DIR}/mjcf/M20.xml",
        f"{_MJCF_DIR}/meshes/*.STL",
        f"{_SDK}/policy/policy.onnx",
    ),
)
M20_MJCF = M20_SDK_SOURCE / _MJCF_DIR / "mjcf" / "M20.xml"
M20_POLICY = M20_SDK_SOURCE / _SDK / "policy" / "policy.onnx"
# The vendor SDK's standing pose (front knees fold back, hind forward), wheels too: dimSLAM's body mask needs every movable joint.
STAND_JOINT_POSITIONS = {
    **{f"{leg}_hipx_joint": 0.0 for leg in ("fl", "fr", "hl", "hr")},
    **{f"{leg}_hipy_joint": -0.3 for leg in ("fl", "fr")},
    **{f"{leg}_knee_joint": 0.6 for leg in ("fl", "fr")},
    **{f"{leg}_hipy_joint": 0.3 for leg in ("hl", "hr")},
    **{f"{leg}_knee_joint": -0.6 for leg in ("hl", "hr")},
    **{f"{leg}_wheel_joint": 0.0 for leg in ("fl", "fr", "hl", "hr")},
}
# The URDF the sim's viewers show, derived from the MJCF it steps (the real robot's controller serves the USD).
M20_MODEL = mjcf_to_urdf(mujoco.MjSpec.from_file(str(M20_MJCF)))

# The M20's USD as its hardware provides it (the controller serves the same files from its binary).
M20_USD_DIR = Path(__file__).parent / "assets"
M20_USD_FILES = {"hardware.usda": M20_USD_DIR / "m20.usda"} | {
    f"meshes/{mesh.name}": mesh for mesh in sorted((M20_USD_DIR / "meshes").glob("*.usdc"))
}


class M20StandingJointStateConfig(ModuleConfig):
    # Seconds between republishes of the fixed pose.
    publish_period_s: float = Field(default=1.0, gt=0.0)


class M20StandingJointState(Module):
    """The standing pose as the joint state and the M20's USD, as the controller does, but no links on tf (legs at rest)."""

    config: M20StandingJointStateConfig

    coordinator_joint_state: Out[JointState]
    # a file of the M20's USD by uri (hardware.usda or a mesh it references)
    hardware_file_request: In[String]
    # the requested file whole (empty for one not provided), and hardware.usda once at start
    hardware_file_response: Out[File]
    # a viewer's, as the controller answers it: "*.usd" gets hardware.usda, a file it references that file, on file_info
    render_file_request: In[String]
    file_info: Out[File]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(Disposable(self.hardware_file_request.subscribe(self._provide)))
        self.register_disposable(Disposable(self.render_file_request.subscribe(self._render)))
        self._provide(String("hardware.usda"))
        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._publish, name="m20-standing-joint-state", daemon=True
        )
        self._thread.start()

    def _provide(self, request: String) -> None:
        path = M20_USD_FILES.get(request.data)
        self.hardware_file_response.publish(File(request.data, path.read_bytes() if path else b""))

    def _render(self, request: String) -> None:
        name = request.data
        path = M20_USD_FILES.get("hardware.usda" if name.endswith((".usd", ".usda")) else name)
        # another module's file: it answers, this stays silent
        if path is not None:
            self.file_info.publish(File(name, path.read_bytes()))

    def _publish(self) -> None:
        while not self._stop_event.is_set():
            self.coordinator_joint_state.publish(
                JointState(
                    ts=time.time(),
                    name=list(STAND_JOINT_POSITIONS),
                    position=list(STAND_JOINT_POSITIONS.values()),
                )
            )
            self._stop_event.wait(self.config.publish_period_s)

    @rpc
    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
            self._thread = None
        super().stop()
