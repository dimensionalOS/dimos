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

"""Policy provenance joined to an exact published command, without actuator ownership."""

from dataclasses import dataclass

from pydantic import BaseModel, ConfigDict, Field


@dataclass(frozen=True)
class PolicyTiming:
    """Stamps of the inputs used for one inference and its host wall-clock interval.

    Sensor stamps come from the messages. Only subtract clocks that share a time base.
    """

    joint_state_ts: float | None
    imu_ts: float | None
    root_ts: float | None
    attitude_ts: float | None
    tick_ts: float
    inference_start_ts: float
    inference_end_ts: float


class PolicyCommandRecord(BaseModel):
    """Identity of the producer of a successfully published command.

    ``ts`` is the command's own Unix timestamp, not observer receipt time.
    ``command_sha256`` hashes its canonical LCM bytes, including that timestamp.
    Join on both fields; missing records are gaps, never evidence to carry a
    previous policy forward across a transition. A successful publish does not
    establish reception or physical execution. Session and sequence identify
    observer gaps; epoch changes when the producer changes within that session.
    """

    model_config = ConfigDict(frozen=True, allow_inf_nan=False)

    ts: float
    session: str
    sequence: int = Field(ge=1)
    epoch: int = Field(ge=0)
    robot: str
    task: str
    policy_type: str
    variant: str | None = None
    command_port: str
    command_type: str
    command_sha256: str = Field(pattern=r"^[0-9a-f]{64}$")
    timing: PolicyTiming | None = None
