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

"""Writes fixtures/*.hex: samples serialized by Unitree's own IDL classes, for the Rust wire tests.

Run once by hand, outside dimos's venv, with Unitree's Python SDK on the path:
    git clone https://github.com/unitreerobotics/unitree_sdk2_python  # b7fec6020eb93d4c059a6edf19905e12a75a8d3d
    pip install cyclonedds && PYTHONPATH=unitree_sdk2_python python reference_samples.py
"""

from pathlib import Path

from unitree_sdk2py.idl.unitree_api.msg.dds_ import (  # type: ignore[import-not-found]
    Request_,
    RequestHeader_,
    RequestIdentity_,
    RequestLease_,
    RequestPolicy_,
    Response_,
    ResponseHeader_,
    ResponseStatus_,
)
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import (  # type: ignore[import-not-found]
    IMUState_,
    LowCmd_,
    LowState_,
    MotorCmd_,
    MotorState_,
)
from unitree_sdk2py.utils.crc import CRC  # type: ignore[import-not-found]

FIXTURES = Path(__file__).parent / "fixtures"
cmd = LowCmd_(
    mode_pr=0,
    mode_machine=5,
    motor_cmd=[
        MotorCmd_(mode=1, q=0.1 * i, dq=-0.01 * i, tau=0.5, kp=60.0 + i, kd=1.5, reserve=0)
        for i in range(35)
    ],
    reserve=[0, 0, 0, 0],
    crc=0,
)
cmd.crc = CRC().Crc(cmd)
(FIXTURES / "lowcmd.hex").write_text(cmd.serialize().hex() + "\n")
st = LowState_(
    version=[1, 2],
    mode_pr=0,
    mode_machine=5,
    tick=123456,
    imu_state=IMUState_(
        quaternion=[0.9, 0.1, 0.2, 0.3],
        gyroscope=[0.01, 0.02, 0.03],
        accelerometer=[0.1, 0.2, 9.8],
        rpy=[0.4, 0.5, 0.6],
        temperature=40,
    ),
    motor_state=[
        MotorState_(
            mode=1,
            q=0.2 * i,
            dq=0.01 * i,
            ddq=0.0,
            tau_est=-0.3 * i,
            temperature=[30, 31],
            vol=48.5,
            sensor=[0, 0],
            motorstate=0,
            reserve=[0, 0, 0, 0],
        )
        for i in range(35)
    ],
    wireless_remote=[0] * 40,
    reserve=[0, 0, 0, 0],
    crc=0,
)
(FIXTURES / "lowstate.hex").write_text(st.serialize().hex() + "\n")
req = Request_(
    header=RequestHeader_(
        identity=RequestIdentity_(id=42, api_id=7105),
        lease=RequestLease_(id=0),
        policy=RequestPolicy_(priority=0, noreply=False),
    ),
    parameter='{"velocity": [0.3, 0.0, 0.1], "duration": 1.0}',
    binary=[],
)
(FIXTURES / "request.hex").write_text(req.serialize().hex() + "\n")
resp = Response_(
    header=ResponseHeader_(
        identity=RequestIdentity_(id=42, api_id=7001), status=ResponseStatus_(code=0)
    ),
    data='{"data": 500}',
    binary=[],
)
(FIXTURES / "response.hex").write_text(resp.serialize().hex() + "\n")
