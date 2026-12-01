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

"""Read-only G1 probe: prints the DDS topics, the motion mode and every locomotion FSM change.

It sends no commands. Run it on the robot's computer while stepping through a gantry
start with the remote:

    python dimos/robot/unitree/g1/demo_g1_probe.py eth0
"""

from __future__ import annotations

import json
import sys
import time

from cyclonedds.builtin import (  # type: ignore[import-not-found]
    BuiltinDataReader,
    BuiltinTopicDcpsPublication,
)
from cyclonedds.domain import DomainParticipant  # type: ignore[import-not-found]
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import (  # type: ignore[import-not-found]
    MotionSwitcherClient,
)
from unitree_sdk2py.core.channel import ChannelFactoryInitialize  # type: ignore[import-not-found]
from unitree_sdk2py.g1.loco.g1_loco_api import (  # type: ignore[import-not-found]
    ROBOT_API_ID_LOCO_GET_FSM_ID,
    ROBOT_API_ID_LOCO_GET_FSM_MODE,
)
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient  # type: ignore[import-not-found]


def _query(loco: LocoClient, api_id: int) -> str:
    code, data = loco._Call(api_id, "{}")
    if code != 0 or not data:
        return f"error {code}"
    return str(json.loads(data).get("data"))


def _print_topics(participant: DomainParticipant) -> None:
    reader = BuiltinDataReader(participant, BuiltinTopicDcpsPublication)
    time.sleep(3.0)
    topics = sorted({(s.topic_name, s.type_name) for s in reader.take(N=1000)})
    print(f"{len(topics)} published topics:")
    for name, type_name in topics:
        print(f"  {name}  {type_name}")


def main() -> None:
    interface = sys.argv[1] if len(sys.argv) > 1 else "eth0"
    ChannelFactoryInitialize(0, interface)
    _print_topics(DomainParticipant(0))

    switcher = MotionSwitcherClient()
    switcher.Init()
    print(f"motion mode: {switcher.CheckMode()}")

    loco = LocoClient()
    loco.Init()
    last = None
    print("watching the locomotion FSM, Ctrl-C to stop")
    while True:
        now = (
            _query(loco, ROBOT_API_ID_LOCO_GET_FSM_ID),
            _query(loco, ROBOT_API_ID_LOCO_GET_FSM_MODE),
        )
        if now != last:
            print(f"{time.strftime('%H:%M:%S')}  fsm id {now[0]}  fsm mode {now[1]}")
            last = now
        time.sleep(0.2)


if __name__ == "__main__":
    main()
