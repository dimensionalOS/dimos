#!/usr/bin/python3
# Copyright 2026-2027 Dimensional Inc.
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

"""Mouse input for a running VirtualBox VM, through the VirtualBox API.

Coordinates are pixels of the VM screen, the same as in a screenshot.

    mouse.py <vm> move X Y
    mouse.py <vm> click X Y [left|right|middle] [count]
    mouse.py <vm> drag X1 Y1 X2 Y2
    mouse.py <vm> scroll X Y CLICKS      positive scrolls down

Run it with /usr/bin/python3. VirtualBox installs its vboxapi package for the
system Python only, so `uv run` cannot import it.
"""

import sys
import time

from vboxapi import VirtualBoxManager

BUTTONS = {"left": 0x01, "right": 0x02, "middle": 0x04}
STEP_DELAY = 0.08
DRAG_STEPS = 20


def main() -> None:
    vm, action, *args = sys.argv[1:]
    manager = VirtualBoxManager(None, None)
    vbox = manager.getVirtualBox()
    session = manager.getSessionObject(vbox)
    vbox.findMachine(vm).lockMachine(session, manager.constants.LockType_Shared)
    try:
        mouse = session.console.mouse
        if not mouse.absoluteSupported:
            sys.exit("the guest does not accept absolute mouse positions")

        def put(x: int, y: int, buttons: int = 0, wheel: int = 0) -> None:
            mouse.putMouseEventAbsolute(x, y, wheel, 0, buttons)
            time.sleep(STEP_DELAY)

        if action == "move":
            put(int(args[0]), int(args[1]))
        elif action == "click":
            x, y = int(args[0]), int(args[1])
            button = BUTTONS[args[2] if len(args) > 2 else "left"]
            put(x, y)
            for _ in range(int(args[3]) if len(args) > 3 else 1):
                put(x, y, button)
                put(x, y)
        elif action == "drag":
            x1, y1, x2, y2 = (int(a) for a in args)
            put(x1, y1)
            put(x1, y1, BUTTONS["left"])
            for step in range(1, DRAG_STEPS + 1):
                x = x1 + (x2 - x1) * step // DRAG_STEPS
                y = y1 + (y2 - y1) * step // DRAG_STEPS
                put(x, y, BUTTONS["left"])
            put(x2, y2)
        elif action == "scroll":
            x, y = int(args[0]), int(args[1])
            put(x, y)
            put(x, y, wheel=int(args[2]))
        else:
            sys.exit(__doc__)
    finally:
        session.unlockMachine()


if __name__ == "__main__":
    main()
