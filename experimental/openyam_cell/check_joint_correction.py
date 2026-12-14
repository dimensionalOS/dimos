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

"""Check the cell's calibration on the live arm: where the robot thinks things are against
what its cameras see.

With the ``openyam-harness`` up on the real arm, it takes the board's pose from the
calibration (``head_camera.json``; else from the head camera's picture), then moves the wrist camera to poses the calibration never used and measures how far the
board drawn from tf lands from the board the wrist camera sees (RMS px). It ends with the
grasp point ``--hover`` m above the board's centre, gripper straight down, for a tape
measure.

    python experimental/openyam_cell/check_joint_correction.py [--hover 0.10]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import time
from typing import Any

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import calibrate_cameras as cc

from dimos.agents.robot_use.client import RobotProxy, RobotUseClient, find_robot_use
from dimos.porcelain.dimos import Dimos

Mat = cc.Mat
#: The random draw of :func:`calibrate_cameras.load_poses` to check with (the calibration
#: used 0), and every how-many-th of its poses to visit.
CHECK_SEED = 1
STRIDE = 3


def world_board(robot: RobotProxy, client: RobotUseClient) -> tuple[Mat, Mat]:
    """The board's pose in the world by the head camera (independent of the arm's joints),
    and its centre."""
    board = cc.make_board()
    snapshot = cc.look(robot, client, ("cam_head",))
    objects, pixels = cc.board_points(board, robot.image("head", snapshot=snapshot.id))
    if len(objects) < 30:
        raise SystemExit("The head camera does not see the whole board")
    model = client.call("camera_models", snapshot.id)["snapshot"]["cam_head"]
    pose = np.asarray(model["pose"]) @ cc.lens_of(model).pose(objects, pixels)
    return pose, (pose @ np.append(cc.BOARD_CENTRE, 1.0))[:3]


def wrist_error(robot: RobotProxy, client: RobotUseClient, board_pose: Mat) -> float | None:
    """RMS px between the board drawn from tf and the board the wrist camera sees."""
    snapshot = cc.look(robot, client, ("cam_wrist",))
    objects, pixels = cc.board_points(cc.make_board(), robot.image("wrist", snapshot=snapshot.id))
    if len(objects) < cc.MIN_POINTS:
        return None
    model = client.call("camera_models", snapshot.id)["snapshot"]["cam_wrist"]
    cam_board = np.linalg.inv(np.asarray(model["pose"])) @ board_pose
    pts = objects @ cam_board[:3, :3].T + cam_board[:3, 3]
    return float(np.sqrt(np.mean((cc.lens_of(model).project(pts) - pixels) ** 2)))


def goto(robot: RobotProxy, xyz: list[float], kwargs: dict[str, Any]) -> Any:
    """``robot.goto``, retried when the arm's tf lags the planner ("no pose ... in tf")."""
    for _ in range(4):
        try:
            return robot.goto(cc.ARM, xyz, **kwargs)
        except Exception as error:
            if "in tf" not in str(error):
                raise
            time.sleep(0.5)
    return None


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--hover", type=float, default=0.10, help="grasp point above board (m)")
    args = parser.parse_args()
    app = Dimos.connect()
    client = RobotUseClient(lambda: find_robot_use(app))
    robot = RobotProxy(client)
    correction = cc.active_joint_correction(app)
    print(f"Joint correction: {correction['source'] if correction else 'off'}")
    saved = json.loads(cc.HEAD_CAMERA_FILE.read_text()).get("board_pose")
    if saved is None:
        board_pose, centre = world_board(robot, client)
        print(f"Board centre by the head camera: {np.round(centre, 3).tolist()}")
    else:
        # The calibration's board: the head camera's own estimate is a few mm off.
        board_pose = np.asarray(saved)
        centre = (board_pose @ np.append(cc.BOARD_CENTRE, 1.0))[:3]
        print(f"Board centre by the calibration: {np.round(centre, 3).tolist()}")
    # Load-spread poses from another random draw than the calibration's: views it never fit.
    targets = cc.load_poses(centre, seed=CHECK_SEED)[::STRIDE]
    errors = []
    for target in targets:
        kwargs = {k: v for k, v in target.items() if k != "xyz" and v is not None}
        if not cc.check(robot, target["xyz"], kwargs).reachable:
            continue
        move = goto(robot, target["xyz"].tolist(), kwargs)
        if move is None or not move.ok:
            continue
        time.sleep(1.5)
        error = wrist_error(robot, client, board_pose)
        print(f"  pose {np.round(target['xyz'], 3).tolist()}: board off by {error} px")
        if error is not None:
            errors.append(error)
    if errors:
        print(f"Wrist board error over {len(errors)} poses: median {np.median(errors):.1f} px")
    hover = [float(centre[0]), float(centre[1]), args.hover]
    goto(robot, hover, {"pitch": 90.0})
    time.sleep(2.0)
    tip = robot.state().arms[cc.ARM].tip
    print(
        f"Grasp point at {np.round(tip, 3).tolist()} (asked {np.round(hover, 3).tolist()}): "
        f"measure the table to the middle of the finger pads; it should read "
        f"{tip[2] * 100:.1f} cm"
    )


if __name__ == "__main__":
    main()
