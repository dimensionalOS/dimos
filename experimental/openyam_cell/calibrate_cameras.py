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

"""Calibrate the OpenYAM cell's cameras from the ChArUco board taped to the table.

The board (4 x 3 squares of 60 mm, 45 mm DICT_4X4_50 markers) stays put while the arm
moves the wrist camera through poses that look at it. From those pictures:

1. the wrist camera's lens (intrinsics and distortion, fisheye or radial);
2. where the wrist camera sits on the grasp point (hand-eye), where the board lies in the
   world and the zero errors of joints 2-5, refined together on every picture's
   reprojection error;
3. the head camera's pose in the world, from its pictures of the board.

They are written to ``~/.local/state/dimos/arms/openyam/``: ``wrist_camera.json`` and
``head_camera.json``, which the ``openyam-harness`` blueprint loads on its next start, and
``joint_correction.json``, which the connection applies with
``--openyamconnection.joint-correction <file>`` (the wrist camera's mount assumes it).

Run it with the harness up on the real arm (``dimos run openyam-harness --can-port can0``):

    python experimental/openyam_cell/calibrate_cameras.py             # collect, then solve
    python experimental/openyam_cell/calibrate_cameras.py collect     # move and save pictures
    python experimental/openyam_cell/calibrate_cameras.py solve DIR ...  # solve saved runs
    python experimental/openyam_cell/calibrate_cameras.py ... --dry   # list poses, no moves
    python experimental/openyam_cell/calibrate_cameras.py collect --load  # load-spread poses
    python experimental/openyam_cell/calibrate_cameras.py link        # the head's camera_link
    python experimental/openyam_cell/calibrate_cameras.py head        # the head moved: re-pose it

``head`` re-measures the head camera's pose alone, after the head camera was moved: from
pictures of the board, whose place in the world the last ``solve`` recorded
(``board_pose``). Nothing moves, and the wrist camera and joint correction stay as they are;
the board must not have moved and the head must see most of it. The harness loads the new
pose on its next start.

``link`` runs the head RealSense alone as dimOS's ``RealSenseCamera`` (stop the harness
first: the camera cannot be opened twice) and records its own extrinsic, ``camera_link`` to
the colour optical frame, as ``"link_to_optical"`` in ``head_camera.json``. With it, the
harness runs the head as ``RealSenseCamera`` (aligned depth) and mounts ``camera_link`` so
that the colour optical frame lands where the board measured it.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import itertools
import json
import math
from pathlib import Path
import time
from typing import Any

import cv2
import numpy as np
from numpy.typing import NDArray
import pinocchio as pin
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from dimos.agents.robot_use.client import RobotProxy, RobotUseClient, find_robot_use
from dimos.agents.robot_use.robot import gripper_rotation
from dimos.control.calibration.schema import ARMS_STATE_DIR
from dimos.core.coordination.blueprints import autoconnect
from dimos.porcelain.dimos import Dimos
from dimos.protocol.tf.tf import MultiTBuffer
from dimos.robot.manipulators.openyam.blueprints.harness import (
    BASE_HEIGHT_M,
    HEAD_CAMERA_FILE,
    HEAD_COLOR_OPTICAL,
    HEAD_LINK,
    JOINT_CORRECTION_FILE,
    WRIST_CAMERA_FILE,
    head_depth_camera,
    wrist_camera_mount,
)
from dimos.robot.manipulators.openyam.config import (
    OPENYAM,
    OPENYAM_HOME_JOINTS,
    OPENYAM_MODEL_PATH,
)
from dimos.robot.manipulators.openyam.joint_correction import JointCorrection
from dimos.robot.manipulators.openyam.joints import OPENYAM_ARM_JOINTS

Mat = NDArray[np.float64]

ARM = "arm"
#: The board: columns x rows of squares, square and marker edge (m), marker dictionary.
BOARD_SIZE = (4, 3)
SQUARE_M = 0.060
MARKER_M = 0.045
BOARD_DICT = cv2.aruco.DICT_4X4_50
BOARD_CENTRE = np.array([BOARD_SIZE[0] * SQUARE_M / 2, BOARD_SIZE[1] * SQUARE_M / 2, 0.0])
RUNS_DIR = ARMS_STATE_DIR / "openyam" / "camera_calibration"
#: Least board points a picture needs to count.
MIN_POINTS = 12
#: The wrist camera's rough place for aiming: (back along the gripper, up from it) from the
#: grasp point (m), and how far below the gripper's axis it looks (first run's fit).
CAMERA_ON_TIP = (0.05, 0.065)
CAMERA_TILT_DEG = 45.0
#: How far the wrist camera stays from the board.
CAMERA_TO_BOARD_M = 0.28
#: Where :func:`axis_poses` aims the gripper's axis, from the board's centre (m).
AXIS_AIM_SHIFT = (0.22, -0.05)
#: The most poses a run visits.
MAX_POSES = 20
#: The worst reprojection error (px, RMS) a calibration may have to be written.
MAX_RMS_PX = 3.0
#: Wait after a move before the picture, for the arm to settle.
SETTLE_S = 0.8


def make_board() -> cv2.aruco.CharucoBoard:
    return cv2.aruco.CharucoBoard(
        BOARD_SIZE, SQUARE_M, MARKER_M, cv2.aruco.getPredefinedDictionary(BOARD_DICT)
    )


def board_points(board: cv2.aruco.CharucoBoard, rgb: NDArray[np.uint8]) -> tuple[Mat, Mat]:
    """The board's points in ``rgb``: (N x 3 on the board, N x 2 in pixels); the ChArUco
    corners and the marker corners. Empty when the board is not seen."""
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    corners, corner_ids, markers, marker_ids = cv2.aruco.CharucoDetector(board).detectBoard(gray)
    objects, pixels = [], []
    if corner_ids is not None and len(corner_ids) > 0:
        obj, img = board.matchImagePoints(corners, corner_ids)
        objects.append(obj.reshape(-1, 3))
        pixels.append(img.reshape(-1, 2))
    if marker_ids is not None and len(marker_ids) > 0:
        # matchImagePoints on a ChArUco board takes its corners only; map markers by id.
        layout = dict(zip(board.getIds().reshape(-1).tolist(), board.getObjPoints(), strict=True))
        for marker, marker_id in zip(markers, marker_ids.reshape(-1).tolist(), strict=True):
            if marker_id in layout:
                objects.append(np.asarray(layout[marker_id]).reshape(-1, 3))
                pixels.append(np.asarray(marker).reshape(-1, 2))
    if not objects:
        return np.zeros((0, 3)), np.zeros((0, 2))
    return np.concatenate(objects).astype(np.float64), np.concatenate(pixels).astype(np.float64)


def matrix(rvec: Any, tvec: Any) -> Mat:
    out = np.eye(4)
    out[:3, :3] = Rotation.from_rotvec(np.asarray(rvec, dtype=float).reshape(3)).as_matrix()
    out[:3, 3] = np.asarray(tvec, dtype=float).reshape(3)
    return out


def vector(m: Mat) -> Mat:
    return np.concatenate([Rotation.from_matrix(m[:3, :3]).as_rotvec(), m[:3, 3]])


@dataclass
class Lens:
    """A camera's intrinsics: ``model`` "equidistant" (fisheye) or "rational_polynomial"."""

    K: Mat
    D: Mat
    model: str
    size: tuple[int, int]

    def project(self, cam_points: Mat) -> Mat:
        pts = cam_points.reshape(-1, 1, 3)
        zero = np.zeros(3)
        if self.model == "equidistant":
            out, _ = cv2.fisheye.projectPoints(pts, zero, zero, self.K, self.D)
        else:
            out, _ = cv2.projectPoints(pts, zero, zero, self.K, self.D)
        return out.reshape(-1, 2)

    def pose(self, objects: Mat, pixels: Mat) -> Mat:
        """The board's pose in the camera (4 x 4) from its points."""
        if self.model == "equidistant":
            undistorted = cv2.fisheye.undistortPoints(
                pixels.reshape(-1, 1, 2), self.K, self.D, P=self.K
            )
            ok, rvec, tvec = cv2.solvePnP(objects, undistorted, self.K, None)
        else:
            ok, rvec, tvec = cv2.solvePnP(objects, pixels, self.K, self.D)
        if not ok:
            raise RuntimeError("solvePnP failed")
        return matrix(rvec, tvec)

    def to_json(self) -> dict[str, Any]:
        return {
            "K": self.K.tolist(),
            "D": self.D.reshape(-1).tolist(),
            "distortion_model": self.model,
            "size": list(self.size),
        }


def poses(centre: Mat) -> list[dict[str, Any]]:
    """Grasp-point targets that put the wrist camera about ``CAMERA_TO_BOARD_M`` from the
    board, looking at points around ``centre`` so the board lands across the picture.

    The camera looks ``CAMERA_TILT_DEG`` below the gripper's axis and sits
    ``CAMERA_ON_TIP`` (back along the axis, up from it) from the grasp point (the first
    run's fit), so a gripper pitch ``p`` gives a camera pitch ``p + CAMERA_TILT_DEG``.
    """
    out: list[dict[str, Any]] = []
    toward = math.degrees(math.atan2(centre[1], centre[0]))
    aims = [(0.0, 0.0), (0.06, 0.04), (-0.06, -0.04), (0.06, -0.04), (-0.06, 0.04)]
    back, up = CAMERA_ON_TIP
    for i, pitch in enumerate((10.0, 25.0, 40.0, 55.0)):
        for j, turn in enumerate(range(-150, 151, 30)):
            heading = toward + turn
            h = math.radians(heading)
            p = math.radians(pitch)
            c = math.radians(min(pitch + CAMERA_TILT_DEG, 89.0))
            axis = np.array([math.cos(p) * math.cos(h), math.cos(p) * math.sin(h), -math.sin(p)])
            above = np.array([math.sin(p) * math.cos(h), math.sin(p) * math.sin(h), math.cos(p)])
            look_dir = np.array(
                [math.cos(c) * math.cos(h), math.cos(c) * math.sin(h), -math.sin(c)]
            )
            ax, ay = aims[(i + j) % len(aims)]
            camera = centre + np.array([ax, ay, 0.0]) - look_dir * CAMERA_TO_BOARD_M
            xyz = camera + axis * back - above * up
            out.append({"xyz": xyz, "pitch": pitch, "jaw": None, "heading": heading})
    return out


def axis_poses(centre: Mat) -> list[dict[str, Any]]:
    """Grasp-point targets whose gripper axis aims ``AXIS_AIM_SHIFT`` past the board (the
    camera looks about 45 degrees below the axis, so it sees the board): the first run's
    poses, which a board this close to the base leaves reachable."""
    out: list[dict[str, Any]] = []
    aim = centre + np.array([*AXIS_AIM_SHIFT, 0.0])
    toward = math.degrees(math.atan2(aim[1], aim[0]))
    shifts = [(0.0, 0.0), (0.05, 0.05), (-0.05, -0.05), (0.05, -0.05), (-0.05, 0.05)]
    for i, pitch in enumerate((70.0, 55.0, 40.0)):
        for j, turn in enumerate((-40.0, -20.0, 0.0, 20.0, 40.0)):
            heading = toward + turn
            h, p = math.radians(heading), math.radians(pitch)
            axis = np.array([math.cos(p) * math.cos(h), math.cos(p) * math.sin(h), -math.sin(p)])
            sx, sy = shifts[(i + j) % len(shifts)]
            xyz = aim + np.array([sx, sy, 0.0]) - axis * 0.16
            out.append({"xyz": xyz, "pitch": pitch, "jaw": None, "heading": heading})
    return out


#: For :func:`load_poses`: how many random grasp-point targets to try, the board's
#: circle (m) that must stay in the wrist picture, the farthest the board may be from the
#: camera (m), the lowest a link may come to the table (m), and the shoulder-torque bins
#: (N m) it spreads the poses over, with the most poses per bin.
LOAD_SAMPLES = 4000
LOAD_BOARD_RADIUS_M = 0.15
LOAD_MAX_RANGE_M = 0.55
LOAD_TABLE_CLEARANCE_M = 0.06
LOAD_BINS_NM = np.arange(-5.0, 2.5, 1.0)
LOAD_PER_BIN = 3


def load_poses(centre: Mat, seed: int = 0) -> list[dict[str, Any]]:
    """Grasp-point targets whose wrist picture holds the whole board, spread over the
    shoulder's gravity torque, for telling a joint's fixed zero error from its flex under load.

    Needs the wrist camera's calibration (``wrist_camera.json``): each random target's
    picture is predicted through it. The robot API tries both finger rolls and takes the
    quicker; a target is kept only if the roll nearer the previous pose still sees the board.
    """
    wrist = json.loads(WRIST_CAMERA_FILE.read_text())
    lens = lens_of(wrist)
    tip_cam = np.eye(4)
    tip_cam[:3, :3] = Rotation.from_quat(wrist["quat_xyzw"]).as_matrix()
    tip_cam[:3, 3] = wrist["xyz"]
    arm = Arm(BASE_HEIGHT_M)
    angles = np.linspace(0, 2 * math.pi, 9)[:-1]
    ring = np.array(
        [centre + LOAD_BOARD_RADIUS_M * np.array([math.cos(a), math.sin(a), 0.0]) for a in angles]
        + [centre]
    )
    w, h = lens.size

    def sees(tip: Mat) -> bool:
        pts = (np.linalg.inv(tip @ tip_cam) @ np.c_[ring, np.ones(len(ring))].T)[:3].T
        if np.any(pts[:, 2] < 0.1) or np.linalg.norm(pts[-1]) > LOAD_MAX_RANGE_M:
            return False
        px = lens.project(pts)
        return bool(np.all((px > 20) & (px < np.array([w - 20, h - 20]))))

    def tip_at(xyz: Mat, pitch: float, heading: float, roll: float) -> Mat:
        tip = np.eye(4)
        tip[:3, :3] = gripper_rotation(heading + 90.0 + roll, pitch, heading, _GRASP)
        tip[:3, 3] = xyz
        return tip

    rng = np.random.default_rng(seed)
    home = np.asarray(OPENYAM_HOME_JOINTS, dtype=float)
    starts = [home, np.array([-0.8, 1.2, 1.0, 0, 0.5, 0]), np.array([-0.8, 2.0, 2.0, 0, 0.6, 0])]
    found: list[tuple[dict[str, Any], Mat]] = []
    for _ in range(LOAD_SAMPLES):
        xyz = np.array([rng.uniform(-0.15, 0.6), rng.uniform(-0.75, 0.15), rng.uniform(0.12, 0.55)])
        pitch = float(rng.uniform(15, 90))
        heading = math.degrees(math.atan2(xyz[1], xyz[0])) + float(rng.uniform(-120, 120))
        tip = tip_at(xyz, pitch, heading, 0.0)
        if not sees(tip):
            continue
        for start in starts:
            q = arm.joints_at(tip, start, bounded=True)
            if np.all(np.isfinite(q)) and arm.lowest(q) > LOAD_TABLE_CLEARANCE_M:
                target = {"xyz": xyz, "pitch": pitch, "jaw": heading + 90.0, "heading": heading}
                found.append((target, q))
                break
    torques = np.array([arm.gravity(q)[1] for _, q in found])
    chosen: list[tuple[dict[str, Any], Mat]] = []
    for low, high in itertools.pairwise(LOAD_BINS_NM):
        in_bin = [k for k in np.argsort(torques) if low <= torques[k] < high]
        if in_bin:
            keep = np.linspace(0, len(in_bin) - 1, min(LOAD_PER_BIN, len(in_bin))).round()
            chosen += [found[in_bin[int(k)]] for k in sorted(set(keep.tolist()))]
    # Visit them nearest-first from home; predict the roll the robot API will take.
    out: list[dict[str, Any]] = []
    now = home
    while chosen:
        k = min(range(len(chosen)), key=lambda i: float(np.max(np.abs(chosen[i][1] - now))))
        target, _ = chosen.pop(k)
        best = None
        for roll in (0.0, 180.0):
            tip = tip_at(target["xyz"], target["pitch"], target["heading"], roll)
            q = arm.joints_at(tip, now, bounded=True)
            if np.all(np.isfinite(q)):
                step = float(np.max(np.abs(q - now)))
                if best is None or step < best[0]:
                    best = (step, q, sees(tip))
        if best is not None and best[2]:
            now = best[1]
            target["shoulder_nm"] = round(float(arm.gravity(now)[1]), 2)
            out.append(target)
    print(
        f"{len(found)} of {LOAD_SAMPLES} random targets see the board; "
        f"{len(out)} chosen, shoulder torque {sorted(t['shoulder_nm'] for t in out)} N m"
    )
    for target in out:
        del target["shoulder_nm"]
    return out


class _GraspFrame:
    """OpenYAM's robot-API grasp frame (approach x, jaw y: ``robot_use.py``)."""

    @staticmethod
    def grasp_axes() -> Mat:
        return np.eye(3)


_GRASP: Any = _GraspFrame()


def look(robot: RobotProxy, client: RobotUseClient, needed: tuple[str, ...]) -> Any:
    """A snapshot with ``needed`` cameras' pictures, looking again (up to 2 s) while one is
    still on its way."""
    for _ in range(10):
        snapshot = robot.look("all")
        client.pictures()
        if all(cam in snapshot.cameras for cam in needed):
            return snapshot
        time.sleep(0.2)
    raise RuntimeError(f"no snapshot with pictures from {needed}")


def check(robot: RobotProxy, xyz: Mat, kwargs: dict[str, Any]) -> Any:
    """``robot.check``, retried: while the planner is busy the arm's tf can lag, and a step
    with no pose near it fails the lookup (a later step has one)."""
    for _ in range(4):
        try:
            return robot.check(ARM, xyz.tolist(), **kwargs)
        except Exception as error:
            if "in tf" not in str(error):
                raise
            time.sleep(0.4)
    return robot.check(ARM, xyz.tolist(), **kwargs)


def board_centre_from_head(
    robot: RobotProxy, client: RobotUseClient, board: cv2.aruco.CharucoBoard
) -> Mat:
    """Where the board's centre is in the world, by the head camera's present pose."""
    snapshot = look(robot, client, ("cam_head",))
    image = robot.image("head", snapshot=snapshot.id)
    objects, pixels = board_points(board, image)
    if len(objects) < MIN_POINTS:
        raise SystemExit("The head camera does not see the board; is it on the table?")
    models = client.call("camera_models", snapshot.id)["snapshot"]
    head = lens_of(models["cam_head"])
    world_head = np.asarray(models["cam_head"]["pose"])
    # The head pose is a rough guess, so trust its direction to the board, not its depth:
    # follow the ray through the board's centre down to the table (z = 0).
    centre_cam = (head.pose(objects, pixels) @ np.append(BOARD_CENTRE, 1.0))[:3]
    origin = world_head[:3, 3]
    ray = world_head[:3, :3] @ (centre_cam / np.linalg.norm(centre_cam))
    return origin + ray * (-origin[2] / ray[2])


def lens_of(model: dict[str, Any]) -> Lens:
    return Lens(
        np.asarray(model["K"], dtype=float).reshape(3, 3),
        np.asarray(model["D"] or [0.0] * 5, dtype=float),
        str(model.get("distortion_model") or "plumb_bob"),
        (int(model["size"][0]), int(model["size"][1])),
    )


def active_joint_correction(app: Dimos) -> dict[str, Any] | None:
    """The joint correction the running connection applies; None if off or if the running
    connection predates joint corrections."""
    if "joint_correction" not in {rpc.name for rpc in app.list_rpcs("OpenYamConnection")}:
        return None
    correction: dict[str, Any] | None = app.get_module("OpenYamConnection").joint_correction()
    return correction


def collect(
    run_dir: Path, dry: bool, centre_xy: list[float] | None = None, load: bool = False
) -> Path:
    """Move the wrist camera through the board poses and save each picture and pose; with
    ``load``, through :func:`load_poses` instead."""
    app = Dimos.connect()
    client = RobotUseClient(lambda: find_robot_use(app))
    robot = RobotProxy(client)
    # The robot API's joint angles are true ones when the connection corrects them.
    active_correction = active_joint_correction(app)
    board = make_board()
    if centre_xy is None:
        centre = board_centre_from_head(robot, client, board)
        print(f"Board centre (by the head camera's present pose): {np.round(centre, 3).tolist()}")
    else:
        centre = np.array([*centre_xy, 0.0])
    centre[2] = 0.0
    targets = load_poses(centre) if load else poses(centre) + axis_poses(centre)
    reachable = []
    for target in targets:
        kwargs = {k: v for k, v in target.items() if k != "xyz" and v is not None}
        result = check(robot, target["xyz"], kwargs)
        print(
            f"  {np.round(target['xyz'], 3).tolist()} {kwargs}: "
            f"{'ok' if result.reachable else 'unreachable ' + str(result.reason)}"
        )
        if result.reachable:
            reachable.append((target, kwargs))
    print(f"{len(reachable)} of {len(targets)} poses reachable")
    if len(reachable) > MAX_POSES and not load:
        # Keep an even spread over the candidates (ordered by pitch, then heading).
        keep = np.linspace(0, len(reachable) - 1, MAX_POSES).round().astype(int)
        reachable = [reachable[k] for k in sorted(set(keep.tolist()))]
        print(f"using {len(reachable)} of them")
    tip_cam = wrist_camera_mount().to_matrix()
    # Everything a pose does but the move, so a dry run finds a fault before the arm moves.
    snapshot = look(robot, client, ("cam_wrist", "cam_head"))
    models = client.call("camera_models", snapshot.id)["snapshot"]
    world_tip = np.asarray(models["cam_wrist"]["pose"]) @ np.linalg.inv(tip_cam)
    for cam in ("wrist", "head"):
        robot.image(cam, snapshot=snapshot.id)
    print(f"Grasp point now (from tf): {np.round(world_tip[:3, 3], 3).tolist()}")
    if dry:
        return run_dir
    run_dir.mkdir(parents=True, exist_ok=True)
    robot.gripper(ARM, 1.0)
    records = []
    for i, (target, kwargs) in enumerate(reachable):
        try:
            move = robot.goto(ARM, target["xyz"].tolist(), **kwargs)
        except Exception as error:
            print(f"  pose {i}: move refused ({error}); skipping")
            continue
        if not move.ok:
            print(f"  pose {i}: move stopped ({move.stop}); skipping")
            continue
        time.sleep(SETTLE_S)
        try:
            snapshot = look(robot, client, ("cam_wrist", "cam_head"))
        except RuntimeError:
            print(f"  pose {i}: no pictures; skipping")
            continue
        models = client.call("camera_models", snapshot.id)["snapshot"]
        # The wrist camera's tf pose is the grasp point's pose times the harness's mount.
        world_tip = np.asarray(models["cam_wrist"]["pose"]) @ np.linalg.inv(tip_cam)
        joints = robot.state().arms[ARM].joints
        record: dict[str, Any] = {"pose": i, "world_tip": world_tip.tolist(), "joints": joints}
        for cam in ("wrist", "head"):
            image = robot.image(cam, snapshot=snapshot.id)
            name = f"{i:02d}_{cam}.png"
            cv2.imwrite(str(run_dir / name), cv2.cvtColor(image, cv2.COLOR_RGB2BGR))
            record[cam] = name
        seen = len(board_points(board, robot.image("wrist", snapshot=snapshot.id))[0])
        print(f"  pose {i}: wrist sees {seen} board points")
        records.append(record)
    robot.home()
    time.sleep(SETTLE_S)
    snapshot = look(robot, client, ("cam_head",))
    image = robot.image("head", snapshot=snapshot.id)
    cv2.imwrite(str(run_dir / "home_head.png"), cv2.cvtColor(image, cv2.COLOR_RGB2BGR))
    models = client.call("camera_models", snapshot.id)["snapshot"]
    (run_dir / "poses.json").write_text(
        json.dumps(
            {
                "records": records,
                "head_model": models["cam_head"],
                "base_height_m": BASE_HEIGHT_M,
                "joint_correction": active_correction,
            },
            indent=1,
        )
    )
    print(f"Saved {len(records)} pictures in {run_dir}")
    return run_dir


def calibrate_lens(views: list[tuple[Mat, Mat]], size: tuple[int, int]) -> Lens:
    """The wrist camera's lens from its pictures of the board: fisheye or rational radial,
    whichever reprojects better."""
    objects = [o.reshape(-1, 1, 3) for o, _ in views]
    pixels = [p.reshape(-1, 1, 2) for _, p in views]
    w, h = size
    guess = np.array([[w * 0.5, 0, w / 2], [0, w * 0.5, h / 2], [0, 0, 1]], dtype=float)
    results: list[tuple[float, Lens]] = []
    try:
        rms, K, D, _, _ = cv2.fisheye.calibrate(
            objects,
            pixels,
            size,
            guess.copy(),
            np.zeros(4),
            flags=cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC
            | cv2.fisheye.CALIB_FIX_SKEW
            | cv2.fisheye.CALIB_USE_INTRINSIC_GUESS,
            criteria=(cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 200, 1e-9),
        )
        results.append((rms, Lens(K, D.reshape(-1), "equidistant", size)))
        print(f"  fisheye lens: {rms:.3f} px")
    except cv2.error as error:
        print(f"  fisheye lens failed: {error}")
    rms, K, D, _, _ = cv2.calibrateCamera(
        [o.astype(np.float32) for o in objects],
        [p.astype(np.float32) for p in pixels],
        size,
        guess.copy(),
        None,
        flags=cv2.CALIB_RATIONAL_MODEL | cv2.CALIB_USE_INTRINSIC_GUESS,
    )
    results.append((rms, Lens(K, D.reshape(-1), "rational_polynomial", size)))
    print(f"  rational lens: {rms:.3f} px")
    return min(results, key=lambda r: r[0])[1]


def screen_lens(
    samples: list[tuple[int, Mat, Mat, Mat]], size: tuple[int, int]
) -> list[tuple[int, Mat, Mat, Mat]]:
    """``samples`` without pictures the lens cannot fit with the rest (a board at the very
    edge of a wide lens): each picture's error under a radial fit of the others."""
    objects = [o.reshape(-1, 1, 3).astype(np.float32) for _, _, o, _ in samples]
    pixels = [p.reshape(-1, 1, 2).astype(np.float32) for _, _, _, p in samples]
    errors = []
    for i in range(len(samples)):
        rest = [j for j in range(len(samples)) if j != i]
        _, K, D, _, _ = cv2.calibrateCamera(
            [objects[j] for j in rest],
            [pixels[j] for j in rest],
            size,
            None,
            None,
            flags=cv2.CALIB_RATIONAL_MODEL,
        )
        ok, rvec, tvec = cv2.solvePnP(objects[i], pixels[i], K, D)
        projected, _ = cv2.projectPoints(objects[i], rvec, tvec, K, D)
        errors.append(float(np.sqrt(np.mean((projected - pixels[i]) ** 2))))
    limit = max(3.0 * float(np.median(errors)), MAX_RMS_PX)
    dropped = [samples[i][0] for i, e in enumerate(errors) if e > limit]
    if dropped:
        print(f"  leaving out poses {dropped}: the lens cannot fit them with the rest")
    return [s for s, e in zip(samples, errors, strict=True) if e <= limit]


class Arm:
    """The OpenYAM model's grasp point (``arm_tcp``) from its six joint angles, in the world
    (the base frame ``base_height`` above the table)."""

    def __init__(self, base_height: float) -> None:
        self.model = pin.buildModelFromUrdf(str(OPENYAM_MODEL_PATH))
        self.data = self.model.createData()
        self.tcp = self.model.getFrameId("arm_tcp")
        self.q_index = [
            self.model.joints[self.model.getJointId(f"arm_joint_{i}")].idx_q for i in range(1, 7)
        ]
        self.base = np.eye(4)
        self.base[2, 3] = base_height

    def tip(self, joints: Mat) -> Mat:
        q = pin.neutral(self.model)
        q[self.q_index] = joints
        pin.framesForwardKinematics(self.model, self.data, q)
        return self.base @ self.data.oMf[self.tcp].homogeneous

    def joints_at(self, world_tip: Mat, start: Mat, bounded: bool = False) -> Mat:
        """Joint angles that put the grasp point at ``world_tip`` (for a run that saved none),
        near ``start``; within the URDF's limits if ``bounded``."""

        def error(q: Mat) -> Mat:
            m = self.tip(q)
            return np.concatenate(
                [(m[:3, 3] - world_tip[:3, 3]) * 10, pin.log3(m[:3, :3].T @ world_tip[:3, :3])]
            )

        if not bounded:
            return np.asarray(least_squares(error, start).x)
        lo = self.model.lowerPositionLimit[self.q_index]
        hi = self.model.upperPositionLimit[self.q_index]
        result = least_squares(error, np.clip(start, lo + 1e-6, hi - 1e-6), bounds=(lo, hi))
        return np.asarray(result.x) if np.linalg.norm(result.fun) < 1e-3 else np.full(6, np.nan)

    def gravity(self, joints: Mat) -> Mat:
        """Each joint's gravity torque (N m) by the URDF's masses."""
        q = pin.neutral(self.model)
        q[self.q_index] = joints
        v_index = [
            self.model.joints[self.model.getJointId(f"arm_joint_{i}")].idx_v for i in range(1, 7)
        ]
        return np.asarray(pin.computeGeneralizedGravity(self.model, self.data, q))[v_index]

    def lowest(self, joints: Mat) -> float:
        """The lowest of the links' and grasp point's origins above the table (m)."""
        q = pin.neutral(self.model)
        q[self.q_index] = joints
        pin.framesForwardKinematics(self.model, self.data, q)
        names = [f"arm_link_{i}" for i in range(2, 7)] + ["arm_tcp"]
        return float(
            self.base[2, 3]
            + min(self.data.oMf[self.model.getFrameId(n)].translation[2] for n in names)
        )


#: The joints whose zero is fitted, by index: 2-5 (shoulder, elbow, wrist pitch, wrist
#: yaw), the best of ``fit_sag.py``'s models on unseen pictures (arm 129, 2026-12-13).
#: Joint 1's zero is the board's yaw and joint 6's the wrist camera's mount: not fittable.
FITTED_JOINTS = (1, 2, 3, 4)


def encoder_joints(data: dict[str, Any], joints: Mat) -> Mat:
    """A run's recorded joint angles as the encoders read them: a run recorded with a
    joint correction on saved true angles."""
    active = data.get("joint_correction")
    if not active:
        return joints
    correction = JointCorrection(
        tuple(active["joints"]),
        np.asarray(active["offset_rad"]),
        np.asarray(active["compliance_rad_per_nm"]),
        OPENYAM.model,
    )
    return correction.encoder_from_true(joints)


def solve(run_dirs: list[Path], write: bool = True) -> None:
    """Fit the wrist lens, the wrist camera on the grasp point, the board flat on the table
    and the joints' zero offsets together over ``run_dirs``' pictures; then the head camera
    from the board, by the last run's pictures."""
    arm = Arm(BASE_HEIGHT_M)
    board = make_board()
    samples: list[tuple[int, Mat, Mat, Mat]] = []
    labels: list[str] = []
    size = None
    for run_dir in run_dirs:
        data = json.loads((run_dir / "poses.json").read_text())
        joints = np.asarray(OPENYAM_HOME_JOINTS, dtype=float)
        for record in data["records"]:
            image = cv2.cvtColor(cv2.imread(str(run_dir / record["wrist"])), cv2.COLOR_BGR2RGB)
            size = (image.shape[1], image.shape[0])
            if "joints" in record:
                joints = encoder_joints(data, np.asarray(record["joints"], dtype=float))
            else:
                # The first run saved the grasp point only, in the base frame (on the table).
                tip = np.asarray(record["world_tip"])
                tip[2, 3] += BASE_HEIGHT_M - float(data.get("base_height_m", 0.0))
                joints = arm.joints_at(tip, joints)
            objects, pixels = board_points(board, image)
            if len(objects) >= MIN_POINTS:
                samples.append((len(labels), joints, objects, pixels))
                labels.append(f"{run_dir.name}:{record['pose']}")
    print(f"{len(samples)} wrist pictures see the board")
    if len(samples) < 6 or size is None:
        raise SystemExit("Too few wrist pictures of the board to calibrate")
    run_dir = run_dirs[-1]
    data = json.loads((run_dir / "poses.json").read_text())

    def fit(samples: list[tuple[int, Mat, Mat, Mat]]) -> tuple[Any, Lens, Any]:
        lens = calibrate_lens([(o, p) for _, _, o, p in samples], size)
        cam_boards = [lens.pose(o, p) for _, _, o, p in samples]
        tips = [arm.tip(q) for _, q, _, _ in samples]
        r, t = cv2.calibrateHandEye(
            [w[:3, :3] for w in tips],
            [w[:3, 3] for w in tips],
            [c[:3, :3] for c in cam_boards],
            [c[:3, 3] for c in cam_boards],
            method=cv2.CALIB_HAND_EYE_PARK,
        )
        tip_cam = np.eye(4)
        tip_cam[:3, :3], tip_cam[:3, 3] = r, t.reshape(3)
        world_board = tips[0] @ tip_cam @ cam_boards[0]
        # The board lies on the table: its z axis is vertical (up or into the table).
        flip = np.diag([1.0, -1.0, -1.0, 1.0]) if world_board[2, 2] < 0 else np.eye(4)
        yaw = math.atan2(world_board[1, 0], world_board[0, 0])

        def unpack(x: Mat) -> tuple[Mat, Mat, Mat]:
            board_pose = matrix([0.0, 0.0, x[8]], [x[6], x[7], 0.0]) @ flip
            offsets = np.zeros(6)
            offsets[list(FITTED_JOINTS)] = x[9:]
            return matrix(x[:3], x[3:6]), board_pose, offsets

        def residuals(x: Mat) -> Mat:
            tc, wb, offsets = unpack(x)
            out = []
            for _, q, objects, pixels in samples:
                cam_board = np.linalg.inv(arm.tip(q + offsets) @ tc) @ wb
                pts = objects @ cam_board[:3, :3].T + cam_board[:3, 3]
                out.append((lens.project(pts) - pixels).reshape(-1))
            return np.concatenate(out)

        x0 = np.concatenate(
            [
                vector(tip_cam),
                [world_board[0, 3], world_board[1, 3], yaw],
                [0.0] * len(FITTED_JOINTS),
            ]
        )
        result = least_squares(residuals, x0, loss="huber", f_scale=2.0)
        return result, lens, unpack

    print("Wrist lens:")
    samples = screen_lens(samples, size)
    result, lens, unpack = fit(samples)
    sizes = np.cumsum([2 * len(o) for _, _, o, _ in samples])[:-1]
    per_view = [float(np.sqrt(np.mean(r**2))) for r in np.split(result.fun, sizes)]
    worst = 3.0 * float(np.median(per_view))
    outliers = [samples[i][0] for i, e in enumerate(per_view) if e > max(worst, MAX_RMS_PX)]
    if outliers:
        print(f"  leaving out poses {outliers} (far worse than the rest); refitting")
        samples = [s for s in samples if s[0] not in outliers]
        result, lens, unpack = fit(samples)
    rms = float(np.sqrt(np.mean(result.fun**2)))
    tip_cam, world_board, offsets = unpack(result.x)
    print(f"Fit over {len(samples)} pictures: {rms:.2f} px RMS")
    print(
        f"  wrist camera on the grasp point: {np.round(tip_cam[:3, 3], 4).tolist()} m "
        f"(looks along {np.round(tip_cam[:3, 2], 3).tolist()} in the grasp point's frame)"
    )
    centre = (world_board @ np.append(BOARD_CENTRE, 1.0))[:3]
    print(
        f"  board on the table: corner {np.round(world_board[:2, 3], 4).tolist()} m, "
        f"centre {np.round(centre[:2], 4).tolist()} m"
    )
    print(
        f"  joint offsets ({', '.join(f'j{j + 1}' for j in FITTED_JOINTS)}): "
        f"{np.round(np.degrees(offsets[list(FITTED_JOINTS)]), 2).tolist()} deg"
    )

    print("Head camera:")
    head = lens_of(data["head_model"])
    head_poses = []
    for name in ["home_head.png"] + [r["head"] for r in data["records"]]:
        image = cv2.cvtColor(cv2.imread(str(run_dir / name)), cv2.COLOR_BGR2RGB)
        objects, pixels = board_points(board, image)
        if len(objects) < 30:  # the whole board: 6 corners and 6 markers' corners
            continue
        head_poses.append(world_board @ np.linalg.inv(head.pose(objects, pixels)))
    if not head_poses:
        raise SystemExit("The head camera never saw the whole board")
    world_head, spread = mean_pose(head_poses)
    print(
        f"  from {len(head_poses)} pictures, spread {spread * 1000:.1f} mm: "
        f"{np.round(world_head[:3, 3], 4).tolist()} m"
    )
    if rms > MAX_RMS_PX:
        print(f"Not written: {rms:.2f} px is over {MAX_RMS_PX} px")
        return
    if not write:
        return
    common = {"source": [str(d) for d in run_dirs], "reprojection_px": rms}
    # The device's own extrinsic (``link``) does not change with a new solve: keep it.
    kept = {}
    if HEAD_CAMERA_FILE.is_file():
        kept = {
            key: value
            for key, value in json.loads(HEAD_CAMERA_FILE.read_text()).items()
            if key == "link_to_optical"
        }
    HEAD_CAMERA_FILE.write_text(
        json.dumps(
            {
                **kept,
                "xyz": world_head[:3, 3].tolist(),
                "quat_xyzw": Rotation.from_matrix(world_head[:3, :3]).as_quat().tolist(),
                # The board's pose in the world from the joint fit, for checks.
                "board_pose": world_board.tolist(),
                **common,
            },
            indent=1,
        )
    )
    WRIST_CAMERA_FILE.write_text(
        json.dumps(
            {
                "xyz": tip_cam[:3, 3].tolist(),
                "quat_xyzw": Rotation.from_matrix(tip_cam[:3, :3]).as_quat().tolist(),
                **lens.to_json(),
                **common,
            },
            indent=1,
        )
    )
    JOINT_CORRECTION_FILE.write_text(
        json.dumps(
            {
                "joints": list(OPENYAM_ARM_JOINTS),
                "offset_rad": offsets.tolist(),
                "compliance_rad_per_nm": [0.0] * len(offsets),
                **common,
            },
            indent=1,
        )
    )
    print(
        f"Wrote {HEAD_CAMERA_FILE}, {WRIST_CAMERA_FILE} and {JOINT_CORRECTION_FILE}; "
        "restart the harness to use them (it applies the joint correction, which the wrist "
        "camera's mount assumes)"
    )


#: How many pictures ``head`` poses the head camera from, and the pause between them (s).
HEAD_PICTURES = 8
HEAD_PICTURE_GAP_S = 0.3
#: A point of the table where the arm works (m), to judge how much a head pose differs.
WORK_AREA_XY = (0.30, 0.0)
#: The board's whole set of points (its 6 corners and 6 markers' 4 corners), and the fewest
#: that pose the head (a marker cut off by the picture's edge still leaves 25).
WHOLE_BOARD_POINTS = 30
HEAD_MIN_POINTS = 20


def mean_pose(poses: list[Mat]) -> tuple[Mat, float]:
    """The mean of a camera's poses (rotations and positions), and the farthest any position
    is from it (m)."""
    mean = np.eye(4)
    mean[:3, :3] = Rotation.from_matrix([p[:3, :3] for p in poses]).mean().as_matrix()
    mean[:3, 3] = np.mean([p[:3, 3] for p in poses], axis=0)
    return mean, max(float(np.linalg.norm(p[:3, 3] - mean[:3, 3])) for p in poses)


def repose_head(write: bool = True) -> None:
    """The head camera's pose from its pictures of the board, which lies where the last
    ``solve`` put it (``head_camera.json``'s ``board_pose``); written to ``head_camera.json``,
    keeping the rest of it."""
    if not HEAD_CAMERA_FILE.is_file():
        raise SystemExit(f"No {HEAD_CAMERA_FILE}: calibrate the cell first (no command)")
    calibration = json.loads(HEAD_CAMERA_FILE.read_text())
    if "board_pose" not in calibration:
        raise SystemExit(f"{HEAD_CAMERA_FILE} has no board_pose: run solve again first")
    world_board = np.asarray(calibration["board_pose"], dtype=float)
    app = Dimos.connect()
    client = RobotUseClient(lambda: find_robot_use(app))
    robot = RobotProxy(client)
    board = make_board()
    poses, errors = [], []
    try:
        for _ in range(HEAD_PICTURES):
            snapshot = look(robot, client, ("cam_head",))
            image = robot.image("head", snapshot=snapshot.id)
            objects, pixels = board_points(board, image)
            if len(objects) >= HEAD_MIN_POINTS:
                head = lens_of(client.call("camera_models", snapshot.id)["snapshot"]["cam_head"])
                board_in_head = head.pose(objects, pixels)
                seen = head.project((board_in_head[:3, :3] @ objects.T).T + board_in_head[:3, 3])
                errors.append(float(np.sqrt(np.mean(np.sum((seen - pixels) ** 2, axis=1)))))
                poses.append(world_board @ np.linalg.inv(board_in_head))
            time.sleep(HEAD_PICTURE_GAP_S)
    finally:
        app.stop()
    if not poses:
        raise SystemExit(
            f"The head camera sees fewer than {HEAD_MIN_POINTS} of the board's "
            f"{WHOLE_BOARD_POINTS} points: aim it at the board"
        )
    world_head, spread = mean_pose(poses)
    rms = float(np.mean(errors))
    old = np.eye(4)
    old[:3, :3] = Rotation.from_quat(calibration["quat_xyzw"]).as_matrix()
    old[:3, 3] = calibration["xyz"]
    board_centre = (world_board @ np.append(BOARD_CENTRE, 1.0))[:3]
    turned = np.degrees(
        (
            Rotation.from_matrix(old[:3, :3]).inv() * Rotation.from_matrix(world_head[:3, :3])
        ).magnitude()
    )
    # How far the old pose puts the work area in the picture from where the new one does.
    work = np.array([*WORK_AREA_XY, 0.0, 1.0])
    shift = np.linalg.norm(
        head.project((np.linalg.inv(old) @ work)[None, :3])
        - head.project((np.linalg.inv(world_head) @ work)[None, :3])
    )
    print(
        f"Head camera from {len(poses)} pictures ({rms:.2f} px, spread {spread * 1000:.1f} mm): "
        f"{np.round(world_head[:3, 3], 4).tolist()} m, "
        f"{np.linalg.norm(world_head[:3, 3] - board_centre):.3f} m from the board's centre.\n"
        f"  Against {HEAD_CAMERA_FILE.name}: moved "
        f"{np.linalg.norm(world_head[:3, 3] - old[:3, 3]) * 1000:.0f} mm, turned {turned:.2f} deg; "
        f"the work area at {list(WORK_AREA_XY)} m is {shift:.1f} px off in its picture"
    )
    if rms > MAX_RMS_PX:
        raise SystemExit(f"Not written: {rms:.2f} px is over {MAX_RMS_PX} px")
    if not write:
        return
    calibration.update(
        xyz=world_head[:3, 3].tolist(),
        quat_xyzw=Rotation.from_matrix(world_head[:3, :3]).as_quat().tolist(),
        reposed={"at": time.strftime("%Y-%m-%dT%H:%M:%S"), "pictures": len(poses), "px": rms},
    )
    HEAD_CAMERA_FILE.write_text(json.dumps(calibration, indent=1))
    print(f"Wrote {HEAD_CAMERA_FILE}; restart the harness to use it")


#: How long ``link`` waits for the camera's frames on tf (s).
LINK_WAIT_S = 60.0


def record_head_link() -> None:
    """Run the head RealSense as ``RealSenseCamera``, read its ``camera_link`` to colour
    optical extrinsic off tf, and keep it in ``head_camera.json`` (``link_to_optical``)."""
    if not HEAD_CAMERA_FILE.is_file():
        raise SystemExit(f"Calibrate the head camera first: {HEAD_CAMERA_FILE} is missing")
    tf = MultiTBuffer()
    # The camera runs in this process's own coordinator (the harness must be stopped: one
    # program at a time opens the RealSense).
    app = Dimos()
    try:
        app.run(autoconnect(head_depth_camera()))
        deadline = time.monotonic() + LINK_WAIT_S
        link = None
        while link is None and time.monotonic() < deadline:
            message = app.peek_stream("tf", timeout=2.0)
            if message is not None:
                tf.receive_tfmessage(message)
                link = tf.get(HEAD_LINK, HEAD_COLOR_OPTICAL, warn=False)
    finally:
        app.stop()
    if link is None:
        raise SystemExit(f"No {HEAD_LINK} -> {HEAD_COLOR_OPTICAL} on tf in {LINK_WAIT_S:.0f} s")
    matrix = link.to_matrix()
    calibration = json.loads(HEAD_CAMERA_FILE.read_text())
    calibration["link_to_optical"] = {
        "xyz": matrix[:3, 3].tolist(),
        "quat_xyzw": Rotation.from_matrix(matrix[:3, :3]).as_quat().tolist(),
    }
    HEAD_CAMERA_FILE.write_text(json.dumps(calibration, indent=1))
    print(
        f"Wrote the head's camera_link extrinsic to {HEAD_CAMERA_FILE}: {calibration['link_to_optical']}"
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument(
        "command", nargs="?", default="all", choices=["all", "collect", "solve", "link", "head"]
    )
    parser.add_argument(
        "run_dirs", nargs="*", type=Path, help="collect: the new run's folder; solve: runs"
    )
    parser.add_argument(
        "--dry", action="store_true", help="list the poses; move nothing (head: write nothing)"
    )
    parser.add_argument(
        "--load",
        action="store_true",
        help="poses spread over the shoulder's load (for fit_sag.py); writes no calibration",
    )
    parser.add_argument(
        "--centre",
        type=float,
        nargs=2,
        metavar=("X", "Y"),
        help="the board's centre in the world (m); default: from the head camera",
    )
    args = parser.parse_args()
    if args.command == "link":
        record_head_link()
        return
    if args.command == "head":
        repose_head(write=not args.dry)
        return
    if args.command == "solve":
        if not args.run_dirs:
            parser.error("solve needs one or more runs' folders")
        solve([d if d.exists() else RUNS_DIR / d for d in args.run_dirs])
        return
    run_dir = args.run_dirs[0] if args.run_dirs else RUNS_DIR / time.strftime("%Y%m%d-%H%M%S")
    collect(run_dir, args.dry, args.centre, args.load)
    if args.load and not args.dry:
        print(f"Fit the joints' sag: python experimental/openyam_cell/fit_sag.py {run_dir.name}")
    elif args.command == "all" and not args.dry:
        solve([run_dir])


if __name__ == "__main__":
    main()
