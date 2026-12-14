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

"""Compare models of an OpenYAM arm's joint error that its encoders cannot see.

Each model is fitted with the wrist lens, the wrist camera's mount and the board (flat on
the table) to calibration runs' wrist pictures, then scored on each run it was not fitted
to (leave one run out). A model per joint is a fixed offset, a compliance times the
joint's gravity torque, or both: see ``dimos/robot/manipulators/openyam/joint_correction.py``.

    python experimental/openyam_cell/fit_sag.py RUN RUN ... [--models "2,3,4" "2,3,4+2"]

A model is "OFFSET JOINTS+FLEX JOINTS", by 1-based joint number. Joint 1's offset is the
board's yaw and joint 6's the wrist camera's mount, so neither can be fitted. Runs are
folder names under the calibration runs folder; record them with
``calibrate_cameras.py collect --load`` (poses spread over the shoulder's load).
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
from pathlib import Path
import sys

import cv2
import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, str(Path(__file__).parent))
import calibrate_cameras as cc

Mat = cc.Mat
HOME = np.asarray(cc.OPENYAM_HOME_JOINTS, dtype=float)
DEFAULT_MODELS = ["", "2,3", "2,3+2,3", "2,3,4", "2,3,4+2", "2,3,4,5"]


@dataclass
class Sample:
    run: str
    pose: int
    joints: Mat
    torque: Mat
    objects: Mat
    pixels: Mat


@dataclass
class Model:
    offsets: tuple[int, ...]  # 0-based joint indices
    flex: tuple[int, ...]

    @classmethod
    def parse(cls, text: str) -> Model:
        off, _, flex = text.partition("+")

        def joints(s: str) -> tuple[int, ...]:
            out = tuple(int(j) - 1 for j in s.split(",") if j.strip())
            if any(j in (0, 5) or not 0 <= j < 6 for j in out):
                raise SystemExit(f"{text}: joints 1 and 6 cannot be fitted")
            return out

        return cls(joints(off), joints(flex))

    def __str__(self) -> str:
        name = ",".join(str(j + 1) for j in self.offsets) or "none"
        return name + ("+flex " + ",".join(str(j + 1) for j in self.flex) if self.flex else "")

    @property
    def size(self) -> int:
        return len(self.offsets) + len(self.flex)

    def errors(self, x: Mat) -> tuple[Mat, Mat]:
        """(offset, compliance) per joint from this model's parameters."""
        c, k = np.zeros(6), np.zeros(6)
        c[list(self.offsets)] = x[: len(self.offsets)]
        k[list(self.flex)] = x[len(self.offsets) :]
        return c, k


@dataclass
class Fit:
    model: Model
    lens: cc.Lens
    tip_cam: Mat
    world_board: Mat
    offset: Mat
    compliance: Mat
    rms: float
    sd: Mat

    def true(self, arm: cc.Arm, joints: Mat) -> Mat:
        return joints + self.offset + self.compliance * arm.gravity(joints)

    def reprojection(self, arm: cc.Arm, samples: list[Sample]) -> float:
        out = []
        for s in samples:
            cam_board = np.linalg.inv(arm.tip(self.true(arm, s.joints)) @ self.tip_cam)
            cam_board = cam_board @ self.world_board
            # The held-out run's pictures are scored through the fitted lens and mount.
            pts = s.objects @ cam_board[:3, :3].T + cam_board[:3, 3]
            out.append((self.lens.project(pts) - s.pixels).reshape(-1))
        return float(np.sqrt(np.mean(np.concatenate(out) ** 2)))


def load(runs: list[str], arm: cc.Arm) -> list[Sample]:
    board = cc.make_board()
    samples = []
    for run in runs:
        data = json.loads((cc.RUNS_DIR / run / "poses.json").read_text())
        q = HOME.copy()
        for r in data["records"]:
            if "joints" in r:
                q = np.asarray(r["joints"], dtype=float)
            else:  # the first run saved the grasp point's pose only
                tip = np.asarray(r["world_tip"])
                tip[2, 3] += cc.BASE_HEIGHT_M - float(data.get("base_height_m", 0.0))
                q = arm.joints_at(tip, q)
            image = cv2.cvtColor(cv2.imread(str(cc.RUNS_DIR / run / r["wrist"])), cv2.COLOR_BGR2RGB)
            o, p = cc.board_points(board, image)
            if len(o) >= cc.MIN_POINTS:
                samples.append(Sample(run, int(r["pose"]), q.copy(), arm.gravity(q), o, p))
    kept = cc.screen_lens(
        [(i, s.joints, s.objects, s.pixels) for i, s in enumerate(samples)], (640, 480)
    )
    return [samples[i] for i, *_ in kept]


def fit(arm: cc.Arm, samples: list[Sample], model: Model, lens: cc.Lens | None = None) -> Fit:
    lens = lens or cc.calibrate_lens([(s.objects, s.pixels) for s in samples], (640, 480))
    cam_boards = [lens.pose(s.objects, s.pixels) for s in samples]
    tips = [arm.tip(s.joints) for s in samples]
    r, t = cv2.calibrateHandEye(
        [w[:3, :3] for w in tips],
        [w[:3, 3] for w in tips],
        [c[:3, :3] for c in cam_boards],
        [c[:3, 3] for c in cam_boards],
        method=cv2.CALIB_HAND_EYE_PARK,
    )
    tc0 = np.eye(4)
    tc0[:3, :3], tc0[:3, 3] = r, t.reshape(3)
    wb0 = tips[0] @ tc0 @ cam_boards[0]
    flip = np.diag([1.0, -1.0, -1.0, 1.0]) if wb0[2, 2] < 0 else np.eye(4)

    def unpack(x: Mat) -> tuple[Mat, Mat, Mat, Mat]:
        c, k = model.errors(x[9:])
        return cc.matrix(x[:3], x[3:6]), cc.matrix([0, 0, x[8]], [x[6], x[7], 0.0]) @ flip, c, k

    def residuals(x: Mat) -> Mat:
        tc, wb, c, k = unpack(x)
        out = []
        for s in samples:
            cb = np.linalg.inv(arm.tip(s.joints + c + k * s.torque) @ tc) @ wb
            pts = s.objects @ cb[:3, :3].T + cb[:3, 3]
            out.append((lens.project(pts) - s.pixels).reshape(-1))
        return np.concatenate(out)

    yaw0 = np.arctan2(wb0[1, 0], wb0[0, 0])
    x0 = np.concatenate([cc.vector(tc0), [wb0[0, 3], wb0[1, 3], yaw0], np.zeros(model.size)])
    f = least_squares(residuals, x0, loss="huber", f_scale=2.0)
    dof = max(1, len(f.fun) - len(f.x))
    try:
        cov = np.linalg.inv(f.jac.T @ f.jac) * np.sum(f.fun**2) / dof
        sd = np.sqrt(np.diag(cov))[9:]
    except np.linalg.LinAlgError:
        sd = np.full(model.size, np.nan)
    tc, wb, c, k = unpack(f.x)
    return Fit(model, lens, tc, wb, c, k, float(np.sqrt(np.mean(f.fun**2))), sd)


def describe(fit: Fit, arm: cc.Arm) -> str:
    parts = [f"{np.degrees(fit.offset[j]):+.2f} deg j{j + 1}" for j in fit.model.offsets]
    parts += [f"{np.degrees(fit.compliance[j]):+.3f} deg/Nm j{j + 1}" for j in fit.model.flex]
    home_true = arm.tip(fit.true(arm, HOME))[:3, 3]
    home = arm.tip(HOME)[:3, 3]
    return (
        f"{', '.join(parts) or '-'} (+/- {np.round(np.degrees(fit.sd), 2).tolist()}); "
        f"grasp point at home {(home[2] - home_true[2]) * 100:.1f} cm low, "
        f"{np.linalg.norm(home_true[:2] - home[:2]) * 100:.1f} cm off sideways"
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("runs", nargs="+")
    parser.add_argument("--models", nargs="+", default=DEFAULT_MODELS)
    args = parser.parse_args()
    arm = cc.Arm(cc.BASE_HEIGHT_M)
    samples = load(args.runs, arm)
    runs = sorted({s.run for s in samples})
    print(f"{len(samples)} pictures from {len(runs)} runs")
    lo = [round(float(min(s.torque[j] for s in samples)), 1) for j in range(1, 4)]
    hi = [round(float(max(s.torque[j] for s in samples)), 1) for j in range(1, 4)]
    print(f"gravity torque, joints 2-4 (N m): from {lo} to {hi}")
    lens = cc.calibrate_lens([(s.objects, s.pixels) for s in samples], (640, 480))
    print(f"{'model':18s} {'all runs':>9s} {'held out':>9s}")
    for text in args.models:
        model = Model.parse(text)
        whole = fit(arm, samples, model, lens)
        held: list[float] = []
        for run in runs if len(runs) > 1 else []:
            part = fit(arm, [s for s in samples if s.run != run], model, lens)
            held.append(part.reprojection(arm, [s for s in samples if s.run == run]))
        score = f"{np.mean(held):8.2f}" if held else "       -"
        print(f"{model!s:18s} {whole.rms:8.2f}  {score}   {describe(whole, arm)}")


if __name__ == "__main__":
    main()
