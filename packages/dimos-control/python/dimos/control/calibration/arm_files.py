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

"""The calibration files a robot's MIT arms run, for whichever connection drives them.

A connection that drives a :class:`~dimos.control.mit.arm.MitArm` keeps one
:class:`CalibrationFiles` and calls it from its own ``connect``,
``get_config`` and ``set_config``; it keeps the locking, the deadman and the
halts itself.

At connect :meth:`CalibrationFiles.load` applies each arm's saved file: its
gains and fitted link masses. A file that does not load or fit the robot
raises. :meth:`CalibrationFiles.state` reports how each arm is driven;
:meth:`CalibrationFiles.check` takes a ``set_config`` patch, which
:meth:`CalibrationFiles.save` writes to each arm's file and applies, or
:meth:`CalibrationFiles.apply_live` applies until the next halt.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from datetime import datetime, timezone
import hashlib
from pathlib import Path
from typing import Any

from pydantic import ValidationError

from dimos.control.calibration._inertial import LinkInertial
from dimos.control.calibration.schema import (
    ARMS_STATE_DIR,
    AppliedFile,
    ArmCalibration,
    ArmCalibrationError,
    ArmConfigPatch,
    ArmConfigState,
    JointGains,
    RobotModelRef,
    calibration_file,
    calibration_path,
    calibration_text,
    check_arm_fits,
    load_calibration,
    merge_patch,
    save_calibration,
    to_inertial_overrides,
)
from dimos.control.calibration.spec import model_name, model_sha256
from dimos.control.mit.arm import MIT_KD_MAX, MIT_KP_MAX, MitArm, check_mit_gains
from dimos.control.mit.robot import MitRobot
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

#: Where "auto" looks for each arm's calibration, ``<root>/<arm_id>/calibration.json``.
#: Read at every load, so tests can point it at a scratch directory.
CALIBRATION_ROOT: Path = ARMS_STATE_DIR


@dataclass(frozen=True, slots=True)
class _ArmFile:
    """One arm's calibration file, read and checked against the robot."""

    path: Path
    calibration: ArmCalibration
    gains: dict[str, tuple[float, float]]
    links: dict[str, LinkInertial]
    sha256: str


@dataclass(frozen=True, slots=True)
class ConfigUpdate:
    """A ``set_config`` patch that :meth:`CalibrationFiles.check` passed."""

    patches: dict[str, ArmConfigPatch]
    files: dict[str, _ArmFile | None]


class CalibrationFiles:
    """The calibration file each arm of ``robot`` runs; call it under the hardware lock.

    Args:
        robot: The robot whose arms are calibrated.
        label: What the connection is called in messages.
    """

    def __init__(self, robot: MitRobot, label: str) -> None:
        self._robot = robot
        self._label = label
        # The calibration file each arm runs, None for none.
        self._applied: dict[str, _ArmFile | None] = {}
        self._model_sha256 = ""

    def arm_joints(self) -> dict[str, list[str]]:
        """Each arm id's joints; none for an unnamed robot."""
        return {
            arm_id: list(joints)
            for arm_id, joints in zip(
                self._robot.arm_ids(), self._robot.arm_joints.values(), strict=False
            )
        }

    def load(self, arm: MitArm, source: str) -> None:
        """Apply the calibration ``source`` names to ``arm``: "auto", "off" or a file's path.

        Call it before the arm is enabled, so the first torque its motors get
        is the calibrated one.

        Raises:
            ArmCalibrationError: If a file does not load or fit the robot.
        """
        self._model_sha256 = model_sha256(self._robot.gravity_model)
        files: dict[str, _ArmFile | None] = dict.fromkeys(self.arm_joints())
        expected: dict[Path, str | None] = {}
        if source == "auto":
            expected = {calibration_path(arm_id, CALIBRATION_ROOT): arm_id for arm_id in files}
            expected = {path: arm_id for path, arm_id in expected.items() if path.exists()}
        elif source != "off":
            expected = {calibration_file(Path(source).expanduser()): None}
        for path, arm_id in expected.items():
            try:
                calibration = load_calibration(
                    path, expected_model_sha256=self._model_sha256, expected_arm_id=arm_id
                )
                item = self._read_file(arm, calibration, path)
            except (ArmCalibrationError, ValueError) as error:
                raise ArmCalibrationError(
                    f"{error} Set calibration: off to run without it."
                ) from error
            files[item.calibration.arm_id] = item
        logger.info(
            f"{self._label}: calibration {source}; URDF defaults for "
            f"{[arm_id for arm_id, item in files.items() if item is None]}"
        )
        self._apply(arm, files)

    def state(self, arm: MitArm, *, teach: bool, deadman_timeout_s: float) -> dict[str, Any]:
        """How each arm is driven now, by arm id: ``ArmConfigState`` as a dict.

        While teaching every joint floats with the robot's ``teach_kd``, as sent.
        """
        gains, floating = arm.get_gains(), arm.floating
        if teach:
            assert self._robot.teach_kd is not None
            floating = dict(zip(self._robot.arm_joint_names, self._robot.teach_kd, strict=True))
        states = {}
        for arm_id, joints in self.arm_joints().items():
            item = self._applied.get(arm_id)
            gravity = None if item is None else item.calibration.gravity
            states[arm_id] = ArmConfigState(
                gains={
                    joint: JointGains(kp=0.0, kd=floating[joint])
                    if joint in floating
                    else JointGains(kp=gains[joint][0], kd=gains[joint][1])
                    for joint in joints
                },
                floating=[joint for joint in joints if joint in floating],
                links={} if gravity is None else dict(gravity.links),
                file=None
                if item is None
                else AppliedFile(
                    path=str(item.path),
                    sha256=item.sha256,
                    created=item.calibration.created.isoformat(),
                ),
                can_float=self._robot.gravity,
                deadman_timeout_s=deadman_timeout_s,
            ).model_dump(mode="json")
        return states

    def check(self, arm: MitArm, patch: dict[str, Any], save: bool) -> ConfigUpdate:
        """``patch`` (``ArmConfigPatch`` dicts by arm id), once every entry is good.

        Live (``save`` False) it takes gains only: kp 0 floats the joint with
        kd damping (needs gravity compensation), kp above 0 holds it with
        those gains. Saved, its gains (kp above 0), links, fit, friction,
        checks and notes are merged into each arm's calibration file.

        Raises:
            ValueError: Naming every bad entry; nothing changed.
        """
        arms = self.arm_joints()
        errors: list[str] = []
        patches: dict[str, ArmConfigPatch] = {}
        for arm_id, raw in patch.items():
            if arm_id not in arms:
                errors.append(f"{arm_id}: not an arm of this robot; its arms are {list(arms)}")
                continue
            try:
                patches[arm_id] = ArmConfigPatch.model_validate(raw, strict=True)
            except ValidationError as error:
                errors += [
                    f"{arm_id}.{'.'.join(map(str, item['loc']))}: {item['msg']}"
                    for item in error.errors()
                ]
                continue
            for joint, gains in (patches[arm_id].gains or {}).items():
                name = f"{arm_id}.gains.{joint}"
                if joint not in arms[arm_id]:
                    errors.append(f"{name}: not a joint of {arm_id}; it has {arms[arm_id]}")
                elif gains.kp == 0.0 and save:
                    errors.append(f"{name}: kp 0 floats a joint, which is live only")
                elif gains.kp == 0.0 and not self._robot.gravity:
                    errors.append(f"{name}: kp 0 needs gravity compensation, which is off")
                else:
                    try:
                        check_mit_gains(joint, gains.kp, gains.kd)
                    except ValueError as error:
                        errors.append(f"{name}: {error}")
            if not save:
                errors += [
                    f"{arm_id}.{key}: saved only (save=True); live takes gains"
                    for key in patches[arm_id].model_dump(exclude_none=True)
                    if key != "gains"
                ]
        files = dict(self._applied)
        now = datetime.now(timezone.utc)
        for arm_id, arm_patch in patches.items() if save and not errors else ():
            path = calibration_path(arm_id, CALIBRATION_ROOT)
            try:
                stored = (
                    load_calibration(
                        path, expected_model_sha256=self._model_sha256, expected_arm_id=arm_id
                    )
                    if path.exists()
                    else ArmCalibration(
                        arm_id=arm_id,
                        robot_model=RobotModelRef(
                            name=model_name(self._robot.gravity_model), sha256=self._model_sha256
                        ),
                        created=now,
                    )
                )
                files[arm_id] = self._read_file(
                    arm, merge_patch(stored, arm_patch, created=now), path
                )
            except (ArmCalibrationError, ValueError) as error:
                errors.append(f"{arm_id}: {error}")
        if errors:
            raise ValueError("set_config changed nothing: " + "; ".join(errors))
        return ConfigUpdate(patches=patches, files=files)

    def save(self, arm: MitArm, update: ConfigUpdate) -> None:
        """Write each patched arm's file, then apply every file, dropping every live change.

        A write that fails puts back the files already written, and raises.
        """
        replaced: dict[Path, bytes | None] = {}
        try:
            for arm_id in update.patches:
                item = update.files[arm_id]
                assert item is not None
                old = item.path.read_bytes() if item.path.exists() else None
                save_calibration(item.path, item.calibration)
                replaced[item.path] = old
        except BaseException:
            for path, old in replaced.items():
                if old is None:
                    path.unlink()
                else:
                    path.write_bytes(old)
            raise
        self._apply(arm, update.files)

    def apply_live(self, arm: MitArm, update: ConfigUpdate) -> None:
        """Hold or float each patched joint as told, until the arm's next ``hold``."""
        for arm_patch in update.patches.values():
            for joint, gains in (arm_patch.gains or {}).items():
                if gains.kp == 0.0:
                    arm.set_float(joint, gains.kd)
                else:
                    arm.set_gains(joint, gains.kp, gains.kd)

    def _read_file(self, arm: MitArm, calibration: ArmCalibration, path: Path) -> _ArmFile:
        """``calibration``, once it fits this robot's model, one of its arms and its motors.

        Every gain must be for one of the arm's joints, inside the MIT range
        with kp above 0, and every mass for a link they move; the masses must
        give finite torques, none above a motor's rated torque at the measured
        pose or at home.
        """
        arms = self.arm_joints()
        joints = arms.get(calibration.arm_id)
        if joints is None:
            raise ArmCalibrationError(
                f"The arm calibration at {path} is for arm {calibration.arm_id!r}; "
                f"this robot's arms are {list(arms)}."
            )
        moved = {
            joint.child_link
            for joint in self._robot.gravity_model.load().joints
            if joint.name in joints
        }
        check_arm_fits(calibration, path, joints, moved, kp_max=MIT_KP_MAX, kd_max=MIT_KD_MAX)
        gains = {name: (item.kp, item.kd) for name, item in (calibration.gains or {}).items()}
        links = to_inertial_overrides(calibration)
        arm.check_calibration(gains, links)
        rated = arm.rated_torques
        home = self._robot.home_joints
        for label, pose in [("the measured pose", None), *([("home", home)] if home else [])]:
            torques = arm.gravity(links, pose)
            for joint in joints:
                if abs(torques[joint]) > rated[joint]:
                    raise ArmCalibrationError(
                        f"The arm calibration at {path} needs {torques[joint]:+.2f} N m of "
                        f"gravity torque on {joint} at {label}, more than its motor's rated "
                        f"{rated[joint]:g} N m; its masses cannot be right."
                    )
        sha256 = hashlib.sha256(calibration_text(calibration).encode("utf-8")).hexdigest()
        return _ArmFile(path=path, calibration=calibration, gains=gains, links=links, sha256=sha256)

    def _apply(self, arm: MitArm, files: Mapping[str, _ArmFile | None]) -> None:
        """Run every file's gains and masses (arms share no joints or links) and record them."""
        gains: dict[str, tuple[float, float]] = {}
        links: dict[str, LinkInertial] = {}
        for item in files.values():
            if item is not None:
                gains.update(item.gains)
                links.update(item.links)
                logger.info(
                    f"Calibration for {item.calibration.arm_id} from {item.path}, created "
                    f"{item.calibration.created:%Y-%m-%d %H:%M} UTC: gains for "
                    f"{sorted(item.gains) or 'no joints'}, masses for {sorted(item.links) or 'no links'}"
                )
        arm.apply_calibration(gains, links)
        self._applied = dict(files)
