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


"""Image-to-observation qualification. The policy never receives a simulated pose."""

from contextlib import ExitStack
from dataclasses import replace
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from pytest_mock import MockerFixture
from scipy.spatial.transform import Rotation

pytest.importorskip("holosoma_inference")
pytest.importorskip("pinocchio")
pytest.importorskip("cv2")

from dimos.control._control_test_helpers import LocalTransport
from dimos.control.calibration.contact import ContactFit, JawFit
from dimos.control.holosoma.policy import FloatArray, KeypointPoses
from dimos.hardware.end_effectors.unitree.dex1.kinematics import Dex1Calibration
from dimos.manipulation.grasping.tote import TableFixture, TransferRoles
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.perception.fiducial.registration import CameraIntrinsics, RegistrationFit
from dimos.perception.fiducial.rgbd import TagMount, TagPose
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.kitchen_workspace import PickupSite
from dimos.robot.unitree.g1.tote_actions import ToteActions
from dimos.robot.unitree.g1.workspace import (
    WorkspaceEstimate,
    WorkspaceFit,
    WorkspaceReading,
    WorkspaceTracker,
    WorkspaceVision,
    simulated_calibration,
)
from dimos.robot.unitree.g1.workspace_localizer import WorkspaceLocalizer, WorkspaceLocalizerConfig
from dimos.simulation.scenes.kitchen_living._test_optics import OverheadCamera
from dimos.simulation.scenes.kitchen_living.optics import TAG_SIZE_M, OpticalNoise
from dimos.simulation.scenes.kitchen_living.table import REHEARSAL


@pytest.fixture
def layout() -> TableFixture:
    return TableFixture.model_validate_json(REHEARSAL.read_bytes()).model_copy(
        update={
            "roles": TransferRoles(
                item="bin_4",
                item_name="Returns bin",
                source="shop_table",
                source_name="Intake",
                destination="packing_bench",
            ),
        }
    )


@pytest.fixture
def camera(layout: TableFixture) -> OverheadCamera:
    assert layout.delivery is not None
    return OverheadCamera(
        OpticalNoise(seed=5, jitter_px=0.07, missing_fraction=0.04),
        TAG_SIZE_M,
        surfaces=(layout.surface, layout.delivery.surface),
    )


def motor(
    side: str, ts: float, position: float = 5.4, effort: float = 0, velocity: float = 0
) -> JointState:
    return JointState(
        ts=ts,
        name=[f"{side}_dex1/motor"],
        position=[position],
        velocity=[velocity],
        effort=[effort],
    )


def posture(ts: float) -> tuple[Imu, JointState]:
    # Deliberately nonzero waist and unequal shoulders. The sensor projection
    # follows model order, feedback arrives reversed and must be joined by name.
    q = np.sin(np.arange(29)) * 0.035
    return (
        Imu(
            ts=ts,
            frame_id="base_link",
            orientation=Quaternion(*Rotation.from_euler("z", 0.65).as_quat()),
        ),
        JointState(ts=ts, name=G1_JOINT_NAMES[::-1], position=list(q[::-1])),
    )


def targets(tracker: WorkspaceTracker) -> dict[int, tuple[Any, Rotation]]:
    imu, joints = posture(1.0)
    actual = tracker.fk.world(
        np.array(joints.position[::-1]),
        np.array([-0.25, 0.25, 0.78]),
        np.roll(tuple(imu.orientation), 1),
    )
    torso = Rotation.from_quat(actual.orientations[1], scalar_first=True)
    return {
        tracker.rig.torso.marker_id: (
            actual.positions[1] + torso.apply(tracker.rig.torso.offset_m),
            torso,
        ),
        **{
            tag.marker_id: (
                np.asarray(tracker.layout.destination()) + tag.offset_m,
                Rotation.identity(),
            )
            for tag in tracker.rig.load
        },
    }


def test_noisy_rgbd_imu_and_encoder_pose_with_support_and_open_hands(
    layout: TableFixture, camera: OverheadCamera
) -> None:
    vision = WorkspaceVision(simulated_calibration(layout), layout, "base_link", camera.info)
    for i in range(10):
        ts = 4 + i / 50
        color, depth = camera.capture(ts, i / 50, targets(vision.tracker))
        sample = vision.observe(color, depth, *posture(ts), motor("left", ts), motor("right", ts))
        assert not sample.rejected
        assert sample.load is not None
        assert sample.odometry is not None
        assert sample.load.target == "bin_4"
        assert sample.load.jaws_open
        assert sample.load.frame_id == sample.odometry.frame_id == "workspace"
        assert sample.load.ts == sample.odometry.ts == ts
        assert sample.odometry.child_frame_id == "base_link"
        assert np.allclose(tuple(sample.odometry.position), [-0.25, 0.25, 0.78], atol=0.002)
        assert np.allclose(sample.load.position_m, layout.destination(), atol=0.002)
        obs = sample.load.measurement(ts).observation
        assert obs.support_force is None and obs.robot_force is None
        assert obs.released and obs.supported() == (i >= 3)
        with pytest.raises(ValueError, match="measured support"):
            _ = obs.measured_support


@pytest.mark.parametrize("rate", [30, 40, 50])
def test_release_rates_distinguish_jitter_from_a_moving_load(
    layout: TableFixture, rate: int
) -> None:
    tracker = WorkspaceTracker(simulated_calibration(layout), layout, "base_link")
    target = np.array(layout.destination())
    # Subpixel localization noise can produce a false 0.1 rad/s spin
    # over 160 ms while the object is motionless.
    for i in range(2 * rate):
        t = i / rate
        drift = max(0.0, t - 1.0)
        jitter = np.sin(t * np.pi * 6)
        position = target + np.array([0.035 * drift + 0.002 * jitter, 0, 0])
        tag = TagPose(t, position, Rotation.from_euler("z", 0.20 * drift + 0.012 * jitter), 0.001)
        observed = tracker.object(tag, motor("left", t), motor("right", t))
        if 0.35 <= t <= 1.0:
            assert observed.support == "resting"
            assert np.linalg.norm(observed.velocity_m_s) < 0.02
            assert observed.angular_speed_rad_s < 0.1
        elif t >= 1.35:
            assert np.linalg.norm(observed.velocity_m_s) > 0.02
            assert observed.angular_speed_rad_s > 0.1
    # Lifting immediately breaks support, even though rates use a history.
    raised = TagPose(2.0, position + np.array([0, 0, 0.01]), tag.rotation, 0.001)
    sample = tracker.object(raised, motor("left", 2), motor("right", 2))
    assert sample.support == "clear"


def test_one_pick_artifact_tracks_both_resized_rims(layout: TableFixture) -> None:
    def grasp(site: TableFixture) -> tuple[str, FloatArray]:
        tracker = WorkspaceTracker(simulated_calibration(site), site, "base_link")
        actions = ToteActions()
        for i in range(8):
            ts = 2.0 + i / 30
            tag = TagPose(ts, np.array(site.destination()), Rotation.identity(), 0.001)
            estimate = tracker.object(tag, motor("left", ts), motor("right", ts))
            actions.observe_estimate(estimate, ts, ts)
        poses = KeypointPoses(np.zeros((6, 3)), np.tile([1.0, 0, 0, 0], (6, 1)))
        program = actions.prepare(poses, ts)
        lower = next(stage for stage in program.stages if stage.name == "lower")
        return actions.digest, lower.target.positions[:2]

    size = (0.31, 0.216, 0.158)
    larger = TableFixture.model_validate(
        {**layout.model_dump(), "tote_m": size, "rim_envelope_m": size}
    )
    digest, initial = grasp(layout)
    other, resized = grasp(larger)
    assert digest == other
    np.testing.assert_allclose(
        resized - initial, [[0, -0.008, 0.008], [0, 0.008, 0.008]], atol=1e-8
    )


def test_release_plane_rejects_an_isolated_bad_normal_but_tracks_tilt(layout: TableFixture) -> None:
    tracker = WorkspaceTracker(simulated_calibration(layout), layout, "base_link")
    target = np.array(layout.destination())

    def observe(i: int, tilt: float, dz: float = 0.0) -> WorkspaceEstimate:
        t = i * 0.02
        tag = TagPose(
            t, target + np.array([0, 0, dz]), Rotation.from_euler("y", tilt, degrees=True), 0.001
        )
        return tracker.object(tag, motor("left", t), motor("right", t))

    for i in range(10):
        observe(i, 0)
    # A two-degree error over a 150 mm half-length puts one corner 5 mm
    # below a rigid support. A sustained tilt must still prevent release.
    assert observe(10, 2).support == "resting"
    assert observe(11, 0).support == "resting"
    for i in range(12, 16):
        observe(i, 2)
    assert observe(16, 2).support == "unknown"
    assert observe(17, 0, 0.012).support == "clear"
    assert observe(22, 0).support == "unknown"


@pytest.mark.parametrize(
    "position, effort, velocity, blocked",
    [
        (0.5, -0.4, 0, False),
        (0.7, -0.4, 5, False),
        (0.7, -0.4, 0, True),
        (0.7, 0.4, 0, False),
    ],
)
def test_no_false_grasp_or_release_from_shaft_effort(
    layout: TableFixture,
    camera: OverheadCamera,
    position: float,
    effort: float,
    velocity: float,
    blocked: bool,
) -> None:
    vision = WorkspaceVision(simulated_calibration(layout), layout, "base_link", camera.info)
    color, depth = camera.capture(4, 0, targets(vision.tracker))
    reading = vision.observe(
        color, depth, *posture(4), motor("left", 4, position, effort, velocity), motor("right", 4)
    )
    assert reading.load is not None and not reading.load.jaws_open
    assert not reading.load.measurement(4).observation.released
    expected = 0.4 / (2 * Dex1Calibration().meters_per_radian) if blocked else 0
    assert reading.load.grip_n == pytest.approx([expected, 0])


@pytest.mark.parametrize(
    "missing", ["body", "object", "left", "old hand", "wrong hand", "bad IMU", "encoders"]
)
def test_failed_measurements_do_not_inherit_the_last_estimate(
    layout: TableFixture, camera: OverheadCamera, missing: str
) -> None:
    vision = WorkspaceVision(simulated_calibration(layout), layout, "base_link", camera.info)
    marks = targets(vision.tracker)
    a = vision.observe(
        *camera.capture(4, 0, marks), *posture(4), motor("left", 4), motor("right", 4)
    )
    assert a.odometry and a.load
    imu, joints = posture(4.02)
    left: JointState | None = motor("left", 4.02)
    if missing == "body":
        del marks[8]
    if missing == "object":
        del marks[13]
        del marks[14]
    if missing == "left":
        left = None
    if missing == "old hand":
        left = motor("left", 3.9)
    if missing == "wrong hand":
        left = motor("right", 4.02)
    if missing == "bad IMU":
        imu.orientation = Quaternion(*Rotation.from_euler("z", 0.2).as_quat())
    if missing == "encoders":
        joints = JointState(ts=4.02, name=G1_JOINT_NAMES[:-1], position=[0.0] * 28)
    b = vision.observe(*camera.capture(4.02, 0.02, marks), imu, joints, left, motor("right", 4.02))
    assert b.rejected
    if missing in ("body", "bad IMU", "encoders"):
        assert not b.odometry and b.load
    else:
        assert b.odometry and not b.load


def test_pelvis_reacquisition_requires_two_consistent_new_captures(
    layout: TableFixture, camera: OverheadCamera
) -> None:
    vision = WorkspaceVision(simulated_calibration(layout), layout, "base_link", camera.info)
    marks = targets(vision.tracker)
    original, rotation = marks[8]

    def observe(ts: float, shift: float) -> Odometry | None:
        marks[8] = (np.add(original, (shift, 0, 0)), rotation)
        return vision.observe(
            *camera.capture(ts, ts - 4.0, marks), *posture(ts), None, None
        ).odometry

    assert observe(4, 0)
    assert not observe(4.5, 0.25)
    assert not observe(4.5, 0.25)
    assert not observe(4.52, 0.10)
    recovered = observe(4.54, 0.25)
    assert recovered and recovered.ts == 4.54
    assert recovered.x == pytest.approx(0.0, abs=0.005)
    assert np.linalg.norm([recovered.vx, recovered.vy, recovered.vz]) < 0.2


def test_measured_site_preserves_identity_and_rejects_another_routine(layout: TableFixture) -> None:
    assert layout.roles
    site = PickupSite.surveyed(layout.roles)
    assert site.key("bin_4") == "bin_4"
    assert site.key("packing_bench") == "counter"
    assert site.target("counter") == "packing_bench"
    assert site.target("table") == "shop_table"
    assert site.key(site.target("source")) == "source"
    for old in ("counter", "tote_sand", "tote_sage/table", "other_bin/source"):
        with pytest.raises(ValueError, match="another pickup"):
            site.key(old)


def test_physical_localizer_rejects_missing_simulated_or_wrong_survey(
    tmp_path: Path, layout: TableFixture
) -> None:
    path = tmp_path / "rig.json"
    cfg = WorkspaceLocalizerConfig(table_fixture=REHEARSAL, pelvis_frame="base_link")
    with pytest.raises(ValueError, match="measured calibration"):
        cfg.load()
    rig = simulated_calibration(layout)
    report = WorkspaceFit(
        evidence_sha256="b" * 64,
        rig=rig,
        registration=RegistrationFit(
            camera=rig.camera, fit_rms_m=0.001, validation_errors_m=(0.002, 0.0015)
        ),
        contact=ContactFit(
            mass_kg=0.9,
            sliding_coefficient=0.8,
            validation_mass_rmse_kg=0.002,
            validation_drag_rmse_n=0.02,
            jaws={
                key: JawFit(zero_nm=0, n_per_nm=rig.pad_n_per_nm[i], validation_rmse_n=0.1)
                for i, key in enumerate(("left", "right"))
            },
        ),
    )
    path.write_text(report.model_dump_json())
    cfg = cfg.model_copy(update={"calibration_file": path})
    with pytest.raises(ValueError, match="Simulated calibration"):
        cfg.load()
    measured = rig.model_copy(update={"source": "measured"})
    path.write_text(report.model_copy(update={"rig": measured}).model_dump_json())
    with pytest.raises(ValueError, match="intrinsics"):
        cfg.load()
    view = CameraIntrinsics(width=896, height=1536, fx=700, fy=700, cx=447.5, cy=767.5)
    measured = measured.model_copy(update={"intrinsics": view})
    checked = report.model_copy(update={"rig": measured})
    path.write_text(checked.model_dump_json())
    assert cfg.load()[1] == measured
    with pytest.raises(ValueError, match="intrinsics disagree"):
        WorkspaceVision(
            measured,
            layout,
            "base_link",
            view.model_copy(update={"fy": 740}).info(measured.camera.optical_frame),
        )
    changed = measured.model_copy(update={"survey_sha256": "d" * 64})
    path.write_text(report.model_copy(update={"rig": changed}).model_dump_json())
    with pytest.raises(ValueError, match="different survey"):
        cfg.load()
    bad = checked.registration.model_copy(update={"validation_errors_m": (0.001, 0.005)})
    path.write_text(checked.model_copy(update={"registration": bad}).model_dump_json())
    with pytest.raises(ValueError, match="registration"):
        cfg.load()


@pytest.mark.asyncio
async def test_live_loss_is_attributed_even_when_the_load_stays_visible_and_root_recovers(
    camera: OverheadCamera, layout: TableFixture, mocker: MockerFixture
) -> None:
    now = mocker.patch("dimos.robot.unitree.g1.workspace_localizer.time.time")
    local = WorkspaceLocalizer(simulation=True, pelvis_frame="base_link", table_fixture=REHEARSAL)
    with ExitStack() as stack:
        stack.callback(local.stop)
        for port in ("odom", "workspace_estimate"):
            local.set_transport(port, LocalTransport())
        rig = simulated_calibration(layout)
        marks = targets(WorkspaceTracker(rig, layout, "base_link"))
        visible_load = {k: v for k, v in marks.items() if k != rig.torso.marker_id}
        await local.handle_workspace_camera_info(camera.info)
        for i in range(5):
            ts = 20 + i / 40
            now.return_value = ts + 0.02
            color, depth = camera.capture(ts, i, marks if i in (0, 4) else visible_load)
            await local.handle_left_motor_state(motor("left", ts))
            await local.handle_right_motor_state(motor("right", ts))
            imu, joints = posture(ts)
            await local.handle_imu(imu)
            await local.handle_joint_state(joints)
            await local.handle_workspace_color(color)
            await local.handle_workspace_depth(depth)
            if i == 3:
                assert local.status()["missed_pelvis_fixes"] == 3
        report = local.status()
        assert report["pelvis"] == 2 and report["objects"] == 5
        assert report["missed_pelvis_fixes"] == 0
        assert report["reason"] is None
        assert report["last_rejection"] == "No torso tag"
        assert report["rejections"] == {"No torso tag": 3}
        assert report["max_pelvis_gap_s"] == pytest.approx(0.1)


@pytest.mark.asyncio
async def test_live_pairing_rejects_replay_and_intrinsics_change(
    camera: OverheadCamera, layout: TableFixture, mocker: MockerFixture
) -> None:
    now = mocker.patch("dimos.robot.unitree.g1.workspace_localizer.time.time", return_value=10.02)
    local = WorkspaceLocalizer(simulation=True, pelvis_frame="base_link", table_fixture=REHEARSAL)
    with ExitStack() as stack:
        stack.callback(local.stop)
        roots: list[Odometry] = []
        loads: list[WorkspaceEstimate] = []
        for port in ("odom", "workspace_estimate"):
            local.set_transport(port, LocalTransport())
        stack.callback(local.odom.subscribe(roots.append))
        stack.callback(local.workspace_estimate.subscribe(loads.append))
        rig = simulated_calibration(layout)
        marks = targets(WorkspaceTracker(rig, layout, "base_link"))
        color, depth = camera.capture(10, 0, marks)
        await local.handle_workspace_camera_info(camera.info)
        await local.handle_left_motor_state(motor("left", 10))
        await local.handle_right_motor_state(motor("right", 10))
        imu, joints = posture(10)
        await local.handle_workspace_color(color)
        await local.handle_imu(imu)
        await local.handle_joint_state(joints)
        await local.handle_workspace_depth(replace(depth, ts=9.98))
        assert not roots and not loads
        await local.handle_workspace_depth(depth)
        assert len(roots) == len(loads) == 1
        await local.handle_workspace_color(color)
        await local.handle_workspace_depth(depth)
        assert len(roots) == len(loads) == 1
        now.return_value = 11.0
        await local.handle_workspace_color(replace(color, ts=10.03))
        await local.handle_workspace_depth(replace(depth, ts=10.03))
        assert "Expired" in local.status()["reason"]
        changed = camera.info.with_ts(11.0)
        changed.width -= 1
        await local.handle_workspace_camera_info(changed)
        assert "intrinsics changed" in local.status()["reason"]
        assert len(roots) == len(loads) == 1


def test_measured_worktops_correct_a_bad_survey_and_never_chase_a_moving_surface(
    layout: TableFixture, camera: OverheadCamera
) -> None:
    assert layout.delivery
    prior = layout.at_heights(layout.surface.height + 0.009, layout.delivery.height_m - 0.007)
    vision = WorkspaceVision(simulated_calibration(prior), prior, "base_link", camera.info)
    marks = targets(WorkspaceTracker(simulated_calibration(layout), layout, "base_link"))

    def frame(sensor: OverheadCamera, ts: float) -> WorkspaceReading:
        return vision.observe(
            *sensor.capture(ts, ts, marks), *posture(ts), motor("left", ts), motor("right", ts)
        )

    blank = OverheadCamera(OpticalNoise(), TAG_SIZE_M)
    empty = frame(blank, 1.0)
    assert empty.odometry is not None and empty.load is None
    assert "Insufficient depth" in empty.rejected[0]
    observed = frame(camera, 1.02)
    assert observed.load is not None and observed.load.layout.delivery
    assert observed.load.layout.surface.height == pytest.approx(layout.surface.height, abs=0.001)
    assert observed.load.layout.delivery.height_m == pytest.approx(
        layout.delivery.height_m, abs=0.001
    )
    assert observed.load.layout.roles == prior.roles
    changed = layout.at_heights(layout.surface.height + 0.007, layout.delivery.height_m)
    shifted = OverheadCamera(
        OpticalNoise(), TAG_SIZE_M, surfaces=(changed.surface, layout.delivery.surface)
    )
    for index in range(1, 13):
        assert frame(camera, 1.02 + index / 50).load
    mismatch = frame(shifted, 1.28)
    assert mismatch.odometry and mismatch.load is None
    assert "Support moved" in mismatch.rejected[0]
    assert frame(camera, 1.30).load is None


def test_repeated_id_is_ambiguous_even_with_one_good_depth_patch(
    camera: OverheadCamera, layout: TableFixture
) -> None:
    vision = WorkspaceVision(simulated_calibration(layout), layout, "base_link", camera.info)
    marks = targets(vision.tracker)
    color, depth = camera.capture(4, 0, marks)
    # Copy a second real printed tag into the opposite half of the image.
    mask, depth2 = camera.capture(4, 0, {13: (np.array([-0.65, 2.4, 1.05]), Rotation.identity())})
    color.data[:400] = mask.data[:400]
    depth.data[:400] = depth2.data[:400]
    assert set(vision.sensor.measure(color, depth)) == {8, 14}
    assert 13 in vision.sensor.measure(mask, depth2)


def test_other_tag_ids_and_a_tilted_landscape_camera(layout: TableFixture) -> None:
    assert layout.delivery is not None
    original = simulated_calibration(layout)
    # A rotated mount and offset principal point catch assumptions about a
    # vertical imager looking straight down or a constant-depth worktop.
    camera_pose = Rotation.from_euler("zyx", (90.0, 3.0, 179.0), degrees=True)
    view = CameraIntrinsics(width=1536, height=896, fx=715, fy=710, cx=756, cy=430)
    registration = original.camera.model_copy(
        update={
            "rotation_xyzw": tuple(camera_pose.as_quat()),
            "optical_frame": "monitor_color_optical_frame",
            "depth_bias_m": -0.007,
        }
    )
    rig = original.model_copy(
        update={
            "camera": registration,
            "intrinsics": view,
            "torso": TagMount(marker_id=4, offset_m=(0.02, 0, 0.485)),
            "load": (TagMount(marker_id=35, offset_m=(-0.02, 0, 0.152)),),
        }
    )
    camera = OverheadCamera(
        OpticalNoise(),
        rig.tag_size_m,
        torso=rig.torso,
        load=rig.load,
        surfaces=(layout.surface, layout.delivery.surface),
        intrinsics=view,
        mount=registration,
    )
    vision = WorkspaceVision(rig, layout, "base_link", camera.info)
    pose, rotation = targets(vision.tracker)[4]
    rgb, depth = camera.render_links(
        4,
        0,
        {
            "main/torso_link": (pose - rotation.apply(rig.torso.offset_m), rotation),
            "/apartment/tote_sand": (np.array(layout.destination()), Rotation.identity()),
        },
    )
    observed = vision.observe(rgb, depth, *posture(4), motor("left", 4), motor("right", 4))
    assert not observed.rejected
    assert observed.load and observed.odometry
    assert np.allclose(observed.load.position_m, layout.destination(), atol=0.004)
    assert np.allclose(tuple(observed.odometry.position), [-0.25, 0.25, 0.78], atol=0.003)
    assert abs(observed.load.clearance_m) < 0.002


def test_a_nearer_marker_hides_the_one_behind_it(
    layout: TableFixture, camera: OverheadCamera
) -> None:
    vision = WorkspaceVision(simulated_calibration(layout), layout, "base_link", camera.info)
    center = np.array([-0.48, 1.30, 1.5])
    for order in [(13, 8), (8, 13)]:
        tags = {
            key: (np.add(center, (0, 0, 0.6 if key == 8 else 0)), Rotation.identity())
            for key in order
        }
        observation = vision.sensor.measure(*camera.capture(4, 0, tags))
        assert set(observation) == {8}


@pytest.mark.asyncio
async def test_unregistered_shadow_only_collects_frames(
    camera: OverheadCamera, layout: TableFixture
) -> None:
    local = WorkspaceLocalizer(pelvis_frame="base_link", allow_unregistered_capture=True)
    with ExitStack() as stack:
        stack.callback(local.stop)
        readings: list[Any] = []
        for port in ("odom", "workspace_estimate"):
            local.set_transport(port, LocalTransport())
            stack.callback(getattr(local, port).subscribe(readings.append))
        rig = simulated_calibration(layout)
        markers = targets(WorkspaceTracker(rig, layout, "base_link"))
        color, depth = camera.capture(10, 0, markers)
        imu, joints = posture(10)
        await local.handle_workspace_camera_info(camera.info)
        await local.handle_imu(imu)
        await local.handle_joint_state(joints)
        await local.handle_left_motor_state(motor("left", 10))
        await local.handle_right_motor_state(motor("right", 10))
        await local.handle_workspace_color(color)
        await local.handle_workspace_depth(depth)
        status = local.status()
        assert status["source"] == "unregistered"
        assert "Capture only" in status["reason"]
        assert not readings
        assert status["objects"] == status["pelvis"] == 0
