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


"""Calibrate from real recording types. Verify the parameters used by the next run."""

import hashlib
import json
import math
from pathlib import Path
from queue import Queue

import numpy as np
import pytest
from reactivex.scheduler import ThreadPoolScheduler
from scipy.spatial.transform import Rotation

from dimos.control._control_test_helpers import LocalTransport
from dimos.control.policy_record import PolicyCommandRecord
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.evals.environments.g1_kitchen import (
    HZ,
    POLICY,
    ControlPosition,
    KitchenConfig,
    KitchenSample,
    workspace_metrics,
)
from dimos.evals.environments.lib.g1_premap import apartment_premap
from dimos.evals.environments.lib.g1_transfer import (
    BoardCapture,
    HeadingFit,
    TransferFit,
    export_desktop,
    identify_transfer,
    identify_workspace,
)
from dimos.evals.environments.lib.workspace_timing import WorkspaceTiming, recorded_delivery
from dimos.evals.suites.g1_workspace import CAMERA, FIRST, MEASUREMENTS, SECOND
from dimos.hardware.end_effectors.unitree.dex1.sim import Dex1SimConfig
from dimos.imitation.dataprep.schema import Episode
from dimos.mapping.relocalization.utils import load_premap
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.perception.fiducial.registration import CameraIntrinsics
from dimos.perception.fiducial.rgbd import MarkerSurvey
from dimos.robot.unitree.g1.blueprints.basic.unitree_g1_sonic_wbc import (
    G1SonicRecorder,
    unitree_g1_sonic_wbc,
)
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.keypoint_kinematics import KeypointKinematics
from dimos.robot.unitree.g1.workspace import (
    WorkspaceEstimate,
    WorkspaceFit,
    WorkspaceReading,
    simulated_calibration,
)
from dimos.robot.unitree.g1.workspace_localizer import WorkspaceLocalizerConfig
from dimos.sim2.sensors.camera.module import CameraModuleConfig
from dimos.simulation.scenes.kitchen_living._test_optics import OverheadCamera
from dimos.simulation.scenes.kitchen_living.optics import OpticalNoise
from dimos.simulation.scenes.kitchen_living.room import KitchenLivingConfig
from dimos.utils.usd_utils.pxr import open_stage


def test_unseen_plant_geometry_is_excluded_from_the_review_and_camera_binding() -> None:
    config = KitchenConfig(
        scenario="delivery",
        layout=FIRST,
        plant_layout=SECOND,
        optics=CAMERA,
        calibration=identify_workspace(MEASUREMENTS).rig,
    )
    assert config.survey == FIRST and config.scene == SECOND
    assert config.survey.delivery != config.scene.delivery
    assert config.tote_id == "tote_sand"
    with pytest.raises(ValueError, match="matching calibrated survey"):
        KitchenConfig.model_validate(
            {**config.model_dump(), "layout": SECOND, "plant_layout": FIRST}
        )


@pytest.mark.self_hosted
def test_preloaded_apartment_needs_no_station_or_known_start(tmp_path: Path) -> None:
    config = (
        _fit(tmp_path)
        .delivery(FIRST, CAMERA)
        .model_copy(update={"plant_layout": SECOND, "calibration": None})
    )
    survey = tmp_path / "layout.json"
    survey.write_text(FIRST.model_dump_json())
    cloud = tmp_path / "survey.db"
    apartment_premap(survey, cloud)
    loaded = load_premap(str(cloud))
    assert loaded.frame_id == "map" and len(loaded) > 10_000
    with pytest.raises(ValueError, match="new .db"):
        apartment_premap(survey, cloud)
    target = export_desktop(config, tmp_path / "onboard", premap=cloud, reference_apartment=True)
    assert json.loads(target.read_bytes())["kitchenliving"]["retain_room"] is True
    imported = export_desktop(config, tmp_path / "field", premap=cloud)
    assert json.loads(imported.read_bytes())["kitchenliving"]["retain_room"] is False
    bp = unitree_g1_sonic_wbc.solidify(
        choices=dict(
            backend="mujoco",
            scene="kitchen_living",
            policy="holosoma_global_mocap",
            localization="premap",
            locomotion="sonic",
            recording="on",
        )
    )
    parsed = BlueprintConfigParser(bp).parse(
        config_path=target, global_overrides={"transport": "zenoh"}
    )
    assert parsed.module_kwargs("premapmodule")["map_file"] == str(cloud.resolve())
    assert not any(
        "overhead" in key or "workspacelocalizer" in key for key in json.loads(target.read_text())
    )
    for module, expected in (("main/onboardworkspace", FIRST), ("kitchenliving", SECOND)):
        layout = Path(parsed.module_kwargs(module)["table_fixture"])
        assert json.loads(layout.read_text()) == expected.model_dump(mode="json")


def test_desktop_config_separates_the_camera_fit_from_the_plant(tmp_path: Path) -> None:
    config = (
        _fit(tmp_path)
        .delivery(FIRST, CAMERA)
        .model_copy(update={"plant_layout": SECOND, "camera_hz": 35})
    )
    target = export_desktop(config, tmp_path / "live")
    blueprint = unitree_g1_sonic_wbc.solidify(
        choices={
            "backend": "mujoco",
            "scene": "kitchen_living",
            "policy": "holosoma_global_mocap",
            "localization": "workspace",
            "locomotion": "sonic",
            "recording": "on",
        }
    )
    parsed = BlueprintConfigParser(blueprint).parse(
        config_path=target, global_overrides={"transport": "zenoh"}
    )
    modules = {
        atom.name: {**atom.kwargs, **parsed.module_kwargs(atom.name)}
        for atom in blueprint.blueprints
    }
    scene = KitchenLivingConfig(**modules["kitchenliving"])
    assert scene.layout == SECOND and scene.overhead == config.physical_camera.mount
    assert config.dynamics and scene.load_dynamics == config.dynamics
    view = CameraModuleConfig(**modules["overhead/simcameramodule"])
    assert view.sensor.hz == 35
    station = open_stage(scene.usd.usd, root=scene.usd.asset_root)
    tote = station.GetPrimAtPath("/apartment/tote_sand")
    assert tote.GetAttribute("physics:mass").Get() == pytest.approx(config.dynamics.mass_kg)
    mu = config.dynamics.sliding_coefficient
    assert station.GetPrimAtPath("/apartment/PhysicsMaterials/polypropylene").GetAttribute(
        "physics:dynamicFriction"
    ).Get() == pytest.approx(mu)
    for side in ("left", "right"):
        hand = Dex1SimConfig(**modules[f"main/{side}_hand/dex1sim"])
        stage = open_stage(hand.usd.usd, root=hand.usd.asset_root)
        for finger in ("finger_1", "finger_2"):
            collider = stage.GetPrimAtPath(f"/dex1/base/{finger}/collision")
            (path,) = collider.GetRelationship("material:binding:physics").GetTargets()
            material = stage.GetPrimAtPath(path)
            assert material.GetAttribute("physics:dynamicFriction").Get() == pytest.approx(mu)
    localizer = WorkspaceLocalizerConfig(**modules["main/workspacelocalizer"])
    layout, rig = localizer.load()
    assert layout == FIRST and rig.source == "simulation"
    assert config.calibration and rig.camera.origin_m == config.calibration.camera.origin_m
    assert rig.camera.depth_bias_m == 0 and rig.imu_yaw_rad == 0
    assert rig.pad_n_per_nm == simulated_calibration(FIRST).pad_n_per_nm
    assert SECOND.survey_sha256 not in json.dumps(
        json.loads(target.read_text())["main/workspacelocalizer"]
    )
    with pytest.raises(ValueError, match="exclusively for simulated"):
        localizer.model_copy(update={"simulation": False}).load()
    with pytest.raises(FileExistsError):
        export_desktop(config, target.parent)
    with pytest.raises(ValueError, match="calibrated"):
        export_desktop(config.model_copy(update={"dynamics": None}), tmp_path / "unfit")


def test_slow_camera_is_graded_only_against_matching_capture_times() -> None:
    config = KitchenConfig(
        scenario="delivery", layout=FIRST, optics=CAMERA, camera_hz=30, camera_delay_ticks=1
    )
    expected = [0, 2, 4, 5, 7, 9]
    assert [i for i in range(10) if config.exposure(i)] == expected
    assert sum(map(config.exposure, range(HZ))) == 30
    samples, readings = [], []
    for tick in range(10):
        ts = 2.0 + tick / HZ
        pelvis = (0.01 * tick, 0.0, 0.78)
        estimate = WorkspaceEstimate(
            ts=ts,
            position_m=FIRST.destination(),
            orientation_xyzw=(0, 0, 0, 1),
            velocity_m_s=(0, 0, 0),
            angular_speed_rad_s=0,
            grip_n=(0, 0),
            jaws_open=True,
            clearance_m=0,
            support="resting",
            layout=FIRST,
        )
        samples.append(
            KitchenSample(
                time=ts,
                pelvis=pelvis,
                heading=0,
                torso=(0, 0, 1),
                feet=(),
                objects={config.tote_id: estimate.measurement(ts).observation},
                receipt=None,
                possession=None,
                foot_pitch_deg=(0, 0),
                control_pelvis=ControlPosition(ts - 0.04, (pelvis[0] - 0.012, 0, 0.78)),
                control_load=ControlPosition(ts - 0.02, FIRST.destination()),
            )
        )
        if tick in expected:
            odom = Odometry(ts=ts, frame_id="workspace", pose=Pose(position=list(pelvis)))
            readings.append(WorkspaceReading(ts, odom, estimate, ()))
    measured = workspace_metrics(config, samples, readings)
    assert not measured["issues"]
    assert measured["pelvis_p95_m"] == 0
    assert measured["at_control"]["pelvis"]["pairs"] == 10
    assert measured["at_control"]["pelvis"]["age_p95_s"] == pytest.approx(0.04)
    assert measured["at_control"]["pelvis"]["position_p95_m"] == pytest.approx(0.012)
    assert measured["at_control"]["pelvis"]["walk_p95_m"] is None
    assert measured["at_control"]["load"]["position_p95_m"] == 0
    assert measured["pelvis_pairs"] == measured["expected_captures"] == 6
    assert workspace_metrics(config, samples, readings[1:])["issues"]
    assert workspace_metrics(config, samples, readings[:-1])["issues"]


def _record_fixes(db: SqliteStore, *, damaged: str = "", late_delay_s: float = 0.051) -> None:
    odom = db.stream("odom", Odometry, codec="lcm")
    loads = db.stream("workspace_estimate", WorkspaceEstimate, codec="pickle")
    for i in range(48):
        stamp = 1.0 + i / 40
        # The recorder sees the slower of the two topics 22 or 33 ms after capture.
        # The later interval deliberately disagrees with that estimate.
        delay = late_delay_s if i >= 24 else 0.033 if i % 4 == 0 else 0.022
        pose = Odometry(ts=stamp, frame_id="workspace", pose=Pose(position=[0, 0, 0.78]))
        estimate = WorkspaceEstimate(
            ts=stamp,
            position_m=FIRST.destination(),
            orientation_xyzw=(0, 0, 0, 1),
            velocity_m_s=(0, 0, 0),
            angular_speed_rad_s=0,
            grip_n=(0, 0),
            jaws_open=True,
            clearance_m=0,
            support="resting",
            layout=SECOND if i and damaged == "survey" else FIRST,
        )
        if i != 0:
            odom.append(pose, ts=stamp, tags={"reception_ts": stamp + (delay if i % 2 else 0.01)})
        if i != 47:
            arrived = stamp + (0.01 if i % 2 else delay)
            if damaged == "clock":
                arrived = stamp - 0.001
            loads.append(estimate, ts=stamp, tags={"reception_ts": arrived})


def _fit(
    directory: Path,
    *,
    gap: bool = False,
    drift: bool = False,
    phase: int | None = None,
    observations: bool = False,
) -> TransferFit:
    data = MEASUREMENTS.model_copy(
        update={
            "episode": Episode(id="sim", start_ts=1.0, end_ts=2.19),
            "fit_s": (0.02, 0.54),
            "validation_s": (0.59, 1.16),
            "hand_delay_steps": 1,
        }
    )
    names = list(G1_JOINT_NAMES)
    n = len(names)
    with SqliteStore(path=directory / "recording.db") as db:
        if observations:
            _record_fixes(db)
        commands = db.stream("motor_command", MotorCommandArray, codec="pickle")
        metadata = db.stream("policy_command_record", PolicyCommandRecord, codec="pickle")
        states = db.stream("joint_state", JointState, codec="pickle")
        for t in range(60):
            stamp = 1 + t / 50
            # At q=1 and qdot=.5 the predicted torque is exactly t, including
            # velocity demand and feedforward. A command repeats for ten sensor frames.
            cmd = MotorCommandArray(
                timestamp=stamp,
                q=[1 + t / 4] * n,
                dq=[0.0] * n,
                kp=[4.0] * n,
                kd=[2.0] * n,
                tau=[1.0] * n,
            )
            commands.append(cmd, ts=stamp)
            identity = PolicyCommandRecord(
                ts=stamp,
                session="sim",
                sequence=t + 1 + int(gap and t >= 10),
                epoch=0,
                robot="g1",
                task=POLICY,
                policy_type="global_mocap",
                command_port="motor_command",
                command_type=f"{MotorCommandArray.__module__}.{MotorCommandArray.__qualname__}",
                command_sha256=hashlib.sha256(cmd.lcm_encode()).hexdigest(),
            )
            metadata.append(identity, ts=stamp)
        for k in range(595):
            if phase is not None and k % 2 != phase:
                continue
            stamp = 1 + (k + 0.5) / 500
            delay = 7 if drift and k >= 290 else 3
            measured = max(0, (k - delay) // 10)
            states.append(
                JointState(
                    ts=stamp,
                    name=names,
                    position=[1.0] * n,
                    velocity=[0.5] * n,
                    effort=[measured] * n,
                ),
                ts=stamp,
            )
        return identify_transfer(db, data)


def test_timing_and_bench_results_become_replay_parameters(tmp_path: Path) -> None:
    fit = _fit(tmp_path)
    assert fit.issues() == []
    assert fit.effort.validation_rmse_nm < 1e-6
    rollout = fit.delivery(FIRST, CAMERA)
    fit.export(tmp_path / "result", rollout)
    frozen = KitchenConfig.model_validate_json((tmp_path / "result/delivery.json").read_bytes())
    assert frozen == rollout
    aligned = fit.model_copy(update={"rig": fit.rig.model_copy(update={"imu_yaw_rad": 0.93})})
    replay = aligned.delivery(FIRST, CAMERA)
    assert replay.feedback_noise and replay.feedback_noise.heading_offset_rad == -0.93
    assert replay.calibration and replay.calibration.imu_yaw_rad == 0.93
    assert (frozen.delay_steps, frozen.hand_delay) == (3, 1)
    assert frozen.dynamics and frozen.dynamics.mass_kg == pytest.approx(0.92, abs=0.003)
    assert frozen.dynamics.sliding_coefficient == pytest.approx(0.9, abs=0.003)
    assert frozen.calibration and frozen.calibration.camera.depth_bias_m == pytest.approx(
        0.005, abs=0.0004
    )
    assert not WorkspaceFit.model_validate_json(
        (tmp_path / "result/rig.json").read_bytes()
    ).issues()
    with pytest.raises(ValueError, match="matching calibrated survey"):
        fit.delivery(SECOND, CAMERA)
    with pytest.raises(ValueError, match="disagree"):
        fit.export(tmp_path / "invalid", rollout.model_copy(update={"delay_steps": 0}))
    assert not (tmp_path / "invalid").exists()


def test_observation_latency_flows_to_replay_without_peeking_at_validation(tmp_path: Path) -> None:
    fit = _fit(tmp_path, observations=True)
    stats = fit.observations
    assert stats is not None
    assert stats.rate_hz == pytest.approx(40)
    assert stats.median_s == pytest.approx(0.022)
    assert stats.p95_s == pytest.approx(0.033)
    assert fit.observation_check is not None
    assert fit.observation_check.median_s == pytest.approx(0.051)
    replay = fit.delivery(FIRST, CAMERA)
    assert (replay.camera_hz, replay.camera_delay_ticks) == (40, 1)
    output = tmp_path / "replay"
    fit.export(output, replay)
    slow = KitchenConfig.model_validate_json((output / "slow.json").read_bytes())
    assert slow == replay.model_copy(update={"camera_delay_ticks": 2})
    with pytest.raises(ValueError, match="disagree"):
        fit.export(tmp_path / "tampered", slow)
    with SqliteStore(path=tmp_path / "recording.db", read_only=True) as db:
        full = WorkspaceTiming.measure(db)
        assert (full.pairs, full.pelvis_only, full.load_only) == (46, 1, 1)
        with pytest.raises(ValueError, match="matching pelvis"):
            WorkspaceTiming.measure(db, interval=(1.04, 1.15))
    with pytest.raises(ValueError, match="this survey"):
        stats.apply(replay.model_copy(update={"layout": SECOND}))


@pytest.mark.parametrize("defect", ["clock", "survey"])
def test_observation_timing_rejects_mixed_clocks_or_survey(tmp_path: Path, defect: str) -> None:
    with SqliteStore(path=tmp_path / "bad.db") as db:
        _record_fixes(db, damaged=defect)
        with pytest.raises(ValueError, match=defect):
            WorkspaceTiming.measure(db)


@pytest.mark.parametrize("phase", [0, 1])
def test_decimating_joint_feedback_aliases_two_delay_candidates(tmp_path: Path, phase: int) -> None:
    fit = _fit(tmp_path, phase=phase)
    assert min(fit.effort.fit_rows, fit.effort.validation_rows) >= 100
    assert sorted(fit.effort.fit_rmse_nm)[:2] == pytest.approx((0, 0))
    with pytest.raises(ValueError, match="alignment"):
        fit.delivery(FIRST, CAMERA)


@pytest.mark.parametrize("defect", ["gap", "drift"])
def test_failed_validation_blocks_identified_plant(tmp_path: Path, defect: str) -> None:
    fit = _fit(tmp_path, gap=defect == "gap", drift=defect == "drift")
    assert fit.effort.effective_delay_s == pytest.approx(0.006)
    reason = "broken command intervals" if defect == "gap" else "held-out effort"
    with pytest.raises(ValueError, match=reason):
        fit.delivery(FIRST, CAMERA)


def test_independent_sensor_checks_precede_motor_recording() -> None:
    rig = identify_workspace(MEASUREMENTS)
    assert not rig.issues()
    point = MEASUREMENTS.check_points[-1]
    moved = point.model_copy(update={"world_m": tuple(x + 0.01 for x in point.world_m)})
    rejected = identify_workspace(
        MEASUREMENTS.model_copy(
            update={
                "check_points": (*MEASUREMENTS.check_points[:-1], moved),
                "bench_check": MEASUREMENTS.bench_check.model_copy(update={"scale_kg": (1.0, 1.1)}),
            }
        )
    )
    assert rejected.rig == rig.rig
    assert len(rejected.issues()) == 2
    assert rejected.evidence_sha256 != rig.evidence_sha256


def test_measured_intrinsics_and_board_from_dimos_recording(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    board = MarkerSurvey(
        tag_size_m=0.135,
        fit={
            0: (-0.95, 0.12, 0.72),
            1: (0.1, 0.19, 0.72),
            2: (-0.92, 2.38, 0.9),
            3: (-0.15, 2.57, 0.9),
        },
        check={5: (-0.41, -0.09, 0.72), 6: (-0.51, 2.62, 0.9)},
    )
    source = BoardCapture(
        markers=board,
        rig=MEASUREMENTS.rig,
        bench=MEASUREMENTS.bench,
        bench_check=MEASUREMENTS.bench_check,
    )
    camera = OverheadCamera(CAMERA, board.tag_size_m)
    tags = {k: (np.asarray(p), Rotation.identity()) for k, p in (board.fit | board.check).items()}
    db_path = tmp_path / "board.db"
    with SqliteStore(path=tmp_path / "empty.db") as db:
        with pytest.raises(ValueError, match="lossless"):
            source.measure(db)
    # Use the hardware recorder's actual codecs and port selection. Its input
    # callbacks are asynchronous. A live subscription acknowledges each write
    # so the test cannot overflow a coalescing queue by publishing in a burst.
    bp = unitree_g1_sonic_wbc.solidify(
        choices={"backend": "real", "policy": POLICY, "commissioning": "shadow"}
    )
    atom = next(a for a in bp.active_blueprints if a.module is G1SonicRecorder)
    options = dict(atom.kwargs, db_path=db_path, record_tf=False, record_workspace_images=True)
    recorder = G1SonicRecorder(**options)
    for name in recorder._data_ports():
        recorder.set_transport(name, LocalTransport())
    scheduler = ThreadPoolScheduler(max_workers=2)
    monkeypatch.setattr("dimos.utils.threadpool.scheduler", scheduler)
    try:
        recorder.start()
        written: Queue[str] = Queue()
        for name, count in (("workspace_color", 13), ("workspace_depth", 12)):

            def acknowledge(_: object, port: str = name) -> None:
                written.put(port)

            recorder.store.streams[name].live().limit(count).subscribe(acknowledge)
        recorder.workspace_camera_info.transport.publish(camera.info.with_ts(1))
        for i in range(13):
            stamp = 1.0 + i / 30
            c, d = camera.capture(stamp, i / 30, tags)
            recorder.workspace_color.transport.publish(c)
            assert written.get(timeout=5) == "workspace_color"
            if i:
                recorder.workspace_depth.transport.publish(d)
                assert written.get(timeout=5) == "workspace_depth"
    finally:
        recorder.stop()
        scheduler.executor.shutdown(wait=True)
    with SqliteStore(path=db_path, read_only=True) as db:
        measurements = source.measure(db)
    fit = identify_workspace(measurements)
    assert measurements.intrinsics.matches(camera.info)
    assert not fit.issues()
    assert fit.registration.camera.depth_bias_m == pytest.approx(0.005, abs=0.002)
    assert max(fit.registration.validation_errors_m) < 0.003


def test_registration_cannot_use_operator_tags_or_validation_duplicates() -> None:
    coordinates = {i: (float(i), 0.0, 0.0) for i in range(4)}
    with pytest.raises(ValueError, match="separate"):
        MarkerSurvey(tag_size_m=0.135, fit=coordinates, check=coordinates)


@pytest.mark.parametrize("drift", [0.0, 0.075])
def test_heading_fits_waist_and_body_and_rejects_late_drift(tmp_path: Path, drift: float) -> None:
    # Fit across the -pi/+pi cut. The displayed tag includes the known waist
    # articulation but the IMU does not. Reversing encoder order must be harmless.
    camera = OverheadCamera(OpticalNoise(seed=5, jitter_px=0.07, missing_fraction=0.04))
    rig = simulated_calibration(FIRST).model_copy(
        update={"intrinsics": CameraIntrinsics.from_info(camera.info)}
    )
    q = np.sin(np.arange(29)) * 0.085
    actual = Rotation.from_euler("z", 0.65)
    torso = KeypointKinematics().world(
        q, np.array([-0.25, 0.25, 0.78]), actual.as_quat(scalar_first=True)
    )
    turn = Rotation.from_quat(torso.orientations[1], scalar_first=True)
    tag = torso.positions[1] + turn.apply(rig.torso.offset_m)
    target = np.pi - 0.002
    path = tmp_path / "stationary.db"
    with SqliteStore(path=path) as store:
        store.stream("workspace_camera_info", CameraInfo, codec="lcm").append(
            camera.info.with_ts(1), ts=1.0
        )
        color = store.stream("workspace_color", Image, codec="lz4+lcm")
        depth = store.stream("workspace_depth", Image, codec="lz4+lcm")
        inertial = store.stream("imu", Imu, codec="lcm")
        joints = store.stream("joint_state", JointState, codec="lcm")
        for i in range(24):
            stamp = 10 + i / 30
            c, d = camera.capture(stamp, i / 30, {rig.torso.marker_id: (tag, turn)})
            yaw = target + (drift if i >= 12 else 0) + (-1) ** i * 0.006
            raw = Rotation.from_euler("z", -yaw) * actual
            color.append(c, ts=stamp)
            depth.append(d, ts=stamp)
            inertial.append(
                Imu(
                    ts=stamp - 0.003,
                    frame_id="main/base_link",
                    orientation=Quaternion(*raw.as_quat()),
                ),
                ts=stamp - 0.003,
            )
            joints.append(
                JointState(ts=stamp + 0.004, name=G1_JOINT_NAMES[::-1], position=list(q[::-1])),
                ts=stamp + 0.004,
            )
    with SqliteStore(path=path, read_only=True) as db:
        if drift:
            with pytest.raises(ValueError, match="Unstable heading"):
                HeadingFit.measure(db, rig, FIRST)
            return
        fit = HeadingFit.measure(db, rig, FIRST)
    assert fit.fit_frames == fit.check_frames == 12
    assert fit.missed_frames == 0
    assert abs(math.remainder(fit.imu_yaw_rad - target, math.tau)) < 0.02
    assert fit.check_yaw_error_rad < 0.015
    assert fit.max_marker_motion_m < 0.01


def test_recorded_trace_replays_gaps_and_same_tick_arrivals(tmp_path: Path) -> None:
    profile = _fit(tmp_path).delivery(FIRST, CAMERA)
    with SqliteStore(path=tmp_path / "trace.db") as db:
        _record_fixes(db, late_delay_s=0.022)
        with pytest.raises(ValueError, match="at least 73 seconds"):
            recorded_delivery(db, profile)
        # One more matched pair after the long gap. The trace must retain
        # that gap, never loop or repeat one of the poses.
        for key in ("odom", "workspace_estimate"):
            source = db.streams[key]
            original = next(iter(source)).data
            later = (
                Odometry(ts=76.0, frame_id="workspace", pose=original.pose)
                if key == "odom"
                else original.model_copy(update={"ts": 76.0})
            )
            source.append(later, ts=76.0, tags={"reception_ts": 76.03})
        replay = recorded_delivery(db, profile)
        with pytest.raises(ValueError, match="same survey"):
            recorded_delivery(db, profile.model_copy(update={"layout": SECOND}))
    assert replay.camera_timeline
    assert KitchenConfig.model_validate_json(replay.model_dump_json()) == replay
    assert replay.frame_arrival(0) == (0, 0)
    assert replay.frame_arrival(1) == (1, 2)
    assert replay.frame_arrival(2) is None
    assert replay.frame_arrival(3) == (1, 0)
    last = replay.frame_arrival(58)
    assert last is not None and last.load is None
    assert not any(replay.exposure(tick) for tick in range(60, 3000))
    with pytest.raises(ValueError, match="fixed rate"):
        KitchenConfig.model_validate({**replay.model_dump(), "camera_delay_ticks": 1})
