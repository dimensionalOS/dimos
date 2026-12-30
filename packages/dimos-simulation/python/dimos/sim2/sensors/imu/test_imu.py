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

import cbor2
from pydantic import ValidationError
import pytest
from scipy.spatial.transform import Rotation

from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.conftest import STEP_NS
from dimos.sim2.description import scene_gravity, sensor_gravity
from dimos.sim2.sensors.imu.modules.imu import ImuConfig, ImuModuleConfig, SimImuModule
from dimos.sim2.state import (
    LINEAR_ACCELERATION,
    ORIENTATION,
    PATH,
    body_ids,
    body_names,
    body_rows,
    joint_ids,
    joint_rows,
    world_state,
)
from dimos.utils.usd_utils.pxr import layer_from, load_pxr

IMU = "world/world/left_mount/cartesian_pusher/base_link/carriage/tool/imu"

pytestmark = pytest.mark.self_hosted  # Motion truth is acquired from a real USD physics scene.


@pytest.fixture
def imu(mocker, world):
    module = SimImuModule(
        usd=world,
        sensor=ImuConfig(
            "world/world/left_mount/cartesian_pusher/base_link/carriage/tool/imu",
            gyro_bias=(0.1, 0.2, 0.3),
            accel_std=0.02,
            seed=4,
        ),
        sim_step_ns=STEP_NS,
    )
    client = mocker.Mock()
    client.get_world_usd.return_value = world.usd
    module.set_module_ref("_simulation", client)
    yield module
    module.dispose()


def test_noise_is_acquired_once_and_timestamp_survives_codec(poses, imu):
    truth = poses()
    first = imu.measure(truth)
    again = imu.measure(truth)
    assert first is again
    assert first.angular_velocity.x == pytest.approx(0.1)
    restored = Imu.lcm_decode(first.lcm_encode())
    assert restored.ts == 0
    assert (
        restored.frame_id == "world/world/left_mount/cartesian_pusher/base_link/carriage/tool/imu"
    )
    assert restored.linear_acceleration.z == first.linear_acceleration.z
    assert restored.orientation_covariance[0] == -1
    truth.header = SampleHeader(
        time_ns=6_000_000, source_id=truth.header.source_id, sequence=6_000_000 // STEP_NS
    )
    later = imu.measure(truth)
    assert later.ts == pytest.approx(0.006)
    assert later.linear_acceleration.z != first.linear_acceleration.z


def test_wrong_frame_cannot_feed_imu(poses, imu):
    truth = poses()
    other = cbor2.dumps("other/imu")
    # New rows, as the "path" rows are shared by every packet of a producer.
    truth.cbor_observations = [
        CborObservation(entity_id=prop.entity_id, key=PATH, value_length=len(other), value=other)
        if prop.key == PATH and cbor2.loads(bytes(prop.value)) == IMU
        else prop
        for prop in truth.cbor_observations
    ]
    with pytest.raises(ValueError, match="lacks configured IMU body"):
        imu.measure(truth)


def test_one_reading_per_observation_whatever_the_wall_clock_spacing(poses, imu):
    """At 200 Hz on 2 ms steps the simulator observes every 2 or 3 steps; wall stamps 4 and 6 ms apart (the other phase) put two in one 5 ms period."""
    truth = poses()
    sequences = [0, 3, 5, 8, 10, 13, 15, 18]
    wall_ns = [1_700_000_000_000_000_000 + ms * 1_000_000 for ms in (0, 4, 10, 14, 20, 24, 30, 34)]
    readings = []
    for sequence, stamp in zip(sequences, wall_ns, strict=True):
        truth.header = SampleHeader(
            time_ns=stamp, source_id=truth.header.source_id, sequence=sequence
        )
        readings.append(imu.measure(truth))
    assert [reading is not None for reading in readings] == [True] * len(sequences)
    assert [reading.ts for reading in readings] == [stamp / 1e9 for stamp in wall_ns]


@pytest.fixture
def ideal_imu(mocker, world):
    module = SimImuModule(
        usd=world,
        sensor=ImuConfig(
            frame_id="world/world/left_mount/cartesian_pusher/base_link/carriage/tool/imu",
            orientation="ideal",
        ),
        sim_step_ns=STEP_NS,
    )
    client = mocker.Mock()
    client.get_world_usd.return_value = world.usd
    module.set_module_ref("_simulation", client)
    yield module
    module.dispose()


def test_stationary_motion_is_kinematic_and_imu_adds_specific_force(backend, poses, ideal_imu):
    body = backend.read_bodies()[
        backend.body_ids.index(
            "world/world/left_mount/cartesian_pusher/base_link/carriage/tool/imu"
        )
    ]
    assert body[LINEAR_ACCELERATION] == pytest.approx([0, 0, 0], abs=1e-9)
    sample = ideal_imu.measure(poses())
    assert sample is not None
    assert sample.linear_acceleration.z == pytest.approx(9.81)
    assert backend.model.nsensor == 0


def with_gravity(usd: str, prim: str, direction=None, magnitude=None) -> str:
    """``usd`` with physics:gravityDirection and physics:gravityMagnitude authored on ``prim`` (a new PhysicsScene when there is none) where given."""
    pxr = load_pxr()
    layer = layer_from(pxr, usd, "gravity test", None)
    stage = pxr.Usd.Stage.Open(layer)
    target = stage.GetPrimAtPath(prim)
    if not target:
        target = pxr.UsdPhysics.Scene.Define(stage, prim).GetPrim()
    if direction is not None:
        attr = target.CreateAttribute("physics:gravityDirection", pxr.Sdf.ValueTypeNames.Vector3f)
        attr.Set(pxr.Gf.Vec3f(*direction))
    if magnitude is not None:
        attr = target.CreateAttribute("physics:gravityMagnitude", pxr.Sdf.ValueTypeNames.Float)
        attr.Set(magnitude)
    return str(layer.ExportToString())


def tilted(truth: WorldState) -> WorldState:
    """``truth`` with the IMU's body pitched 90 degrees about y."""
    rows = body_rows(truth)
    rows[body_names(truth).index(IMU), ORIENTATION] = Rotation.from_euler(
        "y", 90, degrees=True
    ).as_quat()
    properties = truth.cbor_observations
    return world_state(
        truth, body_ids(truth), rows, joint_ids(truth), joint_rows(truth), properties
    )


@pytest.mark.parametrize("gravity", [(0.0, 0.0, -1.62), (0.0, 0.0, 0.0)])
def test_the_imus_own_gravity_is_rotated_into_sensor_axes(poses, ideal_imu, world, gravity, mocker):
    ideal_imu.config.usd = UsdModel.from_layer(
        with_gravity(world.usd, "/" + IMU, (0, 0, -1), -gravity[2]), world.source_path
    )
    ideal_imu._simulation.get_world_usd.side_effect = AssertionError("not needed")
    measured = ideal_imu.measure(tilted(poses()))
    assert measured is not None
    accel = measured.linear_acceleration
    assert [accel.x, accel.y, accel.z] == pytest.approx([gravity[2], 0, 0], abs=1e-6)


def test_the_scenes_gravity_is_the_default_and_one_imu_attribute_miscalibrates_it(
    poses, ideal_imu, world, mocker
):
    moon = with_gravity(world.usd, "/PhysicsScene", (0, 0, -1), 1.62)
    ideal_imu._simulation.get_world_usd.return_value = moon
    measured = ideal_imu.measure(tilted(poses()))
    assert measured is not None and measured.linear_acceleration.x == pytest.approx(-1.62, abs=1e-6)
    miscalibrated = SimImuModule(
        usd=UsdModel.from_layer(
            with_gravity(world.usd, "/" + IMU, magnitude=2.0), world.source_path
        ),
        sensor=ImuConfig(frame_id=IMU, orientation="ideal"),
        sim_step_ns=STEP_NS,
    )
    try:
        miscalibrated.set_module_ref(
            "_simulation", mocker.Mock(**{"get_world_usd.return_value": moon})
        )
        measured = miscalibrated.measure(tilted(poses()))
        assert measured is not None and measured.linear_acceleration.x == pytest.approx(-2.0)
    finally:
        miscalibrated.dispose()


def test_gravity_is_read_again_when_the_scene_changes(poses, ideal_imu, world):
    ideal_imu._simulation.get_world_usd.return_value = with_gravity(
        world.usd, "/PhysicsScene", (0, 0, -1), 1.62
    )
    truth = tilted(poses())
    assert ideal_imu.measure(truth).linear_acceleration.x == pytest.approx(-1.62, abs=1e-6)
    # A restarted simulator on a scene with other gravity sends another model revision.
    ideal_imu._simulation.get_world_usd.return_value = with_gravity(
        world.usd, "/PhysicsScene", (0, 0, -1), 3.0
    )
    restarted = tilted(poses(time_ns=6_000_000))
    restarted.model_revision = truth.model_revision + 1
    assert ideal_imu.measure(restarted).linear_acceleration.x == pytest.approx(-3.0, abs=1e-6)


def test_a_zero_gravity_scene_keeps_its_direction_for_an_imu_that_sets_a_magnitude(world):
    weightless = UsdModel.from_layer(with_gravity(world.usd, "/PhysicsScene", (1, 0, 0), 0.0))
    imu_usd = UsdModel.from_layer(
        with_gravity(world.usd, "/" + IMU, magnitude=2.0), world.source_path
    )
    assert sensor_gravity(imu_usd, IMU, lambda: weightless) == pytest.approx((2.0, 0, 0))


def test_a_physics_scene_inside_a_payload_sets_the_gravity(tmp_path):
    (tmp_path / "physics.usda").write_text(
        '#usda 1.0\n(defaultPrim = "World")\n'
        'def Xform "World" {\n    def PhysicsScene "PhysicsScene" {\n'
        "        vector3f physics:gravityDirection = (0, 0, -1)\n"
        "        float physics:gravityMagnitude = 1.62\n    }\n}\n"
    )
    (tmp_path / "scene.usda").write_text(
        '#usda 1.0\ndef Xform "world" (prepend payload = @./physics.usda@) {}\n'
    )
    scene = UsdModel.from_file(tmp_path / "scene.usda")
    assert scene_gravity(scene) == pytest.approx((0, 0, -1.62))


async def test_rate_warning_counts_only_successfully_published_imu_samples(
    imu, poses, publication_clock, mocker
):
    mocker.patch.object(imu.tf, "publish")  # TF transport is outside this publication-rate check.
    publish = mocker.patch.object(imu.imu, "publish")
    warning = mocker.patch("dimos.sim2.publication.logger.warning")
    for tick in range(10):
        await imu.handle_observations(poses(time_ns=tick * 10_000_000))
    publish.side_effect = RuntimeError("transport failed")
    with pytest.raises(RuntimeError, match="transport failed"):
        await imu.handle_observations(poses(time_ns=100_000_000))
    publication_clock.advance_to(5)
    # The rate is judged when the next input arrives.
    publish.side_effect = None
    await imu.handle_observations(poses(time_ns=110_000_000))
    assert warning.call_count == 1
    assert warning.call_args.kwargs["output"] == "imu"
    assert warning.call_args.kwargs["requested_hz"] == 200
    assert warning.call_args.kwargs["actual_hz"] == 2
    assert warning.call_args.kwargs["published"] == 10


@pytest.mark.parametrize(
    "settings", [{}, {"sensor": {}}, {"sensor": {"frame_id": "imu", "gyro_bias": [1]}}]
)
def test_implicit_imu_model_validates_sensor_before_describing_it(settings):
    with pytest.raises(ValidationError):
        ImuModuleConfig.model_validate(settings)
