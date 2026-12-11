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

import numpy as np
import pytest

from dimos.control._control_test_helpers import LocalTransport
from dimos.protocol.encode.cbor import decode, encode
from dimos.robot.assets.model import UsdModel
from dimos.robot.unitree.g1.body_sim import G1BodySim
from dimos.robot.unitree.g1.support import G1SupportState
from dimos.sim2.contacts import CONTACT_STATE, ContactForce, ContactSnapshot
from dimos.sim2.sim import WorldWriter


def contact(side="left", surface="world", normal=(0, 0, 1), z=2.0, force=150):
    return ContactForce(
        body_a=surface,
        body_b=f"main/{side}_ankle_roll_link",
        point=(0, 0, z),
        normal_on_b=normal,
        normal_force_n=force,
    )


def snapshot(contacts):
    return ContactSnapshot(
        ts=100,
        entity="main",
        backend="mujoco",
        pose=(0, 0, 2.8, 0, 0, 0, 1),
        velocity=(0.03, 0.04, 0, 0, 0, 0),
        contacts=contacts,
    )


def test_support_uses_upward_force_and_surface_height_in_both_geom_orders():
    left = contact()
    right = contact("right").model_copy(
        update={
            "body_a": "main/right_ankle_roll_link",
            "body_b": "world",
            "normal_on_b": (0, 0, -1),
        }
    )
    measured = G1SupportState.from_contacts(snapshot((left, right)))
    assert measured.root_height == pytest.approx(0.8)
    assert measured.root_speed == pytest.approx(0.05)
    assert (measured.left_support_n, measured.right_support_n, measured.nonfoot_contact_n) == (
        150,
        150,
        0,
    )
    assert measured.quaternion_wxyz == (1, 0, 0, 0)
    assert measured.reason is None


@pytest.mark.parametrize(
    "contacts,reason,load",
    [
        ((), "Both feet", 0),
        ((contact(),), "Both feet", 0),
        ((contact(), contact("right", normal=(1, 0, 0))), "Both feet", 150),
        ((contact(), contact("right", surface="tote")), "Both feet", 150),
        ((contact(), contact("right", z=2.03)), "Uneven", 0),
    ],
)
def test_unsupported_contacts_cannot_be_substituted_for_level_ground(contacts, reason, load):
    measured = G1SupportState.from_contacts(snapshot(contacts))
    assert measured.root_height is None
    assert reason in measured.reason
    assert measured.nonfoot_contact_n == load


def test_self_contact_load_is_counted_once_and_unrelated_robots_are_rejected():
    touch = contact(surface="main/left_hand", force=4)
    measured = G1SupportState.from_contacts(snapshot((contact(), contact("right"), touch)))
    assert measured.nonfoot_contact_n == 4
    assert measured.reason is None
    with pytest.raises(ValueError, match="unrelated"):
        G1SupportState.from_contacts(
            snapshot((touch.model_copy(update={"body_a": "other/a", "body_b": "other/b"}),))
        )


def test_corrupt_force_or_normal_is_rejected_instead_of_reporting_support():
    with pytest.raises(ValueError, match="unit vector"):
        contact(normal=(0, 0, 3))
    with pytest.raises(ValueError):
        contact(force=float("nan"))


def test_body_forwards_captured_support_once_without_stalling_joint_or_imu_feedback():
    body = G1BodySim(
        instance_name="main/body",
        attached_to="main",
        usd=UsdModel.from_layer("""#usda 1.0
(defaultPrim = "g1_29dof_rev_1_0")
def Xform "g1_29dof_rev_1_0" {
    def Scope "Geometry" {
        def Xform "pelvis" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    }
}
"""),
        joint_names=("g1/left_hip_pitch",),
        kp=(1,),
        kd=(1,),
    )
    sent, joints, imus = [], [], []
    unsubscribes = []
    try:
        for port, output in (("support_state", sent), ("joint_state", joints), ("imu", imus)):
            body.set_transport(port, LocalTransport())
            unsubscribes.append(getattr(body, port).subscribe(output.append))
        world = WorldWriter()
        world.start_ns = 100_000_000_000
        world.add("main")
        world.add("main/left_hip_pitch_joint")
        world.joint("main/left_hip_pitch_joint", 0.1, 0, 0)
        world.body_state("main", (0, 0, 2.8, 0, 0, 0, 1), (0,) * 6, (0,) * 6)
        world.set("main", CONTACT_STATE, snapshot((contact(), contact("right"))).model_dump())
        body._world.apply(world.end_frame(0))
        body._publish_reading(np.eye(4))
        body._world.apply(world.end_frame(0.002))
        body._publish_reading(np.eye(4))
        assert len(sent) == 1
        assert sent[0].ts == 100
        assert decode(encode(sent[0])) == sent[0]
        world.set("main", CONTACT_STATE, {"ts": 100.02, "entity": "corrupt"})
        body._world.apply(world.end_frame(0.02))
        body._publish_reading(np.eye(4))
        assert len(sent) == 1
        assert [j.position for j in joints] == [[0.1]] * 3
        assert [i.ts for i in imus] == [100, 100.002, 100.02]
    finally:
        for unsubscribe in unsubscribes:
            unsubscribe()
        body.stop()
