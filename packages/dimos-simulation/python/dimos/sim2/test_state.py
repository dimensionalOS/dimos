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

"""Loss and layout changes on the real generated wire representation."""

import pytest

from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.raw.world_msgs.JointState import JointState
from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.sim2.state import (
    EntityIds,
    WorldMirror,
    body_state,
    changes_from,
    entity_id,
    model_revision,
    path_observations,
    source_id,
    timestamp,
    wall_time_ns,
)


def frame(sequence: int, x: float = 0, *, acceleration: float = 0, effort: float = 0) -> WorldState:
    values = [x, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, *([0.0] * 6), acceleration, *([0.0] * 5)]
    paths = path_observations(("tin", "cart", "joint"))
    return WorldState(
        header=SampleHeader(
            source_id=source_id("sim"), sequence=sequence, time_ns=sequence * 2_000_000
        ),
        timestamp=timestamp(1_750_000_000_000_000_001 + sequence),
        model_revision=model_revision("kitchen"),
        bodies_length=2,
        bodies=[body_state("tin", values), body_state("cart", [0.0] * 6 + [1.0] + [0.0] * 12)],
        joints_length=1,
        joints=[
            JointState(entity_id=entity_id("joint"), position=1.0, velocity=0.0, effort=effort)
        ],
        cbor_observations_length=len(paths),
        cbor_observations=paths,
    )


def wire(sample: WorldState) -> WorldState:
    return WorldState.lcm_decode(sample.lcm_encode())


def test_entity_ids_follow_the_producer_and_model_revision() -> None:
    entities = EntityIds()
    for source, revision, joint in [(1, 1, 17), (2, 1, 13), (2, 2, 9)]:
        sample = wire(frame(1))
        sample.header.source_id = source
        sample.model_revision = revision
        sample.joints[0].entity_id = sample.cbor_observations[2].entity_id = joint
        entities.learn(sample)
        assert entities.by_path["joint"] == joint
        assert entities.by_id[joint] == "joint"


def test_empty_delta_preserves_exact_wall_time_even_when_the_clock_steps_back() -> None:
    first, second = frame(3), frame(4)
    second.timestamp = timestamp(wall_time_ns(first) - 1_000_001)
    mirror = WorldMirror()
    mirror.apply(wire(first))
    delta = wire(changes_from(first, second))
    assert delta.incremental and not delta.bodies and not delta.joints
    assert not delta.cbor_observations
    assert wall_time_ns(delta) == wall_time_ns(second)
    result = mirror.apply(delta)
    assert result is not None
    assert result.header.time_ns == 8_000_000
    assert wall_time_ns(result) == wall_time_ns(second)


def test_omitted_last_movement_recovers_and_ignores_out_of_order_packets() -> None:
    initial, moved, stopped = frame(2), frame(5, 0.6), frame(7, 0.6)
    latest = frame(10, 0.6)
    mirror = WorldMirror(lambda: wire(latest))
    mirror.apply(wire(initial))
    # The update that moved the tin is missing. The next one has no body rows.
    empty = wire(changes_from(moved, stopped))
    assert empty.incremental and empty.base_sequence == 5 and not empty.bodies
    result = mirror.apply(empty)
    assert result is not None
    assert result.bodies[0].pose.position.x == 0.6 and result.header.sequence == 10
    assert mirror.recoveries == 1
    assert mirror.apply(wire(moved)) is None
    assert mirror.apply(empty) is None
    assert mirror.current is result


def test_late_join_and_recovery_without_an_rpc() -> None:
    a, b, c = frame(7), frame(11, 0.3), frame(14, 0.3)
    mirror = WorldMirror()
    assert mirror.apply(wire(changes_from(a, b))) is None
    assert mirror.current is None
    mirror.apply(wire(a))
    assert mirror.apply(wire(changes_from(b, c))) is None
    assert mirror.current is None
    assert mirror.apply(wire(c)) is not None
    assert mirror.current is not None and mirror.current.bodies[0].pose.position.x == 0.3


def test_gap_can_recover_the_precise_base_then_apply_the_delta() -> None:
    b, c = frame(3, 0.1), frame(5, 0.2)
    mirror = WorldMirror(lambda: wire(b))
    result = mirror.apply(wire(changes_from(b, c)))
    assert result is not None and result.lcm_encode() == c.lcm_encode()


def test_acceleration_and_effort_only_changes_are_delivered() -> None:
    a, b, c = frame(0), frame(2, acceleration=2), frame(5, acceleration=2, effort=1)
    mirror = WorldMirror()
    old = mirror.apply(wire(a))
    for before, after in [(a, b), (b, c)]:
        delta = wire(changes_from(before, after))
        result = mirror.apply(delta)
        assert delta.incremental
        assert result is not None and result.lcm_encode() == after.lcm_encode()
    assert old is not None and old.lcm_encode() == a.lcm_encode()


def test_rewind_or_incompatible_layout_forces_a_complete_frame() -> None:
    first, second = frame(5), frame(7)
    second.bodies.reverse()
    assert not changes_from(first, second).incremental
    second = frame(7)
    second.header.time_ns = 0
    assert not changes_from(first, second).incremental
    second = frame(7)
    second.model_revision = model_revision("table")
    assert not changes_from(first, second).incremental


def test_unknown_row_never_updates_a_known_baseline() -> None:
    first, second = frame(5), frame(7, 1)
    m = WorldMirror()
    m.apply(first)
    delta = changes_from(first, second)
    delta.bodies[0].entity_id = entity_id("unknown")
    with pytest.raises(ValueError, match="unknown row"):
        m.apply(wire(delta))
    assert m.current is None


@pytest.mark.parametrize(
    "damage", ["duplicate", "count", "nonfinite", "quaternion", "base", "wall"]
)
def test_malformed_state_is_rejected(damage: str) -> None:
    x = frame(8)
    if damage == "duplicate":
        x.bodies[0].entity_id = x.bodies[1].entity_id
    if damage == "count":
        x.joints_length += 1
    if damage == "nonfinite":
        x.bodies[0].pose.position.x = float("nan")
    if damage == "quaternion":
        x.bodies[0].pose.orientation.w = 0
    if damage == "wall":
        x.timestamp.sec = -1
    if damage == "base":
        x.incremental = True
        x.base_sequence = x.header.sequence
    with pytest.raises(ValueError):
        WorldMirror().apply(x)


def test_stale_keyframe_cannot_undo_a_gap_even_across_a_reset() -> None:
    initial, moved, stopped = frame(2), frame(5, 0.6), frame(7, 0.6)
    mirror = WorldMirror()
    mirror.apply(wire(initial))
    assert mirror.apply(wire(changes_from(moved, stopped))) is None
    assert mirror.apply(wire(initial)) is None
    assert mirror.apply(wire(moved)) is None
    assert mirror.current is None
    assert mirror.apply(wire(stopped)) is not None
    reset, newer = frame(0), frame(1, 0.2)
    reset.header.sequence, newer.header.sequence = 8, 9
    assert mirror.apply(wire(changes_from(reset, newer))) is None
    assert mirror.apply(wire(stopped)) is None
    assert mirror.current is None
    assert mirror.apply(wire(newer)) is not None


def test_contact_updates_are_sparse_and_property_layout_changes_send_a_keyframe() -> None:
    a, b, c, d, e = (frame(i) for i in range(5))
    for sample, value in ((b, b"\xf5"), (c, b"\xf5"), (d, b"\xf4")):
        sample.cbor_observations_length += 2
        sample.cbor_observations = [
            *sample.cbor_observations,
            CborObservation(
                entity_id=entity_id("cart"), key="contact", value_length=1, value=value
            ),
            CborObservation(
                entity_id=entity_id("tin"), key="contact", value_length=1, value=b"\xf4"
            ),
        ]
    mirror = WorldMirror()
    mirror.apply(wire(a))
    for before, after, incremental, count in [
        (a, b, False, 5),
        (b, c, True, 0),
        (c, d, True, 1),
        (d, e, False, 3),
    ]:
        packet = wire(changes_from(before, after))
        assert packet.incremental == incremental
        assert packet.cbor_observations_length == count
        view = mirror.apply(packet)
        assert view is not None and view.lcm_encode() == after.lcm_encode()

    # Missing an update invalidates even a later packet with no changed rows.
    stopped = wire(d)
    stopped.header.sequence += 1
    late = WorldMirror(lambda: wire(stopped))
    late.apply(wire(c))
    view = late.apply(wire(changes_from(d, stopped)))
    assert view is not None and view.lcm_encode() == stopped.lcm_encode()
    assert late.recoveries == 1


@pytest.mark.parametrize("count,reason", [(1, "unknown property"), (2, "duplicate property")])
def test_bad_sparse_properties_leave_no_usable_partial_frame(count: int, reason: str) -> None:
    a, b = frame(1), frame(2)
    mirror = WorldMirror()
    mirror.apply(wire(a))
    change = changes_from(a, b)
    change.cbor_observations_length = count
    change.cbor_observations = [
        CborObservation(entity_id=entity_id("tin"), key="new", value_length=1, value=b"\x00")
    ] * count
    with pytest.raises(ValueError, match=reason):
        mirror.apply(wire(change))
    assert mirror.current is None


def test_replacement_producer_has_its_own_sequence_numbers() -> None:
    mirror = WorldMirror()
    before, after = frame(100), frame(1)
    after.header.source_id = source_id("other")
    after.header.time_ns = before.header.time_ns + 2_000_000
    assert mirror.apply(before) is before
    assert not changes_from(before, after).incremental
    assert mirror.apply(after) is after
    assert mirror.apply(after) is None
    assert mirror.apply(wire(before)) is None
    assert mirror.current is after
    newer = frame(2, x=0.1)
    newer.header.source_id = after.header.source_id
    newer.header.time_ns = after.header.time_ns + 2_000_000
    result = mirror.apply(changes_from(after, newer))
    assert result is not None and result.header.sequence == 2
