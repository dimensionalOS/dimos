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

"""Loss and layout changes on the real generated wire representation."""

import numpy as np
import pytest

from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.sim2.state import (
    BODY_WIDTH,
    WorldMirror,
    body_ids,
    body_names,
    body_rows,
    changes_from,
    joint_ids,
    joint_names,
    joint_rows,
    named_world_state,
    unix_time,
    world_state,
)

# frame()'s ids: its bodies, then its joint, from 1.
TIN, CART, JOINT = 1, 2, 3


def frame(sequence: int, x: float = 0, *, acceleration: float = 0, effort: float = 0) -> WorldState:
    values = [x, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, *([0.0] * 6), acceleration, *([0.0] * 5)]
    template = WorldState(
        sequence=sequence,
        timestamp=unix_time(1_750_000_000_000_000_001 + sequence),
        model_revision=1,
    )
    return named_world_state(
        template,
        ["tin", "cart"],
        np.asarray(values + [0.0] * 6 + [1.0] + [0.0] * 12).reshape(2, BODY_WIDTH),
        ["joint"],
        np.asarray([[1.0, 0.0, effort]]),
    )


def contact(path: str, value: bytes) -> CborObservation:
    """A one-byte "contact" property of the entity at ``path`` in frame()'s naming."""
    return CborObservation(
        entity_id=TIN if path == "tin" else CART, key="contact", value_length=1, value=value
    )


def wire(sample: WorldState) -> WorldState:
    return WorldState.lcm_decode(sample.lcm_encode())


def measured(sample: WorldState) -> tuple[int, int]:
    return sample.timestamp.sec, sample.timestamp.nsec


def with_body_ids(sample: WorldState, ids: list[int]) -> WorldState:
    """``sample`` with its body rows given ``ids``."""
    joints, properties = joint_rows(sample), sample.cbor_observations
    base = sample.base_sequence if sample.incremental else None
    return world_state(
        sample, ids, body_rows(sample), joint_ids(sample), joints, properties, base=base
    )


def test_empty_delta_preserves_exact_wall_time_even_when_the_clock_steps_back() -> None:
    first, second = frame(3), frame(4)
    second.timestamp = unix_time(1_750_000_000_000_000_001 - 1_000_001)
    mirror = WorldMirror()
    mirror.apply(wire(first))
    delta = wire(changes_from(first, second))
    assert delta.incremental and not body_ids(delta) and not joint_ids(delta)
    assert not delta.cbor_observations
    assert measured(delta) == measured(second)
    result = mirror.apply(delta)
    assert result is not None
    assert measured(result) == measured(second)


def test_omitted_last_movement_recovers_and_ignores_out_of_order_packets() -> None:
    initial, moved, stopped = frame(2), frame(5, 0.6), frame(7, 0.6)
    latest = frame(10, 0.6)
    mirror = WorldMirror(lambda: wire(latest))
    mirror.apply(wire(initial))
    # The update that moved the tin is missing. The next one has no body rows.
    empty = wire(changes_from(moved, stopped))
    assert empty.incremental and empty.base_sequence == 5 and not body_ids(empty)
    result = mirror.apply(empty)
    assert result is not None
    assert body_rows(result)[0, 0] == 0.6 and result.sequence == 10
    assert mirror.apply(wire(moved)) is None
    assert mirror.apply(empty) is None
    assert mirror.current is result


def test_late_join_and_recovery_without_an_rpc() -> None:
    first, second, third = frame(7), frame(11, 0.3), frame(14, 0.3)
    mirror = WorldMirror()
    assert mirror.apply(wire(changes_from(first, second))) is None
    assert mirror.current is None
    mirror.apply(wire(first))
    assert mirror.apply(wire(changes_from(second, third))) is None
    assert mirror.current is None
    assert mirror.apply(wire(third)) is not None
    assert mirror.current is not None and body_rows(mirror.current)[0, 0] == 0.3


def test_gap_can_recover_the_precise_base_then_apply_the_delta() -> None:
    base, latest = frame(3, 0.1), frame(5, 0.2)
    mirror = WorldMirror(lambda: wire(base))
    result = mirror.apply(wire(changes_from(base, latest)))
    assert result is not None and result.lcm_encode() == latest.lcm_encode()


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


def test_incompatible_layout_or_model_revision_forces_a_complete_frame() -> None:
    first, second = frame(5), frame(7)
    second = with_body_ids(second, body_ids(second)[::-1])
    assert not changes_from(first, second).incremental
    second = frame(7)
    second.model_revision = 2
    assert not changes_from(first, second).incremental


def test_unknown_row_never_updates_a_known_baseline() -> None:
    first, second = frame(5), frame(7, 1)
    mirror = WorldMirror()
    mirror.apply(first)
    delta = with_body_ids(changes_from(first, second), [JOINT + 1])
    with pytest.raises(ValueError, match="unknown row"):
        mirror.apply(wire(delta))
    assert mirror.current is None


@pytest.mark.parametrize(
    "damage", ["duplicate", "count", "nonfinite", "quaternion", "base", "wall"]
)
def test_malformed_state_is_rejected(damage: str) -> None:
    sample = frame(8)
    bodies = body_rows(sample)
    if damage == "duplicate":
        sample = with_body_ids(sample, [TIN, TIN])
    if damage == "count":
        sample.joints_length += 1
    if damage == "nonfinite":
        bodies[0, 0] = float("nan")
    if damage == "quaternion":
        bodies[0, 6] = 0
    if damage in ("nonfinite", "quaternion"):
        sample = world_state(
            sample,
            body_ids(sample),
            bodies,
            joint_ids(sample),
            joint_rows(sample),
            sample.cbor_observations,
        )
    if damage == "wall":
        sample.timestamp.sec = -1
    if damage == "base":
        sample.incremental = True
        sample.base_sequence = sample.sequence
    with pytest.raises(ValueError):
        WorldMirror().apply(sample)


def test_stale_keyframe_cannot_undo_a_gap_and_a_restart_starts_over() -> None:
    initial, moved, stopped = frame(2), frame(5, 0.6), frame(7, 0.6)
    mirror = WorldMirror()
    mirror.apply(wire(initial))
    assert mirror.apply(wire(changes_from(moved, stopped))) is None
    assert mirror.apply(wire(initial)) is None
    assert mirror.apply(wire(moved)) is None
    assert mirror.current is None
    assert mirror.apply(wire(stopped)) is not None
    reset, newer = frame(0), frame(1, 0.2)
    # A restarted simulator numbers its packets again, and its changes need its own complete frame first.
    assert mirror.apply(wire(newer)) is None
    mirror.restart()
    assert mirror.apply(wire(changes_from(reset, newer))) is None
    assert mirror.current is None
    assert mirror.apply(wire(newer)) is not None


def test_contact_updates_are_sparse_and_property_layout_changes_send_a_keyframe() -> None:
    first, second, third, fourth, fifth = (frame(i) for i in range(5))
    for sample, value in ((second, b"\xf5"), (third, b"\xf5"), (fourth, b"\xf4")):
        sample.cbor_observations.extend([contact("cart", value), contact("tin", b"\xf4")])
        sample.cbor_observations_length = len(sample.cbor_observations)
    mirror = WorldMirror()
    mirror.apply(wire(first))
    for before, after, incremental, count in [
        (first, second, False, 2),
        (second, third, True, 0),
        (third, fourth, True, 1),
        (fourth, fifth, False, 0),
    ]:
        packet = wire(changes_from(before, after))
        assert packet.incremental == incremental
        assert packet.cbor_observations_length == (
            count if incremental else len(after.cbor_observations)
        )
        view = mirror.apply(packet)
        assert view is not None and view.lcm_encode() == after.lcm_encode()

    # Missing an update invalidates even a later packet with no changed rows.
    stopped = wire(fourth)
    stopped.sequence += 1
    late = WorldMirror(lambda: wire(stopped))
    late.apply(wire(third))
    view = late.apply(wire(changes_from(fourth, stopped)))
    assert view is not None and view.lcm_encode() == stopped.lcm_encode()


@pytest.mark.parametrize("count,reason", [(1, "unknown property"), (2, "duplicate property")])
def test_bad_sparse_properties_leave_no_usable_partial_frame(count: int, reason: str) -> None:
    a, b = frame(1), frame(2)
    mirror = WorldMirror()
    mirror.apply(wire(a))
    change = changes_from(a, b)
    change.cbor_observations_length = count
    change.cbor_observations = [
        CborObservation(entity_id=TIN, key="new", value_length=1, value=b"\x00")
    ] * count
    with pytest.raises(ValueError, match=reason):
        mirror.apply(wire(change))
    assert mirror.current is None


def test_a_complete_packet_names_every_row_and_a_change_packet_keeps_the_names() -> None:
    first, second = frame(1), frame(2, 0.5)
    assert (body_names(first), joint_names(first)) == (["tin", "cart"], ["joint"])
    assert body_ids(first) == [TIN, CART] and joint_ids(first) == [JOINT]
    mirror = WorldMirror()
    mirror.apply(wire(first))
    delta = wire(changes_from(first, second))
    assert delta.incremental and body_ids(delta) == [TIN] and not delta.cbor_observations
    result = mirror.apply(delta)
    assert result is not None and body_names(result) == ["tin", "cart"]


def test_a_complete_packet_without_a_rows_path_is_rejected() -> None:
    sample = frame(3)
    sample.cbor_observations = [prop for prop in sample.cbor_observations if prop.entity_id != CART]
    sample.cbor_observations_length = len(sample.cbor_observations)
    with pytest.raises(ValueError, match="path"):
        WorldMirror().apply(sample)


def test_generated_rows_read_the_same_as_wire_rows() -> None:
    sample = frame(4, 0.5, acceleration=2, effort=3)
    built = WorldState(
        timestamp=sample.timestamp,
        sequence=sample.sequence,
        model_revision=1,
        bodies_length=2,
        bodies=list(sample.bodies),
        joints_length=1,
        joints=list(sample.joints),
        cbor_observations_length=len(sample.cbor_observations),
        cbor_observations=sample.cbor_observations,
    )
    assert body_ids(built) == [TIN, CART] and joint_ids(built) == [JOINT]
    np.testing.assert_array_equal(body_rows(built), body_rows(sample))
    np.testing.assert_array_equal(joint_rows(built), joint_rows(sample))
    assert WorldMirror().apply(built) is built


@pytest.mark.parametrize("snapshot", ["revision", "other base", "change"])
def test_a_snapshot_that_cannot_be_the_base_leaves_no_baseline(snapshot: str) -> None:
    taken = frame(4)
    if snapshot == "revision":
        taken = frame(3)
        taken.model_revision = 2
    if snapshot == "change":
        taken = changes_from(frame(1), frame(4, 0.1))
    mirror = WorldMirror(lambda: wire(taken))
    assert mirror.apply(wire(changes_from(frame(3), frame(5, 0.2)))) is None
    assert mirror.current is None
