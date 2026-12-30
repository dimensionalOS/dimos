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

import numpy as np
import pytest

from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.sim2.state import (
    BODY_WIDTH,
    WorldMirror,
    body_names,
    changes_from,
    hashed_id,
    joint_names,
    named_world_state,
)

# frame()'s ids: its bodies, then its joint, from 1.
TIN, CART, JOINT = 1, 2, 3


def frame(sequence: int, x: float = 0, *, acceleration: float = 0, effort: float = 0) -> WorldState:
    values = [x, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, *([0.0] * 6), acceleration, *([0.0] * 5)]
    template = WorldState(
        header=SampleHeader(
            clock_id=hashed_id("test"),
            source_id=hashed_id("sim"),
            sequence=sequence,
            time_ns=sequence * 2_000_000,
        ),
        acquired_at_wall_ns=1_750_000_000_000_000_001 + sequence,
        model_revision=hashed_id("kitchen"),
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


def test_empty_delta_preserves_exact_wall_time_even_when_the_clock_steps_back() -> None:
    first, second = frame(3), frame(4)
    second.acquired_at_wall_ns = first.acquired_at_wall_ns - 1_000_001
    mirror = WorldMirror()
    mirror.apply(wire(first))
    delta = wire(changes_from(first, second))
    assert delta.incremental and not delta.body_ids and not delta.joint_ids
    assert not delta.cbor_observations
    assert delta.acquired_at_wall_ns == second.acquired_at_wall_ns
    result = mirror.apply(delta)
    assert result is not None
    assert result.header.time_ns == 8_000_000
    assert result.acquired_at_wall_ns == second.acquired_at_wall_ns


def test_omitted_last_movement_recovers_and_ignores_out_of_order_packets() -> None:
    initial, moved, stopped = frame(2), frame(5, 0.6), frame(7, 0.6)
    latest = frame(10, 0.6)
    mirror = WorldMirror(lambda: wire(latest))
    mirror.apply(wire(initial))
    # The update that moved the tin is missing. The next one has no body rows.
    empty = wire(changes_from(moved, stopped))
    assert empty.incremental and empty.base_sequence == 5 and not empty.body_ids
    result = mirror.apply(empty)
    assert result is not None
    assert result.body_values[0] == 0.6 and result.header.sequence == 10
    assert mirror.recoveries == 1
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
    assert mirror.current is not None and mirror.current.body_values[0] == 0.3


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


def test_another_clock_or_layout_forces_a_complete_frame() -> None:
    first, second = frame(5), frame(7)
    second.body_ids.reverse()
    assert not changes_from(first, second).incremental
    second = frame(7)
    second.header.clock_id = hashed_id("restarted")
    assert not changes_from(first, second).incremental
    second = frame(7)
    second.model_revision = hashed_id("table")
    assert not changes_from(first, second).incremental


def test_unknown_row_never_updates_a_known_baseline() -> None:
    first, second = frame(5), frame(7, 1)
    mirror = WorldMirror()
    mirror.apply(first)
    delta = changes_from(first, second)
    delta.body_ids = [JOINT + 1]
    with pytest.raises(ValueError, match="unknown row"):
        mirror.apply(wire(delta))
    assert mirror.current is None


@pytest.mark.parametrize(
    "damage", ["duplicate", "count", "nonfinite", "quaternion", "base", "wall"]
)
def test_malformed_state_is_rejected(damage: str) -> None:
    sample = frame(8)
    if damage == "duplicate":
        sample.body_ids[0] = sample.body_ids[1]
    if damage == "count":
        sample.joint_values_length += 1
    if damage == "nonfinite":
        sample.body_values[0] = float("nan")
    if damage == "quaternion":
        sample.body_values[6] = 0
    if damage == "wall":
        sample.acquired_at_wall_ns = -1
    if damage == "base":
        sample.incremental = True
        sample.base_sequence = sample.header.sequence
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
    # A restarted simulator has a new clock, whose changes need its own complete frame first.
    reset.header.clock_id = newer.header.clock_id = hashed_id("restarted")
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
    stopped.header.sequence += 1
    late = WorldMirror(lambda: wire(stopped))
    late.apply(wire(third))
    view = late.apply(wire(changes_from(fourth, stopped)))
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
        CborObservation(entity_id=TIN, key="new", value_length=1, value=b"\x00")
    ] * count
    with pytest.raises(ValueError, match=reason):
        mirror.apply(wire(change))
    assert mirror.current is None


def test_replacement_producer_has_its_own_sequence_numbers() -> None:
    mirror = WorldMirror()
    before, after = frame(100), frame(1)
    after.header.source_id = hashed_id("other")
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


def test_a_complete_packet_names_every_row_and_a_change_packet_keeps_the_names() -> None:
    first, second = frame(1), frame(2, 0.5)
    assert (body_names(first), joint_names(first)) == (["tin", "cart"], ["joint"])
    assert list(first.body_ids) == [TIN, CART] and list(first.joint_ids) == [JOINT]
    mirror = WorldMirror()
    mirror.apply(wire(first))
    delta = wire(changes_from(first, second))
    assert delta.incremental and list(delta.body_ids) == [TIN] and not delta.cbor_observations
    result = mirror.apply(delta)
    assert result is not None and body_names(result) == ["tin", "cart"]


def test_a_complete_packet_without_a_rows_path_is_rejected() -> None:
    sample = frame(3)
    sample.cbor_observations = [prop for prop in sample.cbor_observations if prop.entity_id != CART]
    sample.cbor_observations_length = len(sample.cbor_observations)
    with pytest.raises(ValueError, match="path"):
        WorldMirror().apply(sample)
