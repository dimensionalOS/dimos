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

"""A reader's mirror of the world, folding complete and change packets built as a producer sends them."""

from collections.abc import Sequence

import cbor2
import numpy as np
import pytest

from dimos.msgs.raw.std_msgs.Time import Time
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.sim2.constants import PATH
from dimos.sim2.state import (
    BODY_WIDTH,
    StateCacheConfig,
    StateCaches,
    WorldMirror,
    body_ids,
    body_names,
    body_rows,
    entity_paths,
    joint_ids,
    joint_names,
    joint_rows,
    measured_ns,
    world_state,
)

# frame()'s ids: its bodies, then its joint, from 1.
TIN, CART, JOINT = 1, 2, 3
SECOND = 1_750_000_000


def observation(entity: int, key: str, value: bytes) -> CborObservation:
    return CborObservation(entity_id=entity, key=key, value_length=len(value), value=value)


def names() -> list[CborObservation]:
    return [
        observation(entity, PATH, cbor2.dumps(path))
        for entity, path in ((TIN, "tin"), (CART, "cart"), (JOINT, "joint"))
    ]


def bodies(x: float = 0, acceleration: float = 0) -> np.ndarray:
    tin = [x, 0, 0, 0, 0, 0, 1, *([0] * 6), acceleration, 0, 0, 0, 0, 0]
    cart = [0, 0, 0, 0, 0, 0, 1, *([0] * 12)]
    return np.asarray(tin + cart, dtype=float).reshape(2, BODY_WIDTH)


def frame(
    sequence: int,
    x: float = 0,
    *,
    acceleration: float = 0,
    effort: float = 0,
    extra: Sequence[CborObservation] = (),
) -> WorldState:
    """A complete packet of two bodies and a joint, each named by its path."""
    stamp = WorldState(
        sequence=sequence, timestamp=Time(sec=SECOND, nsec=sequence), model_revision=1
    )
    return world_state(
        stamp,
        [TIN, CART],
        bodies(x, acceleration),
        [JOINT],
        np.asarray([[1.0, 0.0, effort]]),
        [*names(), *extra],
    )


def change(
    after: WorldState,
    base: int,
    *,
    tin: bool = False,
    joint: bool = False,
    props: Sequence[CborObservation] = (),
) -> WorldState:
    """A change packet from ``base`` to ``after`` carrying only the rows asked for."""
    body_list = [TIN] if tin else []
    joint_list = [JOINT] if joint else []
    return world_state(
        after,
        body_list,
        body_rows(after)[: len(body_list)],
        joint_list,
        joint_rows(after)[: len(joint_list)],
        list(props),
        base=base,
    )


def wire(sample: WorldState) -> WorldState:
    return WorldState.lcm_decode(sample.lcm_encode())


def test_a_complete_packet_names_every_row_and_its_wall_time() -> None:
    sample = wire(frame(4))
    assert (body_names(sample), joint_names(sample)) == (["tin", "cart"], ["joint"])
    assert body_ids(sample) == [TIN, CART] and joint_ids(sample) == [JOINT]
    assert measured_ns(sample) == SECOND * 1_000_000_000 + 4
    assert entity_paths(sample, StateCaches(StateCacheConfig(entity_paths=1))) == {
        TIN: "tin",
        CART: "cart",
        JOINT: "joint",
    }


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


def test_a_change_packet_updates_only_its_rows_and_keeps_the_names() -> None:
    first, second = frame(1), frame(2, 0.5, effort=4)
    mirror = WorldMirror()
    assert mirror.apply(wire(first)) is not None
    result = mirror.apply(wire(change(second, 1, tin=True, joint=True)))
    assert result is not None and result.lcm_encode() == second.lcm_encode()
    assert body_names(result) == ["tin", "cart"] and mirror.current is result


def test_an_empty_change_keeps_the_exact_wall_time() -> None:
    first, second = frame(3), frame(4)
    second.timestamp = Time(sec=SECOND - 1, nsec=5)
    mirror = WorldMirror()
    mirror.apply(wire(first))
    result = mirror.apply(wire(change(second, 3)))
    assert result is not None and measured_ns(result) == measured_ns(second)


def test_a_gap_recovers_the_precise_base_from_a_snapshot_then_applies_the_change() -> None:
    base, latest = frame(3, 0.1), frame(5, 0.2)
    mirror = WorldMirror(lambda: wire(base))
    result = mirror.apply(wire(change(latest, 3, tin=True)))
    assert result is not None and result.lcm_encode() == latest.lcm_encode()


def test_a_snapshot_newer_than_the_change_is_taken_and_older_packets_are_ignored() -> None:
    initial, moved, latest = frame(2), frame(5, 0.6), frame(10, 0.6)
    mirror = WorldMirror(lambda: wire(latest))
    mirror.apply(wire(initial))
    # The change that moved the tin is missing; the next one has no rows.
    result = mirror.apply(wire(change(frame(7, 0.6), 5)))
    assert result is not None and result.sequence == 10 and body_rows(result)[0, 0] == 0.6
    assert mirror.apply(wire(moved)) is None
    assert mirror.current is result


@pytest.mark.parametrize("snapshot", ["revision", "other base", "change"])
def test_a_snapshot_that_cannot_be_the_base_leaves_no_baseline(snapshot: str) -> None:
    latest = frame(5, 0.2)
    taken = frame(4)
    if snapshot == "revision":
        taken = frame(3)
        taken.model_revision = 2
    if snapshot == "change":
        taken = change(frame(4), 1)
    mirror = WorldMirror(lambda: wire(taken))
    assert mirror.apply(wire(change(latest, 3, tin=True))) is None
    assert mirror.current is None


def test_a_late_join_without_a_snapshot_waits_for_a_complete_packet() -> None:
    first, second, third = frame(7), frame(11, 0.3), frame(14, 0.3)
    mirror = WorldMirror()
    assert mirror.apply(wire(change(second, 7, tin=True))) is None
    mirror.apply(wire(first))
    assert mirror.apply(wire(change(third, 11, tin=True))) is None
    assert mirror.current is None
    result = mirror.apply(wire(third))
    assert result is not None and body_rows(result)[0, 0] == 0.3


def test_a_stale_packet_cannot_undo_a_gap_and_a_restart_starts_over() -> None:
    initial, stopped = frame(2), frame(7, 0.6)
    mirror = WorldMirror()
    mirror.apply(wire(initial))
    # The change from 5 never arrived.
    assert mirror.apply(wire(change(stopped, 5))) is None
    assert mirror.apply(wire(initial)) is None
    assert mirror.apply(wire(stopped)) is not None
    assert mirror.apply(wire(stopped)) is None
    # A restarted simulator numbers its packets again.
    newer = frame(1, 0.2)
    assert mirror.apply(wire(newer)) is None
    mirror.restart()
    assert mirror.apply(wire(newer)) is not None


def test_a_model_revision_change_needs_a_complete_packet() -> None:
    first, second = frame(1), frame(2)
    second.model_revision = 2
    mirror = WorldMirror()
    mirror.apply(wire(first))
    assert mirror.apply(wire(change(second, 1))) is None


def test_property_changes_replace_the_mirrored_values() -> None:
    hot = observation(CART, "contact", b"\xf5")
    cold = observation(CART, "contact", b"\xf4")
    first, second = frame(1, extra=[hot]), frame(2, extra=[cold])
    mirror = WorldMirror()
    mirror.apply(wire(first))
    result = mirror.apply(wire(change(second, 1, props=[cold])))
    assert result is not None and result.lcm_encode() == second.lcm_encode()


@pytest.mark.parametrize(
    "props,reason",
    [
        ([observation(TIN, "new", b"\x00")], "unknown property"),
        ([observation(TIN, PATH, cbor2.dumps("tin"))] * 2, "duplicate property"),
    ],
)
def test_bad_property_changes_leave_no_partial_frame(
    props: list[CborObservation], reason: str
) -> None:
    mirror = WorldMirror()
    mirror.apply(wire(frame(1)))
    with pytest.raises(ValueError, match=reason):
        mirror.apply(wire(change(frame(2), 1, props=props)))
    assert mirror.current is None


def test_an_unknown_row_never_updates_a_known_baseline() -> None:
    first, second = frame(5), frame(7, 1)
    mirror = WorldMirror()
    mirror.apply(first)
    delta = world_state(
        second, [JOINT + 1], body_rows(second)[:1], [], np.zeros((0, 3)), [], base=5
    )
    with pytest.raises(ValueError, match="unknown row"):
        mirror.apply(wire(delta))
    assert mirror.current is None


def _damaged(damage: str) -> WorldState:
    sample = frame(8)
    rows = body_rows(sample)
    ids, props = [TIN, CART], sample.cbor_observations
    if damage == "duplicate":
        ids = [TIN, TIN]
    if damage == "world":
        ids = [0, CART]
    if damage == "nonfinite":
        rows[0, 0] = float("nan")
    if damage == "quaternion":
        rows[0, 6] = 0
    if damage == "unnamed":
        props = [prop for prop in props if prop.entity_id != CART]
    if damage == "same path":
        props = [*props[:1], observation(CART, PATH, cbor2.dumps("tin")), *props[2:]]
    if damage == "path type":
        props = [*props[:1], observation(CART, PATH, cbor2.dumps(7)), *props[2:]]
    sample = world_state(sample, ids, rows, [JOINT], joint_rows(sample), props)
    if damage == "count":
        sample.joints_length += 1
    if damage == "property count":
        sample.cbor_observations_length += 1
    if damage == "wall":
        sample.timestamp.sec = -1
    if damage == "revision":
        sample.model_revision = 0
    if damage == "base":
        sample.incremental = True
        sample.base_sequence = sample.sequence
    return sample


@pytest.mark.parametrize(
    "damage",
    [
        "duplicate",
        "world",
        "nonfinite",
        "quaternion",
        "unnamed",
        "same path",
        "path type",
        "count",
        "property count",
        "wall",
        "revision",
        "base",
    ],
)
def test_malformed_state_is_rejected(damage: str) -> None:
    with pytest.raises(ValueError):
        WorldMirror().apply(_damaged(damage))


def test_a_row_without_a_path_has_no_name() -> None:
    sample = _damaged("unnamed")
    with pytest.raises(ValueError, match="has no path"):
        body_names(sample)
