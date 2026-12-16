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

"""Page values to typed arguments and back (rpc_codec.py)."""

import base64
from collections import namedtuple
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
import enum
import json
from pathlib import Path
from typing import Any, Literal, NamedTuple, NewType, TypedDict, TypeVar

import cbor2
from cbor2 import CBORTag
import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict, Field
import pytest

from dimos.core.rpc_client import RPCClient
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.msgs.trajectory_msgs.TrajectoryPoint import TrajectoryPoint
from dimos.protocol.encode import cbor as internal_cbor
from dimos.web.relay_bridge.gen_rpc_fixtures import build_vectors, native
from dimos.web.relay_bridge.locate import find_web_dir
from dimos.web.relay_bridge.rpc_codec import WireError, binder, converter, dumps, loads, to_wire

GroupId = NewType("GroupId", str)
Input = TypeVar("Input")
Number = TypeVar("Number", int, float)
Message = TypeVar("Message", bound=Twist)


class Gait(enum.Enum):
    WALK = "walk"
    TROT = "trot"


@dataclass
class Goal:
    x: float
    y: float = 0.0
    tags: list[str] = field(default_factory=list)
    gait: Gait = Gait.WALK
    pose: PoseStamped | None = None
    distance: float = field(init=False, default=0.0)

    def __post_init__(self) -> None:
        self.distance = abs(self.x) + abs(self.y)


class Limits(BaseModel):
    model_config = ConfigDict(arbitrary_types_allowed=True)

    speed: float = Field(default=1.0, gt=0)
    goal: Goal | None = None


class Options(TypedDict, total=False):
    retries: int
    label: str


class Span(NamedTuple):
    start: int
    stop: int


class Handle:
    """Stands for a live object: nothing says how it would travel."""


class Robot:
    """Signatures only: the codec reads them and never calls the methods."""

    def scalars(self, a: int, b: float, c: str, d: bool, e: bytes, f: None = None) -> None: ...

    def unions(self, a: float | None = None, b: int | str = 0, c: list[str] | str = "") -> None: ...

    def choices(self, mode: Literal["fast", "safe", 3], gait: Gait = Gait.WALK) -> None: ...

    def containers(
        self,
        a: list[float],
        b: tuple[int, str],
        c: tuple[int, ...],
        d: dict[str, list[int]],
        e: Mapping[GroupId, float],
        f: set[int],
        g: Sequence[str],
        h: dict[int, str],
    ) -> None: ...

    def records(self, goal: Goal, limits: Limits, options: Options) -> None: ...

    def span(self, span: Span) -> None: ...

    def arrays(
        self, a: np.ndarray, b: NDArray[np.float64], c: Any = None, path: Path | None = None
    ) -> None: ...

    def messages(
        self,
        twist: Twist,
        pose: PoseStamped | None = None,
        joints: JointState | None = None,
        image: Image | None = None,
        trajectory: JointTrajectory | None = None,
    ) -> None: ...

    def live(self, x: int, clients: list[RPCClient] | None = None) -> None: ...

    def variadic(self, *args: int, **kwargs: int) -> None: ...

    def keyword_only(self, a: int, /, b: int, *, c: int = 3) -> None: ...

    def positional_only(self, a: int = 0, b: int = 1, /) -> None: ...

    def unannotated(self, a, b=2) -> None: ...  # type: ignore[no-untyped-def]

    def unresolved(self, a: int, b: "NoSuchType | None" = None) -> None: ...  # type: ignore[name-defined]

    def generic(self, a: Input, b: Number, c: Message) -> None: ...


def call(method: Any, arguments: Any) -> dict[str, Any]:
    """The keyword arguments a page's `arguments` become, through real CBOR."""
    args, kwargs = binder(method)(loads(dumps(arguments)))
    assert args == []
    return kwargs


def test_scalars_keep_their_types() -> None:
    kwargs = call(Robot.scalars, {"a": 3, "b": 2, "c": "x", "d": True, "e": b"\x00\xff", "f": None})
    assert kwargs == {"a": 3, "b": 2.0, "c": "x", "d": True, "e": b"\x00\xff", "f": None}
    assert type(kwargs["b"]) is float


def test_unions_take_the_first_member_that_fits() -> None:
    assert call(Robot.unions, {"a": None, "b": "seven", "c": ["x"]}) == {
        "a": None,
        "b": "seven",
        "c": ["x"],
    }
    assert call(Robot.unions, {"a": 1.5, "b": 7, "c": "x"}) == {"a": 1.5, "b": 7, "c": "x"}


def test_literal_and_enum_come_from_their_values() -> None:
    assert call(Robot.choices, {"mode": 3, "gait": "trot"}) == {"mode": 3, "gait": Gait.TROT}


def test_containers_convert_every_element() -> None:
    kwargs = call(
        Robot.containers,
        {
            "a": [1, 2.5],
            "b": [1, "x"],
            "c": [1, 2, 3],
            "d": {"k": [1, 2]},
            "e": {"arm": 1},
            "f": [1, 1, 2],
            "g": ["a"],
            "h": {"7": "seven"},
        },
    )
    assert kwargs == {
        "a": [1.0, 2.5],
        "b": (1, "x"),
        "c": (1, 2, 3),
        "d": {"k": [1, 2]},
        "e": {"arm": 1.0},
        "f": {1, 2},
        "g": ["a"],
        "h": {7: "seven"},
    }


def test_records_are_built_by_their_own_constructors() -> None:
    kwargs = call(
        Robot.records,
        {
            "goal": {"x": 3, "y": -4, "tags": ["a"], "gait": "trot"},
            "limits": {"speed": 2, "goal": {"x": 1}},
            "options": {"retries": 2},
        },
    )
    assert kwargs["goal"] == Goal(3.0, -4.0, ["a"], Gait.TROT)
    assert kwargs["goal"].distance == 7.0  # __post_init__ ran
    assert kwargs["limits"] == Limits(speed=2.0, goal=Goal(1.0))
    assert kwargs["options"] == {"retries": 2}


def test_arrays_arrive_as_numpy_arrays() -> None:
    matrix = np.arange(6, dtype=np.float32).reshape(2, 3)
    kwargs = call(
        Robot.arrays,
        {
            "a": matrix,
            "b": [1, 2, 3],
            "c": {"free": [1, "form"]},
            "path": "/tmp/map.pgm",
        },
    )
    assert kwargs["a"].dtype == np.float32
    assert kwargs["a"].tolist() == [[0.0, 1.0, 2.0], [3.0, 4.0, 5.0]]
    assert kwargs["b"].dtype == np.float64
    assert kwargs["b"].tolist() == [1.0, 2.0, 3.0]
    assert kwargs["c"] == {"free": [1, "form"]}
    assert kwargs["path"] == Path("/tmp/map.pgm")
    # Bytes are a uint8 array, and a typed array of another dtype is converted.
    kwargs = call(Robot.arrays, {"a": b"\x01\x02", "b": np.array([1, 2], dtype=np.int16)})
    assert kwargs["a"].tolist() == [1, 2]
    assert kwargs["b"].dtype == np.float64


def test_messages_are_built_from_their_lcm_fields() -> None:
    kwargs = call(
        Robot.messages,
        {
            "twist": {"linear": {"x": 0.5}, "angular": {"z": 1}},
            "pose": {
                "header": {"frame_id": "map", "stamp": {"sec": 3}},
                "pose": {"position": {"x": 1, "y": 2}, "orientation": {"w": 1}},
            },
            "joints": {"name": ["a", "b"], "position": np.array([0.5, 1.5])},
            "trajectory": {
                "joint_names": ["a"],
                "points": [{"time_from_start": 1, "positions": [0.5]}],
            },
        },
    )
    assert kwargs["twist"] == Twist([0.5, 0, 0], [0, 0, 1])
    assert type(kwargs["pose"]) is PoseStamped
    assert (kwargs["pose"].frame_id, kwargs["pose"].ts) == ("map", 3.0)
    assert (kwargs["pose"].position.x, kwargs["pose"].position.y) == (1.0, 2.0)
    assert (kwargs["joints"].name, list(kwargs["joints"].position)) == (["a", "b"], [0.5, 1.5])
    trajectory = kwargs["trajectory"]
    assert type(trajectory) is JointTrajectory
    assert type(trajectory.points[0]) is TrajectoryPoint
    assert (trajectory.joint_names, trajectory.points[0].positions) == (["a"], [0.5])


def test_a_result_goes_straight_into_another_call() -> None:
    pixels = np.arange(2 * 3 * 3, dtype=np.uint8).reshape(2, 3, 3)
    image = Image(data=pixels, format=ImageFormat.RGB, frame_id="cam", ts=12.5)
    goal = Goal(1.0, 2.0, ["a"], Gait.TROT, PoseStamped(ts=1.0, frame_id="map", position=[1, 2, 3]))
    trajectory = JointTrajectory([TrajectoryPoint(1.0, [0.5], [0.0])], ["a"], timestamp=2.0)
    # What the page holds after decoding each result.
    page = loads(dumps({"image": image, "goal": goal, "trajectory": trajectory}))
    assert type(page["image"]["data"]) is bytes  # pixels are bytes, a Uint8Array in the page
    assert (page["image"]["height"], page["image"]["width"]) == (2, 3)

    args = binder(Robot.messages)({"twist": {}, **{k: page[k] for k in ("image", "trajectory")}})[1]
    assert args["image"] == image
    assert args["trajectory"].points[0].positions == [0.5]
    back = binder(Robot.records)({"goal": page["goal"], "limits": {}, "options": {}})[1]["goal"]
    assert back == goal


def test_results_are_plain_data() -> None:
    assert to_wire(
        {
            "span": Span(1, 2),
            "limits": Limits(goal=Goal(1.0)),
            "gait": Gait.TROT,
            3: (np.float32(1.5), np.int64(7)),
            "id": GroupId("arm"),
            "path": Path("/tmp/x"),
            "flags": np.array([True, False]),
        }
    ) == {
        "span": {"start": 1, "stop": 2},
        "limits": {
            "speed": 1.0,
            "goal": {"x": 1.0, "y": 0.0, "tags": [], "gait": "walk", "pose": None, "distance": 1.0},
        },
        "gait": "trot",
        "3": [1.5, 7],
        "id": "arm",
        "path": "/tmp/x",
        "flags": b"\x01\x00",
    }
    grid = to_wire(np.zeros((2, 2), dtype=np.int64))
    assert grid == {"shape": [2, 2], "data": CBORTag(79, bytes(32))}
    assert to_wire(np.array([1.5], dtype=">f4")) == CBORTag(85, np.float32(1.5).tobytes())


def test_a_named_tuple_result_can_be_passed_back_by_field() -> None:
    fields = loads(dumps(Span(1, 2)))
    args, kwargs = binder(Robot.span)({"span": fields})
    assert args == []
    assert type(kwargs["span"]) is Span
    assert kwargs["span"] == Span(1, 2)


def test_unannotated_named_tuple_fields_accept_plain_page_values() -> None:
    Pair = namedtuple("Pair", ["name", "value"])
    original = Pair("readings", [2, 3])
    assert converter(Pair)(loads(dumps(original)), "pair") == original


@pytest.mark.parametrize(
    ("method", "arguments", "message"),
    [
        (Robot.scalars, {"a": 1.5}, "a: expected an integer, got a number"),
        (Robot.scalars, {"a": True}, "a: expected an integer, got a boolean"),
        (Robot.scalars, {"a": 1, "b": "2"}, "b: expected a number, got a string"),
        (Robot.scalars, {"a": 1}, "b: missing"),
        (Robot.scalars, {"zzz": 1}, "zzz: not a parameter"),
        (Robot.scalars, [1, 2.0, "c", True, b"", None, 7], "expected at most 6 values, got 7"),
        (Robot.scalars, "abc", "expected an object or a list, got a string"),
        (Robot.unions, {"b": 1.5}, "b: fits no type of the union"),
        (Robot.unions, {"a": "x"}, "a: expected a number, got a string"),
        (Robot.choices, {"mode": "slow"}, "mode: expected one of ['fast', 'safe', 3], got 'slow'"),
        (Robot.choices, {"mode": 3, "gait": "run"}, "gait: expected one of ['walk', 'trot']"),
        (Robot.containers, {"a": [1, "x"]}, "a[1]: expected a number, got a string"),
        (Robot.containers, {"a": [], "b": [1]}, "b: expected a list of 2 items, got a list"),
        (Robot.containers, {"a": [], "b": [1, "x"], "c": [], "d": {"k": [1.5]}}, "d['k'][0]"),
        (Robot.records, {"goal": {"x": 1, "speed": 2}}, "goal: unknown field 'speed'"),
        (Robot.records, {"goal": {"y": 1}}, "goal: "),
        (Robot.records, {"goal": {"x": 1, "tags": [1]}}, "goal.tags[0]: expected a string"),
        (Robot.records, {"goal": {"x": 1}, "limits": {"speed": -1}}, "limits.speed: "),
        (Robot.arrays, {"a": ["x"]}, "a: expected a list of numbers"),
        (Robot.arrays, {"a": {"shape": [5], "data": b"12"}}, "a: cannot reshape"),
        (Robot.messages, {"twist": {"linear": {"x": "fast"}}}, "twist.linear.x: expected a number"),
        (Robot.messages, {"twist": {"lineer": {}}}, "twist: unknown field 'lineer'"),
        (Robot.messages, {"twist": {}, "trajectory": {"points": [{"positions": 1}]}}, "points[0]"),
        (Robot.live, {"x": 1, "clients": [{}]}, "clients[0]: a page cannot send a value of type"),
        (Robot.variadic, {}, "*args and **kwargs cannot be passed from a page"),
    ],
)
def test_a_bad_argument_is_named(method: Any, arguments: Any, message: str) -> None:
    with pytest.raises(WireError) as error:
        binder(method)(loads(dumps(arguments)))
    assert message in str(error.value)


def test_a_live_object_parameter_does_not_block_the_rest() -> None:
    assert call(Robot.live, {"x": 1}) == {"x": 1}


def test_a_type_variable_takes_its_bound_or_constraints() -> None:
    kwargs = call(Robot.generic, {"a": {"any": "thing"}, "b": 2.5, "c": {"linear": {"x": 1}}})
    assert kwargs == {"a": {"any": "thing"}, "b": 2.5, "c": Twist([1, 0, 0], [0, 0, 0])}
    with pytest.raises(WireError, match="b: fits no type of the union"):
        call(Robot.generic, {"a": 1, "b": "two", "c": {}})


def test_positional_only_and_keyword_only_parameters() -> None:
    assert binder(Robot.keyword_only)([1, 2]) == ([1], {"b": 2})
    assert binder(Robot.keyword_only)({"a": 1, "b": 2, "c": 4}) == ([1], {"b": 2, "c": 4})
    with pytest.raises(WireError, match="expected at most 2 values"):
        binder(Robot.keyword_only)([1, 2, 3])
    assert binder(Robot.unannotated)({"a": {"any": [1]}}) == ([], {"a": {"any": [1]}})
    # A default holds the place of a parameter the page left out.
    assert binder(Robot.positional_only)({"b": 2}) == ([0, 2], {})


def test_an_unresolved_annotation_leaves_the_evaluated_ones_alone() -> None:
    assert call(Robot.unresolved, {"a": 1}) == {"a": 1}
    with pytest.raises(WireError, match="a: expected an integer"):
        call(Robot.unresolved, {"a": "one"})
    with pytest.raises(WireError, match="b: its type annotation cannot be resolved"):
        call(Robot.unresolved, {"a": 1, "b": 2})


# Every tag cbor2 or the module RPC codec would turn into an object of the
# payload's choosing: a datetime, a regex, a set, a shared reference, and the
# internal codec's class, function, dataclass and custom-decoder tags.
OBJECT_TAGS = [0, 1, 2, 3, 4, 5, 25, 28, 29, 30, 35, 36, 37, 52, 54, 100, 256, 258, 260, 261]
OBJECT_TAGS += [1004, 43000, 55799, *range(4040, 4061)]


def test_page_data_cannot_name_a_class() -> None:
    # The module RPC codec would import and build this dataclass. Here it is refused.
    internal = internal_cbor.encode(Goal(1.0))
    assert isinstance(internal_cbor.decode(internal), Goal)
    with pytest.raises(WireError):
        loads(internal)
    for tag in OBJECT_TAGS:
        for value in (0, "a+", b"\x00" * 16, [1, 2], ["dimos.web.cockpit:Rpc", {}]):
            with pytest.raises(WireError):
                loads(cbor2.dumps(CBORTag(tag, value)))


def test_only_the_typed_array_tags_decode() -> None:
    accepted = []
    for tag in range(0, 5000):
        try:
            loads(cbor2.dumps(CBORTag(tag, bytes(8))))
        except WireError:
            continue
        accepted.append(tag)
    assert accepted == [64, 69, 70, 71, 72, 77, 78, 79, 85, 86]


@pytest.mark.parametrize(
    "data",
    [
        b"\x81" * 100_000 + b"\x00",  # 100,000 nested lists
        b"\x9f\x01\xff",  # an indefinite-length list
        b"\xa2\x61a\x01\x61a\x02",  # a duplicate map key
        b"\xd8\x55\x43abc",  # a float32 array of three bytes
        b"\xd8\x55\x01",  # a typed array that is not bytes
        b"\x1a\x00",  # truncated
    ],
)
def test_malformed_cbor_is_refused(data: bytes) -> None:
    with pytest.raises(WireError):
        loads(data)


def test_an_unsupported_result_names_its_type() -> None:
    with pytest.raises(WireError, match="Handle cannot be sent to a page"):
        dumps({"handle": Handle()})
    with pytest.raises(WireError, match="does not fit 64 bits"):
        dumps(2**70)
    with pytest.raises(WireError, match="dtype complex128"):
        dumps(np.array([1j]))
    cycle: list[Any] = []
    cycle.append(cycle)
    with pytest.raises(WireError, match="nests too deeply"):
        dumps(cycle)


def test_converters_are_compiled_once() -> None:
    assert converter(list[Goal]) is converter(list[Goal])


def same(a: Any, b: Any) -> bool:
    """Equality that looks into arrays and tells a float from an integer."""
    if isinstance(a, np.ndarray) or isinstance(b, np.ndarray):
        return type(a) is type(b) and a.dtype == b.dtype and a.tolist() == b.tolist()
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(same(x, y) for x, y in zip(a, b, strict=True))
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(same(a[key], b[key]) for key in a)
    return type(a) is type(b) and (a == b or (a != a and b != b))


def test_golden_vectors_match_this_codec() -> None:
    path = find_web_dir() / "shared" / "fixtures" / "rpc_values.json"
    vectors = json.loads(path.read_text())["vectors"]
    assert vectors == build_vectors(), "regenerate with gen_rpc_fixtures"
    for vector in vectors:
        assert same(loads(base64.b64decode(vector["b64"])), native(vector["value"])), vector["name"]
