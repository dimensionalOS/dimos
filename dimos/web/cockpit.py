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

"""Cockpit authoring: panels + layout that compile to a manifest-v1 dict.

Robot blueprints describe their cockpit here and the Cockpit web app (repo
root web/cockpit, not this module) renders whatever the manifest describes:

    unitree_go2_cockpit = autoconnect(
        unitree_go2,
        cockpit(layout=Row(Video("color_image"), Map2D(), shares=[2, 1])),
    )

The manifest dict travels through blueprint kwargs into RelayBridgeModule
(dimos/web/relay_bridge/), which advertises it to the relay. Authoring
errors (unknown streams, conflicting rates, malformed trees) raise at
blueprint definition time, not at robot start.

Import-light on purpose: the panel/layout classes work without the [web]
extra; only cockpit() touches the relay bridge module.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from collections.abc import Callable, Iterator, Mapping, Sequence, Set as AbstractSet
from dataclasses import dataclass, field, replace
import inspect
import json
import math
import sys
from typing import TYPE_CHECKING, Any, ClassVar, Literal

if sys.version_info >= (3, 11):
    from typing import Self
else:
    from typing_extensions import Self

from dimos_lcm.std_msgs import Bool

from dimos.core.introspection.module.info import extract_rpc_info
from dimos.msgs.geometry_msgs.PointStamped import PointStamped
from dimos.msgs.nav_msgs.Path import Path
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.protocol.rpc.spec import ORCHESTRATION_METHODS
from dimos.web.codecs import is_generic_lcm_encoding
from dimos.web.lcm_codec import default_encoding, export_schema, rpc_message_input, schema_class_for
from dimos.web.relay_bridge.manifest import (
    MANIFEST_VERSION,
    MAX_MANIFEST_ID_LEN,
    RESERVED_CHANNEL_PREFIX,
    Delivery,
    Dir,
    Publish,
    parse_manifest,
)

if TYPE_CHECKING:
    from dimos.core.coordination.blueprints import Blueprint


def _check_stream(name: str, value: str) -> None:
    if not isinstance(value, str) or not value:
        raise ValueError(f"{name} must be a non-empty stream name, got {value!r}")


def _check_rate(name: str, value: float) -> None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a number, got {value!r}")
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be a positive finite number, got {value!r}")


class _FrozenDict(dict[str, Any]):
    """Read-only dict for Channel.params: a frozen dataclass must not leak a
    mutable mapping whose edits would change what a later cockpit() emits.
    A dict subclass (not mappingproxy) so it stays json.dumps-able and
    copyable: __reduce__ serves copy.deepcopy (blueprint config values are
    deep-copied before deployment), cbor_encode the worker pipe."""

    def __reduce__(self) -> tuple[Any, ...]:
        return (_FrozenDict, (dict(self),))

    def cbor_encode(self) -> dict[str, Any]:
        return dict(self)

    @classmethod
    def cbor_decode(cls, data: dict[str, Any]) -> _FrozenDict:
        return cls(data)

    def __setitem__(self, key: str, value: Any) -> None:
        raise TypeError("Channel params are immutable")

    def __delitem__(self, key: str) -> None:
        raise TypeError("Channel params are immutable")

    # dict.__ior__ mutates at the C level (bypassing update()), so it must be
    # blocked too; deliberately breaking the in-place contract is the whole
    # point here, which typeshed's dict overloads cannot express.
    def __ior__(self, other: Any) -> Self:  # type: ignore[override, misc]
        raise TypeError("Channel params are immutable")

    def clear(self) -> None:
        raise TypeError("Channel params are immutable")

    def pop(self, key: str, default: Any = None) -> Any:
        raise TypeError("Channel params are immutable")

    def popitem(self) -> tuple[str, Any]:
        raise TypeError("Channel params are immutable")

    def setdefault(self, key: str, default: Any = None) -> Any:
        raise TypeError("Channel params are immutable")

    def update(self, *args: Any, **kwargs: Any) -> None:
        raise TypeError("Channel params are immutable")


def _freeze_params(value: Any) -> Any:
    """Recursively immutable copy: dicts freeze, lists become tuples."""
    if isinstance(value, Mapping):
        return _FrozenDict({key: _freeze_params(item) for key, item in value.items()})
    if isinstance(value, (list, tuple)):
        return tuple(_freeze_params(item) for item in value)
    return value


def _thaw_params(value: Any) -> Any:
    """Plain-JSON deep copy of frozen params (manifests and runtime specs
    carry ordinary dicts/lists, and pinned manifests compare with ==)."""
    if isinstance(value, Mapping):
        return {key: _thaw_params(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_thaw_params(item) for item in value]
    return value


@dataclass(frozen=True)
class ChannelRequest:
    """One stream a panel needs advertised.

    The extension point for new panel types (chat, teleop, stats):
    a panel returns its requests from _channel_requests(), and the request
    order defines the panel's channel slot order in the manifest.
    """

    stream: str
    dir: Dir
    encoding: str
    max_hz: float
    params: Mapping[str, Any] = field(default_factory=dict)
    delivery: Delivery = field(default="reliable", kw_only=True)
    publish: Publish = field(default="none", kw_only=True)
    required_scope: str | None = field(default=None, kw_only=True)


@dataclass(frozen=True)
class Channel:
    """One explicitly exposed robot<->browser channel (Web SDK authoring).

    Declares a stream for custom frontends without requiring a cockpit
    panel; pass a sequence of these to cockpit(channels=[...]). A channel
    naming a stream some panel also requests merges with it: dir, encoding,
    delivery, and params must agree exactly, max_hz takes the max.

    `encoding` names a codec: a registered @web_encoder (dimos.web.codecs)
    whose message type must match `message_type`, the generic "json.v1" for
    JSON-shaped types and dataclasses (rx) / JSON scalars, lists and dicts
    (tx decode), or `<msg_name>.lcm.v1` for rx DimOS messages with a
    dimos_lcm schema (the frame is `lcm_encode()`, the schema rides
    params["lcm"]). None picks the default: `<msg_name>.lcm.v1` for rx
    DimOS messages, "json.v1" otherwise.

    A dir="tx" channel is a generic browser publish input: it must declare
    publish="shared" (any authorized viewer may publish; the bridge decodes
    with the registered @web_decoder and publishes on a generated Out port).
    publish="none" tx streams stay reserved for specialized protocol paths
    (the teleop panel); publish="exclusive" arrives with the lease ticket
    (W8). `required_scope` names the operator scope a remote relay demands
    (the local relay never checks scopes).

    rx channels are sampled at max_hz. `paced` spaces sends instead (event
    streams: a burst crosses complete and in order); `resend_on_subscribe`
    replays the last message when the first viewer subscribes (state streams).
    """

    stream: str
    message_type: type[Any]
    dir: Dir = field(default="rx", kw_only=True)
    encoding: str | None = field(default=None, kw_only=True)
    delivery: Delivery = field(default="reliable", kw_only=True)
    max_hz: float = field(default=10.0, kw_only=True)
    params: Mapping[str, Any] | None = field(default=None, kw_only=True)
    publish: Literal["none", "shared", "exclusive"] = field(default="none", kw_only=True)
    required_scope: str | None = field(default=None, kw_only=True)
    paced: bool = field(default=False, kw_only=True)
    resend_on_subscribe: bool = field(default=False, kw_only=True)

    def __post_init__(self) -> None:
        _check_stream("stream", self.stream)
        if len(self.stream) > MAX_MANIFEST_ID_LEN:
            raise ValueError(
                f"stream id {self.stream!r} is longer than {MAX_MANIFEST_ID_LEN} chars"
            )
        if self.stream.startswith(RESERVED_CHANNEL_PREFIX):
            raise ValueError(
                f"stream id {self.stream!r} is invalid: ids beginning with "
                f"{RESERVED_CHANNEL_PREFIX!r} are reserved for protocol control"
            )
        if not isinstance(self.message_type, type):
            raise TypeError(f"message_type must be a class, got {self.message_type!r}")
        if self.dir not in ("rx", "tx"):
            raise ValueError(f"dir must be 'rx' or 'tx', got {self.dir!r}")
        if self.encoding is None:
            object.__setattr__(self, "encoding", default_encoding(self.message_type, self.dir))
        if not isinstance(self.encoding, str) or not 1 <= len(self.encoding) <= MAX_MANIFEST_ID_LEN:
            raise ValueError(
                f"encoding must be 1..{MAX_MANIFEST_ID_LEN} chars, got {self.encoding!r}"
            )
        if self.delivery not in ("latest", "reliable"):
            raise ValueError(f"delivery must be 'latest' or 'reliable', got {self.delivery!r}")
        _check_rate("max_hz", self.max_hz)
        if self.publish not in ("none", "shared", "exclusive"):
            raise ValueError(
                f"publish must be 'none', 'shared', or 'exclusive', got {self.publish!r}"
            )
        if self.publish == "exclusive":
            raise ValueError(
                "publish='exclusive' channels are enabled by the exclusive publisher "
                "lease ticket (W8); use publish='shared' for interleavable input"
            )
        if self.dir == "rx" and self.publish != "none":
            raise ValueError("rx channels must use publish='none'")
        if self.dir == "tx" and self.publish == "none":
            raise ValueError(
                'dir="tx" channels must declare publish="shared": publish="none" tx '
                "streams are reserved for specialized protocol paths (the teleop panel)"
            )
        if self.publish != "none" and self.delivery != "reliable":
            raise ValueError(
                f"publish channels must use delivery='reliable', got {self.delivery!r}"
            )
        if self.required_scope is not None:
            if self.publish == "none":
                raise ValueError("required_scope needs a publish policy (publish='shared')")
            if (
                not isinstance(self.required_scope, str)
                or not 1 <= len(self.required_scope) <= MAX_MANIFEST_ID_LEN
            ):
                raise ValueError(
                    f"required_scope must be 1..{MAX_MANIFEST_ID_LEN} chars, "
                    f"got {self.required_scope!r}"
                )
        for name in ("paced", "resend_on_subscribe"):
            flag = getattr(self, name)
            if not isinstance(flag, bool):
                raise ValueError(f"{name} must be a bool, got {flag!r}")
            if flag and self.dir != "rx":
                raise ValueError(f"{name} applies to rx channels only")
        if self.params is not None and not isinstance(self.params, Mapping):
            raise ValueError(f"params must be a mapping or None, got {self.params!r}")
        params = {} if self.params is None else dict(self.params)
        if any(not isinstance(key, str) for key in params):
            raise ValueError("params keys must be strings")
        try:
            # Params ride the manifest verbatim; non-JSON values (bytes,
            # arrays) and non-finite numbers must fail at authoring, not at
            # manifest parse or on the wire.
            json.dumps(params, allow_nan=False)
        except (TypeError, ValueError) as e:
            raise ValueError(f"params must be JSON-shaped: {e}") from e
        object.__setattr__(self, "params", _freeze_params(params))


def _request_of(channel: Channel) -> ChannelRequest:
    """The manifest request a declaration compiles to."""
    assert channel.encoding is not None  # resolved in __post_init__
    # Deep plain copy: the manifest and specs must not alias the (frozen)
    # authoring record's nested values.
    params = _thaw_params(channel.params or {})
    if is_generic_lcm_encoding(channel.encoding):
        if "lcm" in params:
            raise ValueError("params key 'lcm' is reserved for the LCM schema")
        params["lcm"] = export_schema(schema_class_for(channel.message_type))
    return ChannelRequest(
        channel.stream,
        channel.dir,
        channel.encoding,
        channel.max_hz,
        params,
        delivery=channel.delivery,
        publish=channel.publish,
        required_scope=channel.required_scope,
    )


class Panel(ABC):
    """Base for cockpit panels. `kind` is the Cockpit component registry
    key; `title` "" means untitled (the panel frame falls back to the panel
    id)."""

    kind: ClassVar[str]
    title: str

    @abstractmethod
    def _channel_requests(self) -> tuple[ChannelRequest, ...]: ...

    def _channels(self) -> tuple[Channel, ...]:
        """Declarations for the panel's non-built-in streams (typed like an
        explicit cockpit(channels=[...]) entry, so cockpit() generates the
        bridge ports)."""
        return ()

    def _panel_params(self) -> dict[str, Any]:
        return {}

    def _bound_streams(self, *names: str) -> dict[str, str]:
        """Validate and return the optional stream bindings that are set."""
        bound: dict[str, str] = {}
        for name in names:
            stream = getattr(self, name)
            if stream is not None:
                _check_stream(name, stream)
                bound[name] = stream
        return bound


@dataclass(frozen=True)
class Video(Panel):
    """JPEG video feed of one image stream."""

    kind: ClassVar[str] = "video"
    stream: str = "color_image"
    max_hz: float = field(default=30.0, kw_only=True)
    quality: int = field(default=75, kw_only=True)
    title: str = field(default="", kw_only=True)

    def __post_init__(self) -> None:
        _check_stream("stream", self.stream)
        _check_rate("max_hz", self.max_hz)
        if (
            isinstance(self.quality, bool)
            or not isinstance(self.quality, int)
            or not 0 <= self.quality <= 100
        ):
            raise ValueError(f"quality must be an int in 0..100, got {self.quality!r}")

    def _channel_requests(self) -> tuple[ChannelRequest, ...]:
        return (
            ChannelRequest(
                self.stream,
                "rx",
                "jpeg.v1",
                self.max_hz,
                {"quality": self.quality},
                delivery="latest",
            ),
        )


def _goal_channel(stream: str) -> Channel:
    return Channel(
        stream,
        PointStamped,
        dir="tx",
        encoding="point.json.v1",
        publish="shared",
        max_hz=5.0,
    )


def _path_channel(stream: str) -> Channel:
    # Sampling can drop the final path or clear in a planner burst.
    return Channel(
        stream,
        Path,
        encoding="path.json.v1",
        delivery="latest",
        max_hz=10.0,
        paced=True,
        resend_on_subscribe=True,
    )


@dataclass(frozen=True)
class Map2D(Panel):
    """2D costmap with optional pose and path overlays.

    `click` publishes PointStamped goals; `stop` publishes Bool cancellation
    requests while a path is active, regardless of who set the goal.
    """

    kind: ClassVar[str] = "map2d"
    costmap: str = "global_costmap"
    pose: str | None = "odom"
    path: str | None = field(default=None, kw_only=True)
    click: str | None = field(default=None, kw_only=True)
    stop: str | None = field(default=None, kw_only=True)
    costmap_hz: float = field(default=5.0, kw_only=True)
    pose_hz: float = field(default=20.0, kw_only=True)
    title: str = field(default="", kw_only=True)

    def __post_init__(self) -> None:
        _check_stream("costmap", self.costmap)
        self._bound_streams("pose", "path", "click", "stop")
        _check_rate("costmap_hz", self.costmap_hz)
        _check_rate("pose_hz", self.pose_hz)

    def _channels(self) -> tuple[Channel, ...]:
        channels = []
        if self.path is not None:
            channels.append(_path_channel(self.path))
        if self.click is not None:
            channels.append(_goal_channel(self.click))
        if self.stop is not None:
            channels.append(
                Channel(
                    self.stop, Bool, dir="tx", encoding="bool.json.v1", publish="shared", max_hz=5.0
                )
            )
        return tuple(channels)

    def _panel_params(self) -> dict[str, Any]:
        # Keep the existing costmap/pose slots compatible with older viewers.
        return self._bound_streams("path", "click", "stop")

    def _channel_requests(self) -> tuple[ChannelRequest, ...]:
        requests = [
            ChannelRequest(
                self.costmap, "rx", "costmap.zlib.v1", self.costmap_hz, delivery="latest"
            )
        ]
        if self.pose is not None:
            requests.append(ChannelRequest(self.pose, "rx", "pose.json.v1", self.pose_hz))
        return tuple(requests)


@dataclass(frozen=True)
class Map3D(Panel):
    """3D voxel map: a PointCloud2 stream (the mapper's global map by
    default) voxelized at `res` and drawn as points, with the pose marker.

    `click` publishes PointStamped goals at the clicked voxel's x/y or the
    click ray's intersection with the z=0 ground plane. `path` overlays the
    planner's 2D route on that plane.
    """

    kind: ClassVar[str] = "map3d"
    cloud: str = "global_map"
    pose: str | None = "odom"
    path: str | None = field(default=None, kw_only=True)
    click: str | None = field(default=None, kw_only=True)
    res: float = field(default=0.05, kw_only=True)
    max_hz: float = field(default=1.0, kw_only=True)
    pose_hz: float = field(default=20.0, kw_only=True)
    title: str = field(default="", kw_only=True)

    def __post_init__(self) -> None:
        _check_stream("cloud", self.cloud)
        self._bound_streams("pose", "path", "click")
        _check_rate("res", self.res)
        _check_rate("max_hz", self.max_hz)
        _check_rate("pose_hz", self.pose_hz)

    def _channels(self) -> tuple[Channel, ...]:
        # Not a built-in bridge port, so the panel declares it (like Map2D's
        # path) and cockpit() generates the typed port. A late viewer gets the
        # last full map through the resend.
        channels = [
            Channel(
                self.cloud,
                PointCloud2,
                encoding="voxels.zlib.v1",
                delivery="latest",
                max_hz=self.max_hz,
                params={"res": self.res},
                resend_on_subscribe=True,
            ),
        ]
        if self.path is not None:
            channels.append(_path_channel(self.path))
        if self.click is not None:
            channels.append(_goal_channel(self.click))
        return tuple(channels)

    def _panel_params(self) -> dict[str, Any]:
        return self._bound_streams("path", "click")

    def _channel_requests(self) -> tuple[ChannelRequest, ...]:
        requests = [
            ChannelRequest(
                self.cloud,
                "rx",
                "voxels.zlib.v1",
                self.max_hz,
                {"res": self.res},
                delivery="latest",
            )
        ]
        if self.pose is not None:
            requests.append(ChannelRequest(self.pose, "rx", "pose.json.v1", self.pose_hz))
        return tuple(requests)


@dataclass(frozen=True)
class Teleop(Panel):
    """Keyboard teleop: twist datagrams on one tx stream (WASD drive, Q/E
    strafe, Shift boost, Space e-stop; click the panel to arm).

    All params ride the tx channel in the manifest: the Cockpit machine
    reads speeds and cadence from there, the bridge reads watchdog_ms (its
    deadman window) and clamps incoming twists to max * boost.
    """

    kind: ClassVar[str] = "teleop"
    stream: str = "tele_cmd_vel"
    max_linear: float = field(default=0.8, kw_only=True)
    max_angular: float = field(default=1.0, kw_only=True)
    boost: float = field(default=2.0, kw_only=True)
    publish_hz: float = field(default=15.0, kw_only=True)
    watchdog_ms: float = field(default=300.0, kw_only=True)
    title: str = field(default="", kw_only=True)

    def __post_init__(self) -> None:
        _check_stream("stream", self.stream)
        _check_rate("max_linear", self.max_linear)
        _check_rate("max_angular", self.max_angular)
        _check_rate("boost", self.boost)
        _check_rate("publish_hz", self.publish_hz)
        _check_rate("watchdog_ms", self.watchdog_ms)

    def _channel_requests(self) -> tuple[ChannelRequest, ...]:
        return (
            ChannelRequest(
                self.stream,
                "tx",
                "twist.json.v1",
                self.publish_hz,
                {
                    "maxLinear": self.max_linear,
                    "maxAngular": self.max_angular,
                    "boost": self.boost,
                    "watchdogMs": self.watchdog_ms,
                },
                delivery="latest",
            ),
        )


@dataclass(frozen=True)
class Chat(Panel):
    """Agent conversation: the humancli contract as a panel. Typed text
    goes out on `input` (Agent.human_input); the LangChain transcript
    comes back on `messages` (Agent.agent, one chat.json.v1 frame per
    message, none dropped) and `idle` (Agent.agent_idle) drives the
    thinking spinner. The composer's push-to-talk mic ships recordings as
    audio.json.v1 chunks on `audio` (VoiceInput.audio_in); the transcript
    joins the conversation like typed text. A grid panel next to video/map;
    works as a page too.
    """

    kind: ClassVar[str] = "chat"
    input: str = "human_input"
    messages: str = "agent"
    idle: str = "agent_idle"
    audio: str = "audio_in"
    title: str = field(default="", kw_only=True)

    def __post_init__(self) -> None:
        _check_stream("input", self.input)
        _check_stream("messages", self.messages)
        _check_stream("idle", self.idle)
        _check_stream("audio", self.audio)

    def _channels(self) -> tuple[Channel, ...]:
        # Inline on purpose: langchain-core belongs to the optional [agents]
        # extra, so only a Chat panel pays for it; the codec module imports
        # register chat.json.v1 and audio.json.v1 for cockpit()'s codec
        # resolution.
        from langchain_core.messages import BaseMessage

        from dimos.web.relay_bridge import chat_codec  # noqa: F401
        from dimos.web.relay_bridge.audio_codec import AudioChunk

        return (
            Channel(
                self.input, str, dir="tx", encoding="text.json.v1", publish="shared", max_hz=5.0
            ),
            # Every agent message and idle flip must reach the viewer: paced,
            # not sampled.
            Channel(self.messages, BaseMessage, encoding="chat.json.v1", max_hz=20.0, paced=True),
            Channel(self.idle, bool, delivery="latest", max_hz=20.0, paced=True),
            Channel(
                self.audio,
                AudioChunk,
                dir="tx",
                encoding="audio.json.v1",
                publish="shared",
                max_hz=20.0,
            ),
        )

    def _channel_requests(self) -> tuple[ChannelRequest, ...]:
        return tuple(_request_of(channel) for channel in self._channels())


@dataclass(frozen=True)
class Stats(Panel):
    """dtop as a page: per-process CPU, memory, thread, fd and child stats
    of the running system, one row per worker. The bridge subscribes the
    resource monitor's /resource_stats topic (dimos/core/resource_monitor/,
    a plain dict at 1 Hz; the monitor publishes nowhere else) and
    re-encodes it as stats.json.v1. Meant for `pages=`; works in the grid
    too. The monitor runs only under GlobalConfig.dtop, so cockpit()
    switches that on whenever a Stats panel is present (a page that stays
    empty unless you remember a flag is a trap); `--no-dtop` still wins.
    """

    kind: ClassVar[str] = "stats"
    title: str = field(default="Stats", kw_only=True)

    def _channels(self) -> tuple[Channel, ...]:
        # A 1 Hz producer through the bridge's sampling gate at exactly 1 Hz
        # would lose every arrival that lands a hair early; 2 Hz passes it
        # losslessly without pacing.
        return (
            Channel(
                "resource_stats", dict, encoding="stats.json.v1", delivery="latest", max_hz=2.0
            ),
        )

    def _channel_requests(self) -> tuple[ChannelRequest, ...]:
        return tuple(_request_of(channel) for channel in self._channels())


class _Split:
    """Base for Row/Col: children plus optional flex shares."""

    def __init__(self, *children: Panel | _Split, shares: Sequence[float] | None = None) -> None:
        if not children:
            raise ValueError(f"{type(self).__name__} needs at least one child")
        for child in children:
            if not isinstance(child, (Panel, _Split)):
                raise ValueError(
                    f"{type(self).__name__} children must be panels or Row/Col, got {child!r}"
                )
        checked: tuple[float, ...] | None = None
        if shares is not None:
            checked = tuple(shares)
            if len(checked) != len(children):
                raise ValueError(
                    f"shares needs one entry per child, got {len(checked)} for "
                    f"{len(children)} children"
                )
            for share in checked:
                _check_rate("share", share)
        self.children = children
        self.shares = checked


class Row(_Split):
    """Horizontal split; absent shares mean an equal split."""


class Col(_Split):
    """Vertical split; absent shares mean an equal split."""


def _panels(node: Any) -> Iterator[Panel]:
    """Panels of a layout tree or a pages sequence, depth-first. Anything
    else is skipped here and rejected by build_manifest_data."""
    if isinstance(node, Panel):
        yield node
    elif isinstance(node, _Split):
        for child in node.children:
            yield from _panels(child)
    elif isinstance(node, (list, tuple)):
        for child in node:
            yield from _panels(child)


def _default_preset() -> Row:
    """The no-layout cockpit: video left (2/3); costmap+pose over teleop
    right (1/3)."""
    return Row(
        Video("color_image"),
        Col(Map2D(costmap="global_costmap", pose="odom"), Teleop(), shares=[3, 1]),
        shares=[2, 1],
    )


def build_manifest_data(
    layout: Panel | Row | Col | None,
    pages: Sequence[Panel],
    *,
    registry: Mapping[str, tuple[str, str]],
    tx_streams: AbstractSet[str],
    tx_registry: Mapping[str, tuple[str, str]] | None = None,
    channels: Sequence[ChannelRequest] = (),
    extra_channels: Sequence[ChannelRequest] = (),
) -> dict[str, Any]:
    """Compile a layout tree + pages + explicit channels into a manifest-v1
    dict.

    Shared by cockpit() and the bridge's availability-driven default
    manifest (default_manifest in relay_bridge/config.py). `registry` and
    `tx_registry` map built-in stream name -> (encoding, delivery) in
    advertisement order (the bridge's BUILTIN_CHANNELS/TX_CHANNELS tables);
    tx_streams are the module's typed Out names. Panel ids are p0..pN in
    tree order (layout depth-first, then pages).

    Panel requests and `channels` (cockpit(channels=...) declarations) run
    through one merge: dir, encoding, delivery, and params must agree,
    max_hz takes the max. An rx stream outside `registry` is legal only when
    `channels` declares it (the caller resolves its codec and port type).
    `extra_channels` are advertised channel-only unless something already
    requested the stream.

    Advertisement order: rx built-ins in registry order, then rx customs in
    first-declaration order, then tx in tx_registry order, then declared
    publish tx channels in first-declaration order - so manifests without
    custom channels keep their historical channel order.
    """
    tx_registry = {} if tx_registry is None else tx_registry
    merged: dict[str, ChannelRequest] = {}
    panels_out: list[dict[str, Any]] = []

    def merge(request: ChannelRequest) -> None:
        previous = merged.get(request.stream)
        if previous is None:
            merged[request.stream] = request
            return
        same = (
            previous.dir,
            previous.encoding,
            previous.delivery,
            dict(previous.params),
            previous.publish,
            previous.required_scope,
        ) == (
            request.dir,
            request.encoding,
            request.delivery,
            dict(request.params),
            request.publish,
            request.required_scope,
        )
        if not same:
            raise ValueError(
                f"conflicting requirements for stream {request.stream!r}: "
                f"{previous!r} vs {request!r}"
            )
        if request.max_hz > previous.max_hz:
            merged[request.stream] = replace(previous, max_hz=request.max_hz)

    def add_panel(panel: Panel) -> str:
        panel_id = f"p{len(panels_out)}"
        for channel in panel._channels():
            merge(_request_of(channel))
        requests = panel._channel_requests()
        for request in requests:
            merge(request)
        panels_out.append(
            {
                "id": panel_id,
                "kind": panel.kind,
                "title": panel.title,
                "channels": [request.stream for request in requests],
                "params": panel._panel_params(),
            }
        )
        return panel_id

    def emit(node: Panel | _Split) -> Any:
        if isinstance(node, _Split):
            out: dict[str, Any] = {
                "row" if isinstance(node, Row) else "col": [emit(child) for child in node.children]
            }
            if node.shares is not None:
                out["shares"] = list(node.shares)
            return out
        if isinstance(node, Panel):
            return add_panel(node)
        raise ValueError(f"layout must be a panel or Row/Col, got {node!r}")

    layout_node = None if layout is None else emit(layout)
    page_ids = []
    for page in pages:
        if not isinstance(page, Panel):
            raise ValueError(f"pages entries must be panels, got {page!r}")
        page_ids.append(add_panel(page))

    for request in channels:
        merge(request)

    declared = {request.stream for request in channels}
    for stream, request in merged.items():
        if request.dir == "rx":
            if stream in registry:
                expected_encoding, expected_delivery = registry[stream]
                if expected_encoding != request.encoding:
                    raise ValueError(
                        f"stream {stream!r} encodes {expected_encoding}, not {request.encoding} "
                        f"(wrong panel type for this stream?)"
                    )
                if expected_delivery != request.delivery:
                    raise ValueError(
                        f"stream {stream!r} delivers {expected_delivery}, not {request.delivery}"
                    )
            elif stream not in declared:
                raise ValueError(
                    f"unknown stream {stream!r}; this robot bridge supports: "
                    f"{', '.join(sorted(set(registry) | declared))}"
                )
        elif request.publish != "none":
            # Generic-publish channels are declaration-driven: cockpit()
            # generates their Out port and resolves their decoder, so the
            # static tx tables have nothing to cross-check.
            if stream not in declared:
                raise ValueError(
                    f"unknown publish stream {stream!r}; declare it in cockpit(channels=[...])"
                )
        else:
            if stream not in tx_streams:
                raise ValueError(
                    f"unknown tx stream {stream!r}; this robot bridge has no matching "
                    f"output stream (outputs: {sorted(tx_streams) or 'none'})"
                )
            expected = tx_registry.get(stream)
            if expected is None:
                raise ValueError(
                    f"tx stream {stream!r} has no channel-table entry; this bridge "
                    f"sends: {sorted(tx_registry) or 'none'}"
                )
            if expected[0] != request.encoding:
                raise ValueError(
                    f"stream {stream!r} encodes {expected[0]}, not {request.encoding} "
                    f"(wrong panel type for this stream?)"
                )
            if expected[1] != request.delivery:
                raise ValueError(
                    f"stream {stream!r} delivers {expected[1]}, not {request.delivery}"
                )

    for request in extra_channels:
        if request.stream not in merged:
            merged[request.stream] = request

    ordered = [merged[stream] for stream in registry if stream in merged]
    ordered += [
        request
        for stream, request in merged.items()
        if request.dir == "rx" and stream not in registry
    ]
    ordered += [merged[stream] for stream in tx_registry if stream in merged]
    ordered += [
        request
        for stream, request in merged.items()
        if request.dir == "tx" and stream not in tx_registry
    ]
    # Fully explicit (normalized) emission, publish/requiredScope included:
    # parse_manifest(emitted).model_dump() == emitted must hold (idempotence),
    # and plain model_dump() always carries every field.
    return {
        "version": MANIFEST_VERSION,
        "channels": [
            {
                "ch": request.stream,
                "dir": request.dir,
                "encoding": request.encoding,
                "delivery": request.delivery,
                "maxHz": request.max_hz,
                "params": dict(request.params),
                "publish": request.publish,
                "requiredScope": request.required_scope,
            }
            for request in ordered
        ],
        "rpcs": [],
        "panels": panels_out,
        "layout": layout_node,
        "pages": page_ids,
    }


@dataclass(frozen=True)
class Rpc:
    """Expose a public module method under its deployed instance name."""

    method: Callable[..., Any]
    instance: str | None = None
    id: str = field(init=False)
    defining_method: str = field(init=False)
    descriptor: dict[str, Any] = field(init=False, repr=False)

    def __post_init__(self) -> None:
        name = getattr(self.method, "__name__", "")
        owner, _, _ = getattr(self.method, "__qualname__", "").rpartition(".")
        if (
            not owner
            or owner.endswith("<locals>")
            or not getattr(self.method, "__rpc__", False)
            or name.startswith("_")
            or name in ORCHESTRATION_METHODS
        ):
            raise ValueError(f"{self.method!r} must be a public module RPC")
        if self.instance is not None and (not isinstance(self.instance, str) or not self.instance):
            raise ValueError(f"{owner}.{name}: expected a nonempty instance name")
        cls: Any = sys.modules.get(self.method.__module__)
        for part in owner.split("."):
            cls = getattr(cls, part, None)
        skip_receiver = None
        if cls is not None:
            member = getattr(cls, name, None)
            if getattr(member, "__func__", member) is not getattr(
                self.method, "__func__", self.method
            ):
                raise ValueError(f"{owner}.{name} is not the declared implementation")
            skip_receiver = inspect.isfunction(
                inspect.getattr_static(cls, name)
            ) and not inspect.ismethod(self.method)
        instance = self.instance or owner.rsplit(".", 1)[-1]
        public_id = f"{instance}.{name}"
        info = extract_rpc_info(self.method, skip_receiver=skip_receiver)
        params: list[dict[str, Any]] = []
        for param in info.params:
            required = param.default is None and param.kind not in ("VAR_POSITIONAL", "VAR_KEYWORD")
            if required and param.kind == "POSITIONAL_ONLY":
                raise ValueError(f"{public_id}: {param.name} must accept named arguments")
            wire: dict[str, Any] = {
                "name": param.name,
                "type": param.type_name,
                "kind": param.kind,
                "required": required,
            }
            message = rpc_message_input(param.annotation)
            if message is not None:
                wire["message"] = message
            params.append(wire)
        object.__setattr__(self, "id", public_id)
        object.__setattr__(self, "defining_method", info.defining_method)
        object.__setattr__(
            self, "descriptor", {"id": public_id, "params": params, "returnType": info.return_type}
        )


def cockpit(
    layout: Panel | Row | Col | None = None,
    pages: Sequence[Panel] = (),
    channels: Sequence[Channel] = (),
    rpcs: Sequence[Rpc] = (),
) -> Blueprint:
    """Cockpit blueprint for the given layout (default: `_default_preset`)
    plus explicitly exposed channels.

    Walks the tree, merges panel requests with the `channels` declarations,
    compiles the manifest, validates it eagerly, resolves every rx channel's
    encoder and every publish tx channel's decoder, and returns a relay
    bridge blueprint carrying it all; compose onto a robot with
    `autoconnect(robot_blueprint, cockpit(...))`. Channels whose stream is
    not a built-in bridge port get a generated RelayBridgeModule subclass
    with matching typed ports (In for rx, Out for publish tx, autoconnected
    by name + message type). Streams whose producer never publishes are
    still advertised: their panels show "waiting for data" (no runtime
    stream probing).

    The default preset layout applies only when neither a layout nor
    channels are given; cockpit(channels=[...]) alone compiles with no
    panels and no layout.
    """
    declared: dict[str, Channel] = {}
    for entry in channels:
        if not isinstance(entry, Channel):
            raise ValueError(f"channels entries must be Channel, got {entry!r}")
        if entry.stream in declared:
            raise ValueError(f"duplicate channel declaration for stream {entry.stream!r}")
        declared[entry.stream] = entry
    try:
        from dimos.web.relay_bridge.channels import (
            BUILTIN_CHANNELS,
            TX_CHANNELS,
            RuntimeChannelSpec,
        )
        from dimos.web.relay_bridge.dynamic import DynamicPortSpec, make_relay_bridge_class
        from dimos.web.relay_bridge.relay_bridge_module import RelayBridgeModule
    except ImportError as e:
        raise RuntimeError(
            "the cockpit blueprint needs the web extra: `uv sync --extra web --inexact`"
        ) from e
    from dimos.web.codecs import resolve_decoder, resolve_encoder

    layout = _default_preset() if layout is None and not declared and not rpcs else layout
    # Explicit declarations must agree with the panel; build_manifest_data
    # checks the wire requirements. Bridge flags are combined below.
    panel_channels = [
        channel
        for panel in (*_panels(layout), *_panels(tuple(pages)))
        for channel in panel._channels()
    ]
    for channel in panel_channels:
        previous = declared.setdefault(channel.stream, channel)
        if previous.message_type is not channel.message_type:
            raise ValueError(
                f"conflicting declarations for stream {channel.stream!r}: "
                f"{previous!r} vs {channel!r}"
            )
    paced = {c.stream for c in (*channels, *panel_channels) if c.paced}
    resend = {c.stream for c in (*channels, *panel_channels) if c.resend_on_subscribe}

    requests: list[ChannelRequest] = []
    for channel in declared.values():
        try:
            requests.append(_request_of(channel))
        except ValueError as e:
            raise ValueError(f"channel {channel.stream!r}: {e}") from e

    atom = RelayBridgeModule.blueprint().blueprints[0]
    port_types = {s.name: s.type for s in atom.streams}
    builtin_by_ch = {b.ch: b for b in BUILTIN_CHANNELS}
    data = build_manifest_data(
        layout,
        tuple(pages),
        registry={b.ch: (b.encoding, b.delivery) for b in BUILTIN_CHANNELS},
        tx_streams={s.name for s in atom.streams if s.direction == "out"},
        tx_registry={ch: (encoding, delivery) for ch, encoding, delivery in TX_CHANNELS},
        channels=tuple(requests),
    )
    # The domain parser is the authority; authoring bugs must fail at
    # blueprint definition time, not at robot start.
    if not all(isinstance(rpc, Rpc) for rpc in rpcs):
        raise ValueError("rpcs must contain Rpc(method) declarations")
    data["rpcs"] = [rpc.descriptor for rpc in rpcs]
    parse_manifest(data)

    specs: list[RuntimeChannelSpec] = []
    ports: list[DynamicPortSpec] = []
    for wire in data["channels"]:
        ch = wire["ch"]
        explicit = declared.get(ch)
        if wire["dir"] != "rx":
            if wire["publish"] == "none":
                continue  # specialized tx (teleop): no runtime spec, no decoder
            assert explicit is not None  # build_manifest_data rejected the rest
            ports.append(DynamicPortSpec(ch, explicit.message_type, "tx"))
            try:
                decoder = resolve_decoder(wire["encoding"], explicit.message_type)
            except ValueError as e:
                raise ValueError(f"channel {ch!r}: {e}") from e
            specs.append(
                RuntimeChannelSpec(
                    ch=ch,
                    message_type=explicit.message_type,
                    dir="tx",
                    encoding=wire["encoding"],
                    delivery=wire["delivery"],
                    max_hz=float(wire["maxHz"]),
                    params=dict(wire["params"]),
                    publish=wire["publish"],
                    required_scope=wire["requiredScope"],
                    decoder=decoder.decode,
                    decoder_takes_context=decoder.takes_context,
                )
            )
            continue
        builtin = builtin_by_ch.get(ch)
        if builtin is not None:
            message_type = port_types[ch]
            if explicit is not None and explicit.message_type is not message_type:
                raise ValueError(
                    f"channel {ch!r}: message type {explicit.message_type.__qualname__} "
                    f"does not match the bridge port type {message_type.__qualname__}"
                )
        else:
            assert explicit is not None  # build_manifest_data rejected the rest
            message_type = explicit.message_type
            ports.append(DynamicPortSpec(ch, message_type, "rx"))
        try:
            codec = resolve_encoder(wire["encoding"], message_type)
            if codec.check_params is not None:
                codec.check_params(wire["params"])
        except ValueError as e:
            raise ValueError(f"channel {ch!r}: {e}") from e
        specs.append(
            RuntimeChannelSpec(
                ch=ch,
                message_type=message_type,
                dir="rx",
                encoding=wire["encoding"],
                delivery=wire["delivery"],
                max_hz=float(wire["maxHz"]),
                params=dict(wire["params"]),
                encoder=codec.encode,
                encoder_takes_params=codec.takes_params,
                resend_on_subscribe=(
                    ch in resend or (builtin is not None and builtin.resend_on_subscribe)
                ),
                paced=ch in paced,
            )
        )
    # Generated classes carry only the custom ports; the built-ins are
    # inherited. No custom streams means the plain static class.
    module_class = make_relay_bridge_class(ports) if ports else RelayBridgeModule
    blueprint = module_class.blueprint(
        manifest=data,
        channels=tuple(specs),
        rpc_bindings={rpc.id: rpc.defining_method for rpc in rpcs},
    )
    if any(isinstance(p, Stats) for p in (*_panels(layout), *_panels(tuple(pages)))):
        # Blueprint-level config is the lowest-precedence source, applied by
        # ModuleCoordinator.build before the worker pool (and its
        # StatsMonitor) starts; every other source, --no-dtop included,
        # overrides it.
        blueprint = blueprint.global_config(dtop=True)
    return blueprint
