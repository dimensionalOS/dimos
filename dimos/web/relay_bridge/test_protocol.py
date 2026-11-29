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

"""Golden-fixture tests keeping protocol.py byte-identical to protocol.ts."""

import base64
import json
import struct

import pytest

from dimos.protocol.rpc.spec import ORCHESTRATION_METHODS
from dimos.web.relay_bridge.locate import find_web_dir
from dimos.web.relay_bridge.protocol import (
    CONTROL_CHANNEL,
    MAX_CONTROL_PAYLOAD_BYTES,
    MAX_DATA_FRAME_BYTES,
    MAX_HEADER_LEN,
    MAX_MANIFEST_ID_LEN,
    MAX_MID_LEN,
    MAX_PUB_DATA_BYTES,
    MAX_REQUEST_ID_LEN,
    MAX_RPC_DATA_BYTES,
    MAX_RTC_TRACKS,
    MAX_SDP_LEN,
    MAX_TOKEN_LEN,
    PROTOCOL_VERSION,
    RESERVED_CHANNEL_PREFIX,
    RPC_TIMEOUT,
    ControlFrameReader,
    DataFrameStreamError,
    DataFrameStreamReader,
    Error,
    FrameHeader,
    Hello,
    Manifest,
    Ping,
    ProtocolError,
    Pub,
    RobotInfo,
    Robots,
    RtcAnswer,
    RtcIce,
    RtcOffer,
    RtcStalled,
    TeleopStop,
    decode_data_frame,
    decode_datagram,
    encode_control_frame,
    encode_data_frame,
    encode_datagram,
    msg_from_dict,
    peek_data_frame_lengths,
)
from dimos.web.relay_bridge.topic_profiles import PROFILE_OPTIONS
from dimos.web.relay_bridge.topic_protocol import TopicCapabilities

FIXTURES = find_web_dir() / "shared" / "fixtures"


def _vectors(name):
    with open(FIXTURES / name) as f:
        return json.load(f)["vectors"]


CONTROL = _vectors("control_frames.json")
DATAGRAMS = _vectors("datagrams.json")
DATA = _vectors("data_frames.json")


@pytest.mark.parametrize(
    "vector", _vectors("topics_invalid.json"), ids=lambda vector: vector["name"]
)
def test_topic_messages_reject_shared_invalid_wire_vectors(vector):
    assert decode_datagram(json.dumps(vector["message"]).encode()) is None


def test_rpc_limits_and_invalid_messages_match_the_wire_fixtures():
    fixture = json.loads((FIXTURES / "rpc.json").read_text())
    assert set(fixture["reserved"]) == ORCHESTRATION_METHODS
    assert fixture["limits"]["controlBytes"] == MAX_CONTROL_PAYLOAD_BYTES
    assert fixture["limits"]["dataBytes"] == MAX_RPC_DATA_BYTES
    assert fixture["limits"]["timeoutMs"] == RPC_TIMEOUT * 1000
    for frame in fixture["invalid"]:
        assert decode_datagram(json.dumps(frame).encode()) is None, frame


def test_advertised_profile_options_match_the_fixture_table():
    # The TypeScript fixture spells out the ranges the provider derives from
    # its profile table; the relay normalizes against exactly these.
    hello = next(v["message"] for v in DATAGRAMS if v["name"] == "hello_topic_source_options")
    advertised = hello["topicCapabilities"]["profileOptions"]
    assert advertised == {name: PROFILE_OPTIONS[name] for name in advertised}
    capabilities = TopicCapabilities(
        read=True, write=False, profiles=[*PROFILE_OPTIONS], profileOptions=PROFILE_OPTIONS
    )
    wire = capabilities.model_dump_json(exclude_none=True)
    assert TopicCapabilities.model_validate_json(wire) == capabilities


def _header(d):
    return FrameHeader(
        ch=d["ch"], seq=d["seq"], ts=d["ts"], delivery=d["delivery"], meta=d.get("meta")
    )


def test_protocol_version():
    # Topic sources and persistent upstream routes require matching peers.
    assert PROTOCOL_VERSION == 8


def test_control_hello_payload_is_the_datagram_encoding():
    # @control payloads reuse the datagram encoding: the control_hello data
    # frame's payload must decode to the hello_robot datagram vector's
    # message. Also pins the reserved-channel constants against the mirror.
    assert CONTROL_CHANNEL.startswith(RESERVED_CHANNEL_PREFIX)
    assert MAX_CONTROL_PAYLOAD_BYTES == 64 * 1024
    control = next(v for v in DATA if v["name"] == "control_hello")
    assert control["header"]["ch"] == CONTROL_CHANNEL
    hello = next(v for v in DATAGRAMS if v["name"] == "hello_robot")
    payload = base64.b64decode(control["payload_b64"])
    assert len(payload) <= MAX_CONTROL_PAYLOAD_BYTES
    assert decode_datagram(payload) == msg_from_dict(hello["message"])


def test_control_subs_payload_is_the_datagram_encoding():
    # The robot control carrier sends subs snapshots as @control frames with
    # the same payload-reuses-datagram-encoding rule as control_hello.
    control = next(v for v in DATA if v["name"] == "control_subs")
    assert control["header"]["ch"] == CONTROL_CHANNEL
    subs = next(v for v in DATAGRAMS if v["name"] == "subs_snapshot")
    payload = base64.b64decode(control["payload_b64"])
    assert decode_datagram(payload) == msg_from_dict(subs["message"])


@pytest.mark.parametrize(
    ("frame_name", "datagram_name"),
    [
        ("control_rtc_offer", "rtc_offer_robot"),
        ("control_rtc_answer", "rtc_answer"),
        ("control_rtc_stalled", "rtc_stalled"),
    ],
)
def test_control_rtc_payload_is_the_datagram_encoding(frame_name, datagram_name):
    control = next(v for v in DATA if v["name"] == frame_name)
    assert control["header"]["ch"] == CONTROL_CHANNEL
    msg = next(v for v in DATAGRAMS if v["name"] == datagram_name)
    payload = base64.b64decode(control["payload_b64"])
    assert len(payload) <= MAX_CONTROL_PAYLOAD_BYTES
    assert decode_datagram(payload) == msg_from_dict(msg["message"])


def test_rtc_shape_validation():
    # Mirrors protocol_test.ts; also pins the rtc bounds against the mirror.
    assert (MAX_SDP_LEN, MAX_MID_LEN, MAX_RTC_TRACKS) == (48 * 1024, 16, 8)
    ice = {
        "t": "rtc_ice",
        "iceServers": [
            {"urls": ["stun:s"]},
            {"urls": ["turn:t"], "username": "u", "credential": "c"},
        ],
    }
    decoded = msg_from_dict(ice)
    assert isinstance(decoded, RtcIce) and decoded.iceServers[1].credential == "c"
    # Absent username/credential stay absent on the wire (exclude_none).
    assert encode_datagram(decoded) == json.dumps(ice, separators=(",", ":")).encode()
    offer = {"t": "rtc_offer", "sdp": "v=0\r\n", "tracks": [{"ch": "cam", "mid": "0"}]}
    assert isinstance(msg_from_dict(offer), RtcOffer)
    bare = msg_from_dict({"t": "rtc_offer", "sdp": "v=0\r\n"})
    assert isinstance(bare, RtcOffer) and bare.tracks is None
    assert encode_datagram(bare) == b'{"t":"rtc_offer","sdp":"v=0\\r\\n"}'
    assert isinstance(msg_from_dict({"t": "rtc_answer", "sdp": "v=0\r\n"}), RtcAnswer)
    assert isinstance(msg_from_dict({"t": "rtc_stalled", "ch": "cam"}), RtcStalled)
    many = [{"ch": f"c{i}", "mid": str(i)} for i in range(MAX_RTC_TRACKS + 1)]
    bad = [
        {"t": "rtc_ice", "iceServers": [{"urls": []}]},
        {"t": "rtc_ice", "iceServers": [{"urls": ["stun:s"], "username": None}]},
        {"t": "rtc_offer", "sdp": "x" * (MAX_SDP_LEN + 1)},
        {**offer, "tracks": None},
        {**offer, "tracks": [{"ch": "cam", "mid": "m" * (MAX_MID_LEN + 1)}]},
        {**offer, "tracks": many},
        {**offer, "robotId": None},
        {"t": "rtc_answer"},
        {"t": "rtc_stalled", "ch": ""},
        {"t": "rtc_stalled", "ch": "c" * (MAX_MANIFEST_ID_LEN + 1)},
    ]
    for data in bad:
        with pytest.raises(ProtocolError):
            msg_from_dict(data)


def test_pub_tx_frame_payload_is_the_data_json():
    # A forwarded publish is a tx-channel data frame whose payload is exactly
    # the JSON of the pub's data, with relay provenance in the header meta
    # (meta.id is the relay token, not the viewer's request id). Also pins
    # the pub bounds against the mirror.
    assert MAX_PUB_DATA_BYTES == 32 * 1024
    assert MAX_REQUEST_ID_LEN == 64
    frame = next(v for v in DATA if v["name"] == "pub_tx_frame")
    pub = next(v for v in DATAGRAMS if v["name"] == "pub")
    assert frame["header"]["ch"] == pub["message"]["ch"]
    assert frame["header"]["delivery"] == "reliable"
    meta = frame["header"]["meta"]
    assert set(meta) == {"id", "principal", "relayTs", "clientTs"}
    assert meta["id"] != pub["message"]["id"]
    payload = base64.b64decode(frame["payload_b64"])
    assert len(payload) <= MAX_PUB_DATA_BYTES
    assert json.loads(payload) == pub["message"]["data"]


@pytest.mark.parametrize("vector", CONTROL, ids=[v["name"] for v in CONTROL])
def test_control_frame_encode_matches_golden(vector):
    msg = msg_from_dict(vector["message"])
    assert encode_control_frame(msg) == base64.b64decode(vector["b64"])


def test_control_frame_reader_decodes_golden_stream():
    stream = b"".join(base64.b64decode(v["b64"]) for v in CONTROL)
    msgs = ControlFrameReader().push(stream)
    assert msgs == [msg_from_dict(v["message"]) for v in CONTROL]


def test_control_frame_reader_survives_every_split():
    stream = b"".join(base64.b64decode(v["b64"]) for v in CONTROL)
    expected = [msg_from_dict(v["message"]) for v in CONTROL]
    for split in range(len(stream) + 1):
        reader = ControlFrameReader()
        msgs = reader.push(stream[:split]) + reader.push(stream[split:])
        assert msgs == expected, f"split at {split}"


def test_control_frame_reader_rejects_absurd_length():
    with pytest.raises(ProtocolError):
        ControlFrameReader().push(struct.pack("<I", MAX_HEADER_LEN + 1))


def test_control_frame_reader_rejects_zero_length():
    # An encoder can never produce one, so treat it as framing corruption
    # instead of warn-per-4-bytes on a hostile chunk of zeros.
    with pytest.raises(ProtocolError):
        ControlFrameReader().push(bytes(4))


@pytest.mark.parametrize("vector", DATAGRAMS, ids=[v["name"] for v in DATAGRAMS])
def test_datagram_golden_roundtrip(vector):
    msg = msg_from_dict(vector["message"])
    raw = base64.b64decode(vector["b64"])
    assert encode_datagram(msg) == raw
    assert decode_datagram(raw) == msg


def test_datagram_junk_returns_none():
    assert decode_datagram(b"\xff\x00\x80") is None
    assert decode_datagram(b"[1,2]") is None
    assert decode_datagram(b'{"x":1}') is None


@pytest.mark.parametrize("vector", DATA, ids=[v["name"] for v in DATA])
def test_data_frame_encode_matches_golden(vector):
    frame = encode_data_frame(_header(vector["header"]), base64.b64decode(vector["payload_b64"]))
    assert frame == base64.b64decode(vector["frame_b64"])


@pytest.mark.parametrize("vector", DATA, ids=[v["name"] for v in DATA])
def test_data_frame_decode_roundtrips_golden(vector):
    frame = decode_data_frame(base64.b64decode(vector["frame_b64"]))
    assert frame.header == _header(vector["header"])
    assert frame.payload == base64.b64decode(vector["payload_b64"])


def test_data_frame_stream_reader_completes_at_byte_count_split_anywhere():
    vector = next(v for v in DATA if v["name"] == "image_latest_meta")
    frame_bytes = base64.b64decode(vector["frame_b64"])
    for split in range(len(frame_bytes) + 1):
        reader = DataFrameStreamReader()
        first = reader.push(frame_bytes[:split])
        second = reader.push(frame_bytes[split:])
        if split < len(frame_bytes):
            assert first == [], f"complete before full frame at split {split}"
        out = first + second
        assert len(out) == 1, f"frames after full push at split {split}"
        assert out[0].header == _header(vector["header"])
        assert out[0].payload == base64.b64decode(vector["payload_b64"])


def test_data_frame_stream_reader_parses_back_to_back_frames():
    all_bytes = b"".join(base64.b64decode(v["frame_b64"]) for v in DATA)
    out = DataFrameStreamReader().push(all_bytes)
    assert [f.header for f in out] == [_header(v["header"]) for v in DATA]
    assert [f.payload for f in out] == [base64.b64decode(v["payload_b64"]) for v in DATA]

    trickle = DataFrameStreamReader()
    out = []
    for i in range(len(all_bytes)):
        out.extend(trickle.push(all_bytes[i : i + 1]))
    assert len(out) == len(DATA)


def test_data_frame_stream_reader_raises_on_garbage_between_frames():
    vector = next(v for v in DATA if v["name"] == "odom_reliable")
    reader = DataFrameStreamReader()
    assert len(reader.push(base64.b64decode(vector["frame_b64"]))) == 1
    # Framing is unrecoverable mid-stream; the caller drops the stream.
    with pytest.raises(ProtocolError):
        reader.push(b"\x00" * 32)


def test_data_frame_stream_reader_assembles_large_fragmented_frame():
    payload = bytes(range(256)) * (32 * 1024)  # 8 MiB
    header = FrameHeader(ch="cam", seq=1, ts=0.5, delivery="latest")
    frame_bytes = encode_data_frame(header, payload)
    reader = DataFrameStreamReader()
    out = []
    chunk = 64 * 1024
    for i in range(0, len(frame_bytes), chunk):
        out.extend(reader.push(frame_bytes[i : i + chunk]))
    assert len(out) == 1
    assert out[0].header == header
    assert out[0].payload == payload


def test_data_frame_stream_reader_surfaces_error_with_decoded_batch():
    vector = next(v for v in DATA if v["name"] == "odom_reliable")
    good = base64.b64decode(vector["frame_b64"])
    bad = _raw_data_frame(b"{not json")
    reader = DataFrameStreamReader()
    with pytest.raises(DataFrameStreamError) as exc_info:
        reader.push(good + bad)
    # The valid frame preceding the corrupt one is delivered, not dropped.
    assert [f.header for f in exc_info.value.frames] == [_header(vector["header"])]
    # Poisoned: further input keeps raising with an empty batch.
    with pytest.raises(DataFrameStreamError) as exc_again:
        reader.push(good)
    assert exc_again.value.frames == []


def test_peek_and_decode_guard_truncation_and_absurd_headers():
    assert peek_data_frame_lengths(b"\x00" * 7) is None
    frame_bytes = base64.b64decode(DATA[0]["frame_b64"])
    with pytest.raises(ProtocolError):
        decode_data_frame(frame_bytes[:-1])
    with pytest.raises(ProtocolError):
        peek_data_frame_lengths(struct.pack("<II", MAX_HEADER_LEN + 1, 0))


def _raw_data_frame(header_bytes: bytes, payload: bytes = b"") -> bytes:
    return struct.pack("<II", len(header_bytes), len(payload)) + header_bytes + payload


@pytest.mark.parametrize(
    "header_bytes",
    [
        b"\xff\xfe\xfd",  # invalid UTF-8
        b"{not json",  # malformed JSON
        b"[1,2]",  # not a JSON object
        json.dumps({"ch": "c", "ts": 1.0, "delivery": "latest"}).encode(),  # missing seq
        json.dumps({"ch": "c", "seq": "x", "ts": 1.0, "delivery": "latest"}).encode(),  # seq type
        json.dumps({"ch": "c", "seq": 1, "ts": 1.0, "delivery": "bogus"}).encode(),  # delivery
    ],
    ids=["bad_utf8", "bad_json", "not_object", "missing_seq", "seq_wrong_type", "bad_delivery"],
)
def test_decode_data_frame_rejects_malformed_header(header_bytes):
    with pytest.raises(ProtocolError):
        decode_data_frame(_raw_data_frame(header_bytes))


def test_peek_rejects_oversize_total():
    with pytest.raises(ProtocolError):
        peek_data_frame_lengths(struct.pack("<II", 2, MAX_DATA_FRAME_BYTES))


def test_msg_from_dict_validates_types():
    assert msg_from_dict({"t": "ping", "n": 1, "ts": 2.5}) is not None
    with pytest.raises(ProtocolError):
        msg_from_dict({"t": "ping", "n": "1", "ts": 2.5})  # n not a number
    with pytest.raises(ProtocolError):
        msg_from_dict({"t": "ping", "ts": 2.5})  # missing n
    with pytest.raises(ProtocolError):
        msg_from_dict({"t": "bogus"})  # unknown type
    with pytest.raises(ProtocolError):
        msg_from_dict({"t": "ping", "n": True, "ts": 2.5})  # bool is not a number
    with pytest.raises(ProtocolError):
        # v3-era twist without vy: an old peer must fail loudly, not default.
        msg_from_dict({"t": "twist", "vx": 0.5, "wz": -0.25, "seq": 12, "ts": 2.5})
    # Mirrored-validator parity: protocol.ts must also reject prototype-chain
    # keys instead of resolving them through Object.prototype (protocol_test.ts
    # asserts the same three).
    with pytest.raises(ProtocolError):
        msg_from_dict({"t": "toString"})
    with pytest.raises(ProtocolError):
        msg_from_dict({"t": "constructor"})
    with pytest.raises(ProtocolError):
        msg_from_dict({"t": "hasOwnProperty"})


def test_msg_from_dict_validates_nested_session_shapes():
    robot = {"id": "go2-lab", "name": "Go2 Lab", "model": "unitree-go2"}
    spec = {"ch": "odom", "encoding": "pose.json.v1", "delivery": "reliable", "maxHz": 20.5}
    manifest = {"version": 1, "channels": [spec]}
    full = {"t": "hello", "v": 1, "role": "robot", "robot": robot, "manifest": manifest}
    assert msg_from_dict(full) == Hello(
        v=1,
        role="robot",
        robot=RobotInfo(id="go2-lab", name="Go2 Lab", model="unitree-go2"),
        manifest=manifest,
    )
    # hello stays valid without the optional robot/manifest (viewer form).
    assert msg_from_dict({"t": "hello", "v": 1, "role": "viewer"}) == Hello(v=1, role="viewer")
    # The manifest is opaque at the transport layer: any record passes here
    # (structure is parse_manifest's job, so a garbage manifest gets a proper
    # invalid_manifest reply instead of a silent drop), but null and
    # non-records are still protocol violations.
    garbage = {**full, "manifest": {"channels": "garbage"}}
    assert msg_from_dict(garbage).manifest == {"channels": "garbage"}
    # ManifestMsg nests the manifest; bare = manifest-less robot.
    assert msg_from_dict({"t": "manifest", "robotId": "r"}) == Manifest(robotId="r")
    assert msg_from_dict({"t": "manifest", "robotId": "r", "manifest": manifest}) == Manifest(
        robotId="r", manifest=manifest
    )
    bad = [
        # Optional means absent-or-valid: explicit null is rejected on the
        # wire (local construction with robot=None stays fine: absent).
        {"t": "hello", "v": 1, "role": "robot", "robot": None},
        {**full, "robot": {"id": 5, "name": "x", "model": "m"}},
        {**full, "manifest": None},
        {**full, "manifest": 5},
        {**full, "manifest": [spec]},
        {"t": "manifest", "robotId": "r", "manifest": None},
        {"t": "manifest", "robotId": "r", "manifest": 7},
        {"t": "robots", "robots": {}},
        {"t": "robots", "robots": [{"id": "a", "name": "b"}]},
        {"t": "robots"},
        {"t": "manifest", "manifest": manifest},
        {"t": "watch"},
        {"t": "subs", "chs": ["a", 5], "n": 1},
        {"t": "subs", "chs": ["a"]},
        # Teleop gen mirrors hello.robot: absent ok, null/non-number rejected.
        {"t": "twist", "vx": 0.5, "vy": 0.0, "wz": 0.0, "seq": 1, "ts": 2.5, "gen": None},
        {"t": "twist", "vx": 0.5, "vy": 0.0, "wz": 0.0, "seq": 1, "ts": 2.5, "gen": "1"},
        {"t": "twist", "vx": 0.5, "vy": 0.0, "wz": 0.0, "seq": 1, "ts": 2.5, "gen": True},
        {"t": "teleop_stop", "gen": None},
    ]
    for data in bad:
        with pytest.raises(ProtocolError):
            msg_from_dict(data)


def test_pub_shape_validation():
    ok = {"t": "pub", "id": "a", "ch": "chat", "data": {"x": 1.5}}
    assert isinstance(msg_from_dict(ok), Pub)
    # data is required and spans all of JSON, null included; only an absent
    # data field is invalid.
    bad = [
        {"t": "pub", "id": "a", "ch": "chat"},
        {"t": "pub", "id": "", "ch": "chat", "data": 1.5},
        {"t": "pub", "id": "x" * (MAX_REQUEST_ID_LEN + 1), "ch": "chat", "data": 1.5},
        {"t": "pub", "id": 7, "ch": "chat", "data": 1.5},
        {**ok, "clientTs": None},
        {**ok, "clientTs": "1"},
        {**ok, "clientTs": True},
        {"t": "pub_ack", "id": "", "ch": "chat", "relayTs": 1.5, "bridgeTs": 2.5},
        {"t": "pub_nack", "id": "x" * (MAX_REQUEST_ID_LEN + 1), "code": "c", "message": "m"},
    ]
    for data in bad:
        with pytest.raises(ProtocolError):
            msg_from_dict(data)
    # A top-level null data value survives encoding (Pub serializes itself so
    # the encoders' exclude_none cannot eat it) and the round trip.
    raw = encode_datagram(Pub(id="a", ch="chat", data=None))
    assert raw == b'{"t":"pub","id":"a","ch":"chat","data":null}'
    decoded = decode_datagram(raw)
    assert isinstance(decoded, Pub) and decoded.data is None
    # Nested nulls inside data are ordinary JSON and survive the round trip.
    nested = {"t": "pub", "id": "a", "ch": "chat", "data": {"x": None, "y": 1.5}}
    raw = encode_datagram(msg_from_dict(nested))
    assert b'"x":null' in raw
    decoded = decode_datagram(raw)
    assert isinstance(decoded, Pub) and decoded.data == {"x": None, "y": 1.5}


def test_error_request_id_validation():
    # requestId correlates a publish failure to its request: absent for
    # session-level errors, bounded and never null on the wire.
    plain = msg_from_dict({"t": "error", "code": "c", "message": "m"})
    assert isinstance(plain, Error) and plain.requestId is None
    assert encode_datagram(plain) == b'{"t":"error","code":"c","message":"m"}'
    tagged = msg_from_dict({"t": "error", "code": "c", "message": "m", "requestId": "r-1"})
    assert isinstance(tagged, Error) and tagged.requestId == "r-1"
    for request_id in [None, "", "x" * (MAX_REQUEST_ID_LEN + 1), 7]:
        with pytest.raises(ProtocolError):
            msg_from_dict({"t": "error", "code": "c", "message": "m", "requestId": request_id})


def test_hello_token_validation():
    # The auth token (T12d) is optional, bounded, and never null on the wire;
    # it trails the declared fields so the encoding matches gen.ts.
    plain = msg_from_dict({"t": "hello", "v": PROTOCOL_VERSION, "role": "viewer"})
    assert isinstance(plain, Hello) and plain.token is None
    assert encode_datagram(Hello(v=1, role="viewer", token="tok-en")) == (
        b'{"t":"hello","v":1,"role":"viewer","token":"tok-en"}'
    )
    for token in [None, "x" * (MAX_TOKEN_LEN + 1), 7]:
        with pytest.raises(ProtocolError):
            msg_from_dict({"t": "hello", "v": PROTOCOL_VERSION, "role": "viewer", "token": token})


def test_manifest_dict_roundtrips_verbatim():
    # The opaque manifest is carried untouched: exclude_none must not strip
    # None values inside it (a layout-less manifest legitimately carries
    # "layout": null, which parse peers accept as absent).
    manifest = {"version": 1, "channels": [], "panels": [], "layout": None, "pages": []}
    raw = encode_datagram(Hello(v=PROTOCOL_VERSION, role="robot", manifest=manifest))
    assert b'"layout":null' in raw
    decoded = decode_datagram(raw)
    assert isinstance(decoded, Hello) and decoded.manifest == manifest


def test_encode_omits_absent_optional_fields():
    # A viewer hello must stay byte-identical to its T1 wire form: no
    # "robot":null / "manifest":null keys (JSON.stringify omits undefined).
    assert encode_datagram(Hello(v=1, role="viewer")) == b'{"t":"hello","v":1,"role":"viewer"}'
    # Same for teleop gen: viewer-authored messages carry no "gen":null key.
    assert encode_datagram(TeleopStop()) == b'{"t":"teleop_stop"}'


def test_nested_roundtrip_returns_models():
    msg = Robots(robots=[RobotInfo(id="a", name="A", model="m")])
    decoded = decode_datagram(encode_datagram(msg))
    assert decoded == msg
    assert isinstance(decoded.robots[0], RobotInfo)
    # Extra wire keys inside nested objects are ignored (forward compat).
    extra = {"t": "watch", "robotId": "r", "later": 1}
    assert msg_from_dict(extra) == msg_from_dict({"t": "watch", "robotId": "r"})


def test_non_finite_numbers_rejected():
    # Python's JSON parser accepts NaN/Infinity where the TS mirror's
    # JSON.parse errors; the validator must reject them, and a local encode
    # must fail fast instead of emitting wire JSON the relay cannot parse.
    with pytest.raises(ProtocolError):
        msg_from_dict({"t": "ping", "n": 1, "ts": float("nan")})
    with pytest.raises(ProtocolError):
        msg_from_dict({"t": "ping", "n": float("inf"), "ts": 2.5})
    assert decode_datagram(b'{"t":"ping","n":7,"ts":NaN}') is None
    with pytest.raises(ValueError):
        Ping(n=1, ts=float("nan"))


def test_data_frame_header_rejects_non_finite():
    hdr = b'{"ch":"c","seq":1,"ts":1e999,"delivery":"latest"}'
    with pytest.raises(ProtocolError):
        decode_data_frame(_raw_data_frame(hdr))


def test_data_frame_header_bounds_ch_length():
    # ch is bounded like manifest channel ids (64, mirrored in protocol.ts):
    # oversize undeclared names are dropped before routing, and local
    # construction fails fast too.
    def hdr(ch):
        return json.dumps({"ch": ch, "seq": 1, "ts": 1.0, "delivery": "latest"}).encode()

    assert decode_data_frame(_raw_data_frame(hdr("c" * 64))).header.ch == "c" * 64
    with pytest.raises(ProtocolError):
        decode_data_frame(_raw_data_frame(hdr("c" * 65)))
    with pytest.raises(ValueError):
        FrameHeader(ch="c" * 65, seq=1, ts=1.0, delivery="latest")


def test_huge_int_is_a_valid_number():
    # Arbitrary-precision ints are legal JSON and always finite; they must
    # pass (a math.isfinite check would raise OverflowError on them).
    msg = msg_from_dict({"t": "ping", "n": 10**400, "ts": 2.5})
    assert isinstance(msg, Ping) and msg.n == 10**400


def test_control_reader_drops_invalid_keeps_valid_neighbors():
    hello = encode_control_frame(
        msg_from_dict({"t": "hello", "v": PROTOCOL_VERSION, "role": "viewer"})
    )
    ping = encode_control_frame(msg_from_dict({"t": "ping", "n": 3, "ts": 4.5}))
    junk = struct.pack("<I", len(b"null")) + b"null"  # well-framed, invalid message
    msgs = ControlFrameReader().push(hello + junk + ping)
    assert msgs == [
        msg_from_dict({"t": "hello", "v": PROTOCOL_VERSION, "role": "viewer"}),
        msg_from_dict({"t": "ping", "n": 3, "ts": 4.5}),
    ]
