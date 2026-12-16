# Wire protocol

One protocol connects the bridge, the relay and the browser. It is defined once in [`web/shared/protocol.ts`](/web/shared/protocol.ts), mirrored in [`dimos/web/relay_bridge/protocol.py`](/dimos/web/relay_bridge/protocol.py), and pinned by golden fixtures in `web/shared/fixtures/` that both test suites check. The version is 9, and there is no compatibility mode: a client with another version gets `version_mismatch` and is closed. Nothing on this page is needed to use the cockpit or the SDK. It is for people changing the relay, the bridge or the SDK, and it records why the transport looks the way it does.

## Framing

Three framings, all over WebTransport:

- Control stream frame: `u32-LE length | UTF-8 JSON`. The viewer's bidirectional control stream.
- Datagram: raw UTF-8 JSON, no prefix. Teleop commands, and the relay's replies to the robot.
- Data frame: `u32-LE headerLen | u32-LE payloadLen | header JSON | payload`. Channel data in both directions, and robot-side control (`@control`).

<details>
<summary>diagram source</summary>

```pikchr fold output=assets/data_frame.svg
color = white
fill = none
boxht = 0.55in
margin = 0.06in

A: box "headerLen" "u32, 4 bytes, LE" wid 1.5in
B: box "payloadLen" "u32, 4 bytes, LE" wid 1.5in with .w at A.e
C: box "header JSON" "headerLen bytes" wid 1.5in with .w at B.e
D: box "payload" "payloadLen bytes" wid 1.9in with .w at C.e
```

</details>

![A data frame in wire order: a 4-byte little-endian header length, a 4-byte little-endian payload length, the header JSON, then the payload](assets/data_frame.svg)

The header is `{ch, seq, ts, delivery, meta?}`: the channel id, a per-channel sequence number, a timestamp in seconds, `latest` or `reliable` (declared channels use their manifest), and the encoder's optional metadata. The widths in the picture are not to scale. Limits: a header is at most 64 KiB, a declared frame 64 MiB, a control payload 64 KiB, and a declared published value 32 KiB. Receivers count bytes and never treat end-of-stream as a message boundary (workaround 2 below). IDs beginning with `@` are reserved: `@control` carries protocol messages, while server-assigned `@t:` routes carry raw topic samples. Unknown channels, including those on an empty or absent manifest, grant no subscriptions.

```python
from dimos.web.relay_bridge.protocol import FrameHeader, decode_data_frame, encode_data_frame

frame = encode_data_frame(FrameHeader(ch="odom", seq=7, ts=1.5, delivery="reliable"), b"payload")
print(frame[:8].hex(), len(frame))
decoded = decode_data_frame(frame)
print(decoded.header.ch, decoded.header.seq, decoded.payload)
```

```results
3400000007000000 67
odom 7 b'payload'
```

## Sessions and messages

A robot connects to `/robot`, a viewer to `/viewer`. Both start with `hello`, which carries the protocol version and the role (and a token when the relay has an auth file). The relay answers `welcome` or an `error` and closes.

The robot's `hello` also carries its `{id, name, model}`, its manifest and `rpc {methods, local}`, the module RPCs it lets pages call. It is sent as an `@control` data frame on a one-shot bidirectional stream, and the bridge resends it until the relay's `welcome` datagram arrives. The relay then opens the carrier: one persistent reliable unidirectional stream to each registered robot. Everything else the relay says to the robot is a datagram (`welcome`, `error`, `pong`, `teleop_start {gen}`, `teleop_stop {gen}`, `twist`, `stop`). The carrier carries `subs {chs, n}` snapshots (the set of channels some viewer wants, numbered so a stale one is ignored) and the viewers' published values as tx data frames. Channel data from the robot is sent on one-shot bidirectional streams, one per frame, and the bridge's `pub_ack` and `pub_nack` are `@control` frames sent the same way, as are its `rtc_offer` and `rtc_stalled` (v7). The relay's `rtc_ice` and `rtc_answer` ride the carrier. The robot pings with datagrams.

A viewer opens one bidirectional control stream and sends length-prefixed JSON on it:

| Viewer sends | Relay answers |
|---|---|
| `hello {v, role: "viewer", token?}` | `welcome {v}`, then `robots {robots}` whenever the robot list changes |
| `watch {robotId}` | `manifest {robotId, manifest}` |
| `sub {ch}`, `unsub {ch}` | channel data on relay-opened unidirectional streams: one per frame on a latest channel, one persistent stream per reliable channel |
| `ping` | `pong {n, ts}` |
| `teleop_start` | `teleop_started`, or `error teleop_held` |
| `teleop_stop` | nothing (idempotent) |
| `twist {vx, vy, wz, seq, ts}`, `stop {seq, ts}` (datagrams) | forwarded to the robot with the lease generation when the sender holds the lease, dropped otherwise |
| `pub {id, ch, data, clientTs?}` | `pub_ack {id, ch, relayTs, bridgeTs}`, or `error {code, message, requestId}` |
| `rtc_offer {sdp}` (v7, after the relay's `rtc_ice {iceServers}`) | `rtc_answer {sdp}`. Every later pull arrives as a relay `rtc_offer {sdp, tracks, robotId}` that the viewer answers with `rtc_answer {sdp}`. See [WebRTC video](#webrtc-video) |

Error codes: `hello_required`, `version_mismatch`, `role_mismatch`, `missing_robot_id`, `auth_failed`, `invalid_manifest`, `rtc_unavailable` (a track channel on a relay without `--rtc-file`), `hello_mismatch` (a repeated hello changed identity, manifest or RPC access), `robot_id_conflict`, `invalid_control`, `control_too_large`, `carrier_failed`, `rpc_write_failed`, `unknown_robot`, `unknown_channel`, `no_watch`, `teleop_held`, `duplicate_request`, `publish_too_large`, `not_publishable`, `pending_limit`, `rate_limited`, `publish_timeout`, `robot_disconnected`, `rtc_failed`, `rtc_session_gone`. `auth_failed` is terminal on both sides. An invalid message is dropped, and corrupt framing kills only its stream.

## Delivery modes

A `latest` channel sends each frame on its own stream, so frames can arrive out of order and a slow viewer sees only the newest. Consumers keep the newest frame by `seq`. The relay resets streams older than 500 ms, and a reset in the middle of a frame drops a stale partial by design (workaround 12).

A `reliable` channel uses one persistent, ordered stream per viewer and channel with frames packed back to back. The relay queues up to 64 frames or 16 MiB per viewer and channel (a lone frame over the byte cap still queues) and disconnects a viewer that overflows it.

## Module RPC

A page calls a module method with `session.call()` (the [Module RPC](/docs/web/rpc.md) page). A call and its result are data frames on the channel `@rpc`, on persistent streams that carry nothing else:

| Leg | Stream | Frame meta |
|---|---|---|
| viewer to relay | one viewer-opened bidirectional stream that starts with the magic `DIMR`. The relay never writes on it | `{id, method, robot}` |
| relay to robot | one relay-opened unidirectional stream per robot, below the carrier in send order | `{id: "<viewer>/<id>", method}` |
| robot to relay | one robot-opened bidirectional stream, frame after frame | `{id: "<viewer>/<id>"}`, or `{id, outcome, code, message}` |
| relay to viewer | one relay-opened unidirectional stream per viewer | the same with the viewer's own `id`, plus `robot` |

No call opens a stream, so stream credit never limits the number of calls (workaround 11). The payload of a call is the CBOR of its arguments (a map of parameter names or a list), and the payload of a result is the CBOR of the return value. An error has an empty payload and an `outcome` of `rejected`, `failed` or `unknown`. A payload is at most `MAX_RPC_BODY_BYTES` (16 MiB).

The relay only counts the calls of each viewer that a robot has yet to answer. It checks that `robot` is the robot the viewer watches and that the method is in the robot's `hello.rpc.methods` (or, on a relay bound to loopback, that `hello.rpc.local` is set), then forwards the frame with the viewer's number put before the id. The robot's result returns under that id, and the relay routes it to that viewer and stamps the robot's id on it. It drops a result the viewer does not wait for, so a robot cannot fill the queue of a page that never called it. The SDK takes a result only from the robot the call went to. A call the relay refuses gets its `rejected` result from the relay. When a robot leaves, the `robots` push tells each viewer, and the SDK ends that robot's calls as `unknown`.

The bridge checks the method against its own declarations, and refuses the lifecycle methods whatever the robot allows. Its coordinator serves `<module namespace>/list_modules` so the bridge can find instances in its run. A call of `Coordinator.list_modules` gets that listing from the bridge itself, as a map of instance names to RPC names. For any other method the bridge sends one native request, and the worker binds the arguments to the deployed method's annotations. The bridge returns the result, an error, or `unknown` after 120 s or when the module goes away. On Zenoh the bridge sends a single query that is never retried, and so does the `@native_rpc` stub that passes a call on to a native process. The SDK runs the same 120 s timer for the page.

The values are plain CBOR: null, booleans, integers, floats, text, byte strings, arrays and maps with text keys. A numeric array is a byte string under an RFC 8746 tag, little endian (69 to 71 for `uint16` to `uint64`, 72 and 77 to 79 for `int8` to `int64`, 85 and 86 for `float32` and `float64`), and `uint8` data is a plain byte string. Every other tag is refused on both sides, as are indefinite lengths. Neither side ever reads a type name from a payload. [`rpc_codec.py`](/dimos/web/relay_bridge/rpc_codec.py#L85) and [`rpc.ts`](/web/sdk/src/rpc.ts#L10) are the two codecs.

The relay queues up to 64 MiB of calls per robot and rejects further calls as `busy`. It disconnects a viewer whose result queue exceeds 1024 frames or 64 MiB. The bridge serves 256 calls at once. It closes the relay connection if a result would put its unacknowledged result bytes over 64 MiB.

## Topic sources (v8)

This path is experimental. Access is relay-wide: a relay without an auth file
has topics open, and a relay with one opens them with `--open-topics`. A closed
relay rejects provider hellos with `topics_disabled` and answers every viewer
topic operation with `topic_read_denied` or `topic_write_denied`.

A standalone provider connects to `/robot` with
`hello {v:9, role:"robot", token?, topicSource, topicsVersion:1, topicCapabilities}`.
The optional capabilities contain `read`, `write`, up to 16 fixed `profiles`
and `profileOptions`, the settings each profile takes as
`{kind, min?, max?, values?, default?}` with the profile value as the default
and the ceiling; the relay enforces them and advertises them to viewers. An
older raw provider omits them and supports `raw`. `videoReconfigure` says an
open video variant takes new settings in place (below); without it every
settings change opens another variant. With an auth file, `token` must be the key bound
to that source in `topicSources`. This hello carries neither robot identity nor
manifest, and the source never appears in `robots`. Its initial carrier message
is `topic_sources`, carrying the source's fresh generation. Viewers negotiate
`topicsVersion:1`; their `topic_sources` snapshot lists the connected sources
and is sent again whenever a source connects or leaves.

A pong to a viewer that negotiated topics also carries optional `aborted`,
a cumulative non-negative safe integer for that viewer's congested latest
sends. Bound aborts and expirations with unaccepted bytes increment it;
per-key replacement, disposal and cleanup of already accepted streams do not.
Providers and viewers without topics receive the unchanged pong. Older peers
can omit or ignore the field. The SDK takes deltas without changing the
three-second ping cadence.

| Direction | Message | Meaning |
|---|---|---|
| Viewer → relay | `topic_sub {id, source, keyExpr, delivery, profile, maxHz, settings?}` | Desired subscription, independent of robot watch; `settings` starts it beyond the profile defaults |
| Relay → provider | `topic_open {route, gen, keyExpr, delivery, profile, maxHz, settings?}` | Server-stamped, shared source request; `settings` is the route's first variant, `v1` |
| Provider → relay | `topic_opened {route, gen}` | Zenoh subscription installed; publisher may not exist |
| Relay → viewer | `topic_ready {id, source, route, gen, settings}` | Install this viewer's route before activation; `settings` are in force |
| Viewer → relay → provider | `topic_activate {route, gen}` | Relay maps the viewer route to its provider route; data may begin |
| Viewer → relay | `topic_credit {route, gen, frames, bytes}` | Cumulative browser receipts for reliable route bytes |
| Viewer → relay | `topic_update {id, revision, options}` | Change the settings of one desired subscription; `null` resets a key. The revision returns on the acknowledgement or rejection |
| Relay → viewer | `topic_applied {id, revision, settings}` | The viewer now receives frames with these settings, also when the relay moved it itself |
| Relay → provider | `topic_variant {route, gen, variant, settings}` | Open an encode variant of a media route, or change its rate. Ids count up from `v1` and a route never reuses one |
| Provider → relay | `topic_variant_ready {route, gen, variant, settings}` | The variant encodes with these settings |
| Relay → provider | `topic_variant_close {route, gen, variant}` | No viewer uses the variant any more |
| Viewer → relay | `topic_unsub {id}` | Drop only this connection's desired subscription |
| Relay → provider | `topic_close {route, gen}` | Last consumer released the source subscription |
| Viewer → relay → provider | `topic_rtc_offer {id, route, gen, sdp, variant?}` | A direct video offer for a `video.*` route. The relay checks it like `topic_activate`, then forwards it with a private peer id, the provider route and the viewer's variant |
| Provider → relay → viewer | `topic_rtc_answer {id, route, gen, sdp}` | The provider's answer, mapped back to the subscription id and viewer route |
| Either leg | `topic_rtc_candidate {id, route, gen, candidate, mid}` | A trickled ICE candidate; an empty candidate ends them |
| Either leg | `topic_rtc_close {id, route, gen, reason}` | The peer ended, with the reason (`rtc_limit`, `rtc_unavailable`, `ice_failed`, `encoder_failed`, `settings_changed`, `route_closed`, `rtc_answer_timeout`, `rtc_candidate_limit`) |
| Viewer → relay → provider | `topic_list {id, source, prefix, cursor, limit}` | Bounded catalog page; relay substitutes a private request ID |
| Provider → relay → viewer | `topic_page {id, source, gen, entries, cursor}` | Known/observed/advertised descriptors, not proof of live payloads |
| Either leg | `topic_error {id, revision?, code, message, outcome}` | Rejected, interrupted, or unknown result; with a revision, one rejected update |

Dynamic sample metadata is `{key, encoding, gen, ingressTs, sourceTs?, variant?}`.
The relay shares one route per source, key expression, delivery and profile.
Each latest viewer retains its own rate gate and newest pending sample per key.
Viewer-supplied activation rates never change the rate calculated by the relay.

Settings are `maxHz`, `maxResolution`, `quality`, `keepEvery`, `fields` and
`maxBitrate`. Only `video.h264.v1` accepts `maxBitrate`: an integer target in
bit/s, advertised from 100,000 to 4,500,000 with default 4,500,000. Targets
above the ceiling clamp; normalization also caps the target at the class of
the normalized resolution (360p: 1,000,000; 720p: 2,500,000; 1080p: 4,500,000).
Thus 10,000,000 at 720p acknowledges 2,500,000. The encoder's target is the
smaller of this and the class of the picture it actually encodes: a 640×360
camera under the default 1080p box keeps 1,000,000. SDK adaptation options
(`adapt`, `priority`, `keep`) never cross the wire.
The relay validates a `topic_sub` `settings` object or a `topic_update`
against the provider's `profileOptions` for the profile: an unknown name
rejects with `unsupported_option`, a value outside its range with
`option_out_of_range`, and the normalized settings (clamped to the profile
value) go to the provider and back to the viewer. A media route serves up to
four variants keyed by their encode settings; each samples at the highest
rate among its viewers and stamps its frames with `variant`, which the relay
dispatches on and strips. A video variant also has its rate in the key, since
a peer takes every packet of its encoder. Variant ids are never reused on a
route, so a frame delayed past its variant's retirement matches nothing and is
dropped. A viewer keeps its old variant until the new one
acknowledges, then gets `topic_applied`; a `topic_update` sent before that
merges into the request still waiting. A fifth settings set rejects with
`variant_limit` unless a variant nobody uses can be retired, and such a
variant closes after a two second grace. Raw routes have no variants: `maxHz`
is their only setting, gated per viewer by the relay, which acknowledges the
change itself and sends the route's highest rate on `topic_activate`, as it
does for a provider without `profileOptions`.

A video variant serving only one subscription can change settings in place
once it is no longer the route's opening variant, when the provider advertised
`videoReconfigure` and no other variant of the route already encodes the
requested settings. Pending viewers also count as sharing it. The relay
re-announces that variant with `ready = false`, waits for matching
`topic_variant_ready` settings and acknowledges the update without closing the
peer. The provider resets the encoder at a frame boundary, emits an IDR with
new SPS/PPS and preserves its timestamp clock. Shared video variants, settings
another variant already encodes, and providers without the capability keep the
move and re-offer path with `settings_changed`; data variants still reject a
changed encode key on the same variant id.

`key` is concrete even on wildcard subscriptions; source and ingress times
remain distinct from header send time. Payloads remain opaque bytes.
Current bounds are 1024 UTF-8 key bytes, 8 MiB payloads, 128 concrete keys per
route, and 32 descriptors per page. Overflow is observable; reliable samples
are never silently replaced.

Reliable upstream routes use one persistent bidirectional stream, read
incrementally by the relay. The pinned aioquic sender accounts queued and
unacknowledged bytes together, with a 512-frame/16 MiB route budget and an
aggregate provider budget. Browser-bound reliable routes likewise retain
credit until acknowledged, allowing a pipeline rather than one frame per RTT.
Latest routes use independent bounded streams and per-key pending slots.

Provider readiness precedes forwarding: the initial provider route waits for
activation; a viewer joining an already active route has a bounded queue until
its activation arrives. A source restart retains desired subscriptions but
assigns new routes and generations. Old peers, routes and frames cannot bind
to the replacement. No dynamic route is appended to a shared manifest.

Binary publications use a separate persistent browser bidirectional stream,
prefixed by `DIMP`, containing ordinary `@put` data frames. Metadata is
`{id, source, gen, key, encoding}`. The relay replaces the request ID with a
private correlation ID and forwards on a lower-priority provider stream;
control traffic stays independent. Pending publications are bounded to 16
requests/16 MiB per viewer, 64 requests/32 MiB per source, and 256 requests/64 MiB
globally. A `topic_pub_result` acknowledges a checked local Zenoh put, never robot
execution. Disconnect/timeouts are unknown outcomes and are never retried.

Fixed media profiles are `image.jpeg.{low,balanced,high}.v1`,
`depth.lossless.v1`, `cloud.q16.{low,balanced,full}.v1` and, from a provider
with video enabled, `video.h264.v1`. They require latest delivery. A video
route carries no data frames: the relay drops any, and the provider sends
H.264 to each viewer over a direct WebRTC peer signaled with the four
`topic_rtc_*` messages (see [WebRTC video](#webrtc-video)). Subscriptions with the same settings share the provider's
conversion; two global worker permits are held one per encode, never across
a route's variants, and the newest raw sample is selected with the permit.
Color uses JPEG; depth uses zlib-compressed little-endian numeric samples with
shape, original encoding and units; clouds use zlib-compressed int16 xyz with
origin/scale, optional float32 intensity and RGB bytes. LCM acquisition time
and frame ID travel separately from Zenoh/provider timestamps. The SDK validates
dimensions before bounded inflation and exposes typed arrays.

Guarded topic publishers are separately advertised as `guardedPublishers` in
the source capability. The provider must enable `guarded_publishers` and writes.
The SDK surface is
`topics.publisher(key, safeStopBytes, {group, timeoutMs, takeover})` with
`ready()`, `publish(bytes)`, `status()`/`onStatus()`, and terminal `close()`.

The browser opens one bounded binary `DIMG` command stream, independent of the
bulk `DIMP` stream. `@guard` frames either install a safe stop (at most 8 KiB) or
carry a command for an installed handle. The relay stamps ownership and a short
handle bound to the connection, source and generation. At most 32 publishers per
source and eight unacknowledged commands per publisher are admitted. Control
stop/heartbeat messages have higher send priority than the command lane, which
in turn precedes bulk writes. The provider has one pending command per handle;
superseded commands receive an explicit rejected receipt.

Provider-issued tickets expire on its monotonic clock, without trusting browser
timestamps or clock synchronization. A delayed command cannot extend its
ticket's deadline. Heartbeats alone do not keep a motion command active. A
dedicated watchdog thread sends the supplied stop on expiry, release, takeover
or provider shutdown; it does not wait for media workers or the event loop.
Ownership is acknowledged only after establishing the safe state. Losing focus,
the source, or the connection retires SDK handles; they never reopen or replay
commands. Fresh input must explicitly create a new handle. Receipt success means
local Zenoh put completion, not robot execution.

The robot must independently stop when commands disappear across its network
link, including when the Desktop provider is killed. The R1 Pro connection now
has a 200 ms chassis watchdog beside its ROS output (`cmd_vel_timeout_s`). This
must run on the robot side of that link. Provider guards cannot replace robot
watchdogs or constrain other trusted raw writers.

`_dimos/topics/metadata/*` carries bounded JSON descriptor snapshots from the
optional robot-side `TopicMetadataModule` (`--topic-metadata`). It uses exact
bound Zenoh keys, skips non-Zenoh transports and refreshes asynchronously on
module lifecycle changes. The standalone service's catalog combines these
snapshots, liveliness tokens and explicitly subscribed observations; metadata
expires after 15 seconds. No all-payload observer is installed for discovery.

## Manifest

Manifest version 1 is `{version, channels, panels, layout, pages}`:

- A channel is `{ch, dir, encoding, delivery, maxHz, params, publish, requiredScope}`. Ids are at most 64 characters and must not start with `@`.
- A panel is `{id, kind, title, channels, params}`. Panel channels are indexes into the channel list by id.
- A layout node is a panel id, `{row: [...], shares?}` or `{col: [...], shares?}`. `pages` is a list of panel ids.

Panel kinds are validated by their channels: `video` (one `jpeg.v1` or `video.webrtc.v1` latest rx), `map2d` (a `costmap.zlib.v1` latest rx and optionally a `pose.json.v1` rx), `map3d` (the same with a `voxels.zlib.v1` latest rx), `teleop` (one `twist.json.v1` latest tx), `chat` (four, in order: `text.json.v1` reliable shared tx, `chat.json.v1` reliable rx, `json.v1` latest rx, `audio.json.v1` reliable shared tx), `stats` (one `stats.json.v1` latest rx). Unknown kinds pass through, and the cockpit renders them as unknown panels. The robot's `{id, name, model}` is not part of the manifest. It travels in `hello`. An unsupported manifest version makes the SDK report `manifestUnsupported`.

## Transport per leg

The transport is deliberately asymmetric. The numbered workarounds below explain why.

| Leg | What | Transport |
|---|---|---|
| robot to relay | hello, publish acks | `@control` data frame on a one-shot bidirectional stream (hello resent until welcomed) |
| robot to relay | channel data | one-shot bidirectional stream per frame |
| robot to relay | ping | datagram |
| relay to robot | welcome, errors, pong, teleop | datagrams (lossy, and teleop is loss-tolerant by design) |
| relay to robot | subscription snapshots, publishes | `@control` and tx data frames on the carrier, the one relay-opened reliable unidirectional stream per robot session |
| viewer to relay | control | viewer-opened bidirectional control stream (browser and SDK), or datagrams (the Python test viewer) |
| relay to viewer | control replies and pushes | the same control stream, or datagrams |
| relay to viewer | channel data | relay-opened unidirectional streams: per frame for latest, one persistent per reliable channel |
| robot to relay | rtc_offer, rtc_stalled (v7) | `@control` data frame on a one-shot bidirectional stream, like hello |
| relay to robot | rtc_ice, rtc_answer (v7) | `@control` frames on the carrier |
| viewer and relay | rtc_ice, rtc_offer, rtc_answer (v7) | the viewer's control stream (the SFU carries the media itself) |
| viewer to relay to robot | module RPC calls | a persistent `DIMR` bidirectional stream, then a persistent relay-opened unidirectional stream |
| robot to relay to viewer | module RPC results | a persistent robot-opened bidirectional stream, then a persistent relay-opened unidirectional stream |

Relay-opened unidirectional streams are the proven direction on both legs. Deno's server-to-client unidirectional delivery works to browsers, to Deno's own client and to aioquic alike. Only client-to-Deno-server unidirectional receive is broken (workaround 1).

## Workarounds for Deno and aioquic

Originally verified on Deno 2.6.10 and aioquic 1.3. The pinned runtime now uses
Deno 2.9.8 and aioquic 1.3.0; the relay/shared suite and real Python relay tests
pass on that pin. Code comments cite these by number, so the numbering stays stable.

Deno 2.9.8 releases completed QUIC stream resources from its connection tracker;
2.6 retained one connection-close callback per stream. WebTransport wrappers
still need collection after abort to return stream credit, so the periodic reap
workaround remains. aioquic's HTTP/3 records also need explicit removal after a
WebTransport FIN/reset. The provider compacts closed QUIC stream IDs into ranges
instead of forgetting them: late packets must still be rejected. Operator-only
metrics expose active/finished/range/parser counts for soak verification.

The pinned aioquic pacer floors its packet interval at one microsecond but
calculates burst credit from the unfloored rate. On low-RTT links this makes a
growing congestion window shrink the burst allowance and eventually stall
large frames. `SessionProtocol` uses a narrow pacer subclass that calculates
the burst allowance from the effective packet interval and preserves unused
credit during rate updates.
The congestion window and packet pacing remain enforced; no unpaced path is
introduced. The operator diagnostics include the effective burst allowance.
After resolving the peer address, loopback connections use a thirty-two-packet
maximum burst; other paths keep the upstream sixteen-packet cap. Packets stay at
1200 bytes on every path: the relay's QUIC stack reads at most 1472 bytes per
datagram on macOS, so larger loopback packets arrived truncated and the
handshake never completed there. The quarter-congestion-window burst bound
still applies in either case.

Reliable topic routes use a 90 ms coalescing window for dense event bursts before
draining their ordered stream. Three local arrivals with successive gaps below 5 ms
mark a burst for the next 100 ms of arrivals; isolated or slower events drain
promptly. Every event keeps its own frame and SDK callback; backlogged batches
of up to 128 samples drain immediately. Command and acknowledgement lanes do not
use that window. Outgoing QUIC packet builds coalesce within an event-loop turn,
while inbound control is processed immediately. The packaged provider uses uvloop 0.23.0; an ordinary Python
installation without it uses asyncio's standard loop. Neither choice changes
the queue, credit or expiry limits.

1. Robot data is sent on one-shot bidirectional streams, not unidirectional ones. Deno never delivers the payload of an incoming unidirectional stream on the server side, not even from Deno's own client. Relay-to-viewer unidirectional streams are unaffected.
2. Every message is length-prefixed, and end-of-stream is never a message boundary. Deno's `writer.close()` sends FIN lazily (about a second later, on garbage collection). Receivers count bytes.
3. The relay never writes on a robot-opened stream, and aborts its send half with a RESET.

    What fails: aioquic parses server bytes on client-initiated bidirectional WebTransport streams as HTTP/3 frames and kills the connection (`H3_FRAME_UNEXPECTED`).

    The workaround: the relay's replies to the robot (welcome, error, pong, teleop) are datagrams. Subscription snapshots and published values go on the carrier, one relay-opened reliable unidirectional stream per robot session, the direction that item 1 does not break. Snapshots are therefore ordered, unbounded by the datagram size, and never need a periodic resend. The robot's hello is an `@control` data frame (the payload is the datagram encoding, capped at 64 KiB) on a fresh one-shot stream, resent until the lossy welcome datagram lands, which frees the manifest from any datagram size budget.

    On failure: the carrier is a control dependency. A write failure or an overflow on the relay side fails the whole robot session (`carrier_failed`), and the bridge treats corrupt framing, a reset, or an early end of the carrier the same way. Either way the bridge reconnects, and the fresh registration re-baselines the subscriptions.

4. aioquic must set `max_datagram_frame_size=65536`, or the session dies at SETTINGS time.
5. The relay installs an `unhandledrejection` guard (Deno issue 28406), or it dies about 30 s after a browser tab closes.
6. WebTransport URLs use `https://127.0.0.1`, never `localhost`. Chrome resolves `localhost` to `::1` first, and the endpoint binds IPv4.
7. Relay-to-viewer unidirectional streams use `waitUntilAvailable` and a decreasing `sendOrder`. Without the former, a slow page exhausts stream credit and the create call throws. Without the latter, quinn round-robins in-flight streams and completions arrive in one-second waves.
8. Reading incoming streams on the server side needs a BYOB reader. Default readers never deliver on Deno 2.6.10.
9. aioquic's `reset_stream()` on an already-discarded stream corrupts the stream-id allocator (`_get_or_create_stream_for_send` recreates the stream and rewinds `_local_next_stream_id_*`, so the next stream reuses a finished id). The bridge only resets ids still present in `_quic._streams`, checked and reset in the same event-loop turn.
10. The relay accepts robot data streams from the raw `Deno.QuicConn`, not from `wt.incomingBidirectionalStreams`. A reset that races stream acceptance (a stale latest-wins write reset before the relay read the stream's preamble, and quinn discards buffered data on reset) makes the preamble read inside Deno's `pull` throw, which errors that ReadableStream permanently and silently kills the accept loop. The QUIC-level accept only fails with the connection. The relay parses the WebTransport preamble itself, and a bad or reset stream drops alone.
11. Reliable channels use one persistent unidirectional stream per viewer and channel, not a stream per frame. Firefox grants a WebTransport session about 100 incoming unidirectional streams and replenishes the credit only as streams complete. The relay's FIN goes out lazily (item 2), so with a stream per frame `createUnidirectionalStream({waitUntilAvailable})` hangs after about 100 frames, the reliable queue overflows, and the relay kicks the viewer every 8 s or so. Chromium's much larger window masks this. Latest channels keep per-frame streams because their reset semantics need them, and item 12 keeps their credit pressure bounded.
12. Relay-to-viewer latest streams are never finished with FIN: every one ends in a RESET.

    What fails: JavaScript WebTransport exposes no delivery signal (`getStats()` is a zeros stub in Deno 2.6.10) and quinn buffers writes without bound, so "write accepted" says nothing about delivery, and a closed WritableStream can no longer be aborted.

    The workaround: the relay keeps each latest stream open and reaps it. Streams older than 500 ms (`LATEST_STALE_MS`, matching the Python leg's `stale_after`) are reset, which discards buffered but undelivered bytes on both ends and returns Firefox's stream credit far faster than the lazy FIN would. Reaping fires from newer offers and from a periodic reap every 500 ms, because an idle input stops offering and would otherwise leave about 100 open streams pinning Firefox's credit.

    The wedged send: the one send still stuck in `createUnidirectionalStream` is never reset, since resets do not replenish stream credit while the viewer's application is not reading (a frozen tab behaves the same). Instead, newer offers supersede its payload in place (the payload binds only when the write starts), so a resuming viewer receives the newest frame with no stream churn. Once a write has started the payload can no longer change, so a newer offer resets a write-wedged stream once it is 500 ms old and resends the newest on a fresh stream, bounded to one reset per stale window. Once stream credit runs out the wedge moves back to creation, where superseding is churn-free.

    In `/api/stats`, `aborted` counts these backpressure resets and `expired` counts routine end-of-life resets. Receivers dispatch frames on byte count (item 2) and treat the reset as end-of-stream.

## WebRTC video

Protocol v7 adds `rtc_ice`, `rtc_offer` and `rtc_answer` for `video.webrtc.v1` track channels. A relay started with `--rtc-file` (a Cloudflare Realtime SFU app id and secret, plus an optional TURN key) brokers one SFU session per peer and never touches media. It hands each peer its ICE servers in `rtc_ice` right after `welcome`, and again after every TURN credential refresh (hourly, half the credentials' lifetime): a peer's next peer connection uses the latest set it received, so a connection that dies when its TURN allocation expires with its credentials comes back with fresh ones. The robot offers once, with its sendonly video transceivers and a `tracks` list saying which mid carries which channel, and the relay answers. The viewer offers once with a recvonly transceiver and the relay answers. Every later pull of a subscribed track channel arrives as a relay-sent `rtc_offer` carrying the pulled tracks and the robot they belong to (`robotId`), which the viewer answers; a viewer that switched robots meanwhile answers it but ignores the tracks. The SFU collects a track after 30 s without media, across every session pulling it, so a bridge whose track carried no media that long sends `rtc_stalled {ch}` when its video resumes; the relay closes that track's pulls, declares it again and pulls it onto its viewers, who receive it as a new `rtc_offer`. An SDP is at most `MAX_SDP_LEN` (48 KiB) and an offer names at most `MAX_RTC_TRACKS` (8) tracks. A frame a bridge sends on a track channel anyway is dropped and counted (`rtc.framesOnTrack` in `/api/stats`), never forwarded. A relay without Cloudflare rejects a robot that declares a track channel (`rtc_unavailable`). A failed Cloudflare call surfaces to the viewer as the non-terminal `rtc_failed` error and the relay retries it with backoff; `rtc_session_gone` means the viewer's SFU session no longer exists and the viewer must send a new `rtc_offer`.

### Direct video for topics

A `video.h264.v1` topic subscription is signaled like any other and then
carries its media on a peer connection between the browser and the provider,
with the relay as the signaling path only. After `topic_ready` the viewer
sends `topic_rtc_offer {id, route, gen, sdp}` for its subscription and viewer
route. The relay applies the `topic_activate` binding (this viewer's route, on
the generation it was readied with), admits one offer in flight per route, and
forwards `{id: <peer id>, route: <provider route>, gen, sdp, variant}`. The
provider answers with `topic_rtc_answer` on the same peer id, both sides
trickle `topic_rtc_candidate`, and `topic_rtc_close {reason}` ends a peer from
either side. The relay maps every reply back to the subscription id and viewer
route, closes the peer with the subscription (`route_closed`), when a settings
change moves the viewer to another encoder (`settings_changed`, the viewer
offers again), after 64 candidates (`rtc_candidate_limit`) and when no answer
arrives within 10 s (`rtc_answer_timeout`).

Both sides use host candidates only, with an empty ICE server list: direct
video needs the provider's UDP ports reachable from the browser, and nothing
of it rides the relay or Cloudflare. The provider answers with one sendonly
H.264 transceiver (constrained baseline, level 3.1, no B-frames, a safety
keyframe every 4 s) fed from one encoder per route and settings, rate included;
a viewer joining mid-stream, and a PLI or FIR from any viewer, force the next
frame to be an IDR. An offer without a compatible H.264 codec ends with
`rtc_unavailable`. Bounds: an SDP of at most `MAX_SDP_LEN` (48 KiB), 64 candidates of
at most 512 bytes per peer, `max_peers` (16) and `max_encoders` (4) on the
provider, which refuses beyond them with `rtc_limit`.

## Golden fixtures

`web/shared/fixtures/` pins the wire bytes from both sides. `control_frames.json`, `datagrams.json`, `data_frames.json` and `manifests.json` are generated from TypeScript:

```bash
cd web
deno run --allow-write=shared/fixtures shared/fixtures/gen.ts
```

Four files pin Python encoder output and are generated from Python. `costmap_frames.json` and `voxel_frames.json` hold the zlib bytes of the costmap and voxel encoders, `lcm_frames.json` holds `lcm_encode()` bytes plus the exported schemas, and `rpc_values.json` holds module RPC values with their CBOR bytes:

```bash
uv run python -m dimos.web.relay_bridge.gen_costmap_fixtures
uv run python -m dimos.web.relay_bridge.gen_voxel_fixtures
uv run python -m dimos.web.relay_bridge.gen_lcm_fixtures
uv run python -m dimos.web.relay_bridge.gen_rpc_fixtures
```

`deno test`, vitest and pytest all read them. A wire change regenerates them on both sides in the same commit.
