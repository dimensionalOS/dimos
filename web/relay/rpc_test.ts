// Module RPC through the relay: who may call what (registry, fake peers) and
// the two persistent streams a call crosses (real QUIC, Deno clients).
import { assert, assertEquals } from "@std/assert";
import {
  CONTROL_CHANNEL,
  ControlFrameReader,
  type DataFrame,
  DataFrameStreamReader,
  decodeDataFrame,
  encodeControlFrame,
  encodeDataFrame,
  encodeDatagram,
  MAX_RPC_BODY_BYTES,
  type Msg,
  PROTOCOL_VERSION,
  RPC_CHANNEL,
  RPC_STREAM_MAGIC,
  type RpcAccess,
  rpcCallMeta,
  type RpcResultMeta,
  rpcResultMeta,
} from "@dimos/shared";
import type { CarrierStats } from "./carrier.ts";
import type { ChannelPolicy, FrameSend, FrameWriter, ViewerSink } from "./forward.ts";
import { Registry, type RobotPeer, type ViewerPeer } from "./registry.ts";
import { startRelay } from "./server.ts";

class Robot implements RobotPeer {
  readonly info;
  readonly channels = [];
  readonly manifest = null;
  closed: string | null = null;
  /** Call frames forwarded to this robot. */
  calls: DataFrame[] = [];
  full = false;

  constructor(id: string, readonly rpc: RpcAccess | null) {
    this.info = { id, name: id, model: "test" };
  }

  sendRpc(frame: Uint8Array): boolean {
    if (!this.full) this.calls.push(decodeDataFrame(frame));
    return !this.full;
  }

  sendMsg(): void {}
  sendControl(): void {}
  sendPub(): void {}
  carrierStats(): CarrierStats {
    return { queued: 0, queuedBytes: 0, sent: 0, bytesOut: 0 };
  }
}

class Viewer implements ViewerPeer, ViewerSink {
  static nextId = 100;
  readonly id = Viewer.nextId++;
  watched: string | null = null;
  readonly subs = new Set<string>();
  readonly policies = new Map<string, ChannelPolicy>();
  readonly sink = this;
  greeted = false;
  name = null;
  kicked: string | null = null;
  /** Result frames written to this viewer's RPC stream. */
  results: DataFrame[] = [];
  /** A page that stopped reading: no write on its stream completes. */
  stalled = false;

  sendMsg(): void {}
  sendFrame(): FrameSend {
    throw new Error("RPC results use the persistent stream");
  }
  openStream(): Promise<FrameWriter> {
    return Promise.resolve({
      write: (bytes: Uint8Array) => {
        this.results.push(decodeDataFrame(bytes));
        return this.stalled ? new Promise<void>(() => {}) : Promise.resolve();
      },
      abort: () => Promise.resolve(),
    });
  }
  kick(reason: string): void {
    this.kicked = reason;
  }

  /** The meta of the only result so far, after the stream had a turn to write. */
  async result(): Promise<RpcResultMeta> {
    await new Promise((resolve) => setTimeout(resolve, 0));
    assertEquals(this.results.length, 1);
    return rpcResultMeta(this.results[0].header.meta)!;
  }
}

function setup(access: RpcAccess | null, local = false) {
  const registry = new Registry(Date.now, null, true, local);
  const robot = new Robot("go2", access);
  assert(registry.registerRobot(robot));
  const viewer = new Viewer();
  registry.addViewer(viewer);
  const reply = () => {};
  registry.onViewerMsg(viewer, { t: "hello", v: PROTOCOL_VERSION, role: "viewer" }, reply);
  registry.onViewerMsg(viewer, { t: "watch", robotId: "go2" }, reply);
  const call = (method: string, robotId = "go2", payload = new Uint8Array([0xa0])) =>
    registry.onViewerRpc(
      viewer,
      {
        ch: RPC_CHANNEL,
        seq: 1,
        ts: 0,
        delivery: "reliable",
        meta: { id: "c-1", method, robot: robotId },
      },
      payload,
    );
  return { registry, robot, viewer, call };
}

const DECLARED: RpcAccess = { methods: ["Navigator.plan_to"], local: false };

Deno.test("a declared call reaches the watched robot and its result returns to the caller", async () => {
  const { registry, robot, viewer, call } = setup(DECLARED);
  call("Navigator.plan_to", "go2", new Uint8Array([1, 2, 3]));
  assertEquals(robot.calls.length, 1);
  // The id the robot sees names the viewer. The robot is not told which robot it is.
  assertEquals(robot.calls[0].header.meta, { id: `${viewer.id}/c-1`, method: "Navigator.plan_to" });
  assertEquals(robot.calls[0].payload, new Uint8Array([1, 2, 3]));

  registry.onRobotRpc(
    robot,
    { ch: RPC_CHANNEL, seq: 9, ts: 0, delivery: "reliable", meta: { id: `${viewer.id}/c-1` } },
    new Uint8Array([0xf5]),
  );
  // The viewer gets its own id back, stamped with the robot that answered.
  assertEquals(await viewer.result(), { id: "c-1", robot: "go2" });
  assertEquals(viewer.results[0].payload, new Uint8Array([0xf5]));
});

Deno.test("a hosted relay forwards only declared methods, whatever the robot says", async () => {
  // The robot claims local access. This relay is not bound to loopback.
  const { robot, viewer, call } = setup({ methods: ["Navigator.plan_to"], local: true });
  call("Navigator.stop");
  assertEquals(robot.calls, []);
  const result = await viewer.result();
  assertEquals([result.outcome, result.code, result.robot], ["rejected", "not_allowed", "go2"]);
  call("Navigator.plan_to");
  assertEquals(robot.calls.length, 1);
});

Deno.test("a local relay forwards every method only for a robot with local access", async () => {
  const open = setup({ methods: [], local: true }, true);
  open.call("Navigator.stop");
  assertEquals(open.robot.calls.length, 1);
  const declared = setup(DECLARED, true);
  declared.call("Navigator.stop");
  assertEquals(declared.robot.calls, []);
  assertEquals((await declared.viewer.result()).code, "not_allowed");
  const none = setup(null, true);
  none.call("Navigator.plan_to");
  assertEquals((await none.viewer.result()).code, "not_allowed");
});

Deno.test("a call never reaches a robot other than the one the page was watching", async () => {
  const { registry, robot, viewer, call } = setup(DECLARED);
  const other = new Robot("other", DECLARED);
  assert(registry.registerRobot(other));
  // The page called while it watched "other". The relay watches go2 for it.
  call("Navigator.plan_to", "other");
  assertEquals((await viewer.result()).code, "robot_changed");
  // The watch moves before a frame for go2 arrives: refused, not sent to "other".
  viewer.results = [];
  registry.onViewerMsg(viewer, { t: "watch", robotId: "other" }, () => {});
  call("Navigator.plan_to", "go2");
  assertEquals((await viewer.result()).code, "robot_changed");
  assertEquals([robot.calls, other.calls], [[], []]);
});

Deno.test("a full robot queue refuses the call", async () => {
  const { robot, viewer, call } = setup(DECLARED);
  robot.full = true;
  call("Navigator.plan_to");
  const result = await viewer.result();
  assertEquals([result.outcome, result.code], ["rejected", "busy"]);
});

/** The header of a result frame as a robot sends it. */
const header = (id: string) => ({
  ch: RPC_CHANNEL,
  seq: 1,
  ts: 0,
  delivery: "reliable" as const,
  meta: { id },
});

Deno.test("results for nobody are dropped, and a malformed call ends the viewer", async () => {
  const { registry, robot, viewer, call } = setup(DECLARED);
  registry.onRobotRpc(robot, header("9999/c-1"), new Uint8Array(0)); // no such viewer
  registry.onRobotRpc(robot, header("no-viewer-part"), new Uint8Array(0));
  registry.onRobotRpc(new Robot("ghost", DECLARED), header(`${viewer.id}/c-1`), new Uint8Array(0));
  await new Promise((resolve) => setTimeout(resolve, 0));
  assertEquals(viewer.results, []);
  // After the viewer leaves, its results go nowhere.
  call("Navigator.plan_to");
  registry.viewerClosed(viewer);
  call("Navigator.plan_to");
  assertEquals(robot.calls.length, 1);
  registry.onRobotRpc(robot, header(`${viewer.id}/c-1`), new Uint8Array(0));
  await new Promise((resolve) => setTimeout(resolve, 0));
  assertEquals(viewer.results, []);

  const next = setup(DECLARED);
  next.registry.onViewerRpc(
    next.viewer,
    { ch: RPC_CHANNEL, seq: 1, ts: 0, delivery: "reliable", meta: { method: "A.b" } },
    new Uint8Array(0),
  );
  assertEquals(next.viewer.kicked, "invalid rpc frame");
});

Deno.test("a robot sends a page one result per call the page made to it", async () => {
  const { registry, robot, viewer, call } = setup(DECLARED);
  const other = new Robot("other", DECLARED);
  assert(registry.registerRobot(other));
  const result = (from: Robot) =>
    registry.onRobotRpc(from, header(`${viewer.id}/c-1`), new Uint8Array(0));
  result(robot); // before any call
  call("Navigator.plan_to");
  result(other); // the call went to go2
  await new Promise((resolve) => setTimeout(resolve, 0));
  assertEquals(viewer.results, []);
  // The page may watch another robot by the time its call is answered.
  registry.onViewerMsg(viewer, { t: "watch", robotId: "other" }, () => {});
  result(robot);
  result(robot); // answered already
  assertEquals(await viewer.result(), { id: "c-1", robot: "go2" });
});

Deno.test("a page that stops reading its results is disconnected, not queued for without end", () => {
  const { registry, robot, viewer, call } = setup(DECLARED);
  viewer.stalled = true;
  const result = () => {
    call("Navigator.plan_to");
    registry.onRobotRpc(robot, header(`${viewer.id}/c-1`), new Uint8Array(0));
  };
  for (let i = 0; i < 1024; i++) result();
  assertEquals(viewer.kicked, null);
  for (let i = 0; i < 8; i++) result();
  assertEquals(viewer.kicked, "reliable channel overflow");
});

function certOpts(hashB64: string | undefined): WebTransportOptions {
  return {
    serverCertificateHashes: [{
      algorithm: "sha-256",
      value: Uint8Array.from(atob(hashB64!), (c) => c.charCodeAt(0)),
    }],
  };
}

/** Every data frame the relay sends `wt` on its uni streams, to `deliver`.
 * Returns the set of streams that carried an @rpc frame. */
function readFrames(wt: WebTransport, deliver: (frame: DataFrame) => void): Set<unknown> {
  const rpcStreams = new Set<unknown>();
  (async () => {
    for await (const stream of wt.incomingUnidirectionalStreams) {
      (async () => {
        const frames = new DataFrameStreamReader();
        for await (const chunk of stream as ReadableStream<Uint8Array>) {
          for (const frame of frames.push(chunk)) {
            if (frame.header.ch === RPC_CHANNEL) rpcStreams.add(stream);
            deliver(frame);
          }
        }
      })().catch(() => {});
    }
  })().catch(() => {});
  return rpcStreams;
}

/** A robot that answers every call with its own arguments, and a viewer
 * watching it. The robot declares Echo.echo, and with `local` claims local
 * access. Without `reads` it never reads a call. */
async function echoStack(
  wtUrl: string,
  certHash: string | undefined,
  local = false,
  reads = true,
) {
  const robot = new WebTransport(`${wtUrl}/robot`, certOpts(certHash));
  await robot.ready;
  const hello = await robot.createBidirectionalStream();
  await hello.writable.getWriter().write(encodeDataFrame(
    { ch: CONTROL_CHANNEL, seq: 0, ts: 0, delivery: "reliable" },
    encodeDatagram({
      t: "hello",
      v: PROTOCOL_VERSION,
      role: "robot",
      robot: { id: "echo", name: "Echo", model: "test" },
      rpc: { methods: ["Echo.echo"], local },
    }),
  ));
  // One persistent stream carries every result, as the bridge sends them.
  const results = (await robot.createBidirectionalStream()).writable.getWriter();
  let answers = Promise.resolve();
  const callStreams = !reads ? new Set() : readFrames(robot, (frame) => {
    if (frame.header.ch !== RPC_CHANNEL) return;
    const answer = encodeDataFrame(
      { ...frame.header, meta: { id: rpcCallMeta(frame.header.meta)!.id } },
      frame.payload,
    );
    answers = answers.then(() => results.write(answer));
  });

  const viewer = new WebTransport(`${wtUrl}/viewer`, certOpts(certHash));
  await viewer.ready;
  const control = await viewer.createBidirectionalStream();
  const controlWriter = control.writable.getWriter();
  const send = (msg: Msg) => controlWriter.write(encodeControlFrame(msg));
  const reader = control.readable.getReader();
  const messages = new ControlFrameReader();
  const next = async (t: Msg["t"]): Promise<Msg> => {
    while (true) {
      const { value, done } = await reader.read();
      assert(!done, `control stream ended before ${t}`);
      for (const msg of messages.push(value)) {
        if (msg.t === "robots" && msg.robots.length === 0) continue;
        if (msg.t === t) return msg;
      }
    }
  };
  await send({ t: "hello", v: PROTOCOL_VERSION, role: "viewer" });
  await next("robots");
  await send({ t: "watch", robotId: "echo" });
  await next("manifest");

  const pending = new Map<string, (frame: DataFrame) => void>();
  const resultStreams = readFrames(viewer, (frame) => {
    if (frame.header.ch !== RPC_CHANNEL) return;
    const id = rpcResultMeta(frame.header.meta)!.id;
    pending.get(id)?.(frame);
    pending.delete(id);
  });
  const calls = (await viewer.createBidirectionalStream()).writable.getWriter();
  const magic = new Uint8Array(4);
  new DataView(magic.buffer).setUint32(0, RPC_STREAM_MAGIC, true);
  await calls.write(magic);
  let n = 0;
  let writes = Promise.resolve();
  const call = (payload: Uint8Array, method = "Echo.echo"): Promise<DataFrame> => {
    const id = `c-${++n}`;
    const frame = encodeDataFrame(
      { ch: RPC_CHANNEL, seq: n, ts: 0, delivery: "reliable", meta: { id, method, robot: "echo" } },
      payload,
    );
    writes = writes.then(() => calls.write(frame));
    return new Promise((resolve) => pending.set(id, resolve));
  };
  return {
    call,
    callStreams,
    resultStreams,
    close: () => [robot, viewer].forEach((wt) => wt.close()),
  };
}

Deno.test("calls cross the relay on persistent streams at any count and size", async () => {
  const relay = await startRelay({ port: 0 });
  const { call, callStreams, resultStreams, close } = await echoStack(relay.wtUrl, relay.certHash);
  try {
    // Far past the ~100 streams a browser grants: a stream per call would stall.
    for (let i = 0; i < 400; i++) {
      const result = await call(new Uint8Array([i % 256]));
      assertEquals(result.payload, new Uint8Array([i % 256]));
      assertEquals(result.header.meta, { id: `c-${i + 1}`, robot: "echo" });
    }
    const burst = await Promise.all(
      Array.from({ length: 300 }, (_, i) => call(new Uint8Array([i % 256, 7]))),
    );
    assertEquals(burst.map((r) => r.payload[0]), Array.from({ length: 300 }, (_, i) => i % 256));

    // The largest body, both ways, with a small call queued behind it.
    const body = new Uint8Array(MAX_RPC_BODY_BYTES).fill(0xab);
    const [large, small] = await Promise.all([call(body), call(new Uint8Array([1]))]);
    assertEquals(large.payload.byteLength, MAX_RPC_BODY_BYTES);
    assert(large.payload.every((b) => b === 0xab));
    assertEquals(small.payload, new Uint8Array([1]));

    const refused = rpcResultMeta((await call(new Uint8Array(0), "Echo.other")).header.meta)!;
    assertEquals([refused.outcome, refused.code], ["rejected", "not_allowed"]);

    // 703 calls later: one stream carried every call to the robot and one
    // every result to the viewer. The count of calls opens nothing.
    assertEquals([callStreams.size, resultStreams.size], [1, 1]);
  } finally {
    close();
    await relay.shutdown();
  }
});

Deno.test("a robot that stops reading holds 64 MiB of calls at the relay and no more", async () => {
  const relay = await startRelay({ port: 0 });
  const { call, close } = await echoStack(relay.wtUrl, relay.certHash, false, false);
  try {
    const body = new Uint8Array(MAX_RPC_BODY_BYTES);
    const answered: string[] = [];
    const calls = Array.from({ length: 8 }, () =>
      call(body).then((frame) => {
        const meta = rpcResultMeta(frame.header.meta)!;
        answered.push(`${meta.outcome}: ${meta.code}`);
      }));
    // 128 MiB of calls for a robot that takes none: what fits the queue
    // waits, and every call past it is refused at once.
    await calls[7];
    assert(answered.length >= 4 && answered.length <= 5, `${answered.length} refused`);
    assert(answered.every((outcome) => outcome === "rejected: busy"), answered.join(", "));
  } finally {
    close();
    await relay.shutdown();
  }
});

Deno.test("only a relay bound to loopback honours a robot's local access", async () => {
  for (const host of ["127.0.0.1", "0.0.0.0"]) {
    const relay = await startRelay({ port: 0, host, unsafeNonLoopback: host === "0.0.0.0" });
    const { call, close } = await echoStack(relay.wtUrl, relay.certHash, true);
    try {
      const undeclared = await call(new Uint8Array([1]), "Echo.anything");
      const outcome = rpcResultMeta(undeclared.header.meta)!.outcome;
      assertEquals(outcome, host === "127.0.0.1" ? undefined : "rejected", host);
      // The declared method works on both.
      assertEquals((await call(new Uint8Array([2]))).payload, new Uint8Array([2]));
    } finally {
      close();
      await relay.shutdown();
    }
  }
});
