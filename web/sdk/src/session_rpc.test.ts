import { afterEach, describe, expect, it, vi } from "vitest";
import { MAX_RPC_METHOD_LEN, PROTOCOL_VERSION, RPC_CHANNEL, rpcCallMeta } from "@dimos/shared";
import { decodeRpc, encodeRpc, RpcError } from "./rpc.ts";
import { connect, RPC_TIMEOUT_MS, type Session } from "./session.ts";
import {
  FakeRelayEnd,
  INFO,
  manifest,
  ROBOT_A,
  ROBOT_B,
  settle,
  spec,
  until,
} from "./testing/fakeRelay.ts";

describe("Session.call", () => {
  const handles: Session[] = [];
  afterEach(() => {
    vi.useRealTimers();
    vi.restoreAllMocks();
    for (const handle of handles.splice(0)) handle.close();
  });

  /** A session whose every (re)connection gets its own fresh relay end. */
  function start(): { relays: FakeRelayEnd[]; handle: Session } {
    const relays: FakeRelayEnd[] = [];
    const handle = connect(undefined, {
      fetchInfo: () => Promise.resolve(INFO),
      createWebTransport: () => {
        relays.push(new FakeRelayEnd());
        return relays.at(-1)!.wt;
      },
    });
    handles.push(handle);
    return { relays, handle };
  }

  /** Bring the newest connection to "watching `robot`, manifest adopted". */
  async function goLive(relays: FakeRelayEnd[], handle: Session, robot = ROBOT_A) {
    const count = relays.length;
    await until(() => relays.length >= Math.max(count, 1), "connection");
    const relay = relays.at(-1)!;
    relay.push({ t: "welcome", v: PROTOCOL_VERSION });
    relay.push({ t: "robots", robots: [robot] });
    await until(() => relay.watches(robot.id) >= 1, "watch");
    relay.pushManifest(robot.id, manifest([spec()]));
    await until(() => handle.status.get().manifest !== null, "manifest");
    return relay;
  }

  /** Answer the call at `index` the way the relay forwards a robot's result. */
  function answer(relay: FakeRelayEnd, index: number, result: unknown, robot = ROBOT_A.id) {
    const id = rpcCallMeta(relay.calls[index].header.meta)!.id;
    relay.pushRaw(index, encodeRpc(result), RPC_CHANNEL, { id, robot });
  }

  function refuse(relay: FakeRelayEnd, index: number, outcome: string, code: string) {
    const id = rpcCallMeta(relay.calls[index].header.meta)!.id;
    const meta = { id, robot: ROBOT_A.id, outcome, code, message: "said the robot" };
    relay.pushRaw(index, new Uint8Array(0), RPC_CHANNEL, meta);
  }

  async function error(promise: Promise<unknown>): Promise<RpcError> {
    const caught = await promise.then(
      () => new Error("the call resolved"),
      (e: unknown) => e,
    );
    expect(caught).toBeInstanceOf(RpcError);
    return caught as RpcError;
  }

  it("sends one frame naming the method and the watched robot, and resolves with the result", async () => {
    const { relays, handle } = start();
    const relay = await goLive(relays, handle);
    const promise = handle.call("Navigator.plan_to", { x: 1.5, frame: undefined });
    await until(() => relay.calls.length === 1, "call frame");
    const frame = relay.calls[0];
    expect(frame.header.ch).toBe(RPC_CHANNEL);
    expect(rpcCallMeta(frame.header.meta)).toMatchObject({
      method: "Navigator.plan_to",
      robot: ROBOT_A.id,
    });
    expect(decodeRpc(frame.payload)).toEqual({ x: 1.5 });
    answer(relay, 0, { ok: true, path: new Float32Array([1.5, 2.5]) });
    expect(await promise).toEqual({ ok: true, path: new Float32Array([1.5, 2.5]) });
    await settle();
    expect(relay.calls.length).toBe(1);
  });

  it("passes positional arguments and binary data through", async () => {
    const { relays, handle } = start();
    const relay = await goLive(relays, handle);
    const pixels = new Uint8Array([1, 2, 3, 4, 5, 6]);
    const promise = handle.call<{ data: Uint8Array }>("Camera.flip", [{ data: pixels }, true]);
    await until(() => relay.calls.length === 1, "call frame");
    expect(decodeRpc(relay.calls[0].payload)).toEqual([{ data: pixels }, true]);
    answer(relay, 0, { data: pixels });
    const image = await promise;
    expect(image.data).toBeInstanceOf(Uint8Array);
    // The result goes straight into the next call.
    void handle.call("Camera.flip", { image }).catch(() => {});
    await until(() => relay.calls.length === 2, "second call");
    expect(decodeRpc(relay.calls[1].payload)).toEqual({ image: { data: pixels } });
  });

  it("many concurrent calls settle by id, in any order", async () => {
    const { relays, handle } = start();
    const relay = await goLive(relays, handle);
    const promises = Array.from({ length: 200 }, (_, i) => handle.call("Math.double", [i]));
    await until(() => relay.calls.length === 200, "all frames");
    expect(new Set(relay.calls.map((f) => rpcCallMeta(f.header.meta)!.id)).size).toBe(200);
    for (let i = 199; i >= 0; i--) answer(relay, i, i * 2);
    expect(await Promise.all(promises)).toEqual(Array.from({ length: 200 }, (_, i) => i * 2));
  });

  it("a thousand calls use one stream and leave nothing behind", async () => {
    const { relays, handle } = start();
    const relay = await goLive(relays, handle);
    const set = vi.spyOn(globalThis, "setTimeout");
    const clear = vi.spyOn(globalThis, "clearTimeout");
    for (let round = 0; round < 10; round++) {
      const promises = Array.from({ length: 100 }, (_, i) => handle.call("Math.double", [i]));
      await until(() => relay.calls.length === (round + 1) * 100, "call frames");
      for (let i = 0; i < 100; i++) answer(relay, round * 100 + i, i);
      expect(await Promise.all(promises)).toHaveLength(100);
    }
    // The control stream and the one stream of calls: no call opened another.
    expect(relay.streamsOpened).toBe(2);
    // Each call armed one timeout, and each was cleared when its call settled.
    const timeouts = set.mock.calls
      .map(([, delay], i) => (delay === RPC_TIMEOUT_MS ? set.mock.results[i].value : null))
      .filter((id) => id !== null);
    const cleared = new Set(clear.mock.calls.map(([id]) => id));
    expect(timeouts).toHaveLength(1000);
    expect(timeouts.filter((id) => !cleared.has(id))).toEqual([]);
  });

  it.each(["rejected", "failed", "unknown"] as const)(
    "rejects with the robot's %s outcome",
    async (outcome) => {
      const { relays, handle } = start();
      const relay = await goLive(relays, handle);
      const promise = handle.call("Arm.move", { x: "far" });
      await until(() => relay.calls.length === 1, "call frame");
      refuse(relay, 0, outcome, "some_code");
      const e = await error(promise);
      expect([e.outcome, e.code, e.message]).toEqual([
        outcome,
        "some_code",
        "some_code: said the robot",
      ]);
    },
  );

  it("refuses locally what it can prove was never sent", async () => {
    const { relays, handle } = start();
    expect([(await error(handle.call("A.b"))).outcome, (await error(handle.call("A.b"))).code])
      .toEqual(["rejected", "not_connected"]);
    const relay = await goLive(relays, handle);
    const cases: [unknown, string][] = [
      [{ f: () => 1 }, "not_serializable"],
      [{ big: new Uint8Array(16 * 1024 * 1024 + 1) }, "too_large"],
    ];
    for (const [args, code] of cases) {
      const e = await error(handle.call("A.b", args as never));
      expect([e.outcome, e.code]).toEqual(["rejected", code]);
    }
    handle.close();
    expect((await error(handle.call("A.b"))).code).toBe("closed");
    expect(relay.calls).toEqual([]);
  });

  it("ends as unknown after 120 s and ignores the late result", async () => {
    const { relays, handle } = start();
    const relay = await goLive(relays, handle);
    vi.useFakeTimers();
    const promise = handle.call("Arm.move");
    const outcome = error(promise);
    await vi.advanceTimersByTimeAsync(RPC_TIMEOUT_MS - 1);
    expect(relay.calls.length).toBe(1);
    await vi.advanceTimersByTimeAsync(1);
    const e = await outcome;
    expect([e.outcome, e.code]).toEqual(["unknown", "timeout"]);
    expect(RPC_TIMEOUT_MS).toBe(120_000);
    answer(relay, 0, "late");
    await vi.advanceTimersByTimeAsync(50);
  });

  it("rejects an invalid method without disturbing a pending call", async () => {
    const { relays, handle } = start();
    const relay = await goLive(relays, handle);
    const valid = handle.call("Math.double", [2]);
    for (const method of ["", "x".repeat(MAX_RPC_METHOD_LEN + 1)]) {
      expect(await error(handle.call(method))).toMatchObject({
        outcome: "rejected",
        code: "bad_method",
      });
    }
    await until(() => relay.calls.length === 1, "valid call");
    answer(relay, 0, 4);
    expect(await valid).toBe(4);
    expect(relay.calls).toHaveLength(1);
  });

  it("discards calls that expire while the RPC stream is opening", async () => {
    const { relays, handle } = start();
    const relay = await goLive(relays, handle);
    const open = relay.wt.createBidirectionalStream.bind(relay.wt);
    let release!: () => void;
    const blocked = new Promise<void>((resolve) => {
      release = resolve;
    });
    vi.spyOn(relay.wt, "createBidirectionalStream").mockImplementation(async (options) => {
      await blocked;
      return open(options);
    });
    vi.useFakeTimers();
    const expired = error(handle.call("Math.double", [1]));
    await vi.advanceTimersByTimeAsync(RPC_TIMEOUT_MS);
    expect((await expired).code).toBe("timeout");
    release();
    const valid = handle.call("Math.double", [2]);
    await vi.advanceTimersByTimeAsync(0);
    expect(relay.calls.map((frame) => decodeRpc(frame.payload))).toEqual([[2]]);
    answer(relay, 0, 4);
    expect(await valid).toBe(4);
  });

  it("a lost connection ends its calls as unknown and never resends them", async () => {
    const { relays, handle } = start();
    const relay = await goLive(relays, handle);
    const promise = handle.call("Arm.move", { x: 1 });
    await until(() => relay.calls.length === 1, "call frame");
    relay.endControl();
    const e = await error(promise);
    expect([e.outcome, e.code]).toEqual(["unknown", "connection_lost"]);
    // Between connections nothing can be sent, so a call is refused.
    expect((await error(handle.call("Arm.move"))).code).toBe("not_connected");
    await until(() => relays.length >= 2, "reconnect");
    const next = await goLive(relays, handle);
    await settle();
    expect(relay.calls.length).toBe(1);
    expect(next.calls).toEqual([]);
  });

  it("a robot that leaves the relay ends its calls as unknown", async () => {
    const { relays, handle } = start();
    const relay = await goLive(relays, handle);
    const promise = handle.call("Arm.move");
    await until(() => relay.calls.length === 1, "call frame");
    relay.push({ t: "robots", robots: [] });
    const e = await error(promise);
    expect([e.outcome, e.code]).toEqual(["unknown", "robot_disconnected"]);
    // No manifest any more: nothing to call until a robot is watched again.
    expect((await error(handle.call("Arm.move"))).code).toBe("not_connected");
  });

  it("only the robot a call went to can answer it", async () => {
    const { relays, handle } = start();
    const relay = await goLive(relays, handle);
    const promise = handle.call("Arm.move");
    await until(() => relay.calls.length === 1, "call frame");
    answer(relay, 0, "from another robot", ROBOT_B.id);
    await settle();
    answer(relay, 0, "from the watched robot");
    expect(await promise).toBe("from the watched robot");
  });

  it("a call made after a watch switch names the new robot", async () => {
    const { relays, handle } = start();
    const relay = await goLive(relays, handle);
    void handle.watch(ROBOT_B.id).catch(() => {});
    relay.push({ t: "robots", robots: [ROBOT_A, ROBOT_B] });
    await until(() => relay.watches(ROBOT_B.id) === 1, "watch b");
    // The relay has not confirmed the new watch: the page cannot reach either robot.
    expect((await error(handle.call("Arm.move"))).code).toBe("not_connected");
    relay.pushManifest(ROBOT_B.id, manifest([spec()]));
    await until(() => handle.status.get().manifest !== null, "manifest b");
    void handle.call("Arm.move").catch(() => {});
    await until(() => relay.calls.length === 1, "call frame");
    expect(rpcCallMeta(relay.calls[0].header.meta)!.robot).toBe(ROBOT_B.id);
  });

  it("close() ends the calls in flight as unknown", async () => {
    const { relays, handle } = start();
    const relay = await goLive(relays, handle);
    const promise = handle.call("Arm.move");
    await until(() => relay.calls.length === 1, "call frame");
    handle.close();
    const e = await error(promise);
    expect([e.outcome, e.code]).toEqual(["unknown", "closed"]);
  });

  it("a result that cannot be decoded fails the call", async () => {
    const { relays, handle } = start();
    const relay = await goLive(relays, handle);
    const promise = handle.call("Arm.move");
    await until(() => relay.calls.length === 1, "call frame");
    const id = rpcCallMeta(relay.calls[0].header.meta)!.id;
    relay.pushRaw(0, new Uint8Array([0xc1, 0x00]), RPC_CHANNEL, { id, robot: ROBOT_A.id });
    const e = await error(promise);
    expect([e.outcome, e.code]).toEqual(["failed", "bad_result"]);
  });
});
