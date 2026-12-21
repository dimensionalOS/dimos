import { describe, expect, it } from "vitest";
import { MAX_RPC_BODY_BYTES } from "@dimos/shared";
import { decodeRpc, encodeRpc, type RpcValue } from "./rpc.ts";
import rpcValues from "../../shared/fixtures/rpc_values.json";

const fromB64 = (b64: string) => Uint8Array.from(atob(b64), (c) => c.charCodeAt(0));

const ARRAYS = {
  uint16: Uint16Array,
  uint32: Uint32Array,
  int8: Int8Array,
  int16: Int16Array,
  int32: Int32Array,
  float32: Float32Array,
  float64: Float64Array,
};

/** The page value a fixture value stands for (see gen_rpc_fixtures.py). */
function native(value: unknown): RpcValue {
  if (Array.isArray(value)) return value.map(native);
  if (typeof value !== "object" || value === null) return value as RpcValue;
  const spelled = value as Record<string, unknown>;
  if (typeof spelled.$bytes === "string") return fromB64(spelled.$bytes);
  if (typeof spelled.$float === "string") {
    return { nan: NaN, inf: Infinity, "-inf": -Infinity }[spelled.$float]!;
  }
  if (typeof spelled.$int === "string") return BigInt(spelled.$int);
  if (Array.isArray(spelled.$array)) {
    const [dtype, values] = spelled.$array as [string, (number | string)[]];
    if (dtype === "uint64") return BigUint64Array.from(values, (v) => BigInt(v));
    if (dtype === "int64") return BigInt64Array.from(values, (v) => BigInt(v));
    return ARRAYS[dtype as keyof typeof ARRAYS].from(values as number[]);
  }
  return Object.fromEntries(Object.entries(spelled).map(([k, v]) => [k, native(v)]));
}

describe("module RPC values", () => {
  const vectors = rpcValues.vectors as {
    name: string;
    value: unknown;
    oneWay: boolean;
    b64: string;
  }[];

  it.each(vectors.map((v) => [v.name, v] as const))("reads the golden %s", (_name, vector) => {
    expect(decodeRpc(fromB64(vector.b64))).toEqual(native(vector.value));
  });

  it.each(vectors.filter((v) => !v.oneWay).map((v) => [v.name, v] as const))(
    "writes the golden %s byte for byte",
    (_name, vector) => {
      expect(encodeRpc(native(vector.value))).toEqual(fromB64(vector.b64));
    },
  );

  it("keeps binary data binary in both directions", () => {
    const pixels = new Uint8Array(1920 * 1080 * 3).fill(7);
    const points = new Float32Array([0.5, 1.5, 2.5]);
    const encoded = encodeRpc({ image: { width: 1920, height: 1080, data: pixels }, points });
    // The body is its bytes plus a few dozen of structure: nothing is base64.
    expect(encoded.byteLength).toBeLessThan(pixels.byteLength + 100);
    const decoded = decodeRpc(encoded) as { image: { data: Uint8Array }; points: Float32Array };
    expect(decoded.image.data).toBeInstanceOf(Uint8Array);
    expect(decoded.image.data.byteLength).toBe(pixels.byteLength);
    expect(decoded.image.data[pixels.byteLength - 1]).toBe(7);
    expect(decoded.points).toEqual(points);
    // Bytes are a view of the frame, not a copy.
    expect(decoded.image.data.buffer).toBe(encoded.buffer);
  });

  it("preserves headers and payloads across buffer growth", () => {
    const value = { text: "x".repeat(1500), flags: Array(1500).fill(true) };
    expect(decodeRpc(encodeRpc(value))).toEqual(value);
  });

  it("sends views, buffers and clamped arrays as their bytes", () => {
    const backing = new Uint8Array([9, 1, 2, 3, 9]);
    expect(decodeRpc(encodeRpc(backing.subarray(1, 4)))).toEqual(new Uint8Array([1, 2, 3]));
    expect(decodeRpc(encodeRpc(new Uint8ClampedArray([4, 5])))).toEqual(new Uint8Array([4, 5]));
    expect(decodeRpc(encodeRpc(new Uint8Array([6]).buffer))).toEqual(new Uint8Array([6]));
    // A typed array over part of a buffer sends only that part.
    const floats = new Float64Array([1.5, 2.5, 3.5]).subarray(1);
    expect(decodeRpc(encodeRpc(floats))).toEqual(new Float64Array([2.5, 3.5]));
  });

  it("leaves undefined members out and sends undefined elements as null", () => {
    expect(decodeRpc(encodeRpc({ x: 1.5, name: undefined, list: [undefined, 2] }))).toEqual({
      x: 1.5,
      list: [null, 2],
    });
    expect(decodeRpc(encodeRpc(undefined))).toBeNull();
  });

  it("a result can be passed to another call as it is", () => {
    const result = decodeRpc(fromB64(vectors.find((v) => v.name === "image_shape")!.b64));
    expect(encodeRpc({ image: result }).byteLength).toBeGreaterThan(0);
    expect(decodeRpc(encodeRpc({ image: result }))).toEqual({ image: result });
  });

  it("keeps a key named __proto__ as plain data", () => {
    const decoded = decodeRpc(encodeRpc(JSON.parse('{"__proto__": {"admin": true}}'))) as object;
    expect(Object.keys(decoded)).toEqual(["__proto__"]);
    expect(({} as Record<string, unknown>).admin).toBeUndefined();
    expect(Object.getPrototypeOf(decoded)).toBe(Object.prototype);
  });

  it("refuses what is not plain data", () => {
    const cycle: unknown[] = [];
    cycle.push(cycle);
    for (const bad of [() => 1, Symbol("s"), new Date(), new Map(), cycle, 2n ** 64n]) {
      expect(() => encodeRpc({ bad })).toThrow(TypeError);
    }
  });

  it("refuses a body over 16 MiB before copying it", () => {
    expect(() => encodeRpc(new Uint8Array(MAX_RPC_BODY_BYTES))).toThrow(RangeError);
    expect(encodeRpc(new Uint8Array(MAX_RPC_BODY_BYTES - 5)).byteLength).toBe(MAX_RPC_BODY_BYTES);
  });

  it.each([
    ["an unknown tag", [0xc1, 0x00]],
    ["a typed array that is not bytes", [0xd8, 0x55, 0x01]],
    ["a float32 array of three bytes", [0xd8, 0x55, 0x43, 1, 2, 3]],
    ["a truncated string", [0x65, 0x61]],
    ["trailing bytes", [0x00, 0x00]],
    ["a non-string key", [0xa1, 0x01, 0x02]],
    ["an indefinite list", [0x9f, 0x01, 0xff]],
    ["a huge length", [0x9b, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff]],
  ])("refuses %s", (_name, bytes) => {
    expect(() => decodeRpc(new Uint8Array(bytes))).toThrow();
  });

  it("refuses lists nested without end", () => {
    expect(() => decodeRpc(new Uint8Array(100_000).fill(0x81))).toThrow("nests too deeply");
  });

  it("encodes a million numbers in one pass", () => {
    const numbers = Array.from({ length: 1_000_000 }, (_, i) => i + 0.5);
    expect((decodeRpc(encodeRpc(numbers)) as number[])[999_999]).toBe(999_999.5);
  });
});
