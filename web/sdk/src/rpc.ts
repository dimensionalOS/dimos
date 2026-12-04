// Values of a module RPC call (docs/web/rpc.md): the arguments a page sends
// and the result it gets back, as CBOR. Plain data only: null, booleans,
// numbers, strings, bytes, lists, string-keyed objects and typed arrays. The
// robot builds each argument from the type its method declares, so a value
// never names a type, and a result can be passed to another call as it is.

import { MAX_RPC_BODY_BYTES, type RpcOutcome } from "@dimos/shared";

export type RpcTypedArray =
  | Uint8Array
  | Uint16Array
  | Uint32Array
  | BigUint64Array
  | Int8Array
  | Int16Array
  | Int32Array
  | BigInt64Array
  | Float32Array
  | Float64Array;

/** What a call sends and returns. `undefined` object members are left out. */
export type RpcValue =
  | null
  | undefined
  | boolean
  | number
  | bigint
  | string
  | RpcTypedArray
  | RpcValue[]
  | { [name: string]: RpcValue };

/** A call without a result. `outcome` says whether the method ran:
 * "rejected" it did not, "failed" it ran and raised (or its result could not
 * be sent), "unknown" it may have. Never resend an "unknown" call blindly. */
export class RpcError extends Error {
  constructor(
    readonly outcome: RpcOutcome,
    /** Stable machine-readable reason, such as bad_argument or timeout. */
    readonly code: string,
    message: string,
  ) {
    super(`${code}: ${message}`);
    this.name = "RpcError";
  }
}

// RFC 8746 typed array tags, little endian (every browser platform is).
// Bytes travel as a plain byte string, and tag 64 reads back as one.
const TAGS: [number, new (buffer: ArrayBuffer) => RpcTypedArray][] = [
  [64, Uint8Array],
  [69, Uint16Array],
  [70, Uint32Array],
  [71, BigUint64Array],
  [72, Int8Array],
  [77, Int16Array],
  [78, Int32Array],
  [79, BigInt64Array],
  [85, Float32Array],
  [86, Float64Array],
];
const ARRAY_OF_TAG = new Map(TAGS);
const TAG_OF_ARRAY = new Map(TAGS.map(([tag, array]) => [array.prototype, tag]));

const MAX_DEPTH = 100;
const utf8 = new TextEncoder();
const text = new TextDecoder("utf-8", { fatal: true });

/** Bytes passed by reference above this size, so a large array is copied once. */
const BY_REFERENCE = 4096;

class Writer {
  #chunks: Uint8Array[] = [];
  #buf = new Uint8Array(1024);
  #view = new DataView(this.#buf.buffer);
  #len = 0;
  size = 0;

  #reserve(n: number): number {
    if (this.#len + n > this.#buf.byteLength) {
      this.#flush();
      // Grows with the output, so a long list is not a chunk per kilobyte.
      this.#buf = new Uint8Array(Math.max(1024, n, Math.min(this.size, 1 << 20)));
      this.#view = new DataView(this.#buf.buffer);
    }
    const at = this.#len;
    this.#len += n;
    this.size += n;
    return at;
  }

  #flush(): void {
    if (this.#len > 0) this.#chunks.push(this.#buf.subarray(0, this.#len));
    this.#buf = this.#buf.subarray(this.#len);
    this.#view = new DataView(this.#buf.buffer, this.#buf.byteOffset, this.#buf.byteLength);
    this.#len = 0;
  }

  head(major: number, n: number | bigint): void {
    const type = major << 5;
    if (typeof n === "bigint" || n > 0xffffffff) {
      const at = this.#reserve(9);
      this.#view.setUint8(at, type | 27);
      this.#view.setBigUint64(at + 1, BigInt(n));
    } else if (n < 24) {
      const at = this.#reserve(1);
      this.#view.setUint8(at, type | n);
    } else if (n < 0x100) {
      const at = this.#reserve(2);
      this.#view.setUint8(at, type | 24);
      this.#view.setUint8(at + 1, n);
    } else if (n < 0x10000) {
      const at = this.#reserve(3);
      this.#view.setUint8(at, type | 25);
      this.#view.setUint16(at + 1, n);
    } else {
      const at = this.#reserve(5);
      this.#view.setUint8(at, type | 26);
      this.#view.setUint32(at + 1, n);
    }
  }

  float(n: number): void {
    if (!Number.isFinite(n)) {
      // Half precision, as the robot's encoder writes them: one encoding per value.
      const at = this.#reserve(3);
      this.#view.setUint8(at, 0xf9);
      this.#view.setUint16(at + 1, Number.isNaN(n) ? 0x7e00 : n > 0 ? 0x7c00 : 0xfc00);
      return;
    }
    const at = this.#reserve(9);
    this.#view.setUint8(at, 0xfb);
    this.#view.setFloat64(at + 1, n);
  }

  bytes(bytes: Uint8Array): void {
    if (bytes.byteLength < BY_REFERENCE) {
      const at = this.#reserve(bytes.byteLength);
      this.#buf.set(bytes, at);
      return;
    }
    this.#flush();
    this.#chunks.push(bytes);
    this.size += bytes.byteLength;
  }

  finish(): Uint8Array {
    this.#flush();
    const out = new Uint8Array(this.size);
    let at = 0;
    for (const chunk of this.#chunks) {
      out.set(chunk, at);
      at += chunk.byteLength;
    }
    return out;
  }
}

function write(w: Writer, value: unknown, depth: number): void {
  if (depth > MAX_DEPTH) throw new TypeError(`value nests deeper than ${MAX_DEPTH} levels`);
  if (value === null || value === undefined) return w.head(7, 22);
  switch (typeof value) {
    case "boolean":
      return w.head(7, value ? 21 : 20);
    case "number":
      if (!Number.isSafeInteger(value)) return w.float(value);
      return value < 0 ? w.head(1, -1 - value) : w.head(0, value);
    case "bigint":
      if (value < -(2n ** 63n) || value >= 2n ** 64n) {
        throw new TypeError("a bigint must fit 64 bits");
      }
      return value < 0n ? w.head(1, -1n - value) : w.head(0, value);
    case "string": {
      const bytes = utf8.encode(value);
      w.head(3, bytes.byteLength);
      return w.bytes(bytes);
    }
    case "object":
      break;
    default:
      throw new TypeError(`a ${typeof value} cannot be sent`);
  }
  if (Array.isArray(value)) {
    w.head(4, value.length);
    for (const item of value) write(w, item, depth + 1);
    return;
  }
  if (ArrayBuffer.isView(value) || value instanceof ArrayBuffer) {
    const tag = TAG_OF_ARRAY.get(Object.getPrototypeOf(value)) ?? 64;
    const bytes = value instanceof ArrayBuffer
      ? new Uint8Array(value)
      : new Uint8Array(value.buffer, value.byteOffset, value.byteLength);
    if (tag !== 64) w.head(6, tag);
    w.head(2, bytes.byteLength);
    return w.bytes(bytes);
  }
  const proto = Object.getPrototypeOf(value);
  if (proto !== Object.prototype && proto !== null) {
    throw new TypeError(`a ${proto.constructor?.name ?? "class"} instance cannot be sent`);
  }
  const entries = Object.entries(value).filter(([, item]) => item !== undefined);
  w.head(5, entries.length);
  for (const [name, item] of entries) {
    write(w, name, depth);
    write(w, item, depth + 1);
  }
}

/** Encode a call's arguments. Throws a TypeError for a value that cannot be
 * sent, and a RangeError for a body over the 16 MiB limit. */
export function encodeRpc(value: unknown): Uint8Array {
  const w = new Writer();
  write(w, value, 0);
  if (w.size > MAX_RPC_BODY_BYTES) {
    throw new RangeError(`the arguments are ${w.size} bytes (limit ${MAX_RPC_BODY_BYTES})`);
  }
  return w.finish();
}

class Reader {
  readonly #view: DataView;
  #at = 0;

  constructor(readonly bytes: Uint8Array) {
    this.#view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  }

  get done(): boolean {
    return this.#at === this.bytes.byteLength;
  }

  #take(n: number): number {
    const at = this.#at;
    if (n > this.bytes.byteLength - at) throw new Error("truncated CBOR");
    this.#at += n;
    return at;
  }

  #argument(info: number): number | bigint {
    if (info < 24) return info;
    if (info === 24) return this.#view.getUint8(this.#take(1));
    if (info === 25) return this.#view.getUint16(this.#take(2));
    if (info === 26) return this.#view.getUint32(this.#take(4));
    if (info === 27) {
      const n = this.#view.getBigUint64(this.#take(8));
      return n <= BigInt(Number.MAX_SAFE_INTEGER) ? Number(n) : n;
    }
    throw new Error("unsupported CBOR length");
  }

  #slice(n: number | bigint): Uint8Array {
    if (typeof n !== "number") throw new Error("truncated CBOR");
    const at = this.#take(n);
    return this.bytes.subarray(at, at + n);
  }

  value(depth: number): RpcValue {
    if (depth > MAX_DEPTH) throw new Error("CBOR nests too deeply");
    const initial = this.#view.getUint8(this.#take(1));
    const major = initial >> 5;
    const info = initial & 31;
    if (major === 7) {
      if (info === 20) return false;
      if (info === 21) return true;
      if (info === 22 || info === 23) return null;
      if (info === 26) return this.#view.getFloat32(this.#take(4));
      if (info === 27) return this.#view.getFloat64(this.#take(8));
      if (info === 25) {
        const bits = this.#view.getUint16(this.#take(2));
        const exponent = (bits >> 10) & 31;
        const mantissa = bits & 1023;
        const magnitude = exponent === 31
          ? (mantissa ? NaN : Infinity)
          : exponent === 0
          ? mantissa * 2 ** -24
          : (1 + mantissa / 1024) * 2 ** (exponent - 15);
        return bits & 0x8000 ? -magnitude : magnitude;
      }
      throw new Error("unsupported CBOR simple value");
    }
    const n = this.#argument(info);
    switch (major) {
      case 0:
        return n;
      case 1:
        return typeof n === "bigint" ? -1n - n : -1 - n;
      case 2:
        return this.#slice(n);
      case 3:
        return text.decode(this.#slice(n));
      case 4: {
        const items: RpcValue[] = [];
        for (let i = 0; i < n; i++) items.push(this.value(depth + 1));
        return items;
      }
      case 5: {
        const out: { [name: string]: RpcValue } = {};
        for (let i = 0; i < n; i++) {
          const name = this.value(depth + 1);
          if (typeof name !== "string") throw new Error("a CBOR map needs string keys");
          const item = this.value(depth + 1);
          // Defined, not assigned: a key named __proto__ stays plain data.
          Object.defineProperty(out, name, {
            value: item,
            enumerable: true,
            writable: true,
            configurable: true,
          });
        }
        return out;
      }
      default: {
        const array = ARRAY_OF_TAG.get(n as number);
        const bytes = array === undefined ? undefined : this.value(depth + 1);
        if (array === undefined || !(bytes instanceof Uint8Array)) {
          throw new Error(`unsupported CBOR tag ${n}`);
        }
        if (array === Uint8Array) return bytes;
        // A typed array needs an aligned start, which a slice of the frame
        // seldom has: the copy gives it one.
        return new array(bytes.slice().buffer);
      }
    }
  }
}

/** Decode a call's result. Bytes are views of `bytes`, not copies. */
export function decodeRpc(bytes: Uint8Array): RpcValue {
  const reader = new Reader(bytes);
  const value = reader.value(0);
  if (!reader.done) throw new Error("trailing CBOR bytes");
  return value;
}
