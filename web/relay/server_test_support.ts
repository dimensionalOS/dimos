// WebTransport peers used by the in-process relay tests.
import {
  ControlFrameReader,
  DataFrameStreamReader,
  decodeDatagram,
  type FrameHeader,
  type Msg,
} from "@dimos/shared";

export function certOpts(hashB64: string | undefined): WebTransportOptions {
  if (hashB64 === undefined) throw new Error("the relay advertises no certificate hash");
  return {
    serverCertificateHashes: [{
      algorithm: "sha-256",
      value: Uint8Array.from(atob(hashB64), (c) => c.charCodeAt(0)),
    }],
  };
}

export function within<T>(promise: Promise<T>, what: string, ms = 8000): Promise<T> {
  let timer: ReturnType<typeof setTimeout>;
  const timeout = new Promise<T>((_, reject) => {
    timer = setTimeout(() => reject(new Error(`${what} timed out after ${ms} ms`)), ms);
  });
  return Promise.race([promise, timeout]).finally(() => clearTimeout(timer));
}

/** Pull-based message queue over a stream of control frames (BYOB reads). */
export function controlQueue(readable: ReadableStream<Uint8Array>): () => Promise<Msg> {
  const queue: Msg[] = [];
  const waiters: ((msg: Msg) => void)[] = [];
  (async () => {
    const frames = new ControlFrameReader();
    const reader = readable.getReader({ mode: "byob" });
    while (true) {
      const { value, done } = await reader.read(new Uint8Array(8 * 1024));
      if (value && value.byteLength) {
        for (const msg of frames.push(value)) {
          const waiter = waiters.shift();
          if (waiter) waiter(msg);
          else queue.push(msg);
        }
      }
      if (done) break;
    }
  })().catch(() => {});
  return () => {
    const msg = queue.shift();
    if (msg) return Promise.resolve(msg);
    return new Promise<Msg>((resolve) => waiters.push(resolve));
  };
}

/** Pull-based message queue over incoming datagrams (junk skipped). */
export function datagramQueue(readable: ReadableStream<Uint8Array>): () => Promise<Msg> {
  const queue: Msg[] = [];
  const waiters: ((msg: Msg) => void)[] = [];
  (async () => {
    for await (const dg of readable) {
      const msg = decodeDatagram(dg);
      if (msg === null) continue;
      const waiter = waiters.shift();
      if (waiter) waiter(msg);
      else queue.push(msg);
    }
  })().catch(() => {});
  return () => {
    const msg = queue.shift();
    if (msg) return Promise.resolve(msg);
    return new Promise<Msg>((resolve) => waiters.push(resolve));
  };
}

/**
 * Collect forwarded data frames arriving on relay-initiated uni streams
 * (one frame per latest stream; back-to-back frames on a reliable channel's
 * persistent stream). `onAcceptLoopDeath` fires if the accept loop errors
 * for good (client-side bug 10).
 */
export function frameQueue(
  wt: WebTransport,
  onAcceptLoopDeath?: (e: unknown) => void,
): () => Promise<{ header: FrameHeader; payload: Uint8Array }> {
  const queue: { header: FrameHeader; payload: Uint8Array }[] = [];
  const waiters: ((f: { header: FrameHeader; payload: Uint8Array }) => void)[] = [];
  const deliver = (frame: { header: FrameHeader; payload: Uint8Array }) => {
    const waiter = waiters.shift();
    if (waiter) waiter(frame);
    else queue.push(frame);
  };
  (async () => {
    for await (const stream of wt.incomingUnidirectionalStreams) {
      (async () => {
        const frames = new DataFrameStreamReader();
        const reader = (stream as ReadableStream<Uint8Array>).getReader();
        while (true) {
          const { value, done } = await reader.read();
          if (value && value.byteLength) frames.push(value).forEach(deliver);
          if (done) break;
        }
      })().catch(() => {});
    }
  })().catch((e) => onAcceptLoopDeath?.(e));
  return () => {
    const frame = queue.shift();
    if (frame) return Promise.resolve(frame);
    return new Promise((resolve) => waiters.push(resolve));
  };
}
