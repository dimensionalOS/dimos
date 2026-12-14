/**
 * Watch a gateway's conversations and print what happens in them as JSON lines, for frontends outside Node (the robot
 * live view). Read-only: it attaches as a viewer and never sends.
 *
 *     node dimos/agents/frontends/watch/watch.ts --socket <gateway socket> [--all]
 *
 * It follows the newest conversation and every running one (``--all``: every conversation). Lines on stdout:
 *
 * - `{"type":"conversations","rows":[...]}`: the switcher rows, whenever they change.
 * - `{"type":"items","conversation":id,"items":[...],"history":bool}`: transcript items oldest first; the first line for a
 *   conversation carries its history (`history: true`), later lines only new items.
 * - `{"type":"live","conversation":id,"live":{...}}`: the in-flight state (the partial assistant message with its
 *   thinking, text and tool calls; the running tool slots), at most every `LIVE_MS`.
 * - `{"type":"closed","conversation":id}` when it stops following one; `{"type":"error","error":...}`.
 *
 * It exits when the gateway goes away; the caller restarts it.
 */
import type { Ref } from "@earendil-works/chord";
import type { ConversationId, EntryId } from "@earendil-works/pi-durable";
import { connect } from "#dimos/agents/sdk/main.ts";
import { unixSocket } from "#dimos/agents/sdk/node.ts";
import { ConversationContract } from "#dimos/agents/shared/protocol/conversation/contract.ts";
import { GatewayContract } from "#dimos/agents/shared/protocol/gateway/contract.ts";
import type { ConversationRow } from "#dimos/agents/shared/protocol/conversation/summary.ts";
import type { Transcript, TranscriptItem } from "#dimos/agents/shared/protocol/conversation/state.ts";

/** Least time between two `live` lines of one conversation, ms. */
const LIVE_MS = 100;

type Watched = {
  readonly ref: Ref<typeof ConversationContract>;
  readonly seen: Set<EntryId>;
  readonly stops: (() => void)[];
  liveTimer: ReturnType<typeof setTimeout> | null;
  liveAt: number;
};

/** Provider signatures: opaque, large, and of no use to a viewer. */
const DROPPED = new Set(["thoughtSignature", "thinkingSignature", "textSignature"]);

function emit(line: object): void {
  const text = JSON.stringify(line, (key, value: unknown) => (DROPPED.has(key) ? undefined : value));
  process.stdout.write(`${text}\n`);
}

function option(name: string): string | null {
  const at = process.argv.indexOf(name);
  return at >= 0 && at + 1 < process.argv.length ? process.argv[at + 1] : null;
}

/** The conversations to follow: the newest one and every running one (or all). */
function wanted(rows: readonly ConversationRow[], all: boolean): Set<ConversationId> {
  if (all) return new Set(rows.map((row) => row.id));
  const ids = new Set(rows.filter((row) => row.running !== null).map((row) => row.id));
  const newest = [...rows].sort((a, b) => b.updatedAt - a.updatedAt)[0];
  if (newest !== undefined) ids.add(newest.id);
  return ids;
}

/** The transcript's items, oldest first (the order the gateway sends them in). */
function itemsOldestFirst(transcript: Transcript): TranscriptItem[] {
  return [...transcript.items];
}

async function main(): Promise<number> {
  const socket = option("--socket");
  if (socket === null) {
    process.stderr.write("watch needs --socket <gateway socket>\n");
    return 2;
  }
  const all = process.argv.includes("--all");
  const client = await connect(unixSocket({ path: socket, label: "watch" }));
  const gateway = await Promise.race([client.host.get(GatewayContract, {}), client.ended]);
  if (gateway === undefined) {
    process.stderr.write("watch: the gateway closed the connection\n");
    return 1;
  }
  const watched = new Map<ConversationId, Watched>();
  // Conversations being attached: a second rows change must not attach one twice.
  const attaching = new Set<ConversationId>();

  const sendLive = (id: ConversationId, entry: Watched): void => {
    entry.liveTimer = null;
    entry.liveAt = Date.now();
    emit({ type: "live", conversation: id, live: entry.ref.live.value });
  };

  const follow = async (id: ConversationId): Promise<void> => {
    attaching.add(id);
    let ref: Ref<typeof ConversationContract>;
    try {
      ref = await client.host.get(ConversationContract, { conversation: id, role: "viewer" });
    } finally {
      attaching.delete(id);
    }
    const entry: Watched = { ref, seen: new Set(), stops: [], liveTimer: null, liveAt: 0 };
    watched.set(id, entry);
    let first = true;
    const onTranscript = (): void => {
      const fresh = itemsOldestFirst(ref.transcript.value).filter((item) => !entry.seen.has(item.entry));
      for (const item of fresh) entry.seen.add(item.entry);
      if (fresh.length > 0 || first) emit({ type: "items", conversation: id, items: fresh, history: first });
      first = false;
    };
    const onLive = (): void => {
      if (entry.liveTimer !== null) return;
      const wait = Math.max(0, entry.liveAt + LIVE_MS - Date.now());
      entry.liveTimer = setTimeout(() => sendLive(id, entry), wait);
    };
    entry.stops.push(ref.transcript.subscribe(onTranscript), ref.live.subscribe(onLive));
    onTranscript();
    sendLive(id, entry);
  };

  const unfollow = (id: ConversationId): void => {
    const entry = watched.get(id);
    if (entry === undefined) return;
    watched.delete(id);
    for (const stop of entry.stops) stop();
    if (entry.liveTimer !== null) clearTimeout(entry.liveTimer);
    entry.ref.release();
    emit({ type: "closed", conversation: id });
  };

  const onRows = (): void => {
    const rows = gateway.conversations.value;
    emit({ type: "conversations", rows });
    const ids = wanted(rows, all);
    for (const id of [...watched.keys()]) if (!ids.has(id)) unfollow(id);
    for (const id of ids)
      if (!watched.has(id) && !attaching.has(id))
        follow(id).catch((error: unknown) => emit({ type: "error", conversation: id, error: String(error) }));
  };
  const stopRows = gateway.conversations.subscribe(onRows);
  onRows();
  await client.ended;
  stopRows();
  return 0;
}

main().then(
  (code) => process.exit(code),
  (error: unknown) => {
    emit({ type: "error", error: String(error) });
    process.exit(1);
  },
);
