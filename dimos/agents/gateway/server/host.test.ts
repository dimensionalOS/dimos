import assert from "node:assert/strict";
import type { AgentModuleName } from "#dimos/agents/shared/protocol/runtime/event.ts";
import type { AgentPaths } from "#dimos/agents/gateway/config/paths.ts";
import type { ChildProcess } from "node:child_process";
import type { Host, Readable, Ref, WebSocketLike } from "@earendil-works/chord";
import type { ModelRef } from "@earendil-works/pi-durable";
import type { Message, Provider } from "@earendil-works/pi-ai";
import type { TerminalId } from "#dimos/agents/shared/protocol/auth.ts";
import { ConfigStore } from "#dimos/agents/gateway/config/store.ts";
import { ConversationContract } from "#dimos/agents/shared/protocol/conversation/contract.ts";
import { GatewayContract } from "#dimos/agents/shared/protocol/gateway/contract.ts";
import { GatewayRunning, GatewayServer } from "#dimos/agents/gateway/server/host.ts";
import { LifecycleContract } from "#dimos/agents/shared/protocol/lifecycle/contract.ts";
import { agentPaths } from "#dimos/agents/gateway/config/paths.ts";
import { createHost, webSocketLink } from "@earendil-works/chord";
import { createServer } from "node:net";
import { createInterface } from "node:readline";
import { json } from "node:stream/consumers";
import { unixSocket } from "#dimos/agents/sdk/node.ts";
import { dirname, join } from "node:path";
import { fauxAssistantMessage, fauxToolCall } from "@earendil-works/pi-ai";
import { GENERAL_PROFILE, profileIdentity } from "#dimos/agents/shared/protocol/profiles.ts";
import { gatewayState, stopGateway } from "#dimos/agents/cli/process.ts";
import { mkdir, mkdtemp, readFile, rm, stat, writeFile } from "node:fs/promises";
import { newActionRequest, newUserRequest } from "#dimos/agents/shared/protocol/actions/request.ts";
import { EventEmitter, once } from "node:events";
import { parseJobName } from "#dimos/agents/harness/jobs/registry.ts";
import { parseTimeZone } from "#dimos/agents/harness/jobs/cron.ts";
import { randomUUID } from "node:crypto";
import { reachable } from "#dimos/agents/shared/socket.ts";
import { runGateway } from "#dimos/agents/gateway/main.ts";
import { scriptedModel } from "#dimos/agents/test/scripted-model.ts";
import { setTimeout as delay } from "node:timers/promises";
import { spawn } from "node:child_process";
import { test } from "node:test";
import { tmpdir } from "node:os";

const PACKAGE = dirname(dirname(import.meta.dirname));

const CHECKOUT = dirname(dirname(PACKAGE));

type ClientPrincipal = { readonly kind: "gateway" };

type Client = { readonly host: Host<ClientPrincipal>; readonly socket: WebSocketLike };

type OwnerConversation = Extract<Ref<typeof ConversationContract>, { readonly variant: "owner" }>;

test(
  "profile edits and agent saves publish immediately while conversation identities stay frozen",
  { timeout: 30_000 },
  async (t) => {
    const { root, paths, remove } = await scratch();
    const scripted = scriptedModel();
    const faux = scripted.models.getProvider("faux");
    assert.ok(faux);
    await startGateway(t, root, paths, faux, scripted.model);
    t.after(remove);
    const client = await connect(paths, randomUUID() as TerminalId, "profiles");
    t.after(() => client.host.close());
    const gateway = await client.host.get(GatewayContract, {});
    assert.equal(gateway.variant, "owner");
    if (gateway.variant !== "owner") return;
    const options = await gateway.profileOptions({});
    assert.ok(options.ok);
    assert.ok(options.value.skills.some((skill) => skill.name === "dimensional"));
    const { id: _id, ...general } = GENERAL_PROFILE;
    const draft = { ...general, name: "Snack sorter", role: "SORT_SNACKS_BY_TYPE" };
    const saved = await gateway.saveProfile({ profile: draft });
    assert.ok(saved.ok);
    const profile = saved.value;
    await until(gateway.profiles, (catalog) => catalog.profiles.find((entry) => entry.id === profile.id));
    assert.ok((await gateway.setDefaultProfile({ profile: profile.id })).ok);
    const made = await gateway.createConversation({ request: newActionRequest(), cwd: root });
    assert.ok(made.ok);
    const row = await until(gateway.conversations, (rows) =>
      rows.find((row) => row.id === made.value.conversation && row.profile?.id === profile.id),
    );
    assert.deepEqual(row.profile, profileIdentity(profile));
    const conversation = await client.host.get(ConversationContract, { conversation: row.id, role: "owner" });
    assert.equal(conversation.variant, "owner");
    if (conversation.variant !== "owner") return;
    assert.ok(
      (await gateway.saveProfile({ profile: { ...profile, name: "Edited snack sorter", role: "NEW_ROLE" } })).ok,
    );
    await until(gateway.profiles, (catalog) => catalog.profiles.find((entry) => entry.name === "Edited snack sorter"));
    const manifest = join(paths.profilesDir, "snack-sorter", "SKILL.md");
    await writeFile(manifest, (await readFile(manifest, "utf8")).replace("NEW_ROLE", "Edited on disk."));
    await until(gateway.profiles, (catalog) => catalog.profiles.find((entry) => entry.role === "Edited on disk."));
    const renamed = await gateway.saveProfile({
      edit: { id: profile.id, expected: { name: "Edited snack sorter" }, changes: { name: "Sorter" } },
    });
    assert.ok(renamed.ok);
    assert.equal(renamed.value.role, "Edited on disk.");
    const edit = { id: profile.id, expected: { role: "NEW_ROLE" }, changes: { role: "From the editor." } };
    const conflict = await gateway.saveProfile({ edit });
    assert.ok(!conflict.ok && conflict.refusal.code === "profile_changed");
    assert.equal(conflict.refusal.current.role, "Edited on disk.");
    assert.match(await readFile(manifest, "utf8"), /Edited on disk\./);

    // A confirmation only covers the version the user was asked about.
    await writeFile(manifest, (await readFile(manifest, "utf8")).replace("Edited on disk.", "Edited again."));
    const changedAgain = await gateway.saveProfile({
      edit: { ...edit, expected: { role: conflict.refusal.current.role } },
    });
    assert.ok(!changedAgain.ok && changedAgain.refusal.code === "profile_changed");
    const confirmed = { ...edit, expected: { role: changedAgain.refusal.current.role } };
    await writeFile(
      manifest,
      (await readFile(manifest, "utf8")).replace("displayName: Sorter", "displayName: Updated sorter"),
    );
    const overwritten = await gateway.saveProfile({ edit: confirmed });
    assert.ok(overwritten.ok);
    assert.equal(overwritten.value.name, "Updated sorter");
    assert.equal(overwritten.value.role, "From the editor.");
    assert.deepEqual(await gateway.saveProfile({ edit: confirmed }), overwritten);
    assert.equal((await gateway.deleteProfile({ profile: GENERAL_PROFILE.id })).ok, false);
    assert.ok((await gateway.deleteProfile({ profile: profile.id })).ok);
    await until(gateway.profiles, (catalog) =>
      catalog.profiles.length === 1 && catalog.defaultProfile === null ? catalog : undefined,
    );
    assert.equal((await gateway.saveProfile({ profile })).ok, false);
    const fromAgent = { ...draft, name: "Agent-created" };
    scripted.script([
      (request) => {
        assert.match(JSON.stringify(request.messages), /SORT_SNACKS_BY_TYPE/);
        assert.doesNotMatch(JSON.stringify(request.messages), /NEW_ROLE/);
        return fauxAssistantMessage([fauxToolCall("profile", { op: "save", profile: fromAgent })], {
          stopReason: "toolUse",
        });
      },
      fauxAssistantMessage("Saved the new profile."),
    ]);
    const sent = await conversation.send({
      request: newUserRequest(),
      text: "Save another profile.",
      images: [],
      whenBusy: "followUp",
    });
    assert.ok(sent.ok);
    await until(conversation.outcomes, (rows) => rows.find((entry) => entry.submission === sent.value.submission));
    await until(gateway.profiles, (catalog) => catalog.profiles.find((entry) => entry.name === fromAgent.name));
    assert.deepEqual(
      gateway.conversations.value.find((entry) => entry.id === row.id)?.profile,
      profileIdentity(profile),
    );
    assert.equal(gateway.runs.value.filter((run) => run.alive).length, 0);
    assert.equal(gateway.modules.value.length, 0);
  },
);

/** A free TCP port nothing listens on, so the gateway's DimOS link stays down. */
async function freePort(): Promise<number> {
  const server = createServer();
  server.listen(0, "127.0.0.1");
  await once(server, "listening");
  const address = server.address();
  server.close();
  if (address === null || typeof address === "string") throw new Error("no port");
  return address.port;
}

/** A scratch home for every file the gateway owns; the caller removes it after whatever runs in it stopped. */
async function scratch(): Promise<{ readonly root: string; readonly paths: AgentPaths; remove(): Promise<void> }> {
  const root = await mkdtemp(join(tmpdir(), "dimos-agent-gateway-"));
  const paths = agentPaths({
    HOME: root,
    XDG_CONFIG_HOME: join(root, "config"),
    XDG_DATA_HOME: join(root, "data"),
    XDG_STATE_HOME: join(root, "state"),
    XDG_CACHE_HOME: join(root, "cache"),
    XDG_RUNTIME_DIR: join(root, "run"),
  });
  return { root, paths, remove: () => rm(root, { recursive: true, force: true }) };
}

function opened(socket: WebSocketLike): Promise<void> {
  return new Promise((resolve, reject) => {
    socket.addEventListener("open", () => resolve());
    socket.addEventListener("error", () => reject(new Error("the socket failed to open")));
  });
}

/**
 * A Chord client host over the real socket through `ws`, as every Node frontend connects. The link wraps the socket
 * before its `open` event: the gateway's `hello` can arrive in the same read as the upgrade response, and the stream
 * flows on nextTick, before a promise continuation would attach the link's listener.
 */
async function connect(paths: AgentPaths, terminal: TerminalId, label: string): Promise<Client> {
  const socket = unixSocket({ path: paths.socket, terminal, label })();
  const open = opened(socket);
  const host = createHost<ClientPrincipal>({ name: `client-${label}`, self: { kind: "gateway" }, kind: "client" });
  host.connect(webSocketLink(socket), { principal: { kind: "gateway" } });
  try {
    await open;
  } catch (error) {
    await host.close();
    throw error;
  }
  return { host, socket };
}

/** Resolves with the first non-undefined pick of the readable's values, now or later. */
function until<T, R>(readable: Readable<T>, pick: (value: T) => R | undefined): Promise<R> {
  return new Promise((resolve) => {
    let settled = false;
    // The listener runs once synchronously inside `subscribe`, before `stop` exists; the unsubscribe waits a microtask.
    const stop = readable.subscribe((value) => {
      if (settled) return;
      const picked = pick(value);
      if (picked === undefined) return;
      settled = true;
      resolve(picked);
      queueMicrotask(() => stop());
    });
  });
}

/**
 * The real gateway composition root in this process, with the faux provider beside the built-in ones; it answers once
 * this resolves, and the test's `after` hook stops it through the lifecycle object if the test did not.
 */
async function startGateway(
  t: { after(fn: () => Promise<void>): void },
  root: string,
  paths: AgentPaths,
  faux: Provider,
  model: ModelRef,
): Promise<{ readonly stopped: Promise<void> }> {
  await (await ConfigStore.open(paths.configFile)).update({ model, workspace: root });
  const running = runGateway({
    paths,
    install: {
      root: CHECKOUT,
      python: join(CHECKOUT, ".venv", "bin", "python"),
      cli: join(CHECKOUT, ".venv", "bin", "dimos"),
      mcpUrl: new URL(`http://127.0.0.1:${await freePort()}/mcp`),
      runsDir: join(root, "runs"),
      stateDir: join(root, "state", "dimos"),
    },
    bundledSkillsDir: join(PACKAGE, "harness", "skills"),
    env: { PATH: process.env.PATH, HOME: root },
    providers: [faux],
  });
  t.after(async () => {
    if (!(await reachable(paths.socket, 500))) return;
    try {
      const stopper = await connect(paths, randomUUID() as TerminalId, "stop");
      const lifecycle = await stopper.host.get(LifecycleContract, {});
      if (lifecycle.variant === "owner") await lifecycle.stop({});
      await stopper.host.close();
    } catch {
      // The lifecycle object did not answer; the gateway's SIGTERM handler is the other shutdown path.
      process.kill(process.pid, "SIGTERM");
    }
    await running;
  });
  // The socket listens before the objects are served, so wait until a client is accepted, not just connected.
  const deadline = Date.now() + 60_000;
  for (;;) {
    try {
      const probe = await connect(paths, randomUUID() as TerminalId, "probe");
      await probe.host.close();
      return { stopped: running };
    } catch {
      if (Date.now() > deadline) throw new Error("the gateway did not start serving within 60 s");
      await delay(50);
    }
  }
}

test("sdk CLI replies with JSON and serves entries committed before it attaches", { timeout: 30_000 }, async (t) => {
  const { root, paths, remove } = await scratch();
  const scripted = scriptedModel();
  const faux = scripted.models.getProvider("faux");
  assert(faux);
  const gate = new EventEmitter();
  const secondTurn = once(gate, "started", { signal: t.signal });
  const finish = once(gate, "finish");
  t.after(() => {
    gate.emit("finish");
  });
  scripted.script([
    fauxAssistantMessage("First answer"),
    async () => {
      gate.emit("started");
      await finish;
      return fauxAssistantMessage("Second answer");
    },
  ]);
  await startGateway(t, root, paths, faux, scripted.model);
  t.after(remove);

  const sdk = (...args: string[]) =>
    spawn(process.execPath, [join(PACKAGE, "cli/main.ts"), "sdk", ...args], {
      env: { ...process.env, XDG_RUNTIME_DIR: dirname(paths.socket) },
      stdio: ["pipe", "pipe", "inherit"],
      signal: t.signal,
    });
  const call = (body: object, ...args: string[]) => {
    const child = sdk(...args);
    child.stdin.end(JSON.stringify(body));
    return json(child.stdout);
  };
  assert.deepEqual(await call({}, "createConversation"), {
    status: 400,
    refusal: "invalid",
    error: "createConversation: invalid arguments",
  });
  const created = (await call({ request: newActionRequest(), cwd: root }, "createConversation")) as {
    value: { conversation: number };
  };
  const id = String(created.value.conversation);
  assert.deepEqual(await call({}, "conversation", id), {
    value: { transcript: { items: [], omitted: 0 }, turn: null },
  });
  for (const text of ["first", "second"])
    await call({ text, request: newUserRequest(), images: [], whenBusy: "followUp" }, "send", id);
  await secondTurn;
  const snapshot = (await call({}, "conversation", id)) as { value: { transcript: { items: unknown[] } } };
  assert(snapshot.value.transcript.items.length > 1);

  const served = sdk("serve");
  const closed = once(served, "close");
  served.stdin.write(JSON.stringify({ id: 7, operation: "conversation", conversation: Number(id) }) + "\n");
  let replied = false;
  let watched = false;
  try {
    for await (const line of createInterface({ input: served.stdout })) {
      const event = JSON.parse(line);
      if (event.reply === 7) {
        assert.deepEqual(event.value.transcript, snapshot.value.transcript);
        replied = true;
      }
      if (event.type === "agent/chat" && event.entries) {
        assert.deepEqual(event.entries, snapshot.value.transcript.items);
        watched = true;
      }
      if (replied && watched) return;
    }
    assert.fail("serve exited before replying and emitting the conversation entries");
  } finally {
    served.stdin.end();
    await closed;
  }
});

test("file and stream references reach the model as ordinary text", { timeout: 120_000 }, async (t) => {
  const { root, paths, remove } = await scratch();
  const secret = `file-content-${randomUUID()}`;
  await writeFile(join(root, "notes.txt"), secret);
  await writeFile(
    join(root, "camera.png"),
    Buffer.from(
      "iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mP8/x8AAwMCAO+/l9sAAAAASUVORK5CYII=",
      "base64",
    ),
  );
  const text =
    'inspect notes.txt "camera.png" stream://camera%2Ffront "stream://camera front" @notes.txt @camera.png @missing/ref';
  const scripted = scriptedModel();
  const faux = scripted.models.getProvider("faux");
  assert(faux !== undefined);
  let messages: readonly Message[] = [];
  scripted.script([
    (request) => {
      messages = request.messages;
      return fauxAssistantMessage("Paths received.");
    },
  ]);
  await startGateway(t, root, paths, faux, scripted.model);
  t.after(remove);
  const client = await connect(paths, randomUUID() as TerminalId, "path-text");
  t.after(() => client.host.close());
  const gateway = await client.host.get(GatewayContract, {});
  assert(gateway.variant === "owner");
  const created = await gateway.createConversation({ request: newActionRequest(), cwd: root });
  assert(created.ok);
  const owner = await client.host.get(ConversationContract, {
    conversation: created.value.conversation,
    role: "owner",
  });
  assert(owner.variant === "owner");
  const sent = await owner.send({ request: newUserRequest(), text, images: [], whenBusy: "followUp" });
  assert(sent.ok);
  const outcome = await until(owner.outcomes, (rows) => rows.find((row) => row.submission === sent.value.submission));
  assert.equal(outcome.status, "done");
  const message = messages.findLast((message) => message.role === "user");
  assert(message !== undefined);
  assert(typeof message.content !== "string");
  assert.deepEqual(message.content.at(-1), { type: "text", text });
  assert(message.content.every((part) => part.type === "text"));
  assert(!JSON.stringify(messages).includes(secret));
  const input = await until(owner.transcript, (transcript) => transcript.items.find((item) => item.kind === "input"));
  assert(input.kind === "input");
  assert.equal(input.input.text, text);
  assert.equal(input.input.render, null);
});

test(
  "multiple owners and an explicit viewer, idempotent sends, outcomes, a dead link and a reconnect",
  { timeout: 120_000 },
  async (t) => {
    const { root, paths, remove } = await scratch();
    const scripted = scriptedModel();
    const faux = scripted.models.getProvider("faux");
    assert(faux !== undefined);
    scripted.script([fauxAssistantMessage("The first answer."), fauxAssistantMessage("The second answer.")]);
    const gateway = await startGateway(t, root, paths, faux, scripted.model);
    t.after(remove);
    const A_ID = randomUUID() as TerminalId;
    const B_ID = randomUUID() as TerminalId;
    const a = await connect(paths, A_ID, "tui-a");
    const b = await connect(paths, B_ID, "tui-b");
    t.after(async () => {
      await a.host.close();
      await b.host.close();
    });

    const gw = await a.host.get(GatewayContract, {});
    assert.equal(gw.variant, "owner", "every terminal on the socket operates the system");
    if (gw.variant !== "owner") return;
    const created = await gw.createConversation({ request: newActionRequest(), cwd: root });
    assert.equal(created.ok, true);
    if (!created.ok) return;
    const { conversation } = created.value;
    const row = await until(gw.conversations, (rows) => rows.find((candidate) => candidate.id === conversation));
    assert.deepEqual(
      { parent: row.parent, title: row.title, cwd: row.cwd },
      { parent: null, title: "(empty)", cwd: root },
    );

    const owner = await a.host.get(ConversationContract, { conversation, role: "owner" });
    assert.equal(owner.variant, "owner");
    if (owner.variant !== "owner") return;
    const otherOwner = await b.host.get(ConversationContract, { conversation, role: "owner" });
    assert.equal(otherOwner.variant, "owner", "both clients can control the same conversation");
    if (otherOwner.variant !== "owner") return;
    const viewer = await b.host.get(ConversationContract, { conversation, role: "viewer" });
    assert.equal(viewer.variant, "viewer", "an explicit viewer request remains read-only");
    // A member outside the held variant, called on purpose: Chord refuses it on the wire.
    await assert.rejects(
      (viewer as unknown as OwnerConversation).send({
        request: newUserRequest(),
        text: "x",
        images: [],
        whenBusy: "steer",
      }),
      (error: unknown) => error instanceof Error && "code" in error && error.code === "not_in_variant",
    );

    const request = newUserRequest();
    const args = { request, text: "hello", images: [], whenBusy: "followUp" as const };
    const first = await owner.send(args);
    const again = await owner.send(args);
    assert.equal(first.ok, true);
    if (!first.ok) return;
    assert.deepEqual(again, first, "the same request answers with the first submission");
    const outcome = await until(owner.outcomes, (rows) =>
      rows.find((candidate) => candidate.submission === first.value.submission),
    );
    assert.deepEqual({ status: outcome.status, request: outcome.request }, { status: "done", request });
    const answer = await until(owner.transcript, (transcript) =>
      transcript.items.find((item) => item.kind === "assistant"),
    );
    assert.deepEqual(answer.kind === "assistant" ? answer.message.content : null, [
      { type: "text", text: "The first answer." },
    ]);
    const input = await until(owner.transcript, (transcript) => transcript.items.find((item) => item.kind === "input"));
    assert.deepEqual(input.kind === "input" ? input.input.source : null, { kind: "user", request });

    assert.deepEqual(await owner.configure({ model: scripted.model, thinkingLevel: null }), { ok: true, value: null });
    const moduleRefused = await gw.createModule({
      name: "door_watch" as AgentModuleName,
      path: join(root, "door_watch.py"),
      owner: conversation,
    });
    assert.equal(moduleRefused.ok, false);
    if (moduleRefused.ok) return;
    assert.equal(moduleRefused.refusal.code, "dimos_unavailable");

    const secondRequest = newUserRequest();
    const secondArgs = {
      request: secondRequest,
      text: "from the second client",
      images: [],
      whenBusy: "followUp" as const,
    };
    const second = await otherOwner.send(secondArgs);
    assert.equal(second.ok, true);
    if (!second.ok) return;
    assert.notEqual(second.value.submission, first.value.submission);
    const secondOutcome = await until(owner.outcomes, (rows) =>
      rows.find((candidate) => candidate.submission === second.value.submission),
    );
    assert.deepEqual(
      { status: secondOutcome.status, request: secondOutcome.request },
      { status: "done", request: secondRequest },
    );
    await until(viewer.transcript, (transcript) =>
      transcript.items.find(
        (item) =>
          item.kind === "assistant" &&
          item.message.content.some((part) => part.type === "text" && part.text === "The second answer."),
      ),
    );

    a.socket.close();
    assert.deepEqual(
      await otherOwner.send(secondArgs),
      second,
      "another client stays usable after the first disconnects",
    );
    const a2 = await connect(paths, A_ID, "tui-a");
    t.after(() => a2.host.close());
    const back = await a2.host.get(ConversationContract, { conversation, role: "owner" });
    assert.equal(back.variant, "owner", "reconnection does not depend on another client's attachment");
    if (back.variant !== "owner") return;
    assert.deepEqual(await back.send(args), first, "a retry after reconnect returns the original submission");
    const userInputs = back.transcript.value.items.filter(
      (item) => item.kind === "input" && item.input.source.kind === "user",
    );
    assert.equal(userInputs.length, 2, "each client's request appears once in the shared transcript");
    viewer.release();
    otherOwner.release();
    back.release();

    const jobGateway = await b.host.get(GatewayContract, {});
    assert(jobGateway.variant === "owner");
    const job = {
      name: parseJobName("shared_job"),
      cron: "0 0 1 1 *",
      timeZone: parseTimeZone("UTC"),
      action: { kind: "notify" as const, text: "scheduled input" },
      conversation,
    };
    assert.deepEqual(jobGateway.jobs.value, [], "the jobs document need not exist at startup");
    const createdJob = await jobGateway.createJob(job);
    assert(createdJob.ok);
    const jobRow = await until(jobGateway.jobs, (rows) =>
      rows.find((row) => row.name === job.name && row.nextDue !== null),
    );
    assert.equal(jobRow.upcoming.length, 3);
    assert.equal(jobRow.nextDue, createdJob.value.nextDue);
    const changedJob = await jobGateway.updateJob({ ...job, cron: "0 12 1 1 *" });
    assert(changedJob.ok);
    const savedJob = await until(jobGateway.jobs, (rows) =>
      rows.find(
        (row) => row.name === job.name && row.cron === "0 12 1 1 *" && row.nextDue === changedJob.value.nextDue,
      ),
    );

    const lifecycle = await b.host.get(LifecycleContract, {});
    assert.equal(lifecycle.variant, "owner");
    if (lifecycle.variant !== "owner") return;
    assert.equal(lifecycle.process.value.pid, process.pid);
    assert.deepEqual(await lifecycle.stop({}), { ok: true, value: null });
    await gateway.stopped;
    assert.deepEqual(await gatewayState(paths, 500), { kind: "stopped" });

    const restarted = await startGateway(t, root, paths, faux, scripted.model);
    const c = await connect(paths, randomUUID() as TerminalId, "after-restart");
    t.after(() => c.host.close());
    const recovered = await c.host.get(GatewayContract, {});
    assert(recovered.variant === "owner");
    assert.deepEqual(recovered.jobs.value, [savedJob], "the store initializes its cells from durable state");
    assert.equal(recovered.conversations.value.find((row) => row.id === conversation)?.title, "hello");
    assert.deepEqual(await recovered.deleteJob({ name: job.name }), { ok: true, value: null });
    await until(recovered.jobs, (rows) => (rows.length === 0 ? true : undefined));
    const stop = await c.host.get(LifecycleContract, {});
    assert(stop.variant === "owner");
    await stop.stop({});
    await restarted.stopped;
  },
);

function holdSocket(path: string): Promise<ChildProcess> {
  const child = spawn(process.execPath, [
    "--input-type=module",
    "-e",
    'import {createServer} from "node:net";createServer(() => {}).listen(process.argv[1],()=>process.stdout.write("ready"));',
    path,
  ]);
  return once(child.stdout, "data").then(() => child);
}

test("status answers within its limit for a stale socket file and for a socket nobody answers on", async (t) => {
  const { paths, remove } = await scratch();
  t.after(remove);
  await (await GatewayServer.bind(paths.socket)).close();

  const holder = await holdSocket(paths.socket);
  t.after(async () => {
    holder.kill("SIGKILL");
  });
  let started = performance.now();
  assert.deepEqual(await gatewayState(paths, 500), { kind: "not_answering" });
  assert(performance.now() - started < 1_500, "a socket that accepts and never answers does not hang status");
  await assert.rejects(GatewayServer.bind(paths.socket), GatewayRunning);

  holder.kill("SIGKILL");
  await once(holder, "exit");
  started = performance.now();
  assert.deepEqual(await gatewayState(paths, 500), { kind: "stale_socket" });
  assert(performance.now() - started < 1_000, "a stale socket file does not hang status");

  const replacement = await GatewayServer.bind(paths.socket);
  assert.deepEqual(await gatewayState(paths, 500), { kind: "not_answering" }, "bound, not yet serving");
  await replacement.close();

  const stale = await holdSocket(paths.socket);
  stale.kill("SIGKILL");
  await once(stale, "exit");
  assert.equal(await stopGateway(paths), "not_running");
  await assert.rejects(stat(paths.socket), { code: "ENOENT" }, "stop removes the stale socket file");
});

test(
  "a running conversation picks up a new skill override, snapshots explicit invocations, and restores the bundled skill",
  { timeout: 60_000 },
  async (t) => {
    const { root, paths, remove } = await scratch();
    t.after(remove);
    assert.equal(paths.userSkillsDir, join(root, "data", "dimos", "agent", "skills"));
    const skillDir = join(paths.userSkillsDir, "dimensional");
    const path = join(skillDir, "SKILL.md");
    const reference = join(skillDir, "references", "guide.txt");
    const body = `---\nname: dimensional\ndescription: User override\n---\nRead references/guide.txt.\n${"Complete instructions. ".repeat(200)}END OF SKILL`;
    const scripted = scriptedModel();
    const faux = scripted.models.getProvider("faux");
    assert.ok(faux);
    const raw = "/skill:dimensional  explain this\nusing the reference";
    let modelCalls = 0;
    let receivedSkillBody = false;
    scripted.script([
      fauxAssistantMessage("Ready."),
      (request) => {
        modelCalls += 1;
        const text = JSON.stringify(request);
        assert.ok(text.includes(path), "the prompt and explicit instruction use the custom skill");
        const update = request.messages.filter((message) => message.role === "system").at(-1);
        assert.ok(update);
        assert.ok(
          update.sections?.skills?.includes(`User override (${path})`),
          "the skill changed in the system prompt",
        );
        assert.equal(update.toolsAdded, undefined);
        const message = request.messages.findLast((message) => message.role === "user");
        assert.ok(message && typeof message.content !== "string");
        assert.ok(message.content.some((block) => block.type === "text" && block.text === raw));
        receivedSkillBody = message.content.some((block) => block.type === "text" && block.text.includes(body));
        assert.ok(text.includes(skillDir), "relative references have the skill base directory");
        assert.ok(!text.includes("Read and follow"), "the harness does not ask the model to load the skill");
        return fauxAssistantMessage([fauxToolCall("read", { path: reference }, { id: "call_reference" })], {
          stopReason: "toolUse",
        });
      },
      (request) => {
        modelCalls += 1;
        const results = request.messages.filter((message) => message.role === "toolResult");
        assert.equal(results.length, 1);
        const text = JSON.stringify(results);
        assert.ok(text.includes("Supporting reference from the selected skill."));
        return fauxAssistantMessage("Used the loaded skill and read its supporting reference.");
      },
      (request) => {
        const update = request.messages.filter((message) => message.role === "system").at(-1);
        const section = update?.sections?.skills;
        assert.ok(section);
        assert.ok(section.includes("dimensional:"));
        assert.ok(!section.includes(path), "the removed override left the system prompt");
        return fauxAssistantMessage("Using the bundled skill list.");
      },
    ]);
    const gateway = await startGateway(t, root, paths, faux, scripted.model);
    const client = await connect(paths, randomUUID() as TerminalId, "skill-client");
    t.after(() => client.host.close());
    const gw = await client.host.get(GatewayContract, {});
    assert.equal(gw.variant, "owner");
    if (gw.variant !== "owner") return;
    const bundled = gw.skills.value.find((skill) => skill.name === "dimensional");
    assert.ok(bundled);
    assert.ok(gw.skills.value.some((skill) => skill.name === "dimos-runtime"));
    const created = await gw.createConversation({ request: newActionRequest(), cwd: root });
    assert.ok(created.ok);
    const conversation = await client.host.get(ConversationContract, {
      conversation: created.value.conversation,
      role: "owner",
    });
    assert.equal(conversation.variant, "owner");
    if (conversation.variant !== "owner") return;
    const args = { request: newUserRequest(), text: raw, images: [], whenBusy: "followUp" as const };
    const first = await conversation.send({ ...args, request: newUserRequest(), text: "Hello" });
    assert.ok(first.ok);
    await until(conversation.outcomes, (rows) => rows.find((row) => row.submission === first.value.submission));
    await mkdir(join(skillDir, "references"), { recursive: true });
    await writeFile(path, body);
    await writeFile(reference, "Supporting reference from the selected skill.");
    await until(gw.skills, (skills) => skills.find((skill) => skill.description === "User override"));
    assert.equal(gw.skills.value.filter((skill) => skill.name === "dimensional").length, 1);
    const sent = await conversation.send(args);
    assert.ok(sent.ok);
    const outcome = await until(conversation.outcomes, (rows) =>
      rows.find((row) => row.submission === sent.value.submission),
    );
    assert.equal(receivedSkillBody, true, "the first model call receives the full skill body beyond the input limit");
    assert.equal(outcome.status, "done");
    assert.equal(modelCalls, 2);
    const input = conversation.transcript.value.items.findLast((item) => item.kind === "input");
    assert.ok(input?.kind === "input");
    assert.equal(input.input.text, raw);
    assert.deepEqual(input.input.skill, { name: "dimensional", path, content: body });
    await rm(path);
    assert.deepEqual(
      await conversation.send({ ...args, text: "/skill:missing" }),
      sent,
      "duplicate lookup precedes skill resolution",
    );
    assert.equal(modelCalls, 2);
    const unknown = await conversation.send({ ...args, request: newUserRequest(), text: "/skill:missing" });
    assert.deepEqual(unknown, {
      ok: false,
      refusal: { code: "invalid", field: "text", problem: 'Unknown skill "missing".' },
    });
    assert.deepEqual(
      await conversation.edit({ request: newUserRequest(), message: input.entry, text: "/skill:missing", images: [] }),
      unknown,
      "edited skill failures use the same visible refusal",
    );
    assert.equal(modelCalls, 2, "failed skill resolution starts no model turn");
    await until(gw.skills, (skills) => skills.find((skill) => skill.description === bundled.description));
    const restored = await conversation.send({ ...args, request: newUserRequest(), text: "List the skills" });
    assert.ok(restored.ok);
    const final = await until(conversation.outcomes, (rows) =>
      rows.find((row) => row.submission === restored.value.submission),
    );
    assert.equal(final.status, "done");
    const lifecycle = await client.host.get(LifecycleContract, {});
    assert.equal(lifecycle.variant, "owner");
    if (lifecycle.variant === "owner") await lifecycle.stop({});
    await gateway.stopped;
  },
);
