import assert from "node:assert/strict";
import type { ConversationId } from "@earendil-works/pi-durable";
import { GENERAL_PROFILE, type ProfileDraft } from "#dimos/agents/shared/protocol/profiles.ts";
import { BACKGROUND_CONTEXT } from "@earendil-works/chord/context";
import { openAgent } from "#dimos/agents/harness/main.ts";
import { boundProfile } from "#dimos/agents/harness/profiles/context.ts";
import { readProfile, validateProfile } from "#dimos/agents/harness/profiles/files.ts";
import { fauxAssistantMessage, fauxToolCall } from "@earendil-works/pi-ai";
import { dirname, join } from "node:path";
import { mkdir, mkdtemp, readFile, rm, writeFile } from "node:fs/promises";
import { scriptedModel } from "#dimos/agents/test/scripted-model.ts";
import { test } from "node:test";
import { tmpdir } from "node:os";

const context = BACKGROUND_CONTEXT;
const SNACKS: ProfileDraft = {
  alwaysLoadedSkills: [],
  availableSkills: [],
  name: "Piper snack sorter",
  description: "Sort snacks at the bench.",
  role: "Group snacks by type and arrange them neatly.",
  blueprints: ["piper-teleop"],
};

async function open(path: string, skillRoots: string[]) {
  const model = scriptedModel();
  const root = dirname(path);
  const agent = await openAgent(
    {
      models: model.models,
      storePath: path,
      skillRoots,
      toolResultsDir: join(root, "results"),
      renderCacheDir: join(root, "render"),
      install: {
        root,
        python: "/bin/false",
        cli: "/bin/false",
        mcpUrl: new URL("http://127.0.0.1:9/mcp"),
        stateDir: root,
        runsDir: join(root, "runs"),
      },
      defaults: () => ({ model: model.model, thinkingLevel: null, workspace: root }),
      gatewayEnv: {},
      report: () => {},
    },
    context,
  );
  const { harness } = agent;
  const send = async (id: ConversationId, content: string) => {
    const conversation = await harness.conversation(id, context);
    assert.ok(conversation);
    const sent = await conversation.submit({ type: "input", content }, context);
    const settled = await sent.wait(context);
    assert.equal(settled.status, "done");
    await conversation.waitForIdle(context);
    return conversation;
  };
  const start = (key: string, profile?: string) => agent.conversations.start(null, key, context, profile);
  const snapshot = (id: ConversationId) => boundProfile(harness, id, context);
  return { ...agent, model, send, start, snapshot, close: () => agent.close(context) };
}

test("defaults persist, explicit overrides do not change them, and old conversations retain their definition", async (t) => {
  const dir = await mkdtemp(join(tmpdir(), "dimos-profiles-"));
  t.after(() => rm(dir, { recursive: true, force: true }));
  const path = join(dir, "agent.sqlite");
  const first = await open(path, []);
  const general = await first.start("general");
  assert.equal((await first.snapshot(general)).profile.id, "general");
  const snacks = await first.profiles.save(SNACKS);
  const created = await first.profiles.save({ ...SNACKS, name: "Another sorter" });
  assert.ok(created.id);
  const named = await first.start("by-name", "Another sorter");
  assert.equal((await first.snapshot(named)).profile.id, created.id);
  await first.profiles.save({ ...created, name: "Renamed sorter" });
  assert.equal(first.profiles.catalog().profiles.find((entry) => entry.name === "Renamed sorter")?.id, created.id);
  await assert.rejects(first.profiles.save({ ...SNACKS, name: "Piper snack sorter" }), /already exists/);
  await assert.rejects(
    first.profiles.save({ ...SNACKS, availableSkills: ["sorting"], alwaysLoadedSkills: ["sorting"] }),
    /not both/,
  );
  const namedGeneral = await first.profiles.save({ ...SNACKS, name: "General" });
  assert.equal((await first.profiles.resolve("general")).profile.id, "general");
  assert.equal((await first.profiles.resolve("General")).profile.id, namedGeneral.id);
  await first.profiles.save({ ...namedGeneral, availableSkills: ["missing"] });
  await assert.rejects(first.start("broken", namedGeneral.id), /requires missing skill/);
  assert.equal(await first.conversations.created("broken", context), null);
  await first.profiles.setDefault(snacks.id, context);
  const original = await first.start("original");
  const override = await first.start("override", "general");
  assert.equal((await first.snapshot(override)).profile.id, "general");
  assert.equal(first.profiles.catalog().defaultProfile, snacks.id);
  assert.equal(await first.start("original", "general"), original);
  await first.profiles.save({ ...snacks, name: "Edited profile", role: "A new role." });
  assert.deepEqual((await first.snapshot(original)).profile, snacks);
  await first.close();
  const resumed = await open(path, []);
  t.after(() => resumed.close());
  assert.equal(resumed.profiles.catalog().defaultProfile, snacks.id);
  assert.deepEqual((await resumed.snapshot(original)).profile, snacks);
  const next = await resumed.start("next");
  assert.equal((await resumed.snapshot(next)).profile.name, "Edited profile");
  await resumed.profiles.setDefault("general", context);
  assert.deepEqual((await resumed.snapshot(original)).profile, snacks);
  await assert.rejects(resumed.start("missing", "missing-profile"), /Unknown profile/);
  await assert.rejects(resumed.profiles.setDefault("missing-profile", context), /Unknown profile/);
});

test("always-loaded and available skill bodies are frozen across file edits, forks and a context summary", async (t) => {
  const dir = await mkdtemp(join(tmpdir(), "dimos-profile-skills-"));
  t.after(() => rm(dir, { recursive: true, force: true }));
  const bundled = join(dir, "bundled");
  const userRoot = join(dir, "user");
  const skill = async (name: string, text: string, root = userRoot, disabled = false) => {
    await mkdir(join(root, name), { recursive: true });
    await writeFile(
      join(root, name, "SKILL.md"),
      `---\nname: ${name}\ndescription: ${name} description\ndisable-model-invocation: ${disabled}\n---\n${text}\n`,
    );
  };
  await Promise.all([
    skill("sorting", "ALWAYS_ORIGINAL_INSTRUCTIONS"),
    skill("presentation", "AVAILABLE_ORIGINAL_INSTRUCTIONS"),
    skill("unselected", "UNSELECTED_INSTRUCTIONS"),
    skill("overridden", "Bundled instructions", bundled),
    skill("disabled", "Bundled instructions", bundled),
    skill("overridden", "User instructions"),
    skill("disabled", "Disabled by user", userRoot, true),
  ]);
  const h = await open(join(dir, "agent.sqlite"), [bundled, userRoot]);
  t.after(() => h.close());
  const options = await h.profiles.choices();
  assert.deepEqual(options.skills.map((skill) => skill.name).sort(), [
    "overridden",
    "presentation",
    "sorting",
    "unselected",
  ]);
  assert.ok(options.blueprintsError);
  await skill("newly-added", "New instructions.");
  assert.ok((await h.profiles.choices()).skills.some((skill) => skill.name === "newly-added"));
  const snacks = await h.profiles.save({
    ...SNACKS,
    alwaysLoadedSkills: ["sorting"],
    availableSkills: ["presentation"],
  });
  const id = await h.start("snacks", snacks.id);
  await skill("sorting", "ALWAYS_CHANGED");
  await skill("presentation", "AVAILABLE_CHANGED");
  h.model.script([
    (request) => {
      const prompt = JSON.stringify(request.messages);
      assert.match(prompt, /ALWAYS_ORIGINAL_INSTRUCTIONS/);
      assert.ok(prompt.includes(`Skill directory: ${join(userRoot, "sorting")}`));
      assert.ok(prompt.includes(join(userRoot, "overridden", "SKILL.md")));
      assert.ok(!prompt.includes(join(bundled, "overridden")));
      assert.doesNotMatch(prompt, /- disabled:/);
      assert.match(prompt, /presentation description/);
      assert.doesNotMatch(prompt, /AVAILABLE_ORIGINAL_INSTRUCTIONS|ALWAYS_CHANGED|AVAILABLE_CHANGED|unselected/);
      return fauxAssistantMessage([fauxToolCall("profile", { op: "read_skill", name: "presentation" })], {
        stopReason: "toolUse",
      });
    },
    (request) => {
      const prompt = JSON.stringify(request.messages);
      assert.match(prompt, /AVAILABLE_ORIGINAL_INSTRUCTIONS/);
      assert.ok(prompt.includes(`Skill directory: ${join(userRoot, "presentation")}`));
      return fauxAssistantMessage("Ready to sort.");
    },
  ]);
  const source = await h.send(id, "Get ready.");
  const entries = await source.entries({ order: "ascending" }, 100, undefined, context);
  const at = entries.items.at(-1)?.id;
  assert.ok(at);
  const fork = await source.fork(at, { ownership: { kind: "ownerless" } }, context);
  assert.deepEqual(await h.snapshot(fork.id), await h.snapshot(id));
  const user = entries.items.find((entry) => entry.kind === "pi.user");
  assert.ok(user);
  h.model.script([fauxAssistantMessage("Conversation summarized: ready to sort.")]);
  const summary = await h.history.summarizeFrom(id, user.id, "summary-profile", context);
  assert.ok(summary.kind === "new" || summary.kind === "fork");
  assert.deepEqual(await h.snapshot(summary.conversation), await h.snapshot(id));
  h.model.script([
    (request) => {
      assert.match(JSON.stringify(request.messages), /ALWAYS_ORIGINAL_INSTRUCTIONS/);
      assert.doesNotMatch(JSON.stringify(request.messages), /ALWAYS_CHANGED|AVAILABLE_CHANGED/);
      return fauxAssistantMessage("Still ready.");
    },
  ]);
  await h.send(summary.conversation, "Continue.");
  const fresh = await h.start("fresh", snacks.id);
  assert.match(
    (await h.snapshot(fresh)).skills.find((skill) => skill.name === "sorting")?.instructions ?? "",
    /ALWAYS_CHANGED/,
  );
});

test("profile skill edits and new module files are picked up only by new conversations", async (t) => {
  const dir = await mkdtemp(join(tmpdir(), "dimos-profile-files-"));
  const h = await open(join(dir, "agent.sqlite"), []);
  t.after(async () => {
    await h.close();
    await rm(dir, { recursive: true, force: true });
  });
  const profile = await h.profiles.save(SNACKS);
  const id = await h.start("first", profile.id);
  const original = await h.snapshot(id);
  const skillPath = join(dir, "profiles", "piper-snack-sorter", "SKILL.md");
  const modules = join(dirname(skillPath), "modules");
  const example = join(modules, "piper_snack_sorter.py");
  assert.equal(original.skillPath, skillPath);
  assert.deepEqual(original.modules, [example]);
  const scaffold = await readFile(example, "utf8");
  assert.match(scaffold, /class PiperSnackSorter\(AgentModule\):/);
  const skill = await readFile(skillPath, "utf8");
  assert.ok(skill.endsWith(`${profile.role}\n`));
  const guideLink = "](references/deployment.md)";
  const guide = join(dirname(skillPath), "references/deployment.md");
  const body = (await readFile(guide, "utf8")).trim();
  assert.ok(skill.includes(guideLink));
  assert.ok(body.length > 0 && !skill.includes(body));
  assert.deepEqual(original.skills, [
    {
      name: "piper-snack-sorter",
      description: SNACKS.description,
      path: skillPath,
      instructions: skill,
      mode: "always",
    },
  ]);
  await writeFile(
    skillPath,
    skill.replace(SNACKS.role, "Use labelled bins.").replace("dimos:", "custom: keep-me\ndimos:"),
  );
  await writeFile(example, "# My local changes.\n");
  await writeFile(guide, "Use the deployment's measured acceptance criteria.\n");
  const audit = join(modules, "audit.py");
  await writeFile(audit, "raise RuntimeError('discovery executed Python')");
  await writeFile(join(modules, "README.md"), "Notes.");
  const updated = await h.profiles.resolve(profile.id);
  assert.equal(updated.profile.role, profile.role.replace(SNACKS.role, "Use labelled bins."));
  assert.deepEqual(updated.modules, [audit, example]);
  assert.deepEqual(await h.snapshot(id), original);

  await h.profiles.save({ ...updated.profile, name: "Sorter v2" });
  assert.equal((await h.profiles.resolve(profile.id)).profile.role, updated.profile.role);
  assert.equal(await readFile(guide, "utf8"), "Use the deployment's measured acceptance criteria.\n");
  assert.match(await readFile(skillPath, "utf8"), /custom: keep-me/);
  assert.equal(await readFile(example, "utf8"), "# My local changes.\n");
  const next = await h.start("next", profile.id);
  h.model.script([
    (request) => {
      const prompt = JSON.stringify(request.messages);
      assert.ok(prompt.includes(dirname(skillPath)));
      assert.ok(prompt.includes(audit));
      const system = request.messages.filter((message) => message.role === "system");
      assert.ok(system.every((message) => !message.sections || !("profile" in message.sections)));
      assert.doesNotMatch(JSON.stringify(system), /Use labelled bins|piper-snack-sorter/);
      assert.equal(prompt.split("Use labelled bins.").length - 1, 1);
      const [loaded, input] = request.messages.filter((message) => message.role === "user");
      assert.match(JSON.stringify(loaded.content), /Loaded skill piper-snack-sorter/);
      assert.match(JSON.stringify(loaded.content), /custom: keep-me/);
      assert.ok(JSON.stringify(loaded.content).includes(guideLink));
      assert.ok(!prompt.includes("deployment's measured acceptance criteria"));
      assert.match(JSON.stringify(input.content), /What is my setup/);
      return fauxAssistantMessage("Ready.");
    },
  ]);
  await h.send(next, "What is my setup?");
  await h.profiles.delete(profile.id, context);
  assert.deepEqual(h.profiles.catalog().profiles, [GENERAL_PROFILE]);
  assert.equal(await readFile(example, "utf8"), "# My local changes.\n");
  assert.deepEqual(await h.snapshot(id), original);
});

test("a profile's optional limits are read from its frontmatter and checked", async () => {
  const dir = await mkdtemp(join(tmpdir(), "dimos-profile-limits-"));
  try {
    const path = join(dir, "SKILL.md");
    await writeFile(
      path,
      [
        "---",
        "name: limited",
        "description: A profile that narrows its conversations.",
        "dimos:",
        "  id: limited",
        "  displayName: Limited",
        "  tools: [python]",
        "  withoutExtensions: [dimos-prompt, dimos-runtime]",
        "  contextPolicy:",
        "    pictures: {maxImages: 20, keepImages: 14}",
        "    maxReplies: 100",
        "---",
        "Use the python tool.",
        "",
      ].join("\n"),
    );
    const { profile } = readProfile(path);
    assert.deepEqual(
      [profile.id, profile.tools, profile.withoutExtensions, profile.contextPolicy],
      [
        "limited",
        ["python"],
        ["dimos-prompt", "dimos-runtime"],
        { pictures: { maxImages: 20, keepImages: 14 }, maxReplies: 100 },
      ],
    );
    assert.throws(
      () => validateProfile({ ...profile, contextPolicy: { pictures: { maxImages: 4, keepImages: 4 } } }),
      /fewer pictures/,
    );
  } finally {
    await rm(dir, { recursive: true, force: true });
  }
});
