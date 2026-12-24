import assert from "node:assert/strict";
import type { CatalogSkill } from "#dimos/agents/harness/skills/catalog.ts";
import { mkdir, mkdtemp, rename, rm, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { tmpdir } from "node:os";
import { test } from "node:test";
import { loadSkillCatalog, resolveSkill, watchSkills } from "#dimos/agents/harness/skills/catalog.ts";

test("explicit references use the resolved catalog, including user overrides and disabled skills", async (t) => {
  const root = await mkdtemp(join(tmpdir(), "dimos-skills-"));
  t.after(() => rm(root, { recursive: true, force: true }));
  const bundled = join(root, "bundled");
  const user = join(root, "user");
  for (const [base, name, extra] of [
    [bundled, "guide", ""],
    [user, "guide", ""],
    [bundled, "hidden", ""],
    [user, "hidden", "disable-model-invocation: true\n"],
  ] as const) {
    const dir = join(base, name);
    await mkdir(dir, { recursive: true });
    await writeFile(join(dir, "SKILL.md"), `---\nname: ${name}\ndescription: A guide\n${extra}---\nInstructions.`);
  }
  const reports: unknown[] = [];
  const { skills } = await loadSkillCatalog([bundled, user], (error) => reports.push(error));
  assert.deepEqual(
    skills.map(({ instructions, ...info }) => info),
    [{ bundled: true, name: "guide", description: "A guide", path: join(user, "guide", "SKILL.md") }],
  );
  for (const text of ["/skill:guide", "/skill:guide request", "/skill:guide\nmultiline request"]) {
    assert.deepEqual(await resolveSkill(text, skills), {
      kind: "loaded",
      skill: {
        name: "guide",
        path: join(user, "guide", "SKILL.md"),
        content: "---\nname: guide\ndescription: A guide\n---\nInstructions.",
      },
    });
  }
  for (const text of ["ordinary", "/help", "/guide", "mention /skill:guide"])
    assert.deepEqual(await resolveSkill(text, skills), { kind: "none" });
  for (const name of ["hidden", "missing", ""])
    assert.deepEqual(await resolveSkill(`/skill:${name}`, skills), {
      kind: "invalid",
      problem: `Unknown skill ${JSON.stringify(name)}.`,
    });
  await rm(join(user, "guide", "SKILL.md"));
  const failed = await resolveSkill("/skill:guide", skills);
  assert.ok(failed.kind === "invalid");
  assert.ok(failed.problem.includes(join(user, "guide", "SKILL.md")));
  assert.deepEqual(reports, []);
});

test("live discovery follows new roots, metadata edits, atomic replacements and removals", async (t) => {
  const root = await mkdtemp(join(tmpdir(), "dimos-live-skills-"));
  const user = join(root, "user");
  const dir = join(user, "guide");
  const path = join(dir, "SKILL.md");
  const reports: unknown[] = [];
  const catalog = await watchSkills([user], (error) => reports.push(error));
  t.after(async () => {
    catalog.close();
    await rm(root, { recursive: true, force: true });
  });
  assert.deepEqual(catalog.skills.value, []);
  const write = (destination: string, description: string) =>
    writeFile(destination, `---\nname: guide\ndescription: ${description}\n---\nInstructions.`);
  const expectSkills = (expected: readonly CatalogSkill[]) =>
    t.waitFor(() => assert.deepEqual(catalog.skills.value, expected), { timeout: 5_000 });

  await mkdir(dir, { recursive: true });
  await write(path, "First");
  await expectSkills([{ name: "guide", description: "First", bundled: true, path }]);
  await write(path, "Edited");
  await expectSkills([{ name: "guide", description: "Edited", bundled: true, path }]);
  await write(join(dir, "draft"), "Replaced");
  await rename(join(dir, "draft"), path);
  await expectSkills([{ name: "guide", description: "Replaced", bundled: true, path }]);
  await rm(user, { recursive: true });
  await expectSkills([]);
  assert.deepEqual(reports, []);
});

test("the reconstruction and review commands resolve distinct bundled instructions", async () => {
  const { skills } = await loadSkillCatalog([import.meta.dirname], (error) => {
    throw error;
  });
  const author = await resolveSkill("/skill:real2sim Read brief.txt", skills);
  const reviewer = await resolveSkill("/skill:real2sim-review Read brief.txt", skills);
  assert.ok(author.kind === "loaded" && reviewer.kind === "loaded");
  assert.notEqual(author.skill.path, reviewer.skill.path);
  assert.match(author.skill.content, /inventory\.json/);
  assert.match(reviewer.skill.content, /reviews\/initial/);
});
