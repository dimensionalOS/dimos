import assert from "node:assert/strict";
import { mkdir, mkdtemp, rm, writeFile } from "node:fs/promises";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { test } from "node:test";
import { agentPaths } from "#dimos/agents/gateway/config/paths.ts";
import { profileInputs } from "#dimos/agents/gateway/config/profile-inputs.ts";

test("evals stage the profile and the selected user override by its actual directory", async (t) => {
  const home = await mkdtemp(join(tmpdir(), "profile-inputs-"));
  t.after(() => rm(home, { recursive: true, force: true }));
  const paths = agentPaths({ HOME: home });
  const directory = join(paths.profilesDir, "sorter");
  const bundled = join(home, "bundled");
  const user = join(paths.userSkillsDir, "local-colors");
  const manifest = "---\nname: colors\ndescription: Color guide\n";
  for (const dir of [directory, join(bundled, "colors"), user]) await mkdir(dir, { recursive: true });
  for (const dir of [join(bundled, "colors"), user]) await writeFile(join(dir, "SKILL.md"), manifest + "---\n");
  const resolve = (slug: string) => profileInputs([slug], paths, bundled);
  await writeFile(join(directory, "SKILL.md"), manifest + "---\n");
  await assert.rejects(resolve("sorter"), /Invalid profile skill/);
  await writeFile(
    join(directory, "SKILL.md"),
    manifest + "dimos: {id: stable, displayName: Sorter, availableSkills: [colors]}\n---\nSort.",
  );
  assert.deepEqual(await resolve("sorter"), { id: "stable", directory, userSkills: [user] });
  await writeFile(join(user, "SKILL.md"), manifest + "disable-model-invocation: true\n---\n");
  await assert.rejects(resolve("sorter"), /missing skill "colors"/);
  for (const selector of ["", ".", "..", "../sorter", directory])
    await assert.rejects(resolve(selector), /directory name/);
});
