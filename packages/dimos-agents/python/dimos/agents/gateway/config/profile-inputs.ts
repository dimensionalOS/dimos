import { basename, dirname, join } from "node:path";
import type { AgentPaths } from "#dimos/agents/gateway/config/paths.ts";
import { loadSkillCatalog } from "#dimos/agents/harness/skills/catalog.ts";
import { readProfile, selectedSkills } from "#dimos/agents/harness/profiles/files.ts";

/** File inputs for replaying a saved profile in an isolated gateway, without starting a gateway. */
export async function profileInputs(args: readonly string[], paths: AgentPaths, bundledSkillsDir: string) {
  const [slug] = args;
  if (args.length !== 1 || !slug || slug.startsWith(".") || basename(slug) !== slug)
    throw new Error("Expected a profile directory name.");
  const directory = join(paths.profilesDir, slug);
  const { profile } = readProfile(join(directory, "SKILL.md"));
  const catalog = await loadSkillCatalog([bundledSkillsDir, paths.userSkillsDir], console.error);
  const selected = selectedSkills(profile, catalog.skills);
  const manifests = [...catalog.bundledOverrides, ...selected.map((skill) => skill.path)];
  const userSkills = new Set(manifests.map(dirname).filter((dir) => dirname(dir) === paths.userSkillsDir));
  return { id: profile.id, directory, userSkills: [...userSkills] };
}
