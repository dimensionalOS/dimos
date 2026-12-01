import { basename, dirname, join } from "node:path";
import type { AgentPaths } from "#dimos/agents/gateway/config/paths.ts";
import { readProfile, selectedSkills } from "#dimos/agents/harness/profiles/files.ts";

/** File inputs for replaying a saved profile in an isolated gateway, without starting a gateway. */
export async function profileInputs(args: readonly string[], paths: AgentPaths, bundledSkillsDir: string) {
  const [slug] = args;
  if (args.length !== 1 || !slug || slug.startsWith(".") || basename(slug) !== slug)
    throw new Error("Expected a profile directory name.");
  const directory = join(paths.profilesDir, slug);
  const { profile } = readProfile(join(directory, "SKILL.md"));
  const skills = await selectedSkills(profile, [bundledSkillsDir, paths.userSkillsDir], console.error);
  const userSkills = skills.map((skill) => dirname(skill.path)).filter((dir) => dirname(dir) === paths.userSkillsDir);
  return { id: profile.id, directory, userSkills };
}
