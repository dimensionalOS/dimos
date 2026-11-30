import type { Context } from "@earendil-works/chord/context";
import type { ConversationId, DocumentReader, Tx } from "@earendil-works/pi-durable";
import type { Profile } from "#dimos/agents/shared/protocol/profiles.ts";
import { GENERAL_PROFILE } from "#dimos/agents/shared/protocol/profiles.ts";
import { GenerationTask, defineDoc, defineExtension, hook, section } from "@earendil-works/pi-durable";
import { loadSkills } from "#dimos/agents/harness/skills/catalog.ts";
import { dirname } from "node:path";

export type BoundSkill = {
  name: string;
  description: string;
  instructions: string;
  mode: "always" | "available";
  path: string;
};
export type BoundProfile = {
  profile: Profile;
  skills: BoundSkill[];
  /** The built-in General profile has no skill directory. */
  skillPath?: string;
  modules?: string[];
};

export const BoundProfileDoc = defineDoc<BoundProfile>({
  kind: "dimos.profile",
  version: 1,
  scope: "conversation",
  history: "latest",
  fork: "current",
  initial: () => ({ profile: structuredClone(GENERAL_PROFILE), skills: [] }),
});

export async function boundProfile(
  reader: DocumentReader,
  conversation: ConversationId,
  context: Context,
): Promise<BoundProfile> {
  return (await reader.snapshot(BoundProfileDoc, conversation, context)) ?? { profile: GENERAL_PROFILE, skills: [] };
}

export async function bindProfile(tx: Tx, conversation: ConversationId, bound: BoundProfile): Promise<void> {
  const doc = await tx.doc(BoundProfileDoc, conversation);
  doc.profile = bound.profile;
  doc.skills = bound.skills;
  if (bound.skillPath !== undefined) doc.skillPath = bound.skillPath;
  if (bound.modules !== undefined) doc.modules = bound.modules;
}

export function skillInstructions(skill: BoundSkill): string {
  return `Skill directory: ${dirname(skill.path)}\n\n${skill.instructions}`;
}

/** Build the conversation's skill context from its frozen files. */
function loadedSkillContext(bound: BoundProfile): string {
  const blocks = bound.skills
    .filter((skill) => skill.mode === "always")
    .map((skill) => `Loaded skill ${skill.name}:\n${skillInstructions(skill)}`);
  if (bound.skillPath) {
    blocks.push(
      `The entire selected profile directory (${dirname(bound.skillPath)}) is your persistent workspace for this deployment. Use read, edit, and write there as part of doing the task. You can revise any existing file and create files or directories as useful procedures, helpers, and findings emerge. Read the current file before editing it. Link new resources from SKILL.md or the guide that uses them so future sessions can find them. When setup yields a reusable finding or blocker, update the deployment guide before handing back to the user.`,
      "Before repeating an inline script, check inventory for an existing RPC. If the operation is missing, expose it as a documented, parameterized RPC in a profile module and use it on the next attempt. Deploy a new module with agent_module op=create and the absolute source path. Use the filename stem as its runtime name when available. Edit its source and explicitly restart to deploy changes. Check the live runtime for active blueprints.",
    );
  }
  if (bound.modules?.length) blocks.push(`Available profile module sources:\n${bound.modules.join("\n")}`);
  return blocks.join("\n\n");
}

export async function profileExtension(skillRoots: readonly string[], report: (error: unknown) => void) {
  const generalSkills = await loadSkills(skillRoots, report);
  const bundled = await loadSkills(skillRoots.slice(0, 1), report);
  const baseSkills = generalSkills.filter((skill) => bundled.some((entry) => entry.name === skill.name));
  return defineExtension({
    name: "dimos-profile",
    sections: [
      section("skills", async (input, context) => {
        const bound = await boundProfile(input.read, input.conversationId, context);
        const selected = bound.skills.filter((skill) => skill.path !== bound.skillPath);
        const listed = (bound.profile.id === GENERAL_PROFILE.id ? generalSkills : baseSkills).filter(
          (skill) => !selected.some((item) => item.name === skill.name),
        );
        const lines = [
          ...(listed.length ? ["Read a skill's file before a task it covers:"] : []),
          ...listed.map((skill) => `- ${skill.name}: ${skill.description} (${skill.path})`),
          ...selected
            .filter((skill) => skill.mode === "available")
            .map(
              (skill) =>
                `Available skill ${skill.name}: ${skill.description}. Read its frozen instructions with profile op=read_skill name=${JSON.stringify(skill.name)} when relevant.`,
            ),
        ];
        return lines.length ? lines.join("\n") : undefined;
      }),
    ],
    hooks: [
      hook(GenerationTask, {
        beforeRequest: async ({ messages }, api, context) => {
          const bound = await boundProfile(api, api.conversationId, context);
          const skills = loadedSkillContext(bound);
          if (!skills) return;
          // Supply the skill files before the first conversational message on each request, including after compaction.
          const first = messages.findIndex((message) => message.role !== "system");
          return {
            messages: messages.toSpliced(first === -1 ? messages.length : first, 0, {
              role: "user",
              content: skills,
              timestamp: messages[0]?.timestamp ?? 0,
            }),
          };
        },
      }),
    ],
  });
}
