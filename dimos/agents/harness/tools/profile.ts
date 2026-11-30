import type { AgentTool } from "#dimos/agents/harness/tools/base.ts";
import type { Profiles } from "#dimos/agents/harness/profiles/catalog.ts";
import { ProfileDraftSchema, findProfile } from "#dimos/agents/shared/protocol/profiles.ts";
import { ProfileError } from "#dimos/agents/harness/profiles/files.ts";
import { boundProfile, skillInstructions } from "#dimos/agents/harness/profiles/context.ts";
import { Type } from "typebox";
import { agentTool } from "#dimos/agents/harness/tools/lib/tool.ts";
import { defineTool } from "@earendil-works/pi-durable";

export function profileTool(profiles: Profiles): AgentTool<"profile"> {
  const tool = defineTool({
    name: "profile",
    description:
      "List or get reusable agent profiles, create one when requested, update a definition, or read an available skill's frozen instructions for this conversation. List includes SKILL.md paths keyed by profile ID. To create, omit id and use the user's task as the role. To edit the definition, get its current Markdown role and id first. Use the ordinary file tools to maintain the active profile's guides, code and other resources as you work. Saving the definition updates the catalog for future conversations.",
    parameters: Type.Object({
      op: Type.Union([Type.Literal("list"), Type.Literal("get"), Type.Literal("save"), Type.Literal("read_skill")]),
      name: Type.Optional(Type.String({ description: "Profile name for get; skill name for read_skill." })),
      profile: Type.Optional(ProfileDraftSchema),
    }),
    execute: async (args, api, context) => {
      try {
        let result: unknown;
        switch (args.op) {
          case "list":
            result = profiles.catalog();
            break;
          case "get": {
            const catalog = profiles.catalog();
            result = findProfile(catalog.profiles, args.name ?? "");
            if (result === undefined) throw new ProfileError(`Unknown profile ${args.name ?? ""}.`);
            break;
          }
          case "save":
            if (args.profile === undefined) throw new ProfileError("save needs a complete profile definition.");
            result = await profiles.save(args.profile, context);
            break;
          case "read_skill": {
            const bound = await boundProfile(api, api.conversationId, context);
            // The private profile skill can share its name with a reusable skill from another root.
            const skill = bound.skills.findLast((skill) => skill.name === args.name);
            if (skill === undefined)
              throw new ProfileError(`No profile skill ${args.name ?? ""} in this conversation.`);
            return { output: [{ type: "text", text: skillInstructions(skill) }], details: {} };
          }
        }
        return { output: [{ type: "text", text: JSON.stringify(result) }], details: {} };
      } catch (error) {
        if (!(error instanceof ProfileError)) throw error;
        return { output: [{ type: "text", text: error.message }], isError: true, details: {} };
      }
    },
  });
  return agentTool("profile", tool, {
    replay: "unsafe",
    settle: null,
    fullTextAt: null,
    wholeResult: (call) => call.arguments["op"] === "read_skill",
    background: null,
  });
}
