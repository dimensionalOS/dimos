import type { SkillSummary } from "#dimos/agents/shared/protocol/skills.ts";
import type { Static } from "typebox";
import { Type } from "typebox";
import { Value } from "typebox/value";

export const profileSelections = ["blueprints", "availableSkills", "alwaysLoadedSkills"] as const;
/** Optional fields that narrow a conversation: its tools, its extensions and how its context is kept. */
export const profileLimits = ["tools", "withoutExtensions", "contextPolicy"] as const;
const names = Type.Array(Type.String({ minLength: 1 }));
const ContextPolicySchema = Type.Object(
  {
    pictures: Type.Optional(
      Type.Object(
        { maxImages: Type.Integer({ minimum: 1 }), keepImages: Type.Integer({ minimum: 0 }) },
        {
          additionalProperties: false,
          description: "Past maxImages pictures in a request, the oldest are left out until keepImages remain.",
        },
      ),
    ),
    maxReplies: Type.Optional(
      Type.Integer({ minimum: 1, description: "The run ends with the tool round that reaches this many replies." }),
    ),
  },
  { additionalProperties: false },
);
const fields = {
  name: Type.String({ minLength: 1 }),
  description: Type.String(),
  role: Type.String(),
  blueprints: names,
  availableSkills: names,
  alwaysLoadedSkills: names,
  tools: Type.Optional(Type.Array(Type.String({ minLength: 1 }), { description: "Exactly the tools offered." })),
  withoutExtensions: Type.Optional(
    Type.Array(Type.String({ minLength: 1 }), {
      description: "Harness extensions left out, such as dimos-prompt or dimos-runtime.",
    }),
  ),
  contextPolicy: Type.Optional(ContextPolicySchema),
};

export const ProfileSchema = Type.Object(
  { id: Type.String({ minLength: 1 }), ...fields },
  { additionalProperties: false },
);
export const ProfileDraftSchema = Type.Object(
  {
    id: Type.Optional(
      Type.String({
        minLength: 1,
        description: "Internal saved id, only when editing an existing profile. Omit for a new profile.",
      }),
    ),
    ...fields,
  },
  { additionalProperties: false },
);

const ChangedFields = Type.Partial(Type.Object(fields), { additionalProperties: false });
export const ProfileEditSchema = Type.Object({
  id: Type.String({ minLength: 1 }),
  expected: ChangedFields,
  changes: ChangedFields,
});
export type ProfileEdit = Static<typeof ProfileEditSchema>;
export type Profile = Static<typeof ProfileSchema>;
export type ContextPolicy = Static<typeof ContextPolicySchema>;
export type ProfileDraft = Static<typeof ProfileDraftSchema>;
export type ProfileIdentity = Pick<Profile, "id" | "name" | "description">;
export type ProfileCatalog = {
  readonly profiles: readonly Profile[];
  readonly defaultProfile: string | null;
  /** Locations of custom profiles, keyed by stable profile ID. */
  readonly skillPaths?: Readonly<Record<string, string>>;
};
export type ProfileOptions = {
  readonly blueprints: readonly string[];
  readonly skills: readonly SkillSummary[];
  readonly blueprintsError: string | null;
};

/** A confirmation changes which saved values may be overwritten, never which fields the user edited. */
export function profileEdit(original: Profile, draft: ProfileDraft, expected = original): ProfileEdit {
  const keys = (Object.keys(fields) as (keyof typeof fields)[]).filter(
    (key) => !Value.Equal(original[key], draft[key]),
  );
  return {
    id: original.id,
    expected: Object.fromEntries(keys.map((key) => [key, expected[key]])),
    changes: Object.fromEntries(keys.map((key) => [key, draft[key]])),
  };
}

export const GENERAL_PROFILE: Profile = {
  id: "general",
  name: "General agent",
  description: "DimOS assistance without a robot-specific role.",
  role: "",
  blueprints: [],
  alwaysLoadedSkills: [],
  availableSkills: [],
};

export function profileIdentity(profile: Profile): ProfileIdentity {
  return { id: profile.id, name: profile.name, description: profile.description };
}

export function findProfile(profiles: readonly Profile[], name: string): Profile | undefined {
  return (
    profiles.find((profile) => profile.id === name) ??
    profiles.find((profile) => profile.name.toLowerCase() === name.toLowerCase())
  );
}
