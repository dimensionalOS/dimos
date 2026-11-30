import type { Static } from "typebox";
import { Type } from "typebox";
import { Value } from "typebox/value";

const fields = {
  name: Type.String({ minLength: 1 }),
  description: Type.String(),
  role: Type.String(),
  blueprints: Type.Array(Type.String({ minLength: 1 })),
  availableSkills: Type.Array(Type.String({ minLength: 1 })),
  alwaysLoadedSkills: Type.Array(Type.String({ minLength: 1 })),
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
  readonly skills: readonly { readonly name: string; readonly description: string }[];
  readonly blueprintsError: string | null;
};

export function parseProfileDraft(value: unknown): ProfileDraft | null {
  return Value.Check(ProfileDraftSchema, value) && value.name.trim() !== "" ? value : null;
}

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
