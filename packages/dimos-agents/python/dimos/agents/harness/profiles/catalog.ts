import type { Context } from "@earendil-works/chord/context";
import type { Harness } from "@earendil-works/pi-durable";
import type {
  Profile,
  ProfileCatalog,
  ProfileDraft,
  ProfileEdit,
  ProfileOptions,
} from "#dimos/agents/shared/protocol/profiles.ts";
import type { DimosInstall } from "#dimos/agents/harness/dimos/install.ts";
import { GENERAL_PROFILE, findProfile } from "#dimos/agents/shared/protocol/profiles.ts";
import { Type } from "typebox";
import { Value } from "typebox/value";
import type { BoundProfile } from "#dimos/agents/harness/profiles/context.ts";
import { defineDoc } from "@earendil-works/pi-durable";
import { loadSkillCatalog } from "#dimos/agents/harness/skills/catalog.ts";
import { resolve } from "node:path";
import { unlinkSync } from "node:fs";
import { isDeepStrictEqual, promisify } from "node:util";
import { watchFiles } from "#dimos/agents/harness/watch-files.ts";
import { skillSummary } from "#dimos/agents/shared/protocol/skills.ts";
import { Status } from "#dimos/agents/shared/protocol/status.ts";
import {
  ProfileError,
  checkIdentity,
  createProfile,
  editProfile,
  profileModules,
  readProfiles,
  selectedSkills,
  validateProfile,
  type ProfileEntry,
  type ProfileFile,
} from "#dimos/agents/harness/profiles/files.ts";
import { execFile } from "node:child_process";
import { randomUUID } from "node:crypto";

const runFile = promisify(execFile);
const DefaultProfileDoc = defineDoc<{ defaultProfile: string | null }>({
  kind: "dimos.profiles",
  version: 1,
  scope: "session",
  initial: () => ({ defaultProfile: null }),
});

export class ProfileChanged extends ProfileError {
  readonly current: Profile;

  constructor(current: Profile) {
    super("Changes were made to fields you edited.");
    this.current = current;
  }
}

function applyEdit(current: Profile, edit: ProfileEdit): Profile {
  for (const key of Object.keys(edit.changes) as (keyof ProfileEdit["changes"])[]) {
    if (!Object.hasOwn(edit.expected, key)) throw new ProfileError(`Missing original value for ${key}.`);
    if (!isDeepStrictEqual(current[key], edit.expected[key]) && !isDeepStrictEqual(current[key], edit.changes[key]))
      throw new ProfileChanged(current);
  }
  return { ...current, ...edit.changes };
}

/** The menu and agent edit the same catalog; conversations only read their creation-time snapshot. */
export class Profiles {
  private readonly options: {
    readonly harness: Harness;
    readonly profilesDir: string;
    readonly skillRoots: readonly string[];
    readonly report: (error: unknown) => void;
    readonly install: Pick<DimosInstall, "cli" | "root">;
    readonly env: NodeJS.ProcessEnv;
  };

  readonly status: Status<ProfileCatalog>;
  private defaultId: string | null = null;
  private stopWatching?: () => void;

  private constructor(options: Profiles["options"]) {
    this.options = options;
    this.status = new Status<ProfileCatalog>({ profiles: [GENERAL_PROFILE], defaultProfile: null }, options.report);
  }

  static async open(options: Profiles["options"], context: Context): Promise<Profiles> {
    const profilesDir = resolve(options.profilesDir);
    const profiles = new Profiles({ ...options, profilesDir });
    profiles.defaultId = (await options.harness.snapshot(DefaultProfileDoc, context))?.defaultProfile ?? null;
    profiles.stopWatching = await watchFiles((observe) => {
      profiles.catalog(readProfiles(profilesDir, options.report, observe));
    }, options.report);
    return profiles;
  }

  close(): void {
    this.stopWatching?.();
  }

  private files(): ProfileFile[] {
    return readProfiles(this.options.profilesDir, this.options.report);
  }

  catalog(files: readonly ProfileEntry[] = this.files()): ProfileCatalog {
    const profiles = [GENERAL_PROFILE, ...files.map((file) => file.profile)].sort((a, b) =>
      a.name.localeCompare(b.name),
    );
    const catalog = {
      profiles,
      skillPaths: Object.fromEntries(files.map((file) => [file.profile.id, file.path])),
      defaultProfile: profiles.some((p) => p.id === this.defaultId) ? this.defaultId : null,
    };
    if (!isDeepStrictEqual(catalog, this.status.value)) this.status.set(catalog);
    return catalog;
  }

  async save(input: ProfileDraft | ProfileEdit, context?: Context): Promise<Profile> {
    context?.abortSignal?.throwIfAborted();
    const files = this.files();
    const file = files.find((entry) => entry.profile.id === input.id);
    if (input.id !== undefined && !file) throw new ProfileError(`Unknown profile ${JSON.stringify(input.id)}.`);
    const draft = "changes" in input && file ? applyEdit(file.profile, input) : input;
    const profile = { ...draft, id: draft.id ?? randomUUID() };
    validateProfile(profile);
    const changes = "changes" in input ? input.changes : profile;
    if (changes.name !== undefined) profile.name = profile.name.trim();
    if (changes.description !== undefined && !profile.description.trim()) profile.description = profile.name;
    const others = files.filter((entry) => entry !== file);
    checkIdentity(profile, others);
    const saved = file ? { path: file.path, profile } : createProfile(this.options.profilesDir, profile);
    if (file && !isDeepStrictEqual(file.profile, profile)) editProfile(file, profile);
    // A rename can reveal a hand-authored profile previously shadowed by this name.
    if (file && file.profile.name !== profile.name) this.catalog();
    else this.catalog([...others, saved]);
    return saved.profile;
  }

  async delete(id: string, context: Context): Promise<void> {
    context.abortSignal?.throwIfAborted();
    if (id === GENERAL_PROFILE.id) throw new ProfileError("General agent is built in and cannot be deleted.");
    const file = this.files().find((file) => file.profile.id === id);
    if (!file) throw new ProfileError(`Unknown profile ${JSON.stringify(id)}.`);
    // Authored modules can still belong to a running conversation.
    unlinkSync(file.path);
    await this.changeDefault((current) => (current === id ? null : current), context);
  }

  async setDefault(profile: string | null, context: Context): Promise<void> {
    await this.changeDefault(() => {
      if (profile !== null && !this.catalog().profiles.some((saved) => saved.id === profile))
        throw new ProfileError(`Unknown profile ${JSON.stringify(profile)}.`);
      return profile;
    }, context);
  }

  private async changeDefault(update: (current: string | null) => string | null, context: Context): Promise<void> {
    this.defaultId = await this.options.harness.commit(async (tx) => {
      const doc = await tx.doc(DefaultProfileDoc);
      doc.defaultProfile = update(doc.defaultProfile);
      return doc.defaultProfile;
    }, context);
    this.catalog();
  }

  async resolve(profile: string | null | undefined, context?: Context): Promise<BoundProfile> {
    context?.abortSignal?.throwIfAborted();
    const files = this.files();
    const catalog = this.catalog(files);
    const id = profile ?? catalog.defaultProfile ?? GENERAL_PROFILE.id;
    const selected = findProfile(catalog.profiles, id);
    if (!selected) throw new ProfileError(`Unknown profile ${JSON.stringify(id)}.`);
    const file = files.find((entry) => entry.profile.id === selected.id);
    if (!file) return { profile: selected, skills: [] };
    const hasSelections = selected.alwaysLoadedSkills.length > 0 || selected.availableSkills.length > 0;
    const skills = hasSelections
      ? selectedSkills(selected, (await loadSkillCatalog(this.options.skillRoots, this.options.report)).skills)
      : [];
    skills.unshift({
      name: String(file.header.get("name")),
      description: selected.description,
      path: file.path,
      instructions: file.instructions,
      mode: "always",
    });
    return { profile: selected, skillPath: file.path, modules: profileModules(file.path), skills };
  }

  async choices(): Promise<ProfileOptions> {
    const catalog = await loadSkillCatalog(this.options.skillRoots, this.options.report);
    const skills = catalog.skills.map(skillSummary);
    try {
      const { stdout } = await runFile(this.options.install.cli, ["list", "--json"], {
        cwd: this.options.install.root,
        env: this.options.env,
        timeout: 10_000,
      });
      const names: unknown = JSON.parse(stdout);
      if (!Value.Check(Type.Array(Type.String()), names)) throw new Error("Invalid blueprint catalog.");
      return { blueprints: names, skills, blueprintsError: null };
    } catch {
      return {
        blueprints: [],
        skills,
        blueprintsError: "Could not read blueprints from the configured DimOS installation.",
      };
    }
  }
}
