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
import { GENERAL_PROFILE, findProfile, parseProfileDraft } from "#dimos/agents/shared/protocol/profiles.ts";
import { Type } from "typebox";
import { Value } from "typebox/value";
import type { BoundProfile, BoundSkill } from "#dimos/agents/harness/profiles/context.ts";
import { defineDoc } from "@earendil-works/pi-durable";
import { loadSkills } from "#dimos/agents/harness/skills/catalog.ts";
import { basename, resolve, sep } from "node:path";
import { mkdirSync, unlinkSync, watch, type FSWatcher } from "node:fs";
import { isDeepStrictEqual, promisify } from "node:util";
import { Status } from "#dimos/agents/shared/protocol/status.ts";
import {
  ProfileError,
  createProfile,
  editProfile,
  profileModules,
  readProfiles,
  validateProfile,
  type ProfileFile,
} from "#dimos/agents/harness/profiles/files.ts";
import { readFile } from "node:fs/promises";
import { execFile } from "node:child_process";
import { randomUUID } from "node:crypto";

const runFile = promisify(execFile);
const BLUEPRINT_NAMES = [
  "import json",
  "from dimos.robot.all_blueprints import all_blueprints",
  "from dimos.robot.external_blueprints import list_external_blueprint_names",
  "print(json.dumps(sorted([name for name in all_blueprints if not name.startswith('demo-')] + list_external_blueprint_names())))",
].join("\n");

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
    readonly install: Pick<DimosInstall, "python" | "root">;
    readonly env: NodeJS.ProcessEnv;
  };

  readonly status: Status<ProfileCatalog>;
  private defaultId: string | null = null;
  private watcher?: FSWatcher;
  private timer?: NodeJS.Timeout;

  private constructor(options: Profiles["options"]) {
    this.options = options;
    this.status = new Status<ProfileCatalog>({ profiles: [GENERAL_PROFILE], defaultProfile: null }, options.report);
  }

  static async open(options: Profiles["options"], context: Context): Promise<Profiles> {
    const profilesDir = resolve(options.profilesDir);
    const profiles = new Profiles({ ...options, profilesDir });
    mkdirSync(profilesDir, { recursive: true });
    profiles.defaultId = (await options.harness.snapshot(DefaultProfileDoc, context))?.defaultProfile ?? null;
    profiles.watcher = watch(profilesDir, { recursive: true, persistent: false }, (_event, name) => {
      if (name && name.includes(sep) && basename(name) !== "SKILL.md") return;
      clearTimeout(profiles.timer);
      profiles.timer = setTimeout(() => {
        try {
          profiles.catalog();
        } catch (error) {
          options.report(error);
        }
      }, 40);
      profiles.timer.unref();
    });
    profiles.watcher.on("error", options.report);
    try {
      profiles.catalog();
      return profiles;
    } catch (error) {
      profiles.close();
      throw error;
    }
  }

  close(): void {
    this.watcher?.close();
    clearTimeout(this.timer);
  }

  private files(): ProfileFile[] {
    return readProfiles(this.options.profilesDir, this.options.report);
  }

  catalog(): ProfileCatalog {
    return this.publishCatalog(this.files());
  }

  private publishCatalog(files: ProfileFile[]): ProfileCatalog {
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
    const draft = parseProfileDraft("changes" in input && file ? applyEdit(file.profile, input) : input);
    if (draft === null) throw new ProfileError("Invalid profile definition.");
    const changes = "changes" in input ? input.changes : input;
    let profile = { ...draft, id: draft.id ?? randomUUID() };
    if (changes.name !== undefined) profile.name = profile.name.trim();
    if (changes.description !== undefined && !profile.description.trim()) profile.description = profile.name;
    validateProfile(profile);
    if (
      files.some(
        ({ profile: other }) => other.id !== profile.id && other.name.toLowerCase() === profile.name.toLowerCase(),
      )
    )
      throw new ProfileError(`A profile named ${JSON.stringify(profile.name)} already exists.`);
    if (!file) profile = createProfile(this.options.profilesDir, profile);
    else if (!isDeepStrictEqual(file.profile, profile)) editProfile(file, profile);
    this.catalog();
    return profile;
  }

  async delete(id: string, context: Context): Promise<void> {
    context.abortSignal?.throwIfAborted();
    if (id === GENERAL_PROFILE.id) throw new ProfileError("General agent is built in and cannot be deleted.");
    const file = this.files().find((file) => file.profile.id === id);
    if (!file) throw new ProfileError(`Unknown profile ${JSON.stringify(id)}.`);
    // Authored modules can still belong to a running conversation.
    unlinkSync(file.path);
    const nextDefault = await this.options.harness.commit(async (tx) => {
      const doc = await tx.doc(DefaultProfileDoc);
      if (doc.defaultProfile === id) doc.defaultProfile = null;
      return doc.defaultProfile;
    }, context);
    this.defaultId = nextDefault;
    this.catalog();
  }

  async setDefault(profile: string | null, context: Context): Promise<void> {
    await this.options.harness.commit(async (tx) => {
      if (profile !== null && !this.catalog().profiles.some((saved) => saved.id === profile))
        throw new ProfileError(`Unknown profile ${JSON.stringify(profile)}.`);
      const doc = await tx.doc(DefaultProfileDoc);
      doc.defaultProfile = profile;
    }, context);
    this.defaultId = profile;
    this.catalog();
  }

  async resolve(profile: string | null | undefined, context?: Context): Promise<BoundProfile> {
    context?.abortSignal?.throwIfAborted();
    const files = this.files();
    const catalog = this.publishCatalog(files);
    const id = profile ?? catalog.defaultProfile ?? GENERAL_PROFILE.id;
    const selected = findProfile(catalog.profiles, id);
    if (selected === undefined) throw new ProfileError(`Unknown profile ${JSON.stringify(id)}.`);
    const file = files.find((entry) => entry.profile.id === selected.id);
    const source = file ? { skillPath: file.path, modules: profileModules(file.path) } : {};
    const skills: BoundSkill[] = [];
    if (file) {
      skills.push({
        name: String(file.header.get("name")),
        description: selected.description,
        path: file.path,
        instructions: file.instructions,
        mode: "always",
      });
    }
    if (!selected.availableSkills.length && !selected.alwaysLoadedSkills.length)
      return { profile: selected, skills, ...source };
    const catalogSkills = await loadSkills(this.options.skillRoots, this.options.report);
    const always = new Set(selected.alwaysLoadedSkills);
    for (const name of new Set([...always, ...selected.availableSkills])) {
      const skill = catalogSkills.find((candidate) => candidate.name === name);
      if (skill === undefined) throw new ProfileError(`Profile ${id} requires missing skill ${JSON.stringify(name)}.`);
      let instructions: string;
      try {
        instructions = await readFile(skill.path, "utf8");
      } catch {
        throw new ProfileError(`Cannot read skill ${name} at ${skill.path}.`);
      }
      skills.push({
        name,
        description: skill.description,
        path: skill.path,
        instructions,
        mode: always.has(name) ? "always" : "available",
      });
    }
    return { profile: selected, skills, ...source };
  }

  async choices(): Promise<ProfileOptions> {
    const skills = (await loadSkills(this.options.skillRoots, this.options.report)).map(({ name, description }) => ({
      name,
      description,
    }));
    try {
      const { stdout } = await runFile(this.options.install.python, ["-c", BLUEPRINT_NAMES], {
        cwd: this.options.install.root,
        env: this.options.env,
        timeout: 10_000,
        maxBuffer: 1024 * 1024,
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
