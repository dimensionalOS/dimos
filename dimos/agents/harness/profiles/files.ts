import type { Profile } from "#dimos/agents/shared/protocol/profiles.ts";
import { GENERAL_PROFILE, ProfileSchema } from "#dimos/agents/shared/protocol/profiles.ts";
import { Value } from "typebox/value";
import { Document, parseDocument } from "yaml";
import { dirname, join } from "node:path";
import {
  cpSync,
  existsSync,
  mkdirSync,
  mkdtempSync,
  readFileSync,
  readdirSync,
  renameSync,
  rmSync,
  statSync,
  writeFileSync,
} from "node:fs";
import { randomUUID } from "node:crypto";

function template(name: string): URL {
  return new URL(import.meta.resolve(`#dimos/agents/harness/profiles/template/${name}`));
}

export class ProfileError extends Error {}

export type ProfileFile = { profile: Profile; path: string; header: Document; instructions: string };

function readProfile(path: string): ProfileFile {
  const text = readFileSync(path, "utf8").replaceAll("\r\n", "\n");
  const match = /^---\n([\s\S]*?)\n---(?:\n|$)/.exec(text);
  if (!match) throw new Error("Missing SKILL.md frontmatter.");
  const header = parseDocument(match[1]);
  if (header.errors.length) throw header.errors[0];
  const data = header.toJS();
  const profile = {
    id: data?.dimos?.id,
    name: data?.dimos?.displayName,
    description: data?.description,
    role: text.slice(match[0].length).replace(/\n$/, ""),
    blueprints: data?.dimos?.blueprints ?? [],
    availableSkills: data?.dimos?.availableSkills ?? [],
    alwaysLoadedSkills: data?.dimos?.alwaysLoadedSkills ?? [],
  };
  if (
    typeof data?.name !== "string" ||
    !data.name.trim() ||
    !Value.Check(ProfileSchema, profile) ||
    !profile.name.trim()
  )
    throw new Error("Invalid profile skill. Check name, description and the dimos profile fields.");
  validateProfile(profile);
  return { path, profile, header, instructions: text };
}

export function validateProfile(profile: Profile): void {
  if (profile.id === GENERAL_PROFILE.id || profile.name.toLowerCase() === GENERAL_PROFILE.name.toLowerCase())
    throw new ProfileError("General agent is built in. Create a new profile to customize it.");
  if (profile.availableSkills.some((name) => profile.alwaysLoadedSkills.includes(name)))
    throw new ProfileError("A skill must be available or always loaded, not both.");
}

export function readProfiles(root: string, report: (error: unknown) => void): ProfileFile[] {
  const files: ProfileFile[] = [];
  for (const entry of readdirSync(root, { withFileTypes: true }).sort((a, b) => a.name.localeCompare(b.name))) {
    if (!entry.isDirectory() || entry.name.startsWith(".")) continue;
    const path = join(root, entry.name, "SKILL.md");
    try {
      const file = readProfile(path);
      if (
        files.some(
          ({ profile }) =>
            profile.id === file.profile.id || profile.name.toLowerCase() === file.profile.name.toLowerCase(),
        )
      )
        throw new Error("Duplicate profile ID or display name.");
      files.push(file);
    } catch (error) {
      if ((error as NodeJS.ErrnoException).code !== "ENOENT") report(new Error(`${path}: ${String(error)}`));
    }
  }
  return files;
}

function manifest(profile: Profile, header: Document, previous?: Profile): string {
  if (profile.description !== previous?.description) header.set("description", profile.description);
  if (!previous) header.setIn(["dimos", "id"], profile.id);
  if (profile.name !== previous?.name) header.setIn(["dimos", "displayName"], profile.name);
  for (const field of ["blueprints", "availableSkills", "alwaysLoadedSkills"] as const)
    if (!Value.Equal(profile[field], previous?.[field])) header.setIn(["dimos", field], profile[field]);
  return `---\n${header.toString()}---\n${profile.role}\n`;
}

export function editProfile(file: ProfileFile, profile: Profile): void {
  const pending = join(dirname(file.path), `.SKILL-${randomUUID()}.tmp`);
  try {
    writeFileSync(pending, manifest(profile, file.header, file.profile), {
      flag: "wx",
      mode: statSync(file.path).mode,
    });
    renameSync(pending, file.path);
  } finally {
    rmSync(pending, { force: true });
  }
}

function starterModule(slug: string): { filename: string; source: string } {
  const words = slug.split("-");
  const stem = words.join("_");
  const moduleName = /^[a-z]/.test(stem) ? stem : `profile_${stem}`;
  const name = words.map((word) => word.charAt(0).toUpperCase() + word.slice(1)).join("");
  const className = /^[A-Z]/.test(name) && !["True", "False", "None"].includes(name) ? name : `Profile${name}`;
  return {
    filename: `${moduleName}.py`,
    source: readFileSync(template("module.py.tmpl"), "utf8")
      .replaceAll("{{profile_slug}}", slug)
      .replace("{{class_name}}", className),
  };
}

/** Publish the complete scaffold in one rename. A later save only replaces SKILL.md. */
export function createProfile(root: string, profile: Profile): Profile {
  const base =
    profile.name
      .toLowerCase()
      .replace(/[^a-z0-9]+/g, "-")
      .slice(0, 48)
      .replace(/^-|-$/g, "") || "profile";
  let slug = base;
  for (let n = 2; existsSync(join(root, slug)); n++) slug = `${base}-${n}`;
  const pending = mkdtempSync(join(root, ".new-"));
  try {
    const skill = readFileSync(template("SKILL.md"), "utf8").trimEnd();
    const created = { ...profile, role: [profile.role, skill].filter(Boolean).join("\n\n") };
    cpSync(template("references"), join(pending, "references"), { recursive: true });
    mkdirSync(join(pending, "modules"));
    const { filename, source } = starterModule(slug);
    writeFileSync(join(pending, "modules", filename), source);
    writeFileSync(join(pending, "SKILL.md"), manifest(created, new Document({ name: slug })));
    renameSync(pending, join(root, slug));
    return created;
  } finally {
    rmSync(pending, { recursive: true, force: true });
  }
}

export function profileModules(skillPath: string): string[] {
  const dir = join(dirname(skillPath), "modules");
  try {
    return readdirSync(dir, { withFileTypes: true })
      .filter((entry) => entry.isFile() && entry.name.endsWith(".py") && entry.name !== "__init__.py")
      .map((entry) => join(dir, entry.name))
      .sort();
  } catch (error) {
    if ((error as NodeJS.ErrnoException).code === "ENOENT") return [];
    throw error;
  }
}
