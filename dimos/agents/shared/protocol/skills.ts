export type SkillSummary = {
  readonly name: string;
  readonly description: string;
};

/** Only public metadata crosses the gateway. A catalog entry also carries a path and may carry the file body. */
export function skillSummary({ name, description }: SkillSummary): SkillSummary {
  return { name, description };
}

/** The selected file as loaded when its input was accepted. */
export type LoadedSkill = {
  readonly name: string;
  readonly path: string;
  readonly content: string;
};
