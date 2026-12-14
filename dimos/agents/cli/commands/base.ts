import type { ConversationId } from "@earendil-works/pi-durable";
import type { AgentPaths } from "#dimos/agents/gateway/config/paths.ts";

export type CommandContext = {
  readonly paths: AgentPaths;
  readonly env: NodeJS.ProcessEnv;
  readonly conversation: ConversationId | null;
  readonly profile: string | null;
  readonly cwd: string | null;
  readonly view: boolean;
  readonly json: boolean;
  readonly daemon: boolean;
  /** Image files sent with the input. */
  readonly images: readonly string[];
  readonly args: readonly string[];
  readonly bundledSkillsDir: string;
  readonly startGateway: () => Promise<void>;
};

export type Command = (context: CommandContext) => number | Promise<number>;
