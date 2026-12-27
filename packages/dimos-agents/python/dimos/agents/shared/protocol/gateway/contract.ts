import type { Accounts, LoginState } from "#dimos/agents/shared/protocol/auth.ts";
import type { ProfileCatalog } from "#dimos/agents/shared/protocol/profiles.ts";
import type { StreamRef } from "#dimos/agents/shared/protocol/streams.ts";
import type { ConversationRow } from "#dimos/agents/shared/protocol/conversation/summary.ts";
import type { DimosRun } from "#dimos/agents/shared/protocol/runtime/runs.ts";
import type { JobRow } from "#dimos/agents/shared/protocol/jobs/state.ts";
import type { LinkStatus } from "#dimos/agents/shared/protocol/gateway/link.ts";
import type { LoadStatus } from "#dimos/agents/shared/protocol/runtime/load.ts";
import type { ModuleRow } from "#dimos/agents/shared/protocol/runtime/module.ts";
import type { SkillSummary } from "#dimos/agents/shared/protocol/skills.ts";
import type { Settings } from "#dimos/agents/shared/protocol/settings.ts";
import { GATEWAY_ACTIONS } from "#dimos/agents/shared/protocol/actions/gateway.ts";
import { Type } from "typebox";
import { carried } from "#dimos/agents/shared/protocol/schema.ts";
import { hostNamed, remote } from "@earendil-works/chord";
import { methodsOf } from "#dimos/agents/shared/protocol/actions/methods.ts";

/**
 * Everything shared across conversations, one record of schemas used by the gateway's host-lifetime store and by both
 * variants of the served view, so the members are listed once.
 */
export const GatewayState = {
  profiles: carried<ProfileCatalog>(),
  link: carried<LinkStatus>(),
  load: carried<LoadStatus>(),
  runs: carried<readonly DimosRun[]>(),
  conversations: carried<readonly ConversationRow[]>(),
  modules: carried<readonly ModuleRow[]>(),
  streams: carried<readonly StreamRef[]>(),
  jobs: carried<readonly JobRow[]>(),
  skills: carried<readonly SkillSummary[]>(),
  settings: carried<Settings>(),
  accounts: carried<Accounts>(),
} as const;

/** Per principal: only the terminal that started a login sees its prompts. */
export const GatewayPrincipalState = { loginFlow: carried<LoginState>() } as const;

/**
 * The gateway as one client sees it. `owner` is granted to every terminal on the 0600 socket and to browsers with an
 * operator token; `viewer` to browsers with a view token.
 */
export const GatewayContract = remote("dimos.gateway", {
  version: 1,
  input: Type.Object({}),
  host: hostNamed("gateway"),
  variants: {
    owner: { state: { ...GatewayState, ...GatewayPrincipalState }, methods: methodsOf(GATEWAY_ACTIONS, "owner") },
    viewer: { state: { ...GatewayState, ...GatewayPrincipalState } },
  },
});
