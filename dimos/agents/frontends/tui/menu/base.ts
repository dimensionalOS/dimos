import type { ConversationId } from "@earendil-works/pi-durable";
import type { EpochMs } from "#dimos/agents/shared/protocol/time.ts";
import type { Level } from "#dimos/agents/shared/view-models/levels.ts";
import type { Outcome } from "#dimos/agents/shared/protocol/outcome.ts";
import type { Profile } from "#dimos/agents/shared/protocol/profiles.ts";
import type { Ui } from "#dimos/agents/frontends/tui/session.ts";

/** What Enter opens on a row: a pane drawn from served state when it renders, closed by Esc. */
export type MenuDetail = {
  readonly title: string;
  lines(): readonly string[];
};

/** An action offered when a row is selected. */
export type MenuAction = {
  readonly label: string;
  readonly confirm?: string;
  run(): void | Promise<void | Outcome<unknown>>;
};

/** One row of a /menu tab: its text, its level, its actions, and what Enter does. */
export type MenuRow = {
  readonly text: string;
  /** Stable identity for a row with an action screen. */
  readonly id?: string;
  readonly title?: string;
  readonly preview?: readonly string[];
  readonly pinned?: boolean;
  /** Searchable metadata omitted from the display label. */
  readonly searchText?: string;
  readonly level: Level;
  readonly actions: readonly MenuAction[];
  /** Enter: a detail pane, or an action that leaves /menu (null after it ran); none when the row has nothing more. */
  readonly open: (() => MenuDetail | null) | null;
};

/** What a tab reads when it renders. */
export type TabContext = {
  readonly ui: Ui;
  readonly now: EpochMs;
  /** The conversation the chat shows, to mark it. */
  readonly current: ConversationId | null;
  /** Shows a conversation in the chat and closes /menu. */
  attach(conversation: ConversationId): void;
  create(profile: string): void;
  edit(profile: Profile | null): void;
};

/** One tab of /menu. Every tab reads served state when it renders; none pulls. */
export interface MenuTab {
  readonly title: string;
  rows(context: TabContext): readonly MenuRow[];
}
