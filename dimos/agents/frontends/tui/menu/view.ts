import { columns, menuList, menuPanel } from "#dimos/agents/frontends/tui/menu/lib/layout.ts";
import { owner, refusalOfFailure } from "#dimos/agents/sdk/failures.ts";
import type { Component, TUI } from "@earendil-works/pi-tui";
import type { ConversationId } from "@earendil-works/pi-durable";
import type { EpochMs } from "#dimos/agents/shared/protocol/time.ts";
import type { Profile } from "#dimos/agents/shared/protocol/profiles.ts";
import { profilesTab } from "#dimos/agents/frontends/tui/menu/profiles.ts";
import { profileEdit } from "#dimos/agents/shared/protocol/profiles.ts";
import type { MenuDetail, MenuRow, MenuTab, TabContext } from "#dimos/agents/frontends/tui/menu/base.ts";
import type { Ui } from "#dimos/agents/frontends/tui/session.ts";
import { ProfileEditor } from "#dimos/agents/frontends/tui/menu/lib/profile-editor.ts";
import { accent, levelColor, muted } from "#dimos/agents/frontends/tui/style.ts";
import { refusalText } from "#dimos/agents/shared/view-models/outcome.ts";
import { actionLine } from "#dimos/agents/shared/view-models/actions.ts";
import { clean } from "#dimos/agents/shared/view-models/text.ts";
import { conversationsTab } from "#dimos/agents/frontends/tui/menu/conversations.ts";
import { connectionSegment } from "#dimos/agents/shared/view-models/connection.ts";
import { linkSegments, runSegment } from "#dimos/agents/shared/view-models/gateway/link.ts";
import { jobsHeading, jobsTab } from "#dimos/agents/frontends/tui/menu/jobs.ts";
import { listen } from "#dimos/agents/sdk/state.ts";
import { decodeKittyPrintable, matchesKey, truncateToWidth, wrapTextWithAnsi } from "@earendil-works/pi-tui";
import { modulesTab } from "#dimos/agents/frontends/tui/menu/modules.ts";

const TABS: readonly MenuTab[] = [profilesTab, conversationsTab, modulesTab, jobsTab];
const TITLES = TABS.map((tab) => tab.title);
const WIDE = 100;

type Action = { label: string; run(): unknown };
type ItemScreen = { kind: "item"; id: string; selected: number; confirm?: string };
type Screen =
  | { kind: "list"; selectId?: string }
  | ItemScreen
  | { kind: "detail"; detail: MenuDetail; parent: ItemScreen; scroll: number };

export type MenuMemory = { tab: number; selections: number[]; filters: string[] };
export function newMenuMemory(): MenuMemory {
  return { tab: 0, selections: TABS.map(() => 0), filters: TABS.map(() => "") };
}

type MenuViewOptions = {
  readonly ui: Ui;
  readonly tui: TUI;
  readonly current: ConversationId | null;
  readonly attach: (conversation: ConversationId) => void;
  readonly create: (profile: string) => void;
  readonly close: () => void;
  readonly requestRender: () => void;
  readonly height: () => number;
  readonly memory: MenuMemory;
};

export class MenuView implements Component {
  private readonly stop: () => void;
  private readonly options: MenuViewOptions;
  private screen: Screen = { kind: "list" };
  private editor: ProfileEditor | null = null;

  constructor(options: MenuViewOptions) {
    this.options = options;
    const { ui } = options;
    this.stop = listen(
      [
        ui.gateway.link,
        ui.gateway.load,
        ui.gateway.runs,
        ui.gateway.conversations,
        ui.gateway.profiles,
        ui.gateway.modules,
        ui.gateway.jobs,
        ui.actions,
        ui.connection,
      ],
      () => options.requestRender(),
    );
  }

  handleInput(data: string): void {
    if (this.editor !== null) {
      this.editor.handleInput(data);
      this.options.requestRender();
      return;
    }
    this.restoreSelection();
    const screen = this.screen;
    if (matchesKey(data, "escape")) {
      if (screen.kind === "detail") this.screen = screen.parent;
      else if (screen.kind === "item") this.screen = { kind: "list", selectId: screen.id };
      else this.options.close();
    } else if (screen.kind === "detail") {
      if (matchesKey(data, "up")) screen.scroll = Math.max(0, screen.scroll - 1);
      if (matchesKey(data, "down")) screen.scroll++;
    } else if (screen.kind === "item") {
      const actions = this.actions(screen);
      screen.selected = Math.min(screen.selected, Math.max(0, actions.length - 1));
      if (matchesKey(data, "up") || matchesKey(data, "down"))
        screen.selected = Math.max(
          0,
          Math.min(actions.length - 1, screen.selected + (matchesKey(data, "down") ? 1 : -1)),
        );
      else if (matchesKey(data, "enter")) this.run(actions[screen.selected]);
    } else if (matchesKey(data, "left") || matchesKey(data, "right")) {
      const direction = matchesKey(data, "right") ? 1 : -1;
      this.options.memory.tab = (this.tab + direction + TABS.length) % TABS.length;
    } else if (matchesKey(data, "up") || matchesKey(data, "down")) {
      this.selected = Math.max(
        0,
        Math.min(this.items().length - 1, this.selected + (matchesKey(data, "down") ? 1 : -1)),
      );
    } else if (matchesKey(data, "enter")) this.open();
    else {
      const character = decodeKittyPrintable(data) ?? data;
      if (matchesKey(data, "backspace") || matchesKey(data, "ctrl+h"))
        this.filter = [...this.filter].slice(0, -1).join("");
      else if ([...character].length === 1 && character >= " " && character !== "\x7f") this.filter += character;
      else return;
      this.selected = 0;
    }
    if (screen.kind === "list") delete screen.selectId;
    this.options.requestRender();
  }

  render(width: number): string[] {
    if (this.editor !== null) return this.editor.render(width, this.options.height());
    const tabs = TITLES.map((title, index) => (index === this.tab ? accent(`[${title}]`) : muted(` ${title} `))).join(
      " ",
    );
    const { ui } = this.options;
    const runs = ui.gateway.runs.value;
    const run = runSegment(runs);
    const status = [
      connectionSegment(ui.connection.value),
      ...linkSegments(ui.gateway.link.value, ui.gateway.load.value, runs, Date.now() as EpochMs),
      ...(run === null ? [] : [run]),
    ];
    const statusLine = status.map((segment) => levelColor(segment.level, clean(segment.text))).join(muted(" · "));
    const lines = [tabs];
    const withFooter = (footer: string[], focus?: number) =>
      menuPanel(width, this.options.height(), lines, footer, focus);
    const newest = ui.actions.value.at(-1);
    const observation = newest === undefined ? "" : clean(actionLine(newest));
    const screen = this.screen;
    if (screen.kind === "detail") {
      const detailLines = screen.detail.lines().flatMap((line) => wrapTextWithAnsi(clean(line), width));
      const available = Math.max(1, this.options.height() - 6);
      screen.scroll = Math.min(screen.scroll, Math.max(0, detailLines.length - available));
      lines.push(
        "",
        accent(clean(`Jobs › ${screen.detail.title}`)),
        ...detailLines.slice(screen.scroll, screen.scroll + available),
      );
      return withFooter([observation, muted("↑/↓ scroll · Esc back"), statusLine]);
    }
    if (screen.kind === "item") {
      const row = this.rows().find((row) => row.id === screen.id);
      const definition = row?.preview ?? [row?.text ?? "This item is gone."];
      const actions = this.actions(screen, row);
      screen.selected = Math.min(screen.selected, Math.max(0, actions.length - 1));
      const title = row?.title ?? screen.id;
      const available = Math.max(0, this.options.height() - actions.length - 8);
      lines.push(
        "",
        accent(clean(`${TITLES[this.tab]} › ${title}`)),
        ...definition.map((line) => truncateToWidth(clean(line), width)).slice(0, available),
        "",
        ...actions.map((action, index) =>
          index === screen.selected ? accent(`› ${clean(action.label)}`) : `  ${clean(action.label)}`,
        ),
      );
      return withFooter(
        [observation, muted("↑/↓ select action · Enter run · Esc back"), statusLine],
        actions.length ? lines.length - actions.length + screen.selected : undefined,
      );
    }
    this.restoreSelection();
    const items = this.items();
    this.selected = Math.min(this.selected, Math.max(0, items.length - 1));
    const footer = [
      observation,
      muted("←/→ sections · ↑/↓ select · Enter open · type to filter · Esc back"),
      statusLine,
    ];
    const available = Math.max(
      1,
      this.options.height() - lines.length - footer.length - (TABS[this.tab] === jobsTab ? 2 : 1),
    );
    const list = items.length
      ? menuList(items, this.selected, available, (item) => levelColor(item.level, clean(item.text)))
      : [muted("  No matches")];
    const preview = items[this.selected]?.preview;
    lines.push(muted(`Search: ${this.filter || "(type to filter)"}`));
    if (TABS[this.tab] === jobsTab) lines.push(muted(jobsHeading(Date.now() as EpochMs)));
    if (width >= WIDE && preview) {
      const left = Math.floor(width * 0.4);
      const right = width - left - 3;
      const details = preview.flatMap((line) => wrapTextWithAnsi(clean(line), right));
      for (let i = 0; i < Math.min(available, Math.max(list.length, details.length)); i++) {
        lines.push(columns(list[i] ?? "", details[i] ?? "", left));
      }
    } else lines.push(...list);
    return withFooter(footer);
  }

  invalidate(): void {}
  dispose(): void {
    this.stop();
  }
  private get tab(): number {
    return this.options.memory.tab;
  }
  private get selected(): number {
    return this.options.memory.selections[this.tab] ?? 0;
  }
  private set selected(value: number) {
    this.options.memory.selections[this.tab] = value;
  }
  private get filter(): string {
    return this.options.memory.filters[this.tab] ?? "";
  }
  private set filter(value: string) {
    this.options.memory.filters[this.tab] = value;
  }

  private rows(): readonly MenuRow[] {
    const context: TabContext = { ...this.options, now: Date.now() as EpochMs, edit: (profile) => this.edit(profile) };
    return TABS[this.tab]?.rows(context) ?? [];
  }
  private items(): readonly MenuRow[] {
    const filter = this.filter.toLowerCase();
    return this.rows().filter(
      (row) => row.pinned || `${row.text} ${row.searchText ?? row.id ?? ""}`.toLowerCase().includes(filter),
    );
  }
  private restoreSelection(): void {
    const screen = this.screen;
    if (screen.kind !== "list" || screen.selectId === undefined) return;
    const index = this.items().findIndex((row) => row.id === screen.selectId);
    if (index >= 0) this.selected = index;
  }
  private open(): void {
    const row = this.items()[this.selected];
    if (row?.id !== undefined) this.screen = { kind: "item", id: row.id, selected: 0 };
    else if (row?.open) this.run({ label: row.text, run: row.open });
  }
  private actions(screen: ItemScreen, row = this.rows().find((item) => item.id === screen.id)): Action[] {
    if (!row) return [];
    const confirmed = row.actions.find((action) => action.confirm && action.confirm === screen.confirm);
    if (confirmed)
      return [
        {
          label: "Cancel",
          run: () => {
            delete screen.confirm;
            screen.selected = 0;
          },
        },
        {
          label: confirmed.confirm!,
          run: async () => {
            const result = await confirmed.run();
            if (this.screen === screen && result?.ok) this.screen = { kind: "list" };
          },
        },
      ];
    const actions: Action[] = row.actions.map((action) => ({
      label: action.label[0]?.toUpperCase() + action.label.slice(1),
      run: action.confirm
        ? () => {
            screen.confirm = action.confirm;
            screen.selected = 0;
          }
        : action.run,
    }));
    if (row.open)
      actions.unshift({
        label: "View history",
        run: () => {
          const detail = row.open?.();
          if (detail) this.screen = { kind: "detail", detail, parent: screen, scroll: 0 };
        },
      });
    return actions;
  }
  private edit(profile: Profile | null): void {
    const { ui, tui, requestRender } = this.options;
    const failure = (error: unknown) => refusalText(refusalOfFailure(error, Date.now() as EpochMs));
    const editor = new ProfileEditor({
      tui,
      profile,
      cancel: () => {
        this.editor = null;
      },
      save: async (value, confirmed) => {
        const args = profile ? { edit: profileEdit(profile, value, confirmed) } : { profile: value };
        const result = await ui.actions.observe(
          "save profile",
          Promise.resolve().then(() => owner(ui.gateway).saveProfile(args)),
        );
        if (this.editor !== editor) return;
        if (result.ok) {
          this.editor = null;
          if (!profile) {
            this.filter = "";
            this.screen = { kind: "list", selectId: result.value.id };
          }
        } else if (result.refusal.code === "profile_changed") editor.confirmOverwrite(result.refusal.current);
        else editor.setError(refusalText(result.refusal));
        requestRender();
      },
    });
    this.editor = editor;
    void Promise.resolve()
      .then(() => owner(ui.gateway).profileOptions({}))
      .then((result) => {
        if (result.ok) editor.setOptions(result.value);
        else editor.setOptionsError(refusalText(result.refusal));
      })
      .catch((error) => editor.setOptionsError(failure(error)))
      .finally(requestRender);
  }

  private run(action: Action | undefined): void {
    if (action === undefined) return;
    Promise.resolve()
      .then(() => action.run())
      .catch((error) => this.options.ui.actions.refuse(action.label, refusalOfFailure(error, Date.now() as EpochMs)))
      .finally(() => this.options.requestRender());
  }
}
