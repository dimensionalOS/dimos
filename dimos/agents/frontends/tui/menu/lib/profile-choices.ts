import { Input, matchesKey, wrapTextWithAnsi } from "@earendil-works/pi-tui";
import { accent, amber, muted } from "#dimos/agents/frontends/tui/style.ts";
import { clean } from "#dimos/agents/shared/view-models/text.ts";
import { columns, menuList, menuPanel } from "#dimos/agents/frontends/tui/menu/lib/layout.ts";

import type { SkillSummary as Choice } from "#dimos/agents/shared/protocol/skills.ts";
type Catalog = { choices: readonly Choice[]; notice: string };

export class ProfileChoices {
  private readonly options: { title: string; catalog(): Catalog; done(selected: string[]): void };
  private readonly selected: Set<string>;
  private readonly search = new Input({ prompt: "Search: ", placeholder: "Type to filter", placeholderStyle: muted });
  private cursor?: string;
  private doneFocused = false;

  constructor(options: ProfileChoices["options"] & { selected: readonly string[] }) {
    this.options = options;
    this.selected = new Set(options.selected);
  }

  private filtered(choices: readonly Choice[]) {
    const query = this.search.getValue().toLowerCase();
    const matches = choices.filter(({ name, description }) => `${name} ${description}`.toLowerCase().includes(query));
    const index = Math.max(
      0,
      matches.findIndex(({ name }) => name === this.cursor),
    );
    return { matches, index };
  }

  handleInput(data: string): void {
    const key = (name: Parameters<typeof matchesKey>[1]) => matchesKey(data, name);
    if (key("escape") || (this.doneFocused && (key("enter") || data === " ")))
      return this.options.done([...this.selected]);
    if (key("tab") || key("shift+tab")) {
      this.doneFocused = !this.doneFocused;
      return;
    }
    this.doneFocused = false;
    const { matches, index } = this.filtered(this.options.catalog().choices);
    if (key("up") || key("down")) {
      if (matches.length) this.cursor = matches[(index + (key("up") ? -1 : 1) + matches.length) % matches.length]?.name;
    } else if (key("enter") || data === " ") {
      const choice = matches[index];
      if (!choice) return;
      if (this.selected.has(choice.name)) this.selected.delete(choice.name);
      else this.selected.add(choice.name);
    } else {
      this.search.handleInput(data);
      this.cursor = undefined;
    }
  }

  render(width: number, height: number): string[] {
    this.search.focused = !this.doneFocused;
    const { choices, notice } = this.options.catalog();
    const { matches, index } = this.filtered(choices);
    const header = [accent(this.options.title), ...this.search.render(width), muted(`${this.selected.size} selected`)];
    if (notice) header.push(...wrapTextWithAnsi(amber(clean(notice)), width).slice(0, 2));
    const footer = [
      ...wrapTextWithAnsi(muted(clean(matches[index]?.description ?? "")), width).slice(0, 2),
      (this.doneFocused ? accent : muted)("[ Done ]"),
      muted("Enter / Space toggle · Esc back with selections"),
      muted("Type to filter · ↑/↓ move · Tab Done"),
    ];
    const body = menuList(
      matches,
      index,
      Math.max(1, height - header.length - footer.length),
      ({ name, description }) => {
        const label = `${this.selected.has(name) ? "[x]" : "[ ]"} ${clean(name)}`;
        return width >= 50 && description
          ? columns(label, muted(clean(description)), Math.min(32, Math.floor(width / 2)))
          : label;
      },
    );
    if (!body.length) body.push(muted(choices.length ? "  No matching choices" : "  No choices available"));
    return menuPanel(width, height, [...header, ...body], footer);
  }
}
