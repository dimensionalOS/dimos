import {
  CURSOR_MARKER,
  Editor,
  Input,
  matchesKey,
  truncateToWidth,
  wrapTextWithAnsi,
  type TUI,
} from "@earendil-works/pi-tui";
import { wordWrapLine } from "@earendil-works/pi-tui/dist/components/editor.js";
import { getSelectListTheme } from "@earendil-works/pi-coding-agent";
import {
  GENERAL_PROFILE,
  profileSelections,
  type Profile,
  type ProfileDraft,
  type ProfileOptions,
} from "#dimos/agents/shared/protocol/profiles.ts";
import { ProfileChoices } from "#dimos/agents/frontends/tui/menu/lib/profile-choices.ts";
import { accent, muted, red } from "#dimos/agents/frontends/tui/style.ts";
import { clean, cleanMultiline } from "#dimos/agents/shared/view-models/text.ts";

import { menuPanel } from "#dimos/agents/frontends/tui/menu/lib/layout.ts";
type ChoiceField = (typeof profileSelections)[number];
const formFields = ["name", "description", "role", ...profileSelections] as const;
const fields = [...formFields, "cancel", "save"] as const;
const labels = {
  name: "Name *",
  description: "Description",
  role: "Role",
  blueprints: "Blueprints",
  availableSkills: "Available skills",
  alwaysLoadedSkills: "Always loaded skills",
};
const placeholders = { name: "Give this profile a name", description: "A short description" };
type EditorOptions = {
  tui: TUI;
  profile: Profile | null;
  save(profile: ProfileDraft, confirmed?: Profile): void;
  cancel(): void;
};

function input(placeholder: string, value: string): Input {
  const field = new Input({ prompt: "  ", placeholder, placeholderStyle: muted });
  field.setValue(value);
  field.handleInput("\x05");
  return field;
}

const otherMode = {
  blueprints: null,
  availableSkills: "alwaysLoadedSkills",
  alwaysLoadedSkills: "availableSkills",
} as const;

export class ProfileEditor {
  private readonly options: EditorOptions;
  private readonly draft: ProfileDraft;
  private readonly inputs: Record<"name" | "description", Input>;
  private readonly role: Editor;
  private catalog?: ProfileOptions;
  private notice = "Loading choices…";
  private picker?: ProfileChoices;
  private focus = 0;
  private roleWidth = 58;
  private missingName = false;
  private error = "";
  private saving = false;
  private conflict?: Profile;

  constructor(options: EditorOptions) {
    this.options = options;
    const { id: _id, ...defaults } = GENERAL_PROFILE;
    this.draft = structuredClone(options.profile ?? { ...defaults, name: "", description: "" });
    this.inputs = {
      name: input(placeholders.name, this.draft.name),
      description: input(placeholders.description, this.draft.description),
    };
    this.role = new Editor(options.tui, { borderColor: muted, selectList: getSelectListTheme() }, { paddingX: 1 });
    this.role.setText(this.draft.role);
  }

  setOptions(options: ProfileOptions): void {
    this.catalog = options;
    this.notice = "";
  }

  setOptionsError(error: string): void {
    this.notice = error && `Choices unavailable. ${error}`;
  }

  setError(error: string): void {
    this.error = error;
    this.saving = false;
  }

  confirmOverwrite(current: Profile): void {
    this.conflict = current;
    this.saving = false;
  }

  handleInput(data: string): void {
    const key = (name: Parameters<typeof matchesKey>[1]) => matchesKey(data, name);
    if (this.conflict) {
      const current = this.conflict;
      if (key("y") || key("shift+y")) {
        this.conflict = undefined;
        this.submit(current);
      } else if (key("n") || key("shift+n") || key("escape")) this.conflict = undefined;
      return;
    }
    if (this.picker) return this.picker.handleInput(data);
    if (key("escape")) return this.options.cancel();
    if (this.saving) return;
    if (key("ctrl+s")) return this.submit();
    const field = fields[this.focus]!;
    if (key("tab") || key("shift+tab")) {
      this.focus = (this.focus + (key("tab") ? 1 : -1) + fields.length) % fields.length;
    } else if (key("up") || key("down")) {
      if (field === "role" && this.canMoveInRole(key("up"))) return this.role.handleInput(data);
      this.focus = Math.max(0, Math.min(fields.length - 1, this.focus + (key("up") ? -1 : 1)));
    } else if (field === "role") this.role.handleInput(key("enter") ? "\n" : data);
    else if (field === "name" || field === "description") {
      if (key("enter")) this.focus++;
      else this.inputs[field].handleInput(data);
    } else if (key("enter") || data === " ") {
      if (field === "save") this.submit();
      else if (field === "cancel") this.options.cancel();
      else this.openPicker(field);
    }
  }

  private canMoveInRole(up: boolean): boolean {
    const { line, col } = this.role.getCursor();
    const lines = this.role.getLines();
    if (up ? line > 0 : line < lines.length - 1) return true;
    const chunks = wordWrapLine(lines[line] ?? "", Math.max(1, this.roleWidth - 2 * this.role.getPaddingX()));
    return up ? col >= (chunks[1]?.startIndex ?? Infinity) : col < (chunks.at(-1)?.startIndex ?? 0);
  }

  render(width: number, height: number): string[] {
    if (this.conflict)
      return [
        ...wrapTextWithAnsi(accent("Changes were made to fields you edited. Overwrite those changes?"), width),
        ...wrapTextWithAnsi("Y overwrite · N or Esc keep editing", width),
      ].slice(0, height);
    if (this.picker) return this.picker.render(width, height);
    const focused = fields[this.focus];
    const title = this.options.profile ? "Edit profile" : "Create profile";
    const sections = formFields.map((field) => {
      const active = field === focused;
      const label = active ? accent(`› ${labels[field]}`) : `  ${labels[field]}`;
      if (field === "name" || field === "description") {
        const box = this.inputs[field];
        box.focused = active;
        const value = active ? box.render(width)[0] : `  ${clean(box.getValue()) || muted(placeholders[field])}`;
        return [
          label,
          value ?? "",
          ...(field === "name" && this.missingName && !box.getValue().trim() ? [red("  Enter a name.")] : []),
        ];
      }
      if (field === "role") {
        this.role.focused = active;
        this.roleWidth = Math.max(3, width - 2);
        const rows = active
          ? this.role.render(this.roleWidth).slice(1, -1)
          : wrapTextWithAnsi(
              cleanMultiline(this.role.getExpandedText()) || muted("Describe this agent's role and instructions."),
              this.roleWidth,
            );
        const limit = height >= 30 ? 5 : 3;
        const cursor = rows.findIndex((row) => row.includes(CURSOR_MARKER));
        const start = Math.max(0, cursor - limit + 1);
        return [label, ...rows.slice(start, start + limit).map((row) => `  ${row}`)];
      }
      const values = this.draft[field];
      return [
        label,
        `  [ Choose… ] ${values.length ? clean(`${values.length} selected · ${values.join(", ")}`) : muted("None selected")}`,
      ];
    });
    const button = (field: typeof focused, text: string) => (field === focused ? accent : muted)(`[ ${text} ]`);
    const footer = [
      ...wrapTextWithAnsi(red(clean(this.error)), width).slice(0, 2),
      `  ${button("cancel", "Cancel")}  ${button("save", this.saving ? "Saving…" : this.options.profile ? "Save changes" : title)}`,
      muted("↑/↓ fields · Tab / Shift+Tab · Ctrl+S save · Esc cancel"),
    ];
    const focusLine = sections.slice(0, this.focus + 1).flat().length;
    if (height < 1) return [];
    return [
      truncateToWidth(accent(title), width),
      ...menuPanel(width, height - 1, sections.flat(), footer, focusLine - 1),
    ];
  }

  private pickerData(field: ChoiceField) {
    const other = otherMode[field];
    const catalog =
      field === "blueprints"
        ? this.catalog?.blueprints.map((name) => ({ name, description: "" }))
        : this.catalog?.skills;
    const items = new Map(catalog?.map(({ name, description }) => [name, description]));
    for (const name of [...this.draft[field], ...(other ? this.draft[other] : [])]) {
      if (!items.has(name)) items.set(name, "Saved selection · not in current catalog");
    }
    if (other)
      for (const name of this.draft[other])
        items.set(name, `${labels[other]} · choosing moves it here. ${items.get(name)}`);
    return {
      choices: Array.from(items, ([name, description]) => ({ name, description })),
      notice:
        this.notice ||
        (field === "blueprints" && this.catalog?.blueprintsError
          ? `Blueprints unavailable. ${this.catalog.blueprintsError}`
          : ""),
    };
  }

  private openPicker(field: ChoiceField): void {
    this.picker = new ProfileChoices({
      catalog: () => this.pickerData(field),
      title: labels[field],
      selected: this.draft[field],
      done: (selected) => {
        this.draft[field] = selected;
        const other = otherMode[field];
        if (other) this.draft[other] = this.draft[other].filter((name) => !selected.includes(name));
        this.picker = undefined;
      },
    });
  }

  private submit(confirmed?: Profile): void {
    const name = this.inputs.name.getValue();
    if (!name.trim()) {
      this.missingName = true;
      this.focus = 0;
      return;
    }
    this.saving = true;
    this.error = "";
    this.options.save(
      { ...this.draft, name, description: this.inputs.description.getValue(), role: this.role.getExpandedText() },
      confirmed,
    );
  }
}
