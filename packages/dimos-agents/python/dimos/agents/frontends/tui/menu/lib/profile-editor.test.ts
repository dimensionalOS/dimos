import assert from "node:assert/strict";
import { test } from "node:test";
import { stripVTControlCharacters } from "node:util";
import { CURSOR_MARKER, ProcessTerminal, TuiMainScreen, visibleWidth } from "@earendil-works/pi-tui";
import { initTheme } from "@earendil-works/pi-coding-agent";
import { GENERAL_PROFILE, type Profile, type ProfileDraft } from "#dimos/agents/shared/protocol/profiles.ts";
import { ProfileEditor } from "#dimos/agents/frontends/tui/menu/lib/profile-editor.ts";

initTheme("dark", false);
const tui = new TuiMainScreen(new ProcessTerminal());
const up = "\x1b[A",
  down = "\x1b[B",
  esc = "\x1b",
  enter = "\r",
  save = "\x13",
  tab = "\t";
const piper = { ...GENERAL_PROFILE, id: "piper-id", name: "Piper" };

function form(profile: Profile | null = null) {
  const saved: ProfileDraft[] = [];
  let cancelled = false;
  const editor = new ProfileEditor({
    tui,
    profile,
    save: (draft) => saved.push(draft),
    cancel: () => {
      cancelled = true;
    },
  });
  function text(width = 60, height = 24) {
    const lines = editor.render(width, height);
    assert(lines.length <= height && lines.every((line) => visibleWidth(line) <= width));
    return stripVTControlCharacters(lines.join("\n"));
  }
  function press(...keys: string[]) {
    for (const key of keys) editor.handleInput(key);
  }
  return { editor, saved, text, press, cancelled: () => cancelled };
}

test("validate the six-field form and submit multiline instructions with the keyboard", () => {
  const f = form();
  for (const width of [60, 100])
    assert.match(
      f.text(width),
      /Name \*[\s\S]*Description[\s\S]*Role[\s\S]*Blueprints[\s\S]*Available skills[\s\S]*Always loaded skills[\s\S]*Cancel[\s\S]*Create profile/,
    );
  f.press(...Array(7).fill(tab), enter);
  assert.match(f.text(60, 16), /Name \*[\s\S]*Enter a name\.[\s\S]*Create profile/);
  f.press(..."Piper", enter, ..."Snack sorting", tab, ..."Sort", enter, ..."snacks", save, save);
  const { id: _id, ...defaults } = GENERAL_PROFILE;
  assert.deepEqual(f.saved, [{ ...defaults, name: "Piper", description: "Snack sorting", role: "Sort\nsnacks" }]);
});

test("edits keep the stable ID and cursor position, and a failed save can be retried", () => {
  const f = form(piper);
  assert(!f.text().includes(piper.id));
  f.press("\x1b[D", "!", save);
  f.editor.setError("Name already exists.");
  assert.match(f.text(), /already exists/);
  f.press("2", save);
  assert.deepEqual(f.saved, [
    { ...piper, name: "Pipe!r" },
    { ...piper, name: "Pipe!2r" },
  ]);
});

test("search by description, toggle in place, and move a skill between modes", () => {
  const f = form({ ...piper, alwaysLoadedSkills: ["snacks"] });
  f.press(tab, tab, tab, tab, enter);
  assert.match(f.text(), /Loading/);
  f.editor.setOptions({
    blueprints: [],
    blueprintsError: null,
    skills: [
      { name: "snacks", description: "Sort mixed snacks" },
      { name: "safety", description: "Safe handling" },
    ],
  });
  f.press(..."mixed", enter);
  assert.match(f.text(), /\[x\] snacks/);
  assert.doesNotMatch(f.text(), /Safe handling/);
  f.press(enter);
  assert.match(f.text(), /\[ \] snacks/);
  f.press(" ", esc);
  assert.match(f.text(), /1 selected · snacks/);
  f.press(save);
  assert.deepEqual(f.saved, [{ ...piper, availableSkills: ["snacks"] }]);
});

test("open pickers retain missing selections and accept a later catalog", () => {
  const f = form({ ...piper, blueprints: ["offline"] });
  f.press(tab, tab, tab, enter);
  f.editor.setOptionsError("Connection lost");
  assert.match(f.text(), /Connection lost[\s\S]*\[x\] offline/);
  f.editor.setOptions({
    blueprints: Array.from({ length: 20 }, (_, i) => `blueprint-${i}`),
    skills: [],
    blueprintsError: null,
  });
  f.press(..."blueprint", ...Array(12).fill(down), enter);
  assert.match(f.text(), /\[x\] blueprint-12/);
  f.press(tab, enter, save);
  assert.deepEqual(f.saved[0]?.blueprints, ["offline", "blueprint-12"]);
  assert(!f.cancelled());
  f.press(esc);
  assert(f.cancelled());
});

for (const role of [
  "First\nSecond\nThird",
  "A long role instruction that wraps onto several visual lines in a narrow terminal.",
]) {
  test(`arrows leave the role only at its visual boundaries: ${JSON.stringify(role)}`, () => {
    const f = form({ ...piper, role });
    f.press(down, down);
    const active = () => f.text(30, 16).includes("› Role");
    assert(active());
    f.press(up);
    assert(active());
    for (let i = 0; i < 10 && active(); i++) f.press(up);
    assert.match(f.text(30, 16), /› Description/);
    f.press(down, down);
    assert(active());
    for (let i = 0; i < 10 && active(); i++) f.press(down);
    assert.match(f.text(30, 16), /› Blueprints/);
  });
}

test("long instructions keep the cursor and save button visible on a short terminal", () => {
  const f = form({ ...piper, role: Array.from({ length: 30 }, (_, i) => `Instruction ${i}`).join("\n") });
  f.press(tab, tab);
  for (let i = 0; i < 20; i++) {
    assert(f.editor.render(60, 16).some((line) => line.includes(CURSOR_MARKER)));
    assert.match(f.text(60, 16), /Save changes/);
    f.press(up);
  }
});
