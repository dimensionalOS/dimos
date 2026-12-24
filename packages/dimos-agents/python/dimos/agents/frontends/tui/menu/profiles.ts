import type { ConversationRow } from "#dimos/agents/shared/protocol/conversation/summary.ts";
import type { MenuAction, MenuRow, MenuTab, TabContext } from "#dimos/agents/frontends/tui/menu/base.ts";
import { GENERAL_PROFILE, type Profile } from "#dimos/agents/shared/protocol/profiles.ts";
import { owner } from "#dimos/agents/sdk/failures.ts";

function profileRow(
  profile: Profile,
  ctx: TabContext,
  previous: ConversationRow | undefined,
  current: boolean,
): MenuRow {
  const { ui } = ctx;
  const { id, name, description, role, blueprints, alwaysLoadedSkills, availableSkills } = profile;
  const catalog = ui.gateway.profiles.value;
  const path = catalog.skillPaths?.[id];
  const isDefault = (catalog.defaultProfile ?? GENERAL_PROFILE.id) === id;
  const actions: MenuAction[] = [{ label: "Start new conversation", run: () => ctx.create(id) }];
  if (previous)
    actions.push({ label: `Resume latest conversation #${previous.id}`, run: () => ctx.attach(previous.id) });
  if (id !== GENERAL_PROFILE.id) actions.push({ label: "Edit profile", run: () => ctx.edit(profile) });
  actions.push({
    label: "Set as default",
    run: () => ui.actions.observe(`default ${name}`, owner(ui.gateway).setDefaultProfile({ profile: id })),
  });
  if (id !== GENERAL_PROFILE.id)
    actions.push({
      label: "Delete profile",
      confirm: `Confirm delete ${name}`,
      run: () => ui.actions.observe(`delete ${name}`, owner(ui.gateway).deleteProfile({ profile: id })),
    });
  return {
    id,
    title: name,
    level: "ok",
    actions,
    open: null,
    text: name + (isDefault ? " · default" : "") + (current ? " · current" : ""),
    searchText: `${description} ${role}`,
    preview: [
      `${name} · ${description}`,
      `Role: ${role || "unspecified"}`,
      `Expected blueprints: ${blueprints.join(", ") || "none"}`,
      `Always-loaded skills: ${alwaysLoadedSkills.join(", ") || "none"}`,
      `Available skills: ${availableSkills.join(", ") || "none"}`,
      ...(path ? [`Profile skill (always loaded): ${path}`] : []),
    ],
  };
}

export const profilesTab: MenuTab = {
  title: "Profiles",
  rows: (ctx) => {
    const latest = new Map<string, ConversationRow>();
    let current: string | undefined;
    for (const row of ctx.ui.gateway.conversations.value) {
      const id = row.profile?.id ?? GENERAL_PROFILE.id;
      if (row.id === ctx.current) current = id;
      if (row.updatedAt > (latest.get(id)?.updatedAt ?? -Infinity)) latest.set(id, row);
    }
    return [
      {
        text: "+ Create profile",
        level: "ok",
        pinned: true,
        actions: [],
        open: () => {
          ctx.edit(null);
          return null;
        },
      },
      ...ctx.ui.gateway.profiles.value.profiles.map((p) => profileRow(p, ctx, latest.get(p.id), p.id === current)),
    ];
  },
};
