import assert from "node:assert/strict";
import type { ConversationId } from "@earendil-works/pi-durable";
import { ContextBudget } from "#dimos/agents/harness/limit/budget.ts";
import { LOGIN_PROMPT_MS, LoginFlows } from "#dimos/agents/gateway/auth/dialog.ts";
import { ModelCatalog, modelChoices, openModels, refreshCatalog } from "#dimos/agents/gateway/auth/models.ts";
import { fauxAssistantMessage } from "@earendil-works/pi-ai";
import { getBuiltinModels } from "@earendil-works/pi-ai/providers/all";
import { join } from "node:path";
import { mkdtemp, rm, writeFile } from "node:fs/promises";
import { test } from "node:test";
import { tmpdir } from "node:os";
import { until } from "#dimos/agents/sdk/until.ts";

test("startup and login discover newly published models", async (t) => {
  const dir = await mkdtemp(join(tmpdir(), "dimos-model-catalog-"));
  const home = process.env.HOME;
  process.env.HOME = dir;
  t.after(async () => {
    process.env.HOME = home;
    await rm(dir, { recursive: true, force: true });
  });
  const provider = "openai";
  const model = { ...getBuiltinModels(provider)[0], id: "first-catalog-model" };
  const partial = { id: "model-without-metadata" };
  t.mock.method(globalThis, "fetch", async () =>
    Response.json([model, partial], { headers: { "last-modified": new Date().toUTCString() } }),
  );
  const config = join(dir, "models.json");
  await writeFile(config, JSON.stringify({ providers: { openai: { apiKey: "fixture-key" } } }));
  const report = (error: unknown) => assert.fail(String(error));
  const models = await openModels(join(dir, "auth.json"), config, [], report);
  await refreshCatalog(models, report);
  assert.ok(models.getModel(provider, model.id));

  await t.test("incomplete entries use the ID and omit context estimates", async () => {
    const choice = (await modelChoices(models)).find((m) => m.id === partial.id);
    assert.ok(choice);
    assert.deepEqual([choice.name, choice.reasoning, choice.contextWindow], [partial.id, false, 0]);
  });
  await t.test("a response with no known context window leaves the budget unknown", () => {
    const budget = new ContextBudget(models);
    const handlers = budget.extension().hooks?.[0].handlers;
    assert.ok(handlers && "afterResponse" in handlers && typeof handlers.afterResponse === "function");
    const conversationId = 1 as ConversationId;
    handlers.afterResponse({ ...fauxAssistantMessage("ok"), provider, model: partial.id }, { conversationId });
    assert.equal(budget.remainingChars(conversationId), null);
  });

  model.id = "newer-catalog-model";
  const principal = { kind: "gateway" } as const;
  const logins = new LoginFlows(models, new ModelCatalog(models), report, LOGIN_PROMPT_MS);
  const state = logins.of(principal);
  await logins.start(principal, provider, "api_key");
  const prompt = await until(state, (s) => (s.phase === "running" ? (s.prompt ?? undefined) : undefined));
  await logins.answer(principal, prompt.dialog, "fixture-key");
  await until(state, (s) => (s.phase === "done" ? true : undefined));
  assert.ok(models.getModel(provider, model.id));
});
