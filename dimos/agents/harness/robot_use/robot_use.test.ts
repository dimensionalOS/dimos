import assert from "node:assert/strict";
import type { ImageContent, Message, TextContent } from "@earendil-works/pi-ai";
import type { ConversationId } from "@earendil-works/pi-durable";
import type { UserRequestId } from "#dimos/agents/shared/protocol/conversation/input.ts";
import { BACKGROUND_CONTEXT } from "@earendil-works/chord/context";
import { after, before, test } from "node:test";
import { dimosFixture } from "#dimos/agents/test/environment.ts";
import { fauxAssistantMessage, fauxToolCall } from "@earendil-works/pi-ai";
import { join } from "node:path";
import { cpSync, mkdtempSync, rmSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { openAgent } from "#dimos/agents/harness/main.ts";
import { scriptedModel } from "#dimos/agents/test/scripted-model.ts";
import { tmpdir } from "node:os";

const dimos = dimosFixture({
  serve: "from dimos.agents.robot_use.test_client import serve_robot_use; serve_robot_use()",
  load: false,
  ready: "python",
});

let scratch = "";

/** The robot-use profile as the repository ships it. */
const PROFILE = fileURLToPath(new URL("../../robot_use/profile", import.meta.url));

before(() => {
  scratch = mkdtempSync(join(tmpdir(), "dimos-agent-robot-use-"));
});

after(() => {
  rmSync(scratch, { recursive: true, force: true });
});

/** A 1×1 JPEG, as the launcher sends the opening pictures. */
const PIXEL =
  "/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAgGBgcGBQgHBwcJCQgKDBQNDAsLDBkSEw8UHRofHh0aHBwgJC4nICIsIxwcKDcpLDAxNDQ0Hyc5PTgyPC4zNDL/wAALCAABAAEBAREA/8QAFAABAAAAAAAAAAAAAAAAAAAACP/EABQQAQAAAAAAAAAAAAAAAAAAAAD/2gAIAQEAAD8AVN//2Q==";

const picture = (): ImageContent => ({ type: "image", data: PIXEL, mimeType: "image/jpeg" });

function texts(message: Message | undefined): string[] {
  if (message === undefined || message.role === "assistant") return [];
  if (typeof message.content === "string") return [message.content];
  return message.content.map((block: TextContent | ImageContent) =>
    block.type === "text" ? block.text : `<${block.type}>`,
  );
}

async function until<T>(check: () => Promise<T | null>, label: string, timeoutMs = 120_000): Promise<T> {
  const deadline = Date.now() + timeoutMs;
  for (;;) {
    const value = await check();
    if (value !== null) return value;
    if (Date.now() > deadline) throw new Error(`timed out waiting for ${label}`);
    await new Promise((resolve) => setTimeout(resolve, 200));
  }
}

test(
  "a robot-use conversation: the manual as its loaded profile, only python, a cell awaited past its poll, and a reply without a tool call ends the run",
  { timeout: 300_000 },
  async (t) => {
    const system = dimos();
    if (system === null) {
      t.skip("no .venv in the checkout");
      return;
    }
    const context = BACKGROUND_CONTEXT;
    const profilesDir = join(scratch, "profiles");
    cpSync(PROFILE, join(profilesDir, "robot-use"), { recursive: true });
    const model = scriptedModel();
    const requests: Message[][] = [];
    const reports: unknown[] = [];
    const record = (messages: Message[]): void => {
      requests.push(structuredClone(messages));
    };
    model.script([
      (request) => {
        record(request.messages);
        return fauxAssistantMessage(
          [
            fauxToolCall(
              "python",
              { code: "n = robot.wait(2.5)\nrobot.look('head')\nprint('waited', n)" },
              { id: "c1" },
            ),
          ],
          { stopReason: "toolUse" },
        );
      },
      (request) => {
        record(request.messages);
        return fauxAssistantMessage("The block is picked up.");
      },
    ]);
    const agent = await openAgent(
      {
        install: system.install,
        models: model.models,
        storePath: join(scratch, "agent.sqlite"),
        toolResultsDir: join(scratch, "tool-results"),
        renderCacheDir: join(scratch, "render"),
        skillRoots: [],
        profilesDir,
        defaults: () => ({ model: model.model, thinkingLevel: null, workspace: scratch }),
        gatewayEnv: system.env,
        report: (error) => reports.push(error),
      },
      context,
    );
    try {
      const conversation: ConversationId = await agent.conversations.start(null, "episode-1", context, "robot-use");
      const handle = await agent.harness.conversation(conversation, context);
      assert.ok(handle !== undefined);
      // `python` registers once McpServer advertises CellsModule; the profile named it before.
      const offered = await until(async () => {
        const tools = (await handle.agent(context)).tools.map((tool) => tool.name);
        return tools.includes("python") ? tools : null;
      }, "the python tool");
      assert.deepEqual(offered, ["python"]);

      const submitted = await agent.inputs.submit(
        conversation,
        {
          source: { kind: "user", request: "0b6f0f9e-1d1e-4a35-9a43-3c1c9f4b2a10" as UserRequestId },
          text: "# Task\nPick up the block.",
          images: [picture(), picture(), picture()],
          render: null,
          whenBusy: "followUp",
        },
        context,
      );
      assert.equal(submitted.kind, "submitted");
      if (submitted.kind !== "submitted") return;
      const outcome = await (await agent.harness.submission(submitted.submission, context))?.wait(context);
      assert.equal(outcome?.status, "done", JSON.stringify(outcome));
      assert.equal(requests.length, 2, "the model answered twice: a reply without a tool call ends the run");

      const [first, second] = requests as [Message[], Message[]];
      const prompt = JSON.stringify(first[0]);
      assert.ok(first[0]?.role === "system", prompt);
      assert.ok(!prompt.includes("DimOS agent"), "the DimOS prompt is left out");
      assert.ok(!prompt.includes("dimos_runtime"), "the runtime baseline is left out");
      const loaded = texts(first[1]).join("");
      assert.ok(loaded.includes("You control a robot's arms"), "the manual comes with the profile");
      assert.ok(!loaded.includes("persistent workspace"), "no guidance for tools the profile leaves out");
      const opening = texts(first.at(-1));
      assert.deepEqual(opening, ["# Task\nPick up the block.", "<image>", "<image>", "<image>"]);
      const tools = first.flatMap((message) =>
        message.role === "system" ? (message.toolsAdded ?? []).map((tool) => tool.name) : [],
      );
      assert.deepEqual(tools, ["python"]);

      const result = second.at(-1);
      assert.ok(result?.role === "toolResult" && result.toolName === "python");
      const [response, image] = texts(result);
      const parsed = JSON.parse(response ?? "{}") as {
        output: string;
        pictures: string[];
        status: { step: number; steps_left: number; seconds: number };
      };
      // The cell outlasts CellsModule's 2 s poll: the tool waited for it with python_wait.
      assert.equal(parsed.output, "waited 62\n");
      assert.deepEqual(parsed.pictures, ["snapshot 0 head"]);
      assert.equal(parsed.status.step, 62);
      assert.equal(parsed.status.steps_left, 938);
      assert.ok(parsed.status.seconds >= 2.5);
      assert.equal(image, "<image>");
      assert.deepEqual(
        reports.filter((error) => !/DimOS link|not reachable/.test(String(error))),
        [],
        "nothing went wrong in the gateway",
      );
    } finally {
      await agent.close(context);
    }
  },
);
