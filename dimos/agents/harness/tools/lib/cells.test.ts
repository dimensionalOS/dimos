import assert from "node:assert/strict";
import type { JsonObject } from "@earendil-works/pi-durable";
import type { RemoteCall, ToolCallOutcome } from "#dimos/agents/harness/dimos/connection.ts";
import { DimosUnavailable } from "#dimos/agents/harness/dimos/connection.ts";
import { runCell } from "#dimos/agents/harness/tools/lib/cells.ts";
import { test } from "node:test";

const WAIT = { retryMs: 1, patienceMs: 3 };

function reply(text: string, state: "done" | "running", cell: number): ToolCallOutcome {
  return { content: [{ type: "text", text }], structured: { metadata: { state, cell } }, isError: false };
}

const unreachable = (): DimosUnavailable => new DimosUnavailable({ state: "connecting", attempt: 1, lastError: null });

/** A fake McpServer answering each call with the next step: an outcome, or an error it throws. */
function scripted(steps: (ToolCallOutcome | Error)[]): { call: RemoteCall; calls: [string, JsonObject][] } {
  const calls: [string, JsonObject][] = [];
  const call: RemoteCall = async (tool, args) => {
    calls.push([tool, args]);
    const step = steps.shift();
    if (step === undefined) throw new Error(`unexpected call ${tool}`);
    if (step instanceof Error) throw step;
    return step;
  };
  return { call, calls };
}

test("a cell done within one call is that call's reply", async () => {
  const { call, calls } = scripted([reply("4", "done", 1)]);
  const result = await runCell(WAIT)(call, { code: "2 + 2" }, undefined);
  assert.deepEqual(result, { output: [{ type: "text", text: "4" }], isError: false, details: { cell: 1 } });
  assert.deepEqual(calls, [["python", { code: "2 + 2" }]]);
});

test("a running cell is awaited with python_wait, through a link that drops and comes back", async () => {
  const { call, calls } = scripted([
    reply("cell 3 is still running", "running", 3),
    unreachable(),
    reply("cell 3 is still running", "running", 3),
    reply("done", "done", 3),
  ]);
  const result = await runCell(WAIT)(call, { code: "robot.wait(500)" }, undefined);
  assert.deepEqual(result, { output: [{ type: "text", text: "done" }], isError: false, details: { cell: 3 } });
  assert.deepEqual(
    calls.map(([tool]) => tool),
    ["python", "python_wait", "python_wait", "python_wait"],
  );
  assert.deepEqual(calls[1]?.[1], { cell: 3 });
});

test("a link down for longer than the patience says the cell may still be running", async () => {
  const { call } = scripted([reply("running", "running", 2), ...Array.from({ length: 4 }, unreachable)]);
  const result = await runCell(WAIT)(call, { code: "x" }, undefined);
  assert.equal(result.isError, true);
  assert.deepEqual(result.details, { cell: 2 });
  assert.match(JSON.stringify(result.output), /cell 2 may still be running/);
});

test("an error reply and a reply without cell metadata end the call", async () => {
  const failed: ToolCallOutcome = { ...reply("Traceback", "running", 5), isError: true };
  assert.deepEqual((await runCell(WAIT)(scripted([failed]).call, { code: "x" }, undefined)).isError, true);
  const plain: ToolCallOutcome = { content: [{ type: "text", text: "ok" }], structured: undefined, isError: false };
  assert.deepEqual((await runCell(WAIT)(scripted([plain]).call, { code: "x" }, undefined)).details, { cell: null });
});

test("DimOS unreachable before the cell starts is left to the tool's unavailable result", async () => {
  await assert.rejects(runCell(WAIT)(scripted([unreachable()]).call, { code: "x" }, undefined), DimosUnavailable);
});
