import type { AgentTool } from "#dimos/agents/harness/tools/base.ts";
import type { JsonObject, ToolExecutionResult, ToolRegistration } from "@earendil-works/pi-durable";
import type { RemoteCall } from "#dimos/agents/harness/dimos/connection.ts";
import { DimosUnavailable } from "#dimos/agents/harness/dimos/connection.ts";
import { Type } from "typebox";
import { Value } from "typebox/value";
import { agentTool } from "#dimos/agents/harness/tools/lib/tool.ts";
import { setTimeout as delay } from "node:timers/promises";

/** CellsModule's reply metadata, from the result's structured content (`SkillResult.to_json`). */
const ReplyState = Type.Object({
  metadata: Type.Object({
    state: Type.Union([Type.Literal("done"), Type.Literal("running")]),
    cell: Type.Optional(Type.Integer({ minimum: 1 })),
  }),
});

/** While a cell runs and DimOS is unreachable: how long to wait before asking again, and how long to keep asking. */
export type CellWait = { readonly retryMs: number; readonly patienceMs: number };

export const CELL_WAIT: CellWait = { retryMs: 5_000, patienceMs: 5 * 60_000 };

/**
 * Runs the cell with CellsModule's `python` and returns its reply, text and pictures. A cell still running when one
 * call returns is awaited with `python_wait`, through a DimOS link that drops and comes back within `wait.patienceMs`.
 */
export function runCell(
  wait: CellWait,
): (call: RemoteCall, args: JsonObject, signal: AbortSignal | undefined) => Promise<ToolExecutionResult> {
  return async (call, args, signal) => {
    let outcome = await call("python", args);
    let unreachableMs = 0;
    for (;;) {
      const reply = Value.Check(ReplyState, outcome.structured) ? outcome.structured.metadata : null;
      if (reply === null || outcome.isError || reply.state !== "running" || reply.cell === undefined)
        return { output: [...outcome.content], isError: outcome.isError, details: { cell: reply?.cell ?? null } };
      try {
        outcome = await call("python_wait", { cell: reply.cell });
        unreachableMs = 0;
      } catch (error) {
        if (!(error instanceof DimosUnavailable)) throw error;
        if (unreachableMs >= wait.patienceMs)
          return {
            output: [{ type: "text", text: `${error.message}; cell ${reply.cell} may still be running.` }],
            isError: true,
            details: { cell: reply.cell },
          };
        await delay(wait.retryMs, undefined, { signal });
        unreachableMs += wait.retryMs;
      }
    }
  };
}

/** `python`: cells run one at a time, in call order, and the reply is shown whole. */
export function cellsTool(registration: ToolRegistration): AgentTool<"python"> {
  return agentTool(
    "python",
    { ...registration, executionMode: "sequential" },
    { replay: "unsafe", settle: null, fullTextAt: null, wholeResult: () => true, background: null },
  );
}
