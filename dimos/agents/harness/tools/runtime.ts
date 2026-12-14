import type { AgentTool } from "#dimos/agents/harness/tools/base.ts";
import type { DetailsByTool, RuntimeToolName } from "#dimos/agents/shared/protocol/tools/details.ts";
import type { DimosConnection, RemoteCall, RemoteTool } from "#dimos/agents/harness/dimos/connection.ts";
import type { DimosInstall } from "#dimos/agents/harness/dimos/install.ts";
import type { FileRenderer } from "#dimos/agents/shared/render/render.ts";
import type { JsonObject, ToolExecutionResult, ToolRegistration } from "@earendil-works/pi-durable";
import type { RuntimeToolSchemas } from "#dimos/agents/harness/tools/runtime-catalog.ts";
import type { RuntimeClient } from "#dimos/agents/harness/dimos/client.ts";
import { DimosUnavailable, SKILL_CALL_TIMEOUT_MS } from "#dimos/agents/harness/dimos/connection.ts";
import { Type } from "typebox";
import { agentTool } from "#dimos/agents/harness/tools/lib/tool.ts";
import { CELL_WAIT, cellsTool, runCell } from "#dimos/agents/harness/tools/lib/cells.ts";
import { hasLiveRun } from "#dimos/agents/harness/dimos/install.ts";
import { streamTool } from "#dimos/agents/harness/tools/lib/stream.ts";

/** Remote tools remain null until McpServer advertises them; stream_get is local. */
type RuntimeTools = { readonly [N in RuntimeToolName]: AgentTool<N> | null };

type RuntimeToolOptions = {
  readonly connection: DimosConnection;
  readonly install: DimosInstall;
  readonly renderer: FileRenderer;
  readonly runtime: RuntimeClient;
  readonly exportsDir: string;
};

type Policy<N extends RuntimeToolName> = {
  readonly replay: "safe" | "unsafe";
  readonly timeoutMs: (args: JsonObject) => number;
  readonly background: { readonly details: Omit<DetailsByTool[N], "limit" | "background"> };
};

type RemoteName = Exclude<RuntimeToolName, "stream_get" | "python">;

/** What a tool does with its arguments through McpServer; DimOS being unreachable throws `DimosUnavailable`. */
type RemoteRun = (call: RemoteCall, args: JsonObject, signal: AbortSignal | undefined) => Promise<ToolExecutionResult>;

/** One McpServer call of the tool's own name, its outcome the result. */
function callOnce(name: RemoteName): RemoteRun {
  return async (call, args) => {
    const outcome = await call(name, args);
    return { output: [...outcome.content], isError: outcome.isError, details: { render: null } };
  };
}

const POLICY: { readonly [N in RemoteName]: Policy<N> } = {
  inventory: { replay: "safe", timeoutMs: () => 30_000, background: { details: { render: null } } },
  agent_module: { replay: "unsafe", timeoutMs: () => SKILL_CALL_TIMEOUT_MS, background: { details: { render: null } } },
};

/**
 * Remote inventory and module operations use MCP. Stream reads use the process's Web SDK session. `python` exists when
 * the blueprint has CellsModule, whose `python` and `python_wait` it calls.
 */
export function runtimeTools(schemas: RuntimeToolSchemas, options: RuntimeToolOptions): RuntimeTools {
  const build = <N extends RemoteName>(name: N): AgentTool<N> | null => {
    const schema = schemas[name];
    if (schema === undefined) return null;
    const policy: Policy<N> = POLICY[name];
    const tool = registration(name, schema, policy.timeoutMs, options, callOnce(name), { render: null });
    return agentTool(name, tool, {
      replay: policy.replay,
      settle: null,
      fullTextAt: null,
      wholeResult: null,
      background: policy.background,
    });
  };
  const { python, python_wait: pythonWait } = schemas;
  return {
    inventory: build("inventory"),
    stream_get: streamTool(options),
    agent_module: build("agent_module"),
    // CellsModule answers each call within its `poll_s`, which it keeps below the skill call limit.
    python:
      python === undefined || pythonWait === undefined
        ? null
        : cellsTool(
            registration("python", python, () => SKILL_CALL_TIMEOUT_MS, options, runCell(CELL_WAIT), { cell: null }),
          ),
  };
}

/** What the runs directory says about whether a system exists, since the link alone cannot tell. */
function runFileNote(install: DimosInstall): string {
  return hasLiveRun(install)
    ? `A run file in ${install.runsDir} names a running DimOS system; the link reconnects on its own. Call this tool again shortly.`
    : `No run file in ${install.runsDir} names a running process, so no DimOS system is running. Start one with \`dimos run <blueprint>\` (for example \`dimos --replay run unitree-go2 --daemon\`) and call this tool again.`;
}

/** The tool calling McpServer through `run`; DimOS being unreachable is an error result with `unavailable` details. */
function registration(
  name: RemoteName | "python",
  schema: RemoteTool,
  timeoutMs: (args: JsonObject) => number,
  options: RuntimeToolOptions,
  run: RemoteRun,
  unavailable: JsonObject,
): ToolRegistration {
  return {
    name,
    description: schema.description,
    parameters: Type.Unsafe<JsonObject>(schema.inputSchema),
    execute: async (args, api, context) => {
      const signal = context.abortSignal;
      const call: RemoteCall = (tool, body) =>
        options.connection.callTool(tool, body, { caller: api.conversationId, timeoutMs: timeoutMs(body), signal });
      try {
        return await run(call, args as JsonObject, signal);
      } catch (error) {
        if (!(error instanceof DimosUnavailable)) throw error;
        return {
          output: [{ type: "text", text: `${error.message}. ${runFileNote(options.install)}` }],
          isError: true,
          details: unavailable,
        };
      }
    },
  };
}
