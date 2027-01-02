// Copyright 2026 Dimensional Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Pi extension: the autoresearch module's MCP tools as Pi tools, so the coding agent needs no shell.
import { readFileSync } from "node:fs";
import { setTimeout as sleep } from "node:timers/promises";

/** @type {{url: string, tools: {name: string, description?: string, inputSchema: any}[]}} */
const { url, tools } = JSON.parse(
  readFileSync(new URL("./mcp-tools.json", import.meta.url), "utf8"),
);
const MAX_WAIT_S = 60;

/** @param {import("@earendil-works/pi-coding-agent").ExtensionAPI} pi */
export default function (pi) {
  for (const { name, description = name, inputSchema } of tools)
    pi.registerTool({
      name,
      label: name,
      description,
      parameters: inputSchema,
      async execute(id, params, signal) {
        const response = await fetch(url, {
          method: "POST",
          headers: { "content-type": "application/json" },
          body: JSON.stringify({
            jsonrpc: "2.0",
            id,
            method: "tools/call",
            params: { name, arguments: params },
          }),
          signal,
        });
        const { result, error } = await response.json();
        if (error) throw new Error(error.message);
        if (result.isError) throw new Error(result.content[0].text);
        return { content: result.content, details: {} };
      },
    });
  pi.registerTool({
    name: "wait",
    label: "wait",
    description: `Wait before the next call, at most ${MAX_WAIT_S} seconds.`,
    parameters: {
      type: "object",
      properties: { seconds: { type: "number", minimum: 0, maximum: MAX_WAIT_S } },
      required: ["seconds"],
    },
    async execute(_id, { seconds }, signal) {
      await sleep(seconds * 1000, undefined, { signal });
      return { content: [{ type: "text", text: `waited ${seconds} s` }], details: {} };
    },
  });
}
