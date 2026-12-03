import { existsSync } from "node:fs";
import config from "#dimos/agents/tsconfig.json" with { type: "json" };

// Use TypeScript's path mappings for the bundle and the native Node test loader too.
export const webAliases: Record<string, URL> = {};
for (const [name, paths] of Object.entries(config.compilerOptions.paths)) {
  const url = paths.map((path) => new URL(path, import.meta.url)).find((candidate) => existsSync(candidate));
  if (!url) throw new Error(`Cannot find ${name} in ${paths.join(" or ")}`);
  webAliases[name] = url;
}

// @dimos/shared resolves to web/shared/protocol.ts.
export const webRoot = new URL("../", webAliases["@dimos/shared"]);
