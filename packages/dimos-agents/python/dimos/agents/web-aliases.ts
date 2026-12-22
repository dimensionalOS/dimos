import config from "#dimos/agents/tsconfig.json" with { type: "json" };

// Use TypeScript's path mappings for the bundle and the native Node test loader too.
export const webAliases: Record<string, URL> = {};
for (const [name, [path]] of Object.entries(config.compilerOptions.paths))
  webAliases[name] = new URL(path, import.meta.url);

// @dimos/shared resolves to web/shared/protocol.ts.
export const webRoot = new URL("../", webAliases["@dimos/shared"]);
