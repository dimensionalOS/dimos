import { registerHooks } from "node:module";
import { webAliases, webRoot } from "#dimos/agents/web-aliases.ts";
import { readFileSync } from "node:fs";
import { transformSync } from "esbuild";

registerHooks({
  resolve(specifier, context, nextResolve) {
    const alias = webAliases[specifier];
    return alias === undefined ? nextResolve(specifier, context) : { url: alias.href, shortCircuit: true };
  },
  load(url, context, nextLoad) {
    if (!url.startsWith(webRoot.href) || !url.endsWith(".ts")) {
      return nextLoad(url, context);
    }
    return {
      format: "module",
      shortCircuit: true,
      source: transformSync(readFileSync(new URL(url), "utf8"), { loader: "ts", format: "esm", target: "node24" }).code,
    };
  },
});
