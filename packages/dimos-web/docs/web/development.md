# Development

The web code is one Deno workspace under `web/` with four packages, plus the Python side under `packages/dimos-web/python/dimos/web/`. Everything runs on Deno 2.9.8, pinned in [`dimos/utils/deno.py`](/packages/dimos-core/python/dimos/utils/deno.py) (CI reads the pin from there). There is no node and no npm: vite, vitest and tsc run as npm packages under Deno (`nodeModulesDir: auto`), and running a blueprint with `--local-relay` downloads Deno when it is missing from `PATH`.

| Directory | What it is |
|---|---|
| `web/shared/` | the wire protocol and the manifest (`protocol.ts`, `manifest.ts`) with their golden fixtures |
| `web/relay/` | the relay: `main.ts` (the CLI), `server.ts` (the HTTP and WebTransport listeners), `session.ts`, `registry.ts`, `forward.ts`, `carrier.ts`, `auth.ts`, `cert.ts` |
| `web/sdk/` | `@dimos/sdk`: transport, session, stores, decoders and React hooks, plus `fixture/`, a Vite consumer |
| `web/cockpit/` | the cockpit app (Vite, React, TypeScript), built on the SDK |
| `web/examples/` | three zero-build SDK pages |
| `packages/dimos-web/python/dimos/web/` | `cockpit.py` and `codecs.py`: the Python authoring API and the codec registry. The codec of LCM messages, `lcm_codec.py`, belongs to core and is in `packages/dimos-core/python/dimos/web/` |
| `packages/dimos-web/python/dimos/web/relay_bridge/` | the bridge module, the Python mirrors of the protocol and the manifest, the WebTransport client, the local relay process, and the fixture generators |

The Python folder also holds an older web server that has nothing to do with this stack: `websocket_vis/` (the socket.io visualizer on port 7779).

## Tasks

From `web/`:

```bash
deno task dev            # relay on http://127.0.0.1:7780, a server (flags on the relay page)
deno task test           # relay + shared tests (unit + loopback e2e)
deno task check          # type-check relay + shared
deno fmt && deno lint    # style, all of web/
deno task -r build       # build the SDK bundle and the cockpit
```

The servers (`dev`, `fixture`) keep their terminal, so run them in a terminal of their own.

From `web/sdk/`:

```bash
deno task test           # vitest
deno task check          # tsc --noEmit
deno task build          # dist/sdk.js, the bundle the relay serves at /sdk.js
deno task fixture        # demo consumer on http://localhost:5174, a server (run a relay first)
```

From `web/cockpit/`:

```bash
deno task dev            # vite dev server on http://localhost:5173 with HMR, a server
deno task test           # vitest
deno task check          # tsc --noEmit
deno task build          # dist/, what the relay serves at /
```

## Dev loop

Run a relay (`deno task dev` in `web/`, or `dimos run <bp> --local-relay`) and the vite server side by side. `localhost:5173` is a secure context. Vite proxies `/api` to the relay on 7780, and the WebTransport connection goes straight to the advertised address. The SDK fixture does the same on 5174.

After changing cockpit or SDK dependencies, run `deno install` in `web/` and commit the `deno.lock` update. CI validates it with `deno install --frozen`. The cockpit's fonts (Inter, JetBrains Mono) are npm packages bundled into `dist/` by vite, so nothing is fetched at runtime. If vitest misbehaves under a new Deno, the fallback ladder is `--no-file-parallelism`, then `--pool=threads`, then pinning a different vitest minor.

## Built bundles and wheels

Without vite, `--local-relay` serves the built `cockpit/dist` at `/` and `sdk/dist/sdk.js` at `/sdk.js`. In a checkout, `ensure_web_dist` in [`relay_process.py`](/packages/dimos-web/python/dimos/web/relay_bridge/relay_process.py#L76) builds both first when either is missing or older than the sources. It stamps the shared, SDK and cockpit sources, the workspace config and the lockfile, builds under a cross-process lock into temporary directories, and swaps both products in together.

The wheel of `dimos-web` ships the relay and both bundles prebuilt inside `dimos/web/relay_bridge/_relay_dist`. Its [build hook](/packages/dimos-web/python/hatch_build.py) copies them and refuses to build without the bundles. So an installed `dimos-web` never builds or downloads npm packages.

Two overrides: `--no-web-build` skips the staleness check and the build, and `DIMOS_WEB_DIR` points the bridge at another web tree.

## Tests

- `deno task test` in `web/` covers the relay and the shared protocol. The SDK and the cockpit have their own vitest suites (`deno task test` in each).
- `uv run pytest packages/dimos-web/python` covers the Python side: the authoring API, the codecs, the manifest and protocol mirrors against the golden fixtures, the bridge module with fakes, and relay tests that spawn a real relay.
- The browser tests, `uv run pytest -m web_browser packages/app/python/dimos/e2e_tests`, drive the whole stack against the Go2 replay dataset in Playwright Chromium and Firefox (their WebTransport stacks differ). [`test_cockpit_browser.py`](/packages/app/python/dimos/e2e_tests/test_cockpit_browser.py) covers the cockpit (live data, a stable session, a kill and restart of dimos), [`test_sdk_browser.py`](/packages/app/python/dimos/e2e_tests/test_sdk_browser.py#L24) the zero-build, cross-origin and `file:` SDK pages, and the other files custom channels, LCM channels, publishing, voice, stats, the robot picker, map clicks and auth. The pinned browsers install on first run. The default pytest suite excludes the marker.

The browser tests do not run on pull requests. The `e2e` workflow runs them once a day on `main`, on a hosted Linux runner and on the self-hosted macOS runner. Start it by hand on a branch (`workflow_dispatch`) to check a cockpit or SDK change before merging.

The CI `web` job runs deno fmt, lint, check and test, the SDK and cockpit vitest suites and builds, and a build of the relay Docker image.

## Golden fixtures

The wire is pinned by the fixtures in `web/shared/fixtures/`. The [Wire protocol](/packages/dimos-web/docs/web/protocol.md#golden-fixtures) page has the three regeneration commands. A wire change regenerates them on both sides in the same commit.
