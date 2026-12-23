# dimOS

Blueprints compose robot modules. `autoconnect()` matches `Out[T]` and `In[T]`
streams by name and type. Modules call each other via RPC.

## Working in this checkout

- Before writing Python, read the relevant [code quality rules](docs/coding-agents/code-quality-rules.md).
  For Python tests, follow the [unit test skill](.agents/skills/python-unit-tests/SKILL.md).
  The [agent guide](docs/coding-agents/index.md) covers docs, style and worktrees.
- Set up a new checkout with `uv sync --group lint` from the root, once system
  dependencies are installed. The test dependencies are included by default. On a fresh machine, preview the
  [installer](docs/installation/index.md) with `bash scripts/install.sh --mode dev --project-dir . --dry-run`.
  `pip install dimos` installs the old single-package release.
- **Test motion, control and driver changes in simulation or replay before hardware.**
  In the PR, report the robot, firmware and observations, or state that hardware was untested.
- `uv run dimos list` hides built-in blueprints starting with `demo-`.
  `uv run dimos run unitree-go2 --help` shows the stack's settings without
  starting it. For [replay or simulation](docs/quickstart.md),
  use `uv run dimos --replay run unitree-go2` or `uv run dimos --simulation run unitree-g1`.
  `dimos run` blocks until stopped. Add `--daemon`, then use `uv run dimos log` and `uv run dimos stop`.

## Where code goes

All `packages/*/python/dimos/` trees share the `dimos.*` namespace. Check
[package ownership](docs/development/packages.md#the-packages) and declare dependencies
in the importing package's `python/pyproject.toml`. Shared contracts live in
`dimos-contracts`. For a new arm, follow the [arm guide](packages/dimos-manipulation/docs/capabilities/manipulation/adding_a_custom_arm.md).

Many files predate the [role folders](docs/development/packages.md#role-folders).
Use these folders for new code under the package's own directory, e.g.
`packages/dimos-mapping/python/dimos/mapping/`. Keep tests beside their code.

| Folder | What belongs there |
| --- | --- |
| `modules/` | `Module` subclasses |
| `blueprints/` | Public module-level blueprints such as `my_stack = autoconnect(...)` for `dimos run my-stack` |
| `protocols/` | `Spec` protocols |
| `subcommands/` | [CLI commands](docs/development/packages.md#cli-commands) with a `main` function or Typer `app`, e.g. `map.py` for `dimos map` |

Fix placement errors without adding to `role_folders_exceptions.txt`.

After adding, renaming, moving or removing a built-in module, blueprint, CLI
command or optional package import, regenerate `dimos/registry/*.py` with
`uv run pytest packages/app/python/dimos/robot/test_all_blueprints_generation.py`.
Locally this test writes the files and fails if they have unstaged changes.
Review and include the generated diff. Set `CI=1` on the same command to verify
without writing. External blueprints use [entry points](packages/dimos-core/docs/usage/blueprints.md#publishing-external-blueprints).

## Module wiring

- `async def handle_<input>` subscribes to an `In[T]` stream on startup and keeps
  only the latest pending message. See [synchronous subscriptions](packages/dimos-core/docs/usage/modules.md#sync-input-handlers)
  when every message matters.
- If you override `start()` or `stop()`, keep `@rpc` so the coordinator can call it.
  Call `super().start()` to bind handlers and `super().stop()` to dispose subscriptions.
- Keep [blueprint](packages/dimos-core/docs/usage/blueprints.md) imports free of
  downloads, hardware access and startup work. Even `dimos run ... --help` imports
  them. Put device settings on the [module config](packages/dimos-core/docs/usage/configuration.md).
- For cross-module calls, mark the provider method `@rpc` and annotate the
  consumer's attribute with a [Spec](packages/dimos-core/docs/usage/blueprints.md#calling-the-methods-of-other-modules).
- To expose a [skill](packages/dimos-agents/docs/capabilities/agents/index.md#skills),
  use `@skill` on a typed method and include `McpServer.blueprint()` alongside its module.
  The docstring becomes the tool description. The [MCP demo](packages/dimos-agents/docs/capabilities/agents/index.md#mcp)
  runs without hardware or an LLM.
- Declare exclusive capabilities with `uses`. For `lifecycle="background"`, call
  `start_tool` inside the skill and `stop_tool` when work ends to release them.

## Verification and contributions

- Run `uv run pytest <test-file-or-package>` for focused tests. After adding or
  moving files, or changing imports or dependencies, also run
  `uv run pytest packages/app/python/dimos/codebase_checks`, which takes about 30 seconds.
  See [testing](docs/development/testing.md) for other suites.
- For type checks, run `uv run --group lint mypy` without paths. For dependency,
  web or TypeScript agent changes, follow the corresponding `lint`, `web` or
  `agent` job in [CI](.github/workflows/ci.yml).
- For Rust changes, the `rust` job checks formatting. To run the `cachix-build`
  checks locally, enable `nix-command` and `flakes` in Nix. Run
  `python3 bin/native-modules --build` to refresh native executables before pytest,
  then `python3 bin/native-modules --lint` and `python3 bin/native-modules --test`.
- For Rust changes that affect Python bindings, follow the `pyo3` job. Run
  `uv run python bin/pyo3-extensions --build`, then `uv run python bin/pyo3-extensions --test`.
- Branch from `main` as `<who>/<type>/<topic>` and target `main`. Run `source .venv/bin/activate`
  before committing. CI rejects commits with AI co-author trailers or `Generated with` lines.
- Before pushing, run `uv run pytest --numprocesses=auto` and `pre-commit run --all-files`.
  The hooks need Cargo, rustfmt and Deno on `PATH` even if you only changed Python.
  Each push starts about an hour of CI, so batch commits into one push and avoid force-pushes.
- When preparing a PR, follow [CONTRIBUTING.md](CONTRIBUTING.md) and the [AI policy](AI_POLICY.md),
  and fill in the [PR template](.github/pull_request_template.md). The submitter must understand the change.
  Non-trivial contributions need an accepted issue. Start core architecture changes with a discussion.
