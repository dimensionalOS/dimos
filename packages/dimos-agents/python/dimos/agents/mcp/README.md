# dimOS MCP Server

Expose dimOS robot skills to coding agents (Claude Code, Codex, Cursor, and more) via Model Context Protocol.

Try the [standalone MCP demo](https://docs.dimensional.org/capabilities/agents/#mcp) to check that `ping` returns `pong`. It runs locally without a robot, a model API key, or the Go2 dataset.

## Setup

```bash
uv sync --extra base --extra unitree --inexact
```

Add to your coding agents (choose project or global):

```bash
npx add-mcp http://localhost:9990/mcp --name dimos      # project-level: this directory only
npx add-mcp http://localhost:9990/mcp --name dimos -g   # global: all projects (user-level)
```

Verify that it was added:

```bash
npx add-mcp list      # project-level
npx add-mcp list -g   # global
```

## Usage

**Terminal 1** - Start dimOS:
```bash
# Recorded Go2 replay (no robot hardware or OPENAI_API_KEY needed)
uv run dimos --replay run unitree-go2-agentic --disable agent --disable speak-skill
```

To start just the MCP server without downloading replay data, run `uv run dimos run mcp-server`. On a real Go2, replace `--replay` with `--robot-ip <IP>` (and drop the `--disable` flags if you also want the built-in `Agent` with `OPENAI_API_KEY`).

**Terminal 2** - Check exposed tools:
```bash
uv run dimos mcp list-tools
```

With `--replay`, the recorded path is fixed. The movement prompts below cannot change it.

**Your coding agent** - Use robot skills:
```
> move forward 1 meter
> go to the kitchen
> tag this location as "desk"
```

## MCP Inspector

If you want to inspect the server manually, you can use MCP Inspector:

```bash
npx -y @modelcontextprotocol/inspector
```

It opens a browser window. Select **Streamable HTTP**, set **URL** to `http://localhost:9990/mcp`, and click **Connect**.

## How It Works

1. `McpServer` in the blueprint starts a FastAPI server on port 9990 by default
2. Your coding agent connects directly to `http://localhost:9990/mcp`
3. Skills are exposed as MCP tools (e.g., `move_to`, `navigate_with_text`)

## MCP Registry

`server.json` in the repository root describes this server for the [MCP Registry](https://registry.modelcontextprotocol.io/): the `dimos-agents` package on PyPI, started as `uvx dimos-agents run mcp-server` and reached over Streamable HTTP at `http://localhost:9990/mcp`.

`McpServer` moves to `dimos-agents` in the split into packages. Publish `server.json` to the registry only after `dimos-agents` is on PyPI in the version the file names (see the registry's [publishing guide](https://modelcontextprotocol.io/registry/quickstart)). Keep both versions in `server.json` equal to the version in `pyproject.toml`.

Two things have to be true of `dimos-agents` by then:

- The registry checks that the PyPI package belongs to this server by finding `mcp-name: io.github.dimensionalOS/dimos` in the README that PyPI publishes. The root `README.md` carries that line in an HTML comment until the README of `dimos-agents` takes it over.
- `uvx` runs the command named like the package. The `dimos` command belongs to `dimos-core`, so `dimos-agents` needs a command of its own name.
