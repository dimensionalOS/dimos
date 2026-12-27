# dimos-agents

LLM agents for [DimOS](https://github.com/dimensionalOS/dimos), the agentic operating system
for generalist robotics. A module offers what its robot can do as skills. `McpServer` serves
the skills of a running blueprint as MCP tools, and `Agent` is a LangGraph agent that calls
them. The package also holds general skills (navigation, speech, observing with the camera),
speech to text and text to speech, and the tools `humancli` and `agentspy`.

The `dimos-*` packages share the `dimos` import namespace and one version number. This one
needs `dimos-core`, `dimos-contracts` and `dimos-web`.

- `dimos run <blueprint> mcp-server` adds the MCP server to a blueprint, at
  `http://localhost:9990/mcp`. `dimos mcp list-tools` and `dimos mcp call` talk to it.
- The command `dimos-agents` is the `dimos` command under the name of this package, so that
  an MCP client can start the server with `uvx dimos-agents run mcp-server`.
- A skill that wraps another package names it when that package is missing, such as
  `dimos-models` for the navigation skills.
- `dimos-agents[whisper]` adds faster-whisper, the speech to text of `VoiceInput`. It brings
  the CPU build of ONNX Runtime, which must not be installed next to `onnxruntime-gpu`.
- `SpeakSkill` plays through sounddevice. On Linux that needs the PortAudio library of the
  system, `libportaudio2` on Ubuntu.
- The on-robot agent behind `dimos agent` is a Node program. It runs from a checkout of the
  repository, and a wheel does not hold it.

See the [documentation](https://docs.dimensional.org/) to get started.

<!-- mcp-name: io.github.dimensionalOS/dimos -->
