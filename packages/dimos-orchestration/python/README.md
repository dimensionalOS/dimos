# dimos-orchestration

Runs the mission of a robot from a file, for
[DimOS](https://github.com/dimensionalOS/dimos), the agentic operating system for generalist
robotics. A workflow file describes a state machine: its nodes, the calls each node makes to
other modules, and the conditions that lead from one node to the next. The `Orchestrator`
module checks the file against the running robot and then executes it.

The `dimos-*` packages share the `dimos` import namespace and one version number. This one
needs `dimos-core`. See the [documentation](https://docs.dimensional.org/) to get started.
