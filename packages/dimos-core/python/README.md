# dimos-core

The core of [DimOS](https://github.com/dimensionalOS/dimos), the agentic operating system for
generalist robotics. Modules talk through typed streams, blueprints compose them into a
robot stack, and skills let an agent call what a robot can do. This package holds what every
other DimOS package builds on: the module system, the transports, the message types and the
`dimos` command.

The other `dimos-*` packages add capabilities such as mapping, navigation or perception, and
the robots. They all share the `dimos` import namespace and one version number. Install the
packages you need. See the [documentation](https://docs.dimensional.org/) to get started.
