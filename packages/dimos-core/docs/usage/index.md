# Core concepts

This page explains general dimOS concepts that you'd use to build applications: modules, streams, blueprints, RPC, skills, and agents.

## Table of Contents

- [Modules](/packages/dimos-core/docs/usage/modules.md): The primary units of deployment in dimOS, modules run in parallel and are python classes.
- [Streams](/packages/dimos-core/docs/usage/data_streams/index.md): How modules communicate, a Pub / Sub system.
- [Blueprints](/packages/dimos-core/docs/usage/blueprints.md): a way to group modules together and define their connections to each other.
- [Distributed runs](/packages/dimos-core/docs/usage/distributed/index.md): one blueprint across several machines.
- [RPC](/packages/dimos-core/docs/usage/blueprints.md#calling-the-methods-of-other-modules): how one module can call a method on another module (arguments get serialized to JSON-like binary data).
- [Skills](/packages/dimos-core/docs/usage/blueprints.md#defining-skills): An RPC function, except it can be called by an AI agent (a tool for an AI).
- [Agents](/packages/dimos-agents/docs/usage/agent.md): AI that has an objective, access to stream data, and is capable of calling skills as tools.
- [Autoresearch](/packages/app/docs/usage/autoresearch/index.md) lets an agent compare candidates against a baseline and export the winner as a skill.
