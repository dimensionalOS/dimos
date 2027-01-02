---
description: "Experimental xArm6 WorldBelief perception stack for on-demand RGB-D object scan and MCP recall, using shared detector, embedding, and 3D object primitives."
---

# Perception

## Detections

## Experimental WorldBelief

The experimental xArm6 WorldBelief stack records RGB-D observations and processes
them on demand to maintain object identities across scans and process restarts.
Its implementation lives in
`packages/app/python/dimos/experimental/world_belief/` while the shared detector,
embedding, and 3D object primitives remain in their standard packages.

Install the `yolo` extra of `dimos-models` for WorldBelief's text prompts, then run the hardware blueprint.

```bash
uv sync --package dimos-models --extra yolo --inexact
dimos run xarm6-worldbelief --xarmconnection.ip <ROBOT_IP>
```

Then request a scan or recall from another terminal:

```bash
dimos mcp call scan -a prompt='["mug", "coke can"]'
dimos mcp call recall -a text="mug"
```

This stack is experimental and may change without compatibility guarantees.

The arm's address is configured per hardware id, here `arm`; see [Hardware configuration](/packages/dimos-core/docs/usage/configuration.md#hardware-configuration).
