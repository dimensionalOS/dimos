# Sim2 native physics

A native engine exports the C symbols in [sim2.h](sim2.h). It owns the model and mutable physics state. The same SimModule still owns the simulation clock, action scheduling, expiry, sampling and transport. One world runs on one physics thread. No interpreter or RPC server is required in the engine.

## Build the optional MuJoCo plugin

From the repository root on macOS with a C++17 compiler and the Sim2 test dependencies installed, run

    uv sync --frozen --package dimos-simulation --extra sim2 --python 3.12
    uv export --frozen --only-group test-tools --no-emit-workspace --no-hashes | uv pip install -r -
    physics=packages/dimos-simulation/python/dimos/sim2/physics
    uv pip install "$physics/abi"
    .venv/bin/python -m pytest "$physics/test_native.py" -m native_e2e --no-cov --error-for-skips

Select the engine in the existing blueprint.

    from dimos.sim2.modules.sim import SimModule
    from dimos.sim2.physics.native import NativeMujocoBackend

    blueprint = SimModule.blueprint(scene=world, backend=NativeMujocoBackend)

The optional wheel links against the pinned mujoco-core library. The Python simulation wheel includes the header and adapter. The Python MuJoCo backend remains available and supports its own offline evaluation helpers.

## Implement another engine

Pass a shared library path to NativeBackend. An engine that reads USD directly gets the composed USD string, an asset root (empty when absent), timestep in nanoseconds, world gravity and a CBOR mount map. The map contains devices and object_contact_rates. Device keys are robot_id, usd, asset_root, held_until_commanded, odom_frame, free and contact_rate_hz. The engine returns the ordered paths for bodies, scalar joints, driven joints and placeable roots. IDs follow state.entity_id.

An engine with a separate importer can override NativeBackend._prepare to return a model buffer and metadata. MuJoCo reuses CompiledScene to resolve USD names, drives and mounts. The model is a MuJoCo 4.1 MJB and metadata is CBOR with the following fields.

| Field | Contents |
| --- | --- |
| bodies, joints, driven, roots | Ordered Sim2 paths |
| body_ids, joint_ids, driven_ids | Signed IDs in model body order excluding world, model joint order including free joints, and driven path order |
| initial | Pairs of qpos address and initial coordinate |
| held, owners | Robot IDs held until commanded and pairs of joint ID and robot ID |
| layout | Encoded hardware_layout observation, empty for an unmounted scene |
| contacts | Resolved selectors with name, MuJoCo body index, rate in hz and entity id |

Both buffers come from the same scene compilation and are consumed during load. The MJB is specific to the engine version. No Python pointers cross the ABI. A caller can release the input buffers after load.

A rejected action leaves drives and holds intact. MuJoCo accepts joint commands and rejects CBOR commands. CBOR contact observations retain their acquisition timestamp until the next sample. Consumers should compare decoded values by entity ID and key, as equivalent CBOR floats can use different widths.
