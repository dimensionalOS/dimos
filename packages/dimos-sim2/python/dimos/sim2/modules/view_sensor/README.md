# Physics-world cache

`world_model.py` caches the compiled MuJoCo world and ray shapes. Geometry,
transforms, opacity, physics settings, dependencies and importer code participate
in the key. Pure appearance properties do not; textures cannot change this
physics model or its current scalar-opacity ray representation.

The semantic key has a second, per-layer cache under `sim2-mujoco/layers`.
A look edit therefore re-serializes only changed layers, while every dependency
still participates in the complete world key. Identical file contents can reuse
an entry across fetched bundle locations. File contents, serializer source and
USD version invalidate entries. Payload checksums reject corruption; writes use
unique temporary files and atomic replacement. An edit during serialization is
not persisted. Recently used completed entries are retained up to512MiB;
unfinished writes are never evicted by another reader.

This caches physics-key computation, not renderer meshes or world composition.
An exact-world hit still follows the existing compiled-model and ray-shapes
path. The per-layer cache is regenerable and can be removed when no build is
using it. Regression coverage lives in `test_world_model.py`.
