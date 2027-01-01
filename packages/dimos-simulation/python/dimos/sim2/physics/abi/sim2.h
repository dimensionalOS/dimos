// Copyright 2026 Dimensional Inc.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// One owner thread per world. UTF-8 strings are NUL terminated. Callers own
// input memory until return. A NULL error means success, otherwise copy the
// borrowed UTF-8 error before the next call on this thread. No exceptions cross.
enum { S2_ABI_VERSION = 1 };
typedef struct S2World S2World;
typedef struct { const uint8_t *data; size_t size; } S2Bytes;
typedef struct {
    const char *usd, *asset_root;
    int64_t dt_ns;
    double gravity[3];
    S2Bytes mounts;  // CBOR {devices: [...], object_contact_rates: {...}}
    S2Bytes model, metadata;  // optional engine-specific prepared scene
} S2Scene;

// Paths are borrowed until close. IDs are the signed big-endian first 8
// SHA-256 bytes of the UTF-8 path, with 0 reserved for "world" (state.py).
typedef struct { const char *const *items; uint32_t count; } S2Names;
typedef struct { S2Names bodies, joints, driven, roots; } S2Layout;
typedef struct { int64_t entity_id; const char *key; S2Bytes value; } S2Entry;
typedef struct {
    int64_t joint_id;
    double position, velocity, effort, kp, kd;  // NaN denotes an omitted term
} S2Command;
typedef struct { double position, velocity, effort; } S2Joint;
typedef struct {
    double position[3], orientation_xyzw[4];
    double linear_velocity[3], angular_velocity[3];
    double linear_acceleration[3], angular_acceleration[3];
} S2Body;

uint32_t s2_version(void);
const char *s2_load(const S2Scene *scene, S2World **out, S2Layout *layout);
void s2_close(S2World *world);
// Validate the entire batch before changing any joint or property.
const char *s2_apply(S2World *, const S2Command *, uint32_t count,
                     const S2Entry *properties, uint32_t property_count);
const char *s2_hold(S2World *, const int64_t *ids, uint32_t count);
const char *s2_step(S2World *);
const char *s2_reset(S2World *);
const char *s2_place(S2World *, int64_t body_id, const double xyz_xyzw[7]);
// Caller allocates one row per layout body, or per requested joint in order.
// All body quantities are world-frame SI, including physical acceleration.
const char *s2_read_bodies(S2World *, S2Body *out, uint32_t count);
const char *s2_read_joints(S2World *, const int64_t *ids, S2Joint *out, uint32_t count);
// Entries and payloads are borrowed until the next call on this world.
const char *s2_read_cbor(S2World *, int64_t acquired_at_wall_ns,
                         const S2Entry **out, uint32_t *count);
#ifdef __cplusplus
}
#endif
