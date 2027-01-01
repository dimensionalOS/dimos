// Copyright 2026-2027 Dimensional Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

//! Collision shapes and the point test: on the body when within the padding of the solid (inside counts).

/// A collision shape in its own frame, centred on the origin, with cylinders and capsules along z.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Shape {
    /// Half extents along x, y, z.
    Box {
        half: [f64; 3],
    },
    /// Radius and half length along z.
    Cylinder {
        radius: f64,
        half_length: f64,
    },
    /// Radius and half length of the core segment along z (the caps reach a radius further).
    Capsule {
        radius: f64,
        half_length: f64,
    },
    Sphere {
        radius: f64,
    },
}

impl Shape {
    /// Half extents of the shape's own axis-aligned bounding box.
    pub fn half_extents(&self) -> [f64; 3] {
        match *self {
            Shape::Box { half } => half,
            Shape::Cylinder {
                radius,
                half_length,
            } => [radius, radius, half_length],
            Shape::Capsule {
                radius,
                half_length,
            } => [radius, radius, half_length + radius],
            Shape::Sphere { radius } => [radius; 3],
        }
    }

    /// Whether every size is finite and >= 0.
    pub(crate) fn is_valid(&self) -> bool {
        let ok = |v: f64| v.is_finite() && v >= 0.0;
        match *self {
            Shape::Box { half } => half.iter().all(|h| ok(*h)),
            Shape::Cylinder {
                radius,
                half_length,
            }
            | Shape::Capsule {
                radius,
                half_length,
            } => ok(radius) && ok(half_length),
            Shape::Sphere { radius } => ok(radius),
        }
    }

    /// The point test with the padding folded in, so the hot loop does no setup.
    pub(crate) fn padded(&self, padding: f64) -> PaddedShape {
        let padding_sq = padding * padding;
        match *self {
            Shape::Box { half } => PaddedShape::Box { half, padding_sq },
            Shape::Cylinder {
                radius,
                half_length,
            } => PaddedShape::Cylinder {
                radius,
                radius_sq: radius * radius,
                half_length,
                padding_sq,
            },
            Shape::Capsule {
                radius,
                half_length,
            } => PaddedShape::Capsule {
                half_length,
                reach_sq: (radius + padding) * (radius + padding),
            },
            Shape::Sphere { radius } => PaddedShape::Sphere {
                reach_sq: (radius + padding) * (radius + padding),
            },
        }
    }
}

/// A shape's point test with its padding precomputed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum PaddedShape {
    Box {
        half: [f64; 3],
        padding_sq: f64,
    },
    Cylinder {
        radius: f64,
        radius_sq: f64,
        half_length: f64,
        padding_sq: f64,
    },
    Capsule {
        half_length: f64,
        reach_sq: f64,
    },
    Sphere {
        reach_sq: f64,
    },
}

impl PaddedShape {
    /// Whether `p` (shape frame) is inside the shape or within the padding of its surface.
    #[inline(always)]
    pub(crate) fn within(&self, p: [f64; 3]) -> bool {
        match *self {
            PaddedShape::Box { half, padding_sq } => {
                let dx = (p[0].abs() - half[0]).max(0.0);
                let dy = (p[1].abs() - half[1]).max(0.0);
                let dz = (p[2].abs() - half[2]).max(0.0);
                dx * dx + dy * dy + dz * dz <= padding_sq
            }
            PaddedShape::Cylinder {
                radius,
                radius_sq,
                half_length,
                padding_sq,
            } => {
                let dz = (p[2].abs() - half_length).max(0.0);
                let r_sq = p[0] * p[0] + p[1] * p[1];
                // inside the radius needs no square root
                let dr = if r_sq <= radius_sq {
                    0.0
                } else {
                    r_sq.sqrt() - radius
                };
                dr * dr + dz * dz <= padding_sq
            }
            PaddedShape::Capsule {
                half_length,
                reach_sq,
            } => {
                let dz = (p[2].abs() - half_length).max(0.0);
                p[0] * p[0] + p[1] * p[1] + dz * dz <= reach_sq
            }
            PaddedShape::Sphere { reach_sq } => p[0] * p[0] + p[1] * p[1] + p[2] * p[2] <= reach_sq,
        }
    }
}
