// Copyright 2026 Dimensional Inc.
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

//! The odometry's real noise per source (xy, z, yaw, tilt) from the solved graph's residuals (Helmert / Förstner variance components).

pub mod learned;
pub mod lidar_range;

/// The noise components in order: xy translation, z translation, yaw, roll/pitch (per keyframe step, m² or rad²).
pub const COMPONENTS: usize = 4;
/// Axes of a 3-D innovation each component shows in; half of it is a component's unit-information prior weight.
const AXES: [f64; COMPONENTS] = [2.0, 1.0, 2.0, 1.0];

/// MAP ln ratio of a source's true to reported variance, from residuals whitened at e^(dispatched); SE ~ sqrt(2 / redundancy).
pub fn residual_ln_ratio(
    sum: f64,
    redundancy: f64,
    dispatched: f64,
    component: usize,
    prior_sd: f64,
) -> f64 {
    residual_ln_ratio_weighted(
        sum,
        redundancy,
        dispatched,
        prior_weight(component, prior_sd),
    )
}

/// `residual_ln_ratio` with the prior's weight given.
fn residual_ln_ratio_weighted(sum: f64, redundancy: f64, dispatched: f64, weight: f64) -> f64 {
    let objective = |ln_ratio: f64| {
        redundancy * (ln_ratio - dispatched)
            + sum * (dispatched - ln_ratio).exp()
            + weight * ln_ratio * ln_ratio
    };
    // Newton on a convex function from the likelihood's maximum, until steps stop shrinking (f64's resolution)
    let mut ln_ratio = dispatched + (sum / redundancy).max(f64::MIN_POSITIVE).ln();
    let mut last_step = f64::INFINITY;
    loop {
        let exponential_term = sum * (dispatched - ln_ratio).exp();
        let (gradient, curvature) = (
            redundancy - exponential_term + 2.0 * weight * ln_ratio,
            exponential_term + 2.0 * weight,
        );
        let step = gradient / curvature;
        if step.abs().partial_cmp(&last_step) != Some(std::cmp::Ordering::Less) {
            break;
        }
        ln_ratio -= step;
        last_step = step.abs();
    }
    if objective(ln_ratio).is_finite() {
        ln_ratio
    } else {
        dispatched
    }
}

/// The posterior standard deviation of `residual_ln_ratio`'s result `ln_ratio` (from the curvature of the same function).
pub fn residual_ln_ratio_sd(
    sum: f64,
    dispatched: f64,
    ln_ratio: f64,
    component: usize,
    prior_sd: f64,
) -> f64 {
    let curvature = sum * (dispatched - ln_ratio).exp() + 2.0 * prior_weight(component, prior_sd);
    (2.0 / curvature).sqrt()
}

/// Prior weight on ln_ratio² (-2 ln units): 1 / sd² when sd > 0, else a unit-information prior (axes / 2).
fn prior_weight(component: usize, sd: f64) -> f64 {
    if sd > 0.0 {
        1.0 / (sd * sd)
    } else {
        AXES[component] / 2.0
    }
}
