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

//! The follower's law: holonomic pursuit with a gait slip inverse, constant time
//! headway, and the stamped precision profile as the governor's input.

use crate::geom::{
    angle_diff, arcs_of, body_error, carrot_lerp, clearance_governor, fan_target, progress_index,
    yaw_command, Params,
};
use crate::stamps::{ceiling_ahead, decode_ceilings};

/// `Params` plus the embodiment's gait calibration (`walk_gain`/`walk_slip`/
/// `walk_slip_ramp`); re-probe on a different gait before it drives hardware.
pub struct HintedParams {
    pub base: Params,
    pub walk_gain: f64,
    pub walk_slip: f64,
    /// Below this the slip correction fades to zero, so a stop stays a stop.
    pub slip_ramp: f64,
    /// The slowest intended ground speed driven. A slower one is raised to it, or is a stop
    /// within `stop_radius` of a target the body stops at, so the gait never marches in place.
    pub min_walk_speed: f64,
    /// How close to a turn's spot, or to a target the floor would overshoot, counts as there.
    pub stop_radius: f64,
}

/// The command for a ground speed of `want`: inverse of `ground ~= gain * cmd - slip`.
/// Identity at 0, full inverse from `ramp` up.
#[inline]
pub fn walk_command(want: f64, gain: f64, slip: f64, ramp: f64) -> f64 {
    if want <= 0.0 {
        return 0.0;
    }
    let correction = (want + slip) / gain - want;
    want + correction * (want / ramp).min(1.0)
}

/// How far ahead in heading the body is led through a turn in place, in `fan_yaw_done`s.
const TURN_LEAD: f64 = 2.0;

/// How far off a turn's spot the body turns: within `stop_radius`, or as close as the gait can
/// walk it, since `k_pos` times a shorter distance asks for less than `min_speed`.
fn turn_reach(cfg: &Params, stop_radius: f64) -> f64 {
    stop_radius.max(cfg.min_speed / cfg.k_pos.abs().max(1e-6))
}

/// The turn in place the carrot would reach within `look` of arc: its spot and the heading to
/// hold next. The body walks to the spot facing the way it is, then turns the way the path
/// turns. None once it faces the turn's last heading.
fn turn_ahead(
    pose: (f64, f64, f64),
    path: &[[f64; 3]],
    arcs: &[f64],
    i: usize,
    look: f64,
    cfg: &Params,
    stop_radius: f64,
) -> Option<([f64; 2], f64)> {
    let n = path.len();
    let turns = |k: usize| {
        arcs[k + 1] - arcs[k] < 1e-6 && angle_diff(path[k + 1][2], path[k][2]).abs() > 1e-6
    };
    let first = (i..n - 1)
        .take_while(|&k| arcs[k] - arcs[i] <= look)
        .find(|&k| turns(k))?;
    let mut last = first + 1;
    while last + 1 < n && arcs[last + 1] - arcs[last] < 1e-6 {
        last += 1;
    }
    let (px, py, pyaw) = pose;
    let off = |k: usize| angle_diff(path[k][2], pyaw).abs();
    if off(last) <= cfg.fan_yaw_done {
        return None;
    }
    // Where the body is in the turn: the pose nearest its heading, the first on a tie.
    let at = (first..=last).fold(first, |at, k| if off(k) < off(at) { k } else { at });
    let spot = [path[first][0], path[first][1]];
    if (spot[0] - px).hypot(spot[1] - py) > turn_reach(cfg, stop_radius) {
        return Some((spot, path[at][2]));
    }
    let (mut to, mut turned) = (at, 0.0);
    while to < last {
        turned += angle_diff(path[to + 1][2], path[to][2]).abs();
        if turned > TURN_LEAD * cfg.fan_yaw_done {
            break;
        }
        to += 1;
    }
    Some((spot, path[to][2]))
}

/// One controller tick; `(vx, vy, wz)` in the body frame. `clearance` and `ts`
/// carry the same room hint (`stamps::decode_ceilings`), either is optional.
pub fn update(
    pose: (f64, f64, f64),
    path: &[[f64; 3]],
    clearance: Option<&[f64]>,
    ts: Option<&[f64]>,
    cfg: &HintedParams,
) -> (f64, f64, f64) {
    if path.len() < 2 {
        // empty path or single-pose stub: the planner is saying "stop"
        return (0.0, 0.0, 0.0);
    }
    let base = &cfg.base;
    let (px, py, pyaw) = pose;
    let arcs = arcs_of(path);
    let i = progress_index(path, px, py, pyaw);

    // Governor first, since the lookahead derives from it. Without a clearance
    // array the same ceiling is decoded off the stamps: alternatives, not layers.
    let vmax = clearance_governor(&arcs, i, clearance, base)
        .or_else(|| {
            let ceilings = decode_ceilings(ts?, path, base)?;
            Some(ceiling_ahead(&ceilings, &arcs, i, base))
        })
        .unwrap_or(base.max_speed);

    // Constant time headway: a fixed carrot chords turns toward the obstacle.
    // The floor keeps min(k_pos * L, vmax) saturating at vmax, so no speed is lost.
    let headway = base.lookahead / base.max_speed.max(1e-6);
    let look = (vmax * headway).max(vmax / base.k_pos.abs().max(1e-6));

    // A turn's spot, a fan's hold and the path's end are where the body stops, a carrot is not.
    let (target_xy, target_yaw, stops) =
        turn_ahead(pose, path, &arcs, i, look, base, cfg.stop_radius)
            .or_else(|| fan_target(path, &arcs, i, pyaw, base))
            .map(|(xy, yaw)| (xy, yaw, true))
            .unwrap_or_else(|| {
                let (xy, yaw) = carrot_lerp(path, &arcs, i, look);
                (xy, yaw, arcs[i] + look >= arcs[path.len() - 1])
            });

    let (bx, by) = body_error(px, py, pyaw, target_xy);
    let (mut vx, mut vy) = (base.k_pos * bx, base.k_pos * by);
    let speed = vx.hypot(vy);
    if speed > 1e-12 {
        // `want` is the intended ground speed; `cmd` is what the gait must be asked for
        let want = speed.min(vmax);
        let want = if want >= cfg.min_walk_speed {
            want
        } else if stops && bx.hypot(by) <= cfg.stop_radius {
            0.0
        } else {
            cfg.min_walk_speed.min(vmax)
        };
        let cmd = walk_command(want, cfg.walk_gain, cfg.walk_slip, cfg.slip_ramp);
        vx = vx / speed * cmd;
        vy = vy / speed * cmd;
    }
    (vx, vy, yaw_command(target_yaw, pyaw, base))
}
