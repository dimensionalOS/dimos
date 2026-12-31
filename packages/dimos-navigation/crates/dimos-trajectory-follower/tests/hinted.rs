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

//! The hinted law's behavioural cases. The envelope bounds the intended ground speed,
//! not the twist, so `walk_command(max_speed)` is the largest linear command (see
//! `walk_slip`). The stamp cases are written against the encoder, not this law's decoder.

use std::f64::consts::PI;

use dimos_local_planner::planner::Emb;
use dimos_trajectory_follower::emb::hinted_params;
use dimos_trajectory_follower::geom::{ieee_remainder, TAU};
use dimos_trajectory_follower::hinted::{update, walk_command, HintedParams};
use dimos_trajectory_follower::stamps::decode_ceilings;

fn cfg() -> HintedParams {
    hinted_params(&Emb::fixture())
}

/// The ground speed a command is worth: the gait plant `walk_command` inverts above the ramp.
fn ground(cmd: f64) -> f64 {
    let c = cfg();
    c.walk_gain * cmd - c.walk_slip
}

/// A straight path along +x.
fn straight() -> Vec<[f64; 3]> {
    (0..40).map(|k| [k as f64 * 0.1, 0.0, 0.0]).collect()
}

/// A rotate-in-place fan, then a straight leg.
fn fan() -> Vec<[f64; 3]> {
    let mut p: Vec<[f64; 3]> = [0.0, 0.3, 0.6, 0.9, 1.2, 1.5]
        .iter()
        .map(|&y| [0.0, 0.0, y])
        .collect();
    p.push([0.1, 0.0, 1.5]);
    p.push([1.0, 0.1, 1.5]);
    p
}

/// A straight leg ending in a rotate-in-place fan.
fn terminal_fan() -> Vec<[f64; 3]> {
    let mut p: Vec<[f64; 3]> = (0..10).map(|k| [k as f64 * 0.1, 0.0, 0.0]).collect();
    p.extend([0.3, 0.6, 0.9, 1.2, 1.5].iter().map(|&y| [0.9, 0.0, y]));
    p
}

#[test]
fn on_path_drives_forward() {
    let (vx, vy, wz) = update((0.0, 0.0, 0.0), &straight(), None, None, &cfg());
    assert!(vx > 0.3, "vx={vx}");
    assert!(vy.abs() < 1e-6 && wz.abs() < 1e-6, "vy={vy} wz={wz}");
}

#[test]
fn lateral_offset_commands_crab_back() {
    let (vx, vy, _) = update((1.0, 0.3, 0.0), &straight(), None, None, &cfg());
    assert!(vy < -0.1 && vx > 0.0, "vx={vx} vy={vy}");
}

#[test]
fn behind_the_path_still_drives_onto_it() {
    let (vx, vy, _) = update((-1.0, 0.0, 0.0), &straight(), None, None, &cfg());
    assert!(vx > 0.0 && vy.abs() < 1e-12, "vx={vx} vy={vy}");
}

/// Asserting the envelope both ways round shows it changed units, not width.
#[test]
fn speed_and_yaw_rate_clamped() {
    let c = cfg();
    let (vx, vy, _) = update((-2.0, -2.0, 0.0), &straight(), None, None, &c);
    let ceiling = walk_command(c.base.max_speed, c.walk_gain, c.walk_slip, c.slip_ramp);
    assert!(vx.hypot(vy) <= ceiling + 1e-12, "speed={}", vx.hypot(vy));
    assert!(
        ceiling > c.base.max_speed,
        "a gait that under-delivers must be over-asked: ceiling={ceiling}"
    );
    assert!(
        (ground(ceiling) - c.base.max_speed).abs() < 1e-9,
        "the ceiling does not buy max_speed of ground: ceiling={ceiling}"
    );
    let (_, _, wz) = update((0.0, 0.0, PI - 0.1), &straight(), None, None, &c);
    assert!(wz.abs() <= c.base.max_yaw_rate + 1e-12, "wz={wz}");
    // saturation, not a sign flip
    let (_, _, wz) = update((0.0, 0.0, PI / 2.0), &straight(), None, None, &c);
    assert!(wz < -0.5, "wz={wz}");
}

/// The correction fades to zero with the intended speed, no cliff at the ramp.
#[test]
fn walk_command_is_identity_at_rest_and_continuous() {
    let c = cfg();
    let (g, s, r) = (c.walk_gain, c.walk_slip, c.slip_ramp);
    assert_eq!(walk_command(0.0, g, s, r), 0.0);
    assert_eq!(walk_command(-1.0, g, s, r), 0.0);
    assert!(walk_command(1e-9, g, s, r) < 1e-6, "a crawl became a lunge");
    // monotone: asking for more ground never asks the gait for less
    let mut prev = 0.0;
    for k in 0..=100 {
        let cmd = walk_command(k as f64 * 0.01, g, s, r);
        assert!(
            cmd >= prev - 1e-12,
            "not monotone at want={}",
            k as f64 * 0.01
        );
        prev = cmd;
    }
}

/// Short of the end, a speed under the floor is raised to it; inside the precision it stops.
#[test]
fn a_crawl_walks_at_the_floor_or_stops() {
    let params = cfg();
    let path = straight();
    let (vx, vy, _) = update((3.83, 0.0, 0.0), &path, None, None, &params);
    let ground_speed = ground(vx.hypot(vy));
    assert!(
        (ground_speed - params.min_walk_speed).abs() < 1e-9,
        "ground={ground_speed}"
    );
    let (vx, vy, _) = update((3.87, 0.0, 0.0), &path, None, None, &params);
    assert_eq!((vx, vy), (0.0, 0.0));
}

/// Governed down to its floor mid-path, the carrot lands inside `stop_radius` and the body walks on.
#[test]
fn a_governed_crawl_walks_on_mid_path() {
    let mut params = cfg();
    params.stop_radius = 0.1;
    let path = straight();
    let tight = vec![0.06; path.len()];
    let (vx, vy, _) = update((1.05, 0.0, 0.0), &path, Some(&tight), None, &params);
    let ground_speed = ground(vx.hypot(vy));
    assert!(
        (ground_speed - params.min_walk_speed).abs() < 1e-9,
        "ground={ground_speed}"
    );
}

/// Within `stop_radius` of a turn's spot the body turns where it stands instead of walking on.
#[test]
fn a_turn_starts_within_the_stop_radius() {
    let mut params = cfg();
    let path = terminal_fan();
    // Farther than turn_reach (min_speed / k_pos = 0.1 m): walk on, still facing the way in.
    let (vx, _, wz) = update((0.79, 0.0, 0.0), &path, None, None, &params);
    assert!(
        vx > 0.0 && wz.abs() < 1e-9,
        "walks on to the spot: vx={vx} wz={wz}"
    );
    params.stop_radius = 0.15;
    let (vx, vy, wz) = update((0.82, 0.0, 0.0), &path, None, None, &params);
    assert!(
        vx.hypot(vy) < 1e-9 && wz > 0.0,
        "turns here: vx={vx} vy={vy} wz={wz}"
    );
}

#[test]
fn fan_rotates_in_place() {
    let (vx, vy, wz) = update((0.0, 0.0, 0.0), &fan(), None, None, &cfg());
    assert!(wz > 0.3, "wz={wz}");
    assert!(
        vx.hypot(vy) < 0.15,
        "holds position: speed={}",
        vx.hypot(vy)
    );
}

#[test]
fn a_terminal_fan_turns_in_place_at_the_goal() {
    let (vx, vy, wz) = update((0.9, 0.0, 0.0), &terminal_fan(), None, None, &cfg());
    assert!(wz > 0.3, "wz={wz}");
    assert!(
        vx.hypot(vy) < 0.15,
        "holds position: speed={}",
        vx.hypot(vy)
    );
}

/// A straight leg along +x to `(1, 0)`, a turn in place there of `turn` rad in 0.05 rad
/// steps, then a leg on along the heading it ends on.
fn dense_turn(turn: f64) -> Vec<[f64; 3]> {
    let mut p: Vec<[f64; 3]> = (0..=10).map(|k| [k as f64 * 0.1, 0.0, 0.0]).collect();
    let n = (turn.abs() / 0.05).round() as usize;
    p.extend((1..=n).map(|k| [1.0, 0.0, turn * k as f64 / n as f64]));
    let (s, c) = turn.sin_cos();
    p.extend((1..=10).map(|k| [1.0 + 0.1 * k as f64 * c, 0.1 * k as f64 * s, turn]));
    p
}

#[test]
fn a_turn_in_place_is_made_on_its_spot_before_the_carrot_moves_on() {
    let p = dense_turn(1.5);
    // Short of the spot: walk to it, still facing the way in.
    let (vx, _, wz) = update((0.8, 0.0, 0.0), &p, None, None, &cfg());
    assert!(vx > 0.1 && wz.abs() < 1e-9, "vx={vx} wz={wz}");
    // On the spot and not yet turned: turn, and hold the spot.
    let (vx, vy, wz) = update((1.0, 0.0, 0.3), &p, None, None, &cfg());
    assert!(wz > 0.3, "wz={wz}");
    assert!(
        vx.hypot(vy) < 1e-9,
        "holds the spot: speed={}",
        vx.hypot(vy)
    );
    // Turned: walk on.
    let (vx, vy, _) = update((1.0, 0.0, 1.45), &p, None, None, &cfg());
    assert!(vx.hypot(vy) > 0.1, "speed={}", vx.hypot(vy));
}

/// 8 cm off a turn's spot: k_pos times that is under min_speed, so the turn starts there.
const SHORT_OF_SPOT: f64 = 0.08;

#[test]
fn a_turn_starts_beside_its_spot_by_less_than_the_gait_can_walk() {
    let config = cfg();
    assert!(config.base.k_pos * SHORT_OF_SPOT < config.base.min_speed);
    let (_, _, wz) = update(
        (1.0, SHORT_OF_SPOT, 0.0),
        &dense_turn(1.5),
        None,
        None,
        &config,
    );
    assert!(wz > 0.3, "wz={wz}");
}

#[test]
fn a_turn_starts_behind_its_spot_by_less_than_the_gait_can_walk() {
    let path = dense_turn(1.5);
    let (_, _, wz) = update((1.0 - SHORT_OF_SPOT, 0.0, 0.0), &path, None, None, &cfg());
    assert!(wz > 0.3, "wz={wz}");
}

#[test]
fn a_path_that_starts_with_a_turn_turns_from_a_start_beside_its_spot() {
    let (turn, steps) = (1.5_f64, 30);
    let (sin, cos) = turn.sin_cos();
    let mut path: Vec<[f64; 3]> = (0..=steps)
        .map(|step| [0.0, 0.0, turn * step as f64 / steps as f64])
        .collect();
    path.extend((1..=10).map(|step| [0.1 * step as f64 * cos, 0.1 * step as f64 * sin, turn]));
    let (_, _, wz) = update((0.0, SHORT_OF_SPOT, 0.0), &path, None, None, &cfg());
    assert!(wz > 0.3, "wz={wz}");
}

#[test]
fn a_turn_in_place_is_made_the_way_the_path_turns() {
    // Just under half a turn clockwise. From 0.15 rad the short way to its end is the other way.
    let p = dense_turn(-3.1);
    let (_, _, wz) = update((1.0, 0.0, 0.15), &p, None, None, &cfg());
    assert!(wz < -0.3, "wz={wz}");
}

/// Out along `y = 0.05` facing +x, a turn in place at its end, and back along `y = 0` facing -x.
fn out_and_back() -> Vec<[f64; 3]> {
    let mut p: Vec<[f64; 3]> = (0..=8).map(|k| [k as f64 * 0.1, 0.05, 0.0]).collect();
    p.extend((1..=10).map(|k| [0.8, 0.05, PI * k as f64 / 10.0]));
    p.extend((1..=8).map(|k| [0.8 - k as f64 * 0.1, 0.0, PI]));
    p
}

#[test]
fn a_spot_the_path_passes_twice_is_matched_by_heading() {
    // On the way back's line, facing the way out: walk out, not turn for the way back.
    let (vx, _, wz) = update((0.3, 0.0, 0.0), &out_and_back(), None, None, &cfg());
    assert!(vx > 0.1 && wz.abs() < 1e-9, "vx={vx} wz={wz}");
}

#[test]
fn fan_done_resumes_translation() {
    let (vx, vy, _) = update((0.0, 0.0, 1.45), &fan(), None, None, &cfg());
    assert!(vx > 0.1 || vy != 0.0, "vx={vx} vy={vy}");
}

#[test]
fn fan_advances_by_yaw_progress() {
    let c = cfg();
    let p = fan();
    let (_, _, wz_mid) = update((0.0, 0.0, 0.6), &p, None, None, &c);
    assert!(
        (wz_mid - c.base.k_yaw * 0.3).abs() < 1e-9,
        "mid-fan target is not the next pose: wz={wz_mid}"
    );
    let (vx, vy, _) = update((0.0, 0.0, 1.5), &p, None, None, &c);
    assert!(
        vx.hypot(vy) > 0.05,
        "still stuck rotating: speed={}",
        vx.hypot(vy)
    );
}

/// Asserted on the ground speed the command buys, not the command, since a creep
/// command below the slip is a stall (see `walk_slip`).
#[test]
fn governor_creeps_in_tight_room() {
    let c = cfg();
    let p = straight();
    let tight = vec![0.06; p.len()]; // barely above the precision floor
    let (vx, vy, _) = update((0.0, 0.0, 0.0), &p, Some(&tight), None, &c);
    let g = ground(vx.hypot(vy));
    assert!(g <= c.base.min_speed + 0.02, "ground={g}");
    assert!(
        g > 0.5 * c.base.min_speed,
        "governed down to a stall, not a creep: ground={g}"
    );
}

#[test]
fn governor_is_open_room_and_a_no_op_without_clearance() {
    let c = cfg();
    let p = straight();
    let wide = vec![1.0; p.len()];
    let open = update((-1.0, 0.0, 0.0), &p, Some(&wide), None, &c);
    let bare = update((-1.0, 0.0, 0.0), &p, None, None, &c);
    assert_eq!(open, bare, "wide clearance changed the command");
    // a wrong-length annotation is ignored
    let stub = vec![0.06; p.len() - 1];
    assert_eq!(update((-1.0, 0.0, 0.0), &p, Some(&stub), None, &c), bare);
}

#[test]
fn governor_reads_room_ahead_not_behind() {
    let c = cfg();
    let p = straight();
    let mut clear = vec![1.0; p.len()];
    clear[..5].fill(0.06);
    let (vx, vy, _) = update((1.5, 0.0, 0.0), &p, Some(&clear), None, &c);
    assert!(
        ground(vx.hypot(vy)) > c.base.min_speed + 0.1,
        "speed={}",
        vx.hypot(vy)
    );
}

#[test]
fn empty_and_single_pose_paths_hold_position() {
    let c = cfg();
    assert_eq!(
        update((1.0, 2.0, 0.3), &[], None, None, &c),
        (0.0, 0.0, 0.0)
    );
    let stub = [[5.0, 5.0, 1.0]];
    assert_eq!(
        update((1.0, 2.0, 0.3), &stub, None, None, &c),
        (0.0, 0.0, 0.0)
    );
}

#[test]
fn stateless_and_deterministic() {
    let c = cfg();
    let p = straight();
    let a = update((0.3, -0.2, 0.4), &p, None, None, &c);
    update((9.0, 9.0, 3.0), &fan(), None, None, &c);
    let b = update((0.3, -0.2, 0.4), &p, None, None, &c);
    assert_eq!(a.0.to_bits(), b.0.to_bits());
    assert_eq!(a.1.to_bits(), b.1.to_bits());
    assert_eq!(a.2.to_bits(), b.2.to_bits());
}

// Constant time headway.

/// A governed-down follower gets a shorter carrot and cuts less of the corner.
#[test]
fn headway_shortens_the_carrot_when_governed_down() {
    let c = cfg();
    // a left-turning arc, 0.1 m discretisation like the planner's
    let p: Vec<[f64; 3]> = (0..40)
        .map(|k| {
            let th = k as f64 * 0.1 / 2.0; // radius 2 m
            [2.0 * th.sin(), 2.0 * (1.0 - th.cos()), th]
        })
        .collect();
    let wide = vec![1.0; p.len()];
    let tight = vec![0.06; p.len()];
    let pose = (p[5][0], p[5][1], p[5][2]);
    let (fx, fy, _) = update(pose, &p, Some(&wide), None, &c);
    let (sx, sy, _) = update(pose, &p, Some(&tight), None, &c);
    // on a left turn the chord to a far carrot leans left of the tangent; that lean is
    // the corner cut, and a nearer carrot leans less
    let fast_off = fy.atan2(fx);
    let slow_off = sy.atan2(sx);
    assert!(
        fast_off > 0.0,
        "the arc does not curve left: fast={fast_off}"
    );
    assert!(
        slow_off < fast_off,
        "the governed carrot did not shorten: fast={fast_off} slow={slow_off}"
    );
}

/// Shortening the carrot must not trade collisions for timeouts.
#[test]
fn headway_never_reduces_the_commanded_speed() {
    let c = cfg();
    let p = straight(); // 0 .. 3.9 m
                        // near the terminus the carrot is the endpoint and the law decelerates into it
    for step in 0..20 {
        let pose = (step as f64 * 0.13, 0.0, 0.0);
        let (vx, vy, _) = update(pose, &p, None, None, &c);
        let want = ground(vx.hypot(vy));
        assert!(
            want >= c.base.max_speed - 1e-9,
            "step {step}: open-room speed dropped to {want}"
        );
    }
}

// The stamped precision profile (the governor channel the follower runs on).

/// `stamps::governor_speed`, transcribed: clearance (m) -> speed ceiling (m/s).
fn governor_speed(clearance: f64) -> f64 {
    let frac = ((clearance - 0.05) / (0.35 - 0.05)).clamp(0.0, 1.0);
    0.2 + (0.5 - 0.2) * frac
}

/// `stamps::encode_precision`, transcribed: dt across a segment is its length over the
/// governor speed of its tighter endpoint; a fan (zero-length) segment is priced by yaw.
fn encode_precision(path: &[[f64; 3]], clearance: &[f64], t0: f64) -> Vec<f64> {
    let mut ts = vec![t0; path.len()];
    let mut t = t0;
    for i in 1..path.len() {
        let (dx, dy) = (path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1]);
        let ds = (dx * dx + dy * dy).sqrt();
        if ds < 1e-6 {
            t += ieee_remainder(path[i][2] - path[i - 1][2], TAU).abs() / 1.4;
        } else {
            t += ds / governor_speed(clearance[i - 1]).min(governor_speed(clearance[i]));
        }
        ts[i] = t;
    }
    ts
}

/// A clearance profile that pinches in the middle of the straight path.
fn pinched(n: usize) -> Vec<f64> {
    (0..n)
        .map(|k| {
            let d = (k as f64 - 20.0).abs() / 20.0;
            0.04 + 0.5 * d * d
        })
        .collect()
}

#[test]
fn stamps_decode_back_to_the_governor_curve() {
    let c = cfg();
    let p = straight();
    let clr = pinched(p.len());
    let ts = encode_precision(&p, &clr, 17.5); // a non-zero t0 must not matter
    let got = decode_ceilings(&ts, &p, &c.base).expect("stamped path decodes");
    for k in 1..p.len() {
        let want = governor_speed(clr[k - 1]).min(governor_speed(clr[k]));
        assert!(
            (got[k] - want).abs() < 1e-9,
            "waypoint {k}: decoded {} want {want}",
            got[k]
        );
    }
    assert_eq!(got[0], got[1]);
}

/// The stamps are a lossless carrier for the clearance annotation.
#[test]
fn stamped_path_governs_exactly_like_the_clearance_array() {
    let c = cfg();
    let p = straight();
    let clr = pinched(p.len());
    let ts = encode_precision(&p, &clr, 0.0);
    for step in 0..30 {
        let pose = (step as f64 * 0.12, 0.01, 0.0);
        let annotated = update(pose, &p, Some(&clr), None, &c);
        let stamped = update(pose, &p, None, Some(&ts), &c);
        assert!(
            (annotated.0 - stamped.0).abs() < 1e-9
                && (annotated.1 - stamped.1).abs() < 1e-9
                && (annotated.2 - stamped.2).abs() < 1e-9,
            "step {step}: annotated {annotated:?} stamped {stamped:?}"
        );
    }
}

/// The stamps are the fallback channel, not a second governor stacked on the first.
#[test]
fn clearance_array_takes_precedence_over_the_stamps() {
    let c = cfg();
    let p = straight();
    let wide = vec![1.0; p.len()];
    let tight_ts = encode_precision(&p, &vec![0.04; p.len()], 0.0);
    let with_both = update((0.0, 0.0, 0.0), &p, Some(&wide), Some(&tight_ts), &c);
    let with_clr = update((0.0, 0.0, 0.0), &p, Some(&wide), None, &c);
    assert_eq!(with_both, with_clr);
}

#[test]
fn unstamped_and_nonsense_stamps_fall_back_to_cruise() {
    let c = cfg();
    let p = straight();
    let bare = update((0.0, 0.0, 0.0), &p, None, None, &c);
    let n = p.len();

    // flat stamps: no dt anywhere
    assert_eq!(
        update((0.0, 0.0, 0.0), &p, None, Some(&vec![3.0; n]), &c),
        bare
    );
    // non-monotone
    let mut backwards: Vec<f64> = (0..n).map(|k| k as f64 * 0.2).collect();
    backwards[7] = 0.0;
    assert_eq!(
        update((0.0, 0.0, 0.0), &p, None, Some(&backwards), &c),
        bare
    );
    // wrong length
    assert_eq!(
        update((0.0, 0.0, 0.0), &p, None, Some(&vec![0.1; n - 1]), &c),
        bare
    );
    // default-constructed poses microseconds apart: an absurd speed clips to cruise
    let jittery: Vec<f64> = (0..n).map(|k| 1.7e9 + k as f64 * 1e-6).collect();
    assert_eq!(update((0.0, 0.0, 0.0), &p, None, Some(&jittery), &c), bare);
}

/// A decoded ceiling is an intended ground speed and the gait does not initiate below
/// ~0.30 m/s commanded, so every governed speed has to leave through `walk_command`.
#[test]
fn the_stamped_creep_is_a_speed_the_gait_can_realize() {
    let c = cfg();
    let p = straight();
    // at or under the floor: every segment stamped at min_speed
    let ts = encode_precision(&p, &vec![0.02; p.len()], 0.0);
    let (vx, vy, _) = update((0.0, 0.0, 0.0), &p, None, Some(&ts), &c);
    let cmd = vx.hypot(vy);
    assert!(
        cmd >= 0.30,
        "commanded {cmd} m/s is inside the gait dead band: the robot marches in place"
    );
    // still a creep, not cruise
    assert!(
        ground(cmd) <= c.base.min_speed + 0.02,
        "ground={}",
        ground(cmd)
    );
}

/// Fan segments carry yaw, not clearance; the decoder inherits across them.
#[test]
fn fan_segments_inherit_rather_than_decode() {
    let c = cfg();
    let p = fan();
    let clr = vec![1.0; p.len()];
    let ts = encode_precision(&p, &clr, 0.0);
    let got = decode_ceilings(&ts, &p, &c.base).expect("fan path decodes");
    assert!(
        got.iter().all(|&v| (v - c.base.max_speed).abs() < 1e-9),
        "a yaw-priced fan leaked into the speed ceiling: {got:?}"
    );
}
