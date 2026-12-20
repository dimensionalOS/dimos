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

//! A third-person chase camera: behind and above a robot, looking at it, swinging round it to the nearest clear line of sight (and pulling in when none is clear at its distance), every motion a critically damped spring.

use std::f64::consts::{PI, TAU};

use serde::{Deserialize, Serialize};

type Vec3 = [f64; 3];

/// Where a chase camera sits and how it moves; chase.py's ChaseCameraConfig documents each.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Chase {
    /// The body or site it follows (the robot's base link).
    pub target: String,
    pub distance: f64,
    pub min_distance: f64,
    pub height: f64,
    pub look_height: f64,
    pub follow_settle: f64,
    pub height_settle: f64,
    pub swing_settle: f64,
    pub patience: f64,
    pub clearance: f64,
    /// The geom groups that block its line of sight.
    pub geom_groups: Vec<i32>,
}

/// u where a critically damped spring's step response is within 2% of its goal, (1 + u) e^-u = 0.02: the standard 2% settling time is u / omega.
const SETTLED_2_PERCENT: f64 = 5.834;

fn omega(settle: f64) -> f64 {
    SETTLED_2_PERCENT / settle.max(f64::EPSILON)
}

/// A critically damped spring's exact step: `value` moving at `rate` toward `goal` after `dt` s, so any frame rate moves it the same.
fn damped(value: f64, rate: f64, goal: f64, omega: f64, dt: f64) -> (f64, f64) {
    let error = value - goal;
    let decay = (-omega * dt).exp();
    let push = (rate + omega * error) * dt;
    (goal + (error + push) * decay, (rate - omega * push) * decay)
}

/// `angle` in (-pi, pi].
fn wrapped(angle: f64) -> f64 {
    let a = angle.rem_euclid(TAU);
    if a > PI {
        a - TAU
    } else {
        a
    }
}

/// Yaw of a wxyz quaternion.
pub fn heading(wxyz: [f64; 4]) -> f64 {
    let [w, x, y, z] = wxyz;
    (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z))
}

/// A camera spot round the robot: its swing from straight behind (rad, + counterclockwise) and its distance.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Spot {
    pub swing: f64,
    pub distance: f64,
}

/// The chase camera's state between frames.
#[derive(Debug, Default)]
pub struct ChaseCamera {
    started: bool,
    pivot: Vec3,
    pivot_rate: Vec3,
    azimuth: f64,
    azimuth_rate: f64,
    distance: f64,
    distance_rate: f64,
    goal: Option<Spot>,
    goal_blocked_for: f64,
    home_clear_for: f64,
}

impl ChaseCamera {
    /// The spot it heads for now.
    pub fn goal(&self) -> Option<Spot> {
        self.goal
    }

    /// The robot's world azimuth from its pivot to the eye (rad).
    pub fn azimuth(&self) -> f64 {
        self.azimuth
    }

    /// Its eye and the point it looks at after `dt` s, the robot's origin at `target` facing `heading`; `reach(origin, directions)` is how far each unit direction from `origin` goes before it hits something (infinite on a miss).
    pub fn step(
        &mut self,
        chase: &Chase,
        target: Vec3,
        heading: f64,
        dt: f64,
        reach: impl Fn(Vec3, &[Vec3]) -> Vec<f64>,
    ) -> (Vec3, Vec3) {
        let dt = if dt.is_finite() { dt.max(0.0) } else { 0.0 };
        let home = Spot {
            swing: 0.0,
            distance: chase.distance,
        };
        if !self.started {
            self.started = true;
            self.pivot = target;
            self.azimuth = heading + PI;
            self.distance = chase.distance;
        }
        let look = [target[0], target[1], target[2] + chase.look_height];
        let goal = self.goal.unwrap_or(home);
        let clear = sightlines(chase, look, target, heading, &[goal, home], &reach);
        self.goal_blocked_for = if clear[0] {
            0.0
        } else {
            self.goal_blocked_for + dt
        };
        self.home_clear_for = if clear[1] {
            self.home_clear_for + dt
        } else {
            0.0
        };
        // Back behind once that has stayed clear as long as a swing takes, so a gap between trees does not pull it back and forth.
        if goal != home && self.home_clear_for >= chase.swing_settle {
            self.goal = Some(home);
            self.goal_blocked_for = 0.0;
        } else if self.goal_blocked_for >= chase.patience || (self.goal.is_none() && !clear[0]) {
            let current = wrapped(self.azimuth - heading - PI);
            self.goal = Some(nearest_clear(chase, look, target, heading, current, &reach));
            self.goal_blocked_for = 0.0;
        }
        let goal = self.goal.unwrap_or(home);
        // Horizontal follow at the follow settle; height at the height settle, long enough to average out the gait's bob.
        for (axis, settle) in [
            chase.follow_settle,
            chase.follow_settle,
            chase.height_settle,
        ]
        .into_iter()
        .enumerate()
        {
            (self.pivot[axis], self.pivot_rate[axis]) = damped(
                self.pivot[axis],
                self.pivot_rate[axis],
                target[axis],
                omega(settle),
                dt,
            );
        }
        let swing = omega(chase.swing_settle);
        // The goal azimuth unwrapped near the current one, so it swings the short way round.
        let goal_azimuth = self.azimuth + wrapped(heading + PI + goal.swing - self.azimuth);
        (self.azimuth, self.azimuth_rate) =
            damped(self.azimuth, self.azimuth_rate, goal_azimuth, swing, dt);
        self.azimuth = wrapped(self.azimuth);
        let pivot = self.pivot;
        let look = [pivot[0], pivot[1], pivot[2] + chase.look_height];
        let eye_at_distance = |distance: f64| {
            [
                pivot[0] + distance * self.azimuth.cos(),
                pivot[1] + distance * self.azimuth.sin(),
                pivot[2] + chase.height,
            ]
        };
        // How far out it can sit at this azimuth: a clearance short of whatever is behind it.
        let far = eye_at_distance(goal.distance);
        let to = [far[0] - look[0], far[1] - look[1], far[2] - look[2]];
        let length = (to[0] * to[0] + to[1] * to[1] + to[2] * to[2]).sqrt();
        let room = reach(look, &[to.map(|x| x / length)])[0] - chase.clearance;
        let fits = goal.distance * (room / length).clamp(0.0, 1.0);
        // Eases toward the room there is (never springing out past it), and snaps in only when the wall comes faster than the spring.
        (self.distance, self.distance_rate) =
            damped(self.distance, self.distance_rate, fits, swing, dt);
        if self.distance > fits {
            (self.distance, self.distance_rate) = (fits, self.distance_rate.min(0.0));
        }
        let eye = eye_at_distance(self.distance);
        (eye, look)
    }
}

/// The eye at `spot` round a robot at `target` facing `heading`.
fn eye_at(chase: &Chase, target: Vec3, heading: f64, spot: Spot) -> Vec3 {
    let azimuth = heading + PI + spot.swing;
    [
        target[0] + spot.distance * azimuth.cos(),
        target[1] + spot.distance * azimuth.sin(),
        target[2] + chase.height,
    ]
}

/// Whether each spot sees `look` with `clearance` to spare past the eye (so the lens is not up against what it looks past).
fn sightlines(
    chase: &Chase,
    look: Vec3,
    target: Vec3,
    heading: f64,
    spots: &[Spot],
    reach: &impl Fn(Vec3, &[Vec3]) -> Vec<f64>,
) -> Vec<bool> {
    let (directions, lengths): (Vec<Vec3>, Vec<f64>) = spots
        .iter()
        .map(|&spot| {
            let eye = eye_at(chase, target, heading, spot);
            let to = [eye[0] - look[0], eye[1] - look[1], eye[2] - look[2]];
            let length = (to[0] * to[0] + to[1] * to[1] + to[2] * to[2]).sqrt();
            ([to[0] / length, to[1] / length, to[2] / length], length)
        })
        .unzip();
    reach(look, &directions)
        .iter()
        .zip(&lengths)
        .map(|(hit, length)| *hit >= length + chase.clearance)
        .collect()
}

/// The clear spot nearest the camera's swing `current`, searched both ways round, at the farthest distance (stepping in by `clearance` to `min_distance`) that has one; a spot is clear when its neighbours a step either side are too, so it never sits on a blocker's edge. None clear anywhere: the nearest distance at `current`.
fn nearest_clear(
    chase: &Chase,
    look: Vec3,
    target: Vec3,
    heading: f64,
    current: f64,
    reach: &impl Fn(Vec3, &[Vec3]) -> Vec<f64>,
) -> Spot {
    let clearance = chase.clearance.max(f64::EPSILON);
    let mut distances = vec![chase.distance];
    while let Some(&last) = distances.last() {
        let next = last - clearance;
        if next < chase.min_distance {
            break;
        }
        distances.push(next);
    }
    // Spots a clearance apart round each ring, the whole way round.
    let rings: Vec<Vec<Spot>> = distances
        .iter()
        .map(|&distance| {
            let count = ((TAU * distance / clearance).ceil() as usize).max(8);
            (0..count)
                .map(|k| Spot {
                    swing: wrapped(TAU * k as f64 / count as f64),
                    distance,
                })
                .collect()
        })
        .collect();
    let all: Vec<Spot> = rings.iter().flatten().copied().collect();
    let clear = sightlines(chase, look, target, heading, &all, reach);
    let mut offset = 0;
    for ring in &rings {
        let n = ring.len();
        let open = |k: usize| clear[offset + k % n];
        let best = (0..n)
            .filter(|&k| open(k + n - 1) && open(k) && open(k + 1))
            // The smaller swing first; a tie goes to the spot nearer straight behind.
            .min_by(|&a, &b| {
                let key = |k: usize| (wrapped(ring[k].swing - current).abs(), ring[k].swing.abs());
                key(a)
                    .partial_cmp(&key(b))
                    .unwrap_or(std::cmp::Ordering::Equal)
            });
        if let Some(k) = best {
            return ring[k];
        }
        offset += n;
    }
    Spot {
        swing: current,
        distance: chase.min_distance,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn chase() -> Chase {
        Chase {
            target: "robot/base_link".into(),
            distance: 4.0,
            min_distance: 1.5,
            height: 1.6,
            look_height: 0.0,
            follow_settle: 0.5,
            height_settle: 2.0,
            swing_settle: 2.0,
            patience: 0.5,
            clearance: 0.3,
            geom_groups: vec![0, 3],
        }
    }

    /// Reach past an upright cylinder (a tree trunk) of `radius` at `center`, infinitely tall.
    fn trunk(center: [f64; 2], radius: f64) -> impl Fn(Vec3, &[Vec3]) -> Vec<f64> {
        move |origin: Vec3, directions: &[Vec3]| {
            directions
                .iter()
                .map(|d| {
                    let (ox, oy) = (origin[0] - center[0], origin[1] - center[1]);
                    let a = d[0] * d[0] + d[1] * d[1];
                    let b = 2.0 * (ox * d[0] + oy * d[1]);
                    let c = ox * ox + oy * oy - radius * radius;
                    let disc = b * b - 4.0 * a * c;
                    if a == 0.0 || disc < 0.0 {
                        return f64::INFINITY;
                    }
                    let t = (-b - disc.sqrt()) / (2.0 * a);
                    if t > 0.0 {
                        t
                    } else {
                        f64::INFINITY
                    }
                })
                .collect()
        }
    }

    fn sees(eye: Vec3, look: Vec3, reach: &impl Fn(Vec3, &[Vec3]) -> Vec<f64>) -> bool {
        let to = [eye[0] - look[0], eye[1] - look[1], eye[2] - look[2]];
        let length = (to[0] * to[0] + to[1] * to[1] + to[2] * to[2]).sqrt();
        reach(look, &[[to[0] / length, to[1] / length, to[2] / length]])[0] >= length
    }

    #[test]
    fn stays_behind_when_clear() {
        let (chase, mut camera) = (chase(), ChaseCamera::default());
        let nothing = |_: Vec3, d: &[Vec3]| vec![f64::INFINITY; d.len()];
        let (eye, _) = camera.step(&chase, [0.0; 3], 0.0, 0.0, nothing);
        assert!((eye[0] + 4.0).abs() < 1e-9 && eye[1].abs() < 1e-9 && (eye[2] - 1.6).abs() < 1e-9);
    }

    #[test]
    fn swings_smoothly_round_a_trunk_behind_and_sees_again() {
        let (chase, mut camera) = (chase(), ChaseCamera::default());
        // A 0.4 m trunk 2 m straight behind a robot facing +x.
        let reach = trunk([-2.0, 0.0], 0.2);
        let dt = 1.0 / 30.0;
        // Straight behind is blocked from the start: it pulls in short of the trunk at once.
        let (mut last_eye, look) = camera.step(&chase, [0.0; 3], 0.0, dt, &reach);
        assert!(sees(last_eye, look, &reach));
        let mut biggest_jump: f64 = 0.0;
        let mut blocked_s = 0.0;
        for _ in 0..(6.0 / dt) as usize {
            let (eye, look) = camera.step(&chase, [0.0; 3], 0.0, dt, &reach);
            biggest_jump = biggest_jump
                .max(((eye[0] - last_eye[0]).powi(2) + (eye[1] - last_eye[1]).powi(2)).sqrt());
            if !sees(eye, look, &reach) {
                blocked_s += dt;
            }
            last_eye = eye;
        }
        let goal = camera.goal().unwrap();
        // The nearest clear swing: just past the trunk's shadow, either way, at full distance.
        assert!(goal.distance == chase.distance);
        assert!(
            goal.swing.abs() > 0.1 && goal.swing.abs() < 0.6,
            "swing {}",
            goal.swing
        );
        // Smooth: at 30 fps no frame moves the eye more than a slow walk's step.
        assert!(biggest_jump < 0.15, "jump {biggest_jump}");
        // Never blocked for long: patience plus part of the swing.
        assert!(
            blocked_s < chase.patience + chase.swing_settle / 2.0,
            "blocked {blocked_s} s"
        );
        assert!(sees(last_eye, look, &reach));
    }

    #[test]
    fn takes_the_smaller_swing() {
        let (chase, mut camera) = (chase(), ChaseCamera::default());
        // A trunk just to the robot's left of straight behind: swinging right of it (positive swing) is the smaller way out.
        let reach = trunk([-2.0, 0.3], 0.3);
        for _ in 0..90 {
            camera.step(&chase, [0.0; 3], 0.0, 1.0 / 30.0, &reach);
        }
        assert!(camera.goal().unwrap().swing > 0.0, "{:?}", camera.goal());
    }

    #[test]
    fn pulls_in_when_no_angle_is_clear_at_its_distance() {
        let (chase, mut camera) = (chase(), ChaseCamera::default());
        // A ring of wall 3 m round the robot: only inside it can it see.
        let ring = |origin: Vec3, directions: &[Vec3]| {
            directions
                .iter()
                .map(|d| {
                    let (ox, oy) = (origin[0], origin[1]);
                    let a = d[0] * d[0] + d[1] * d[1];
                    let b = 2.0 * (ox * d[0] + oy * d[1]);
                    let c = ox * ox + oy * oy - 9.0;
                    (-b + (b * b - 4.0 * a * c).sqrt()) / (2.0 * a)
                })
                .collect()
        };
        for _ in 0..300 {
            camera.step(&chase, [0.0; 3], 0.0, 1.0 / 30.0, ring);
        }
        let goal = camera.goal().unwrap();
        assert!(
            goal.distance < 3.0 && goal.distance >= chase.min_distance,
            "{goal:?}"
        );
        assert!(goal.swing.abs() < 1e-9);
    }

    #[test]
    fn never_sees_from_behind_a_wall() {
        let (chase, mut camera) = (chase(), ChaseCamera::default());
        // A wall 2 m behind the robot (the plane x = -2): the robot turns in place, so the camera sweeps toward it.
        let wall = |origin: Vec3, directions: &[Vec3]| {
            directions
                .iter()
                .map(|d| {
                    let t = (-2.0 - origin[0]) / d[0];
                    if d[0] < 0.0 && t > 0.0 {
                        t
                    } else {
                        f64::INFINITY
                    }
                })
                .collect()
        };
        for k in 0..300 {
            let heading = k as f64 / 300.0 * PI;
            let (eye, _) = camera.step(&chase, [0.0; 3], heading, 1.0 / 30.0, wall);
            assert!(eye[0] > -2.0, "{eye:?} at {k}");
        }
    }

    #[test]
    fn follows_a_turn_without_jumping() {
        let (chase, mut camera) = (chase(), ChaseCamera::default());
        let nothing = |_: Vec3, d: &[Vec3]| vec![f64::INFINITY; d.len()];
        camera.step(&chase, [0.0; 3], 0.0, 0.0, nothing);
        // The robot snaps round a half turn: the camera swings there over its settle time, not at once.
        let (eye, _) = camera.step(&chase, [0.0; 3], PI, 1.0 / 30.0, nothing);
        assert!(eye[0] < -3.9);
        for _ in 0..(2.0 * chase.swing_settle * 30.0) as usize {
            camera.step(&chase, [0.0; 3], PI, 1.0 / 30.0, nothing);
        }
        let (eye, _) = camera.step(&chase, [0.0; 3], PI, 1.0 / 30.0, nothing);
        assert!((eye[0] - 4.0).abs() < 0.05, "{eye:?}");
    }
}
