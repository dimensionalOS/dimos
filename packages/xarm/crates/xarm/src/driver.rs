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

//! The thread that owns the arm: it publishes a reading for each real-time report the arm pushes and carries out each command between them, so every call on the command socket is answered before the next is sent.

use std::sync::mpsc::Receiver;
use std::time::Instant;

use crate::arm::{
    Arm, ArmError, JointStates, MODE_SERVO, MODE_VELOCITY, STATE_READY, STATE_STOPPED,
};
use crate::config::Config;
use crate::estimate::Estimate;
use crate::report::{RealReport, RichReport};

/// The xArm Gripper counts 850 open to 0 closed.
const GRIPPER_OPEN_PULSES: f64 = 850.0;
/// GET_VERSION's device types of the other six-joint UFACTORY arms: the Lite 6 and the 850.
const LITE6_DEVICE_TYPE: u32 = 9;
const UF850_DEVICE_TYPE: u32 = 12;

/// The oldest firmware that answers get_joint_states and takes a jog duration.
const MIN_FIRMWARE: (u32, u32, u32) = (1, 9, 0);

/// One command, its joints in the arm's order (None leaves a joint where it is).
#[derive(Debug, Clone, PartialEq)]
pub enum Command {
    Position {
        arm: Vec<Option<f64>>,
        gripper: Option<f64>,
    },
    Velocity {
        arm: Vec<Option<f64>>,
    },
    ClearErrors,
}

/// What the arm's thread waits on: a command, a pushed report, or a report stream that ended.
#[derive(Debug, Clone, PartialEq)]
pub enum Event {
    Command(Command),
    Real(RealReport),
    Rich(RichReport),
    Lost(String),
    Stop,
}

/// One reading: the arm joints, and the gripper (rad) when it was read this time.
#[derive(Debug, Clone, PartialEq)]
pub struct Reading {
    pub joints: JointStates,
    pub gripper: Option<f64>,
}

/// Where readings and refusals go.
pub trait Sink {
    fn reading(&mut self, reading: &Reading) -> bool;
}

/// The gripper joint's angle (0 open, `closed_rad` closed) of a gripper at `pulses`.
pub fn gripper_rad(pulses: i32, closed_rad: f64) -> f64 {
    closed_rad * (1.0 - pulses as f64 / GRIPPER_OPEN_PULSES)
}

pub fn gripper_pulses(rad: f64, closed_rad: f64) -> i32 {
    (GRIPPER_OPEN_PULSES * (1.0 - rad / closed_rad)).round() as i32
}

/// `first` and whatever queued behind it, cut to what still matters: the newest of each report, a clear_errors if any, then the newest motion command.
#[derive(Debug, Default, PartialEq)]
struct Batch {
    stop: bool,
    lost: Option<String>,
    rich: Option<RichReport>,
    real: Option<RealReport>,
    /// Real-time reports the newest one stands in for, itself included.
    reals: u64,
    commands: Vec<Command>,
}

impl Batch {
    fn of(first: Event, queued: &Receiver<Event>) -> Batch {
        let mut batch = Batch::default();
        let mut clear = false;
        let mut motion = None;
        for event in std::iter::once(first).chain(queued.try_iter()) {
            match event {
                Event::Stop => batch.stop = true,
                Event::Lost(why) => batch.lost = Some(why),
                Event::Rich(report) => batch.rich = Some(report),
                Event::Real(report) => {
                    batch.real = Some(report);
                    batch.reals += 1;
                }
                Event::Command(Command::ClearErrors) => clear = true,
                Event::Command(other) => motion = Some(other),
            }
        }
        batch.commands = clear
            .then_some(Command::ClearErrors)
            .into_iter()
            .chain(motion)
            .collect();
        batch
    }
}

/// The connected arm, enabled and checked to be the one the config names.
pub struct Driver {
    arm: Arm,
    config: Config,
    dof: usize,
    mode: Option<u8>,
    /// Set when the arm reports an error or is stopped; only a clear_errors command clears it.
    fault: Option<String>,
    /// Logged once per fault: a command refused because of it.
    refusal_logged: bool,
    /// Real-time reports so far, which pace the gripper reads.
    reports: u64,
    /// Every arm joint's speed (rad/s) from the latest rich report; empty until one arrives.
    speeds: Vec<f64>,
    warning: u8,
    gripper_sent: Option<i32>,
    /// The latest measured joint positions (rad), and when.
    measured: Vec<f64>,
    measured_at: Instant,
    /// Where the joints are by tf (joints_from_tf), which commands go by while it flows; None goes by the encoders.
    estimate: Option<Box<dyn Estimate>>,
    /// Set while tf isn't flowing and commands go by the encoders; logged once each way.
    on_encoders: bool,
}

impl Driver {
    /// Connect, check it is an xArm with `dof` joints on new enough firmware, and enable it.
    pub fn connect(
        config: Config,
        dof: usize,
        arm: Arm,
        estimate: Option<Box<dyn Estimate>>,
    ) -> Result<Driver, ArmError> {
        let mut driver = Driver {
            arm,
            config,
            dof,
            mode: None,
            fault: None,
            refusal_logged: false,
            reports: 0,
            speeds: Vec::new(),
            warning: 0,
            gripper_sent: None,
            measured: Vec::new(),
            measured_at: Instant::now(),
            estimate,
            on_encoders: false,
        };
        let version = driver.arm.version()?;
        if version.axis as usize != dof
            || matches!(version.device_type, LITE6_DEVICE_TYPE | UF850_DEVICE_TYPE)
        {
            return Err(ArmError::Refused(format!(
                "this module drives an xArm{dof}, but the arm at {} has {} joints (device type {})",
                driver.config.ip, version.axis, version.device_type
            )));
        }
        if version.firmware < MIN_FIRMWARE {
            let (a, b, c) = version.firmware;
            let (x, y, z) = MIN_FIRMWARE;
            return Err(ArmError::Refused(format!(
                "the arm at {} runs firmware {a}.{b}.{c}; this module needs {x}.{y}.{z} or newer",
                driver.config.ip
            )));
        }
        driver.arm.check_gripper_baud()?;
        driver.measure()?;
        driver.check_flags()?;
        if driver.fault.is_none() {
            driver.enable()?;
        }
        Ok(driver)
    }

    /// Publish a reading per real-time report and carry out commands until a Stop, a report stream ending, `events` closing, or `sink` refusing a reading.
    pub fn run(&mut self, events: &Receiver<Event>, sink: &mut impl Sink) {
        while let Ok(first) = events.recv() {
            // Behind a backlog only the newest report is published, so readings never lag the arm.
            let batch = Batch::of(first, events);
            if batch.stop {
                return;
            }
            if let Some(why) = batch.lost {
                tracing::error!(%why, "lost the xArm's reports; joint_state stops");
                return;
            }
            if let Some(report) = batch.rich {
                self.rich(report);
            }
            if let Some(report) = batch.real {
                match self.real(report, batch.reals) {
                    Ok(reading) => {
                        if !sink.reading(&reading) {
                            return;
                        }
                    }
                    Err(err @ ArmError::Io(..)) => {
                        tracing::error!(%err, "lost the xArm; joint_state stops");
                        return;
                    }
                    Err(err) => tracing::warn!(%err, "reading the gripper failed"),
                }
            }
            for command in batch.commands {
                if let Err(err) = self.command(command) {
                    tracing::warn!(%err, "xArm command refused");
                }
            }
        }
    }

    /// Stop the arm (a stopped arm holds still with its brakes on).
    pub fn stop(&mut self) {
        if let Err(err) = self.arm.set_state(STATE_STOPPED) {
            tracing::warn!(%err, "set_state(stopped) failed");
        }
    }

    /// The reading a real-time report makes, standing in for `count` reports; every gripper_read_every-th report the gripper is asked too.
    fn real(&mut self, report: RealReport, count: u64) -> Result<Reading, ArmError> {
        let mut position = report.angles;
        let mut effort = report.torques;
        position.truncate(self.dof);
        effort.truncate(self.dof);
        self.measured.clone_from(&position);
        self.measured_at = Instant::now();
        let every = u64::from(self.config.gripper_read_every);
        let due = (self.reports + 1..=self.reports + count).any(|n| n % every == 1 % every);
        self.reports += count;
        let gripper = if due {
            Some(gripper_rad(
                self.arm.gripper_position()?,
                self.config.gripper_closed_rad,
            ))
        } else {
            None
        };
        Ok(Reading {
            joints: JointStates {
                position,
                velocity: self.speeds.clone(),
                effort,
            },
            gripper,
        })
    }

    /// Take a rich report's joint speeds, turn its error into a fault, and log a new warning.
    fn rich(&mut self, report: RichReport) {
        self.speeds = report.speeds;
        self.speeds.truncate(self.dof);
        self.codes(report.error, report.warning);
    }

    /// Read the joints once, cut to this arm's.
    fn measure(&mut self) -> Result<JointStates, ArmError> {
        let mut joints = self.arm.joint_states()?;
        joints.position.truncate(self.dof);
        joints.velocity.truncate(self.dof);
        joints.effort.truncate(self.dof);
        self.measured.clone_from(&joints.position);
        self.measured_at = Instant::now();
        Ok(joints)
    }

    /// Turn an error the last reply flagged into a fault, and log a new warning.
    fn check_flags(&mut self) -> Result<(), ArmError> {
        let flags = self.arm.flags();
        if !flags.error && !flags.warning {
            self.warning = 0;
            return Ok(());
        }
        let (error, warning) = self.arm.error_codes()?;
        self.codes(error, warning);
        Ok(())
    }

    fn codes(&mut self, error: u8, warning: u8) {
        if error != 0 && self.fault.is_none() {
            self.set_fault(format!(
                "the arm reports error {error}; send true on clear_errors once it is safe"
            ));
        }
        if warning != 0 && warning != self.warning {
            tracing::warn!(warning, "the xArm reports a warning");
        }
        self.warning = warning;
    }

    fn set_fault(&mut self, fault: String) {
        tracing::error!(%fault, "xArm stopped taking commands");
        self.fault = Some(fault);
        self.refusal_logged = false;
    }

    /// Turn the motors and the gripper on, ready for joint targets.
    fn enable(&mut self) -> Result<(), ArmError> {
        self.arm.motion_enable()?;
        self.mode = None;
        self.use_mode(MODE_SERVO)?;
        self.arm.gripper_enable()?;
        self.gripper_sent = None;
        Ok(())
    }

    fn use_mode(&mut self, mode: u8) -> Result<(), ArmError> {
        if self.mode != Some(mode) {
            self.arm.set_mode(mode)?;
            self.arm.set_state(STATE_READY)?;
            self.mode = Some(mode);
        }
        Ok(())
    }

    pub fn command(&mut self, command: Command) -> Result<(), ArmError> {
        if command == Command::ClearErrors {
            return self.clear_errors();
        }
        if let Some(fault) = &self.fault {
            if self.refusal_logged {
                return Ok(());
            }
            self.refusal_logged = true;
            return Err(ArmError::NotReady(format!(
                "{fault} (further commands are dropped quietly)"
            )));
        }
        self.check_values(&command)?;
        let result = match command {
            Command::Position { arm, gripper } => self.position(&arm, gripper),
            Command::Velocity { arm } => self.velocity(&arm),
            Command::ClearErrors => unreachable!(),
        };
        if let Err(ArmError::NotReady(why)) = &result {
            self.set_fault(format!(
                "{why}; send true on clear_errors once it is safe to move"
            ));
        }
        result
    }

    /// Refuse a NaN or infinite value, a gripper angle outside open..closed, and a joint speed over max_joint_speed.
    fn check_values(&self, command: &Command) -> Result<(), ArmError> {
        let (arm, gripper, top_speed) = match command {
            Command::Position { arm, gripper } => (arm, *gripper, None),
            Command::Velocity { arm } => (arm, None, Some(self.config.max_joint_speed)),
            Command::ClearErrors => return Ok(()),
        };
        for (i, value) in arm.iter().enumerate() {
            let Some(value) = value else { continue };
            if !value.is_finite() {
                return Err(ArmError::Refused(format!("joint{} told {value}", i + 1)));
            }
            if let Some(top) = top_speed.filter(|top| value.abs() > *top) {
                return Err(ArmError::Refused(format!(
                    "joint{} told {value:.3} rad/s; at most {top:.3} is taken",
                    i + 1
                )));
            }
        }
        if let Some(rad) =
            gripper.filter(|rad| !(0.0..=self.config.gripper_closed_rad).contains(rad))
        {
            return Err(ArmError::Refused(format!(
                "the gripper told {rad} rad; it takes 0 (open) to {:.3} (closed)",
                self.config.gripper_closed_rad
            )));
        }
        Ok(())
    }

    fn clear_errors(&mut self) -> Result<(), ArmError> {
        // The arm refuses to clear a warning while an error is still set.
        self.arm.clean_error()?;
        self.arm.clean_warning()?;
        self.enable()?;
        self.fault = None;
        tracing::info!("xArm errors cleared; taking commands again");
        Ok(())
    }

    fn position(&mut self, targets: &[Option<f64>], gripper: Option<f64>) -> Result<(), ArmError> {
        if targets.iter().any(Option::is_some) {
            let current = self.current()?;
            // A joint left out stays where it is.
            let angles: Vec<f64> = targets
                .iter()
                .zip(&current)
                .map(|(target, now)| target.unwrap_or(*now))
                .collect();
            let reach = self.config.jump_limit_s * self.config.max_joint_speed;
            for (i, (target, now)) in angles.iter().zip(&current).enumerate() {
                if (target - now).abs() > reach {
                    return Err(ArmError::Refused(format!(
                        "joint{} told {target:.3} rad, {:.3} rad from where it is; at most {reach:.3} rad away \
                         is taken",
                        i + 1,
                        (target - now).abs()
                    )));
                }
            }
            self.use_mode(MODE_SERVO)?;
            self.arm.servo_j(&angles)?;
        }
        if let Some(rad) = gripper {
            let pulses = gripper_pulses(rad, self.config.gripper_closed_rad);
            if self.gripper_sent != Some(pulses) {
                self.arm.gripper_move(pulses)?;
                self.gripper_sent = Some(pulses);
            }
        }
        Ok(())
    }

    /// Where the arm joints are now: by tf while it flows, else (with a warning) by the latest encoder reading, if recent enough.
    fn current(&mut self) -> Result<Vec<f64>, ArmError> {
        if let Some(estimate) = &mut self.estimate {
            if let Some(angles) = estimate.angles() {
                if self.on_encoders {
                    tracing::info!("tf is flowing again; joint targets go by it");
                    self.on_encoders = false;
                }
                return Ok(angles);
            }
        }
        if self.estimate.is_some() && !self.on_encoders {
            tracing::warn!("tf isn't flowing (no joint edge newer than stale_after_s); joint targets go by the encoders");
            self.on_encoders = true;
        }
        let age = self.measured_at.elapsed().as_secs_f64();
        let max_age = self.config.stale_after_s;
        if age > max_age {
            return Err(ArmError::Refused(format!(
                "the arm last reported its joints {age:.2} s ago; joint targets need a report at most {max_age} s old"
            )));
        }
        Ok(self.measured.clone())
    }

    fn velocity(&mut self, speeds: &[Option<f64>]) -> Result<(), ArmError> {
        let speeds: Vec<f64> = speeds.iter().map(|s| s.unwrap_or(0.0)).collect();
        self.use_mode(MODE_VELOCITY)?;
        // The arm stops by itself if no newer speed arrives in time.
        self.arm
            .joint_velocity(&speeds, self.config.velocity_hold_s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_backlog_collapses_to_the_newest_report_and_motion() {
        let (send, queued) = std::sync::mpsc::channel();
        let target = |q: f64| {
            Event::Command(Command::Position {
                arm: vec![Some(q)],
                gripper: None,
            })
        };
        let real = |q: f64| RealReport {
            angles: vec![q],
            torques: vec![0.0],
        };
        send.send(Event::Command(Command::ClearErrors)).unwrap();
        send.send(Event::Real(real(1.0))).unwrap();
        send.send(target(0.2)).unwrap();
        send.send(Event::Real(real(2.0))).unwrap();
        send.send(target(0.3)).unwrap();
        let batch = Batch::of(target(0.1), &queued);
        assert_eq!(batch.real, Some(real(2.0)));
        assert_eq!(batch.reals, 2);
        let Event::Command(newest) = target(0.3) else {
            unreachable!()
        };
        assert_eq!(batch.commands, vec![Command::ClearErrors, newest]);
    }

    #[test]
    fn gripper_conversion_matches_the_python_driver() {
        let closed = 0.85;
        assert_eq!(gripper_pulses(0.0, closed), 850);
        assert_eq!(gripper_pulses(closed, closed), 0);
        assert!((gripper_rad(850, closed) - 0.0).abs() < 1e-12);
        assert!((gripper_rad(0, closed) - closed).abs() < 1e-12);
        assert_eq!(gripper_pulses(gripper_rad(425, closed), closed), 425);
    }
}
