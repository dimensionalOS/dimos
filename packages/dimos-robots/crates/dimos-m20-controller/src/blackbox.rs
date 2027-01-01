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

//! The black box: battery reports and control-loop snapshots as lines fsynced one by one, written off the RT threads.

use std::fs::{File, OpenOptions};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::mpsc::{sync_channel, SyncSender, TrySendError};
use std::time::{SystemTime, UNIX_EPOCH};

use serde_json::json;
use tracing::warn;

use crate::config::JOINTS;
use crate::state_machine::State;
use crate::types::{Drivers, JointCommand, Target};

/// A writer thread's inbox; records past its queue are dropped (the disk stalled), never waited for.
pub struct SyncedLog<T> {
    records: SyncSender<T>,
    name: &'static str,
}

/// Where and how much of a black-box log to keep.
#[derive(Clone, Debug)]
pub struct LogFiles {
    /// the directory (`~/` = home; empty: no log)
    pub dir: String,
    pub keep_files: usize,
    pub file_max_bytes: u64,
}

impl<T: Send + 'static> SyncedLog<T> {
    /// Start `<dir>/<name>_<unix s>.<ext>` files, `format` turning each record into its lines on the writer thread.
    pub fn start(
        files: &LogFiles,
        name: &'static str,
        ext: &'static str,
        header: &'static str,
        format: fn(&T) -> String,
    ) -> Option<SyncedLog<T>> {
        if files.dir.is_empty() {
            return None;
        }
        let dir = expand_home(&files.dir);
        if let Err(error) = std::fs::create_dir_all(&dir) {
            warn!(error = %error, dir = %dir.display(), name, "no black-box log: cannot create its directory");
            return None;
        }
        let (records, inbox) = sync_channel::<T>(64);
        let (keep, max_bytes) = (files.keep_files, files.file_max_bytes);
        let spawned = std::thread::Builder::new()
            .name(format!("blackbox_{name}"))
            .spawn(move || {
                let mut file: Option<(File, u64)> = None;
                for record in inbox {
                    let lines = format(&record);
                    if lines.is_empty() {
                        continue;
                    }
                    if file.as_ref().is_none_or(|(_, size)| *size >= max_bytes) {
                        file = open_new(&dir, name, ext, header, keep);
                    }
                    let Some((f, size)) = file.as_mut() else {
                        continue;
                    };
                    match f.write_all(lines.as_bytes()).and_then(|()| f.sync_data()) {
                        Ok(()) => *size += lines.len() as u64,
                        Err(error) => {
                            warn!(error = %error, name, "black-box write failed; starting a new file");
                            file = None;
                        }
                    }
                }
            });
        if let Err(error) = spawned {
            warn!(error = %error, name, "no black-box log: cannot start its thread");
            return None;
        }
        Some(SyncedLog { records, name })
    }

    /// Hand a record to the writer without waiting.
    pub fn offer(&self, record: T) {
        if let Err(TrySendError::Disconnected(_)) = self.records.try_send(record) {
            warn!(name = self.name, "a black-box writer is gone");
        }
    }
}

pub const BATTERY_HEADER: &str = "unix_s,pack,voltage_v,current_a,level_percent,mos_state,charge_mos_on,\
discharge_mos_on,protection_state,protections,temperature_max_c,cell_min_mv,cell_max_mv,charger_input_v,charge_detect\n";

/// A battery frame (as it came off the bus) with its arrival time.
pub struct BatteryFrame {
    pub unix_s: f64,
    pub frame: Vec<u8>,
}

/// Both packs' lines of a battery frame (none for a frame that is not a battery report).
pub fn battery_lines(record: &BatteryFrame) -> String {
    let Ok(report) = m20_battery::BatteryReport::from_ethernet(&record.frame) else {
        return String::new();
    };
    let mut lines = String::new();
    for (name, p) in [("left", &report.left), ("right", &report.right)] {
        let cells = p.cells_mv();
        lines.push_str(&format!(
            "{:.3},{name},{:.2},{:.2},{},{:#04x},{},{},{:#06x},{},{},{},{},{:.2},{}\n",
            record.unix_s,
            p.voltage_v,
            p.current_a,
            p.level_percent,
            p.mos_state,
            p.charge_mos_on(),
            p.discharge_mos_on(),
            p.protection_state,
            p.protections().join(";"),
            p.temperatures()
                .iter()
                .copied()
                .reduce(f32::max)
                .map_or(String::new(), |t| format!("{t:.1}")),
            cells.iter().min().map_or(String::new(), |c| c.to_string()),
            cells.iter().max().map_or(String::new(), |c| c.to_string()),
            p.charger_input_v,
            p.charge_detect,
        ));
    }
    lines
}

/// One control-loop moment: what the loop saw, what it was asked and what it sent the motors.
#[derive(Clone, Debug)]
pub struct Snapshot {
    pub unix_s: f64,
    /// "period" or what changed
    pub reason: &'static str,
    pub stamp: f64,
    pub state: State,
    pub fault: Option<String>,
    pub target: Target,
    pub gait: u32,
    pub axes: [f64; 3],
    pub velocity: Option<[f64; 3]>,
    pub motion_seq: u64,
    pub q: [f64; JOINTS],
    pub dq: [f64; JOINTS],
    pub tau: [f64; JOINTS],
    pub command: JointCommand,
    pub quat: [f64; 4],
    pub gyro: [f64; 3],
    pub accel: [f64; 3],
    pub imu_rpy_deg: Option<[f32; 3]>,
    pub imu_age_s: Option<f64>,
    pub drivers: Option<Drivers>,
    pub battery: Option<crate::battery::BatteryLevel>,
    /// sum over joints of tau * dq (W) since the last snapshot: mean and peak (a load-surge proxy; no supply current)
    pub power_w_mean: f64,
    pub power_w_peak: f64,
}

/// A snapshot as one JSON line.
pub fn snapshot_line(s: &Snapshot) -> String {
    let line = json!({
        "t": s.unix_s, "why": s.reason, "stamp": s.stamp,
        "state": format!("{:?}", s.state), "fault": s.fault,
        "target": format!("{:?}", s.target), "gait": s.gait, "axes": s.axes, "velocity": s.velocity,
        "motion_seq": s.motion_seq,
        "q": s.q, "dq": s.dq, "tau": s.tau,
        "cmd": {"kp": s.command.kp, "q": s.command.q, "kd": s.command.kd, "dq": s.command.dq,
            "tau": s.command.tau, "enable": s.command.enable},
        "quat": s.quat, "gyro": s.gyro, "accel": s.accel, "rpy_deg": s.imu_rpy_deg, "imu_age_s": s.imu_age_s,
        "status_words": s.drivers.map(|d| d.status_word),
        "motor_temp_c": s.drivers.map(|d| d.motor_temperature_c),
        "driver_temp_c": s.drivers.map(|d| d.driver_temperature_c),
        "battery": s.battery.map(|b| format!("{b:?}")),
        "power_w_mean": s.power_w_mean, "power_w_peak": s.power_w_peak,
        "cpu_temp_c": cpu_temperatures_c(),
    });
    format!("{line}\n")
}

/// Every thermal zone's temperature (deg C), as the vendor's system log had them.
fn cpu_temperatures_c() -> Vec<f64> {
    let Ok(zones) = std::fs::read_dir("/sys/class/thermal") else {
        return Vec::new();
    };
    let mut paths: Vec<PathBuf> = zones
        .filter_map(|e| e.ok().map(|e| e.path().join("temp")))
        .filter(|p| p.exists())
        .collect();
    paths.sort();
    paths
        .iter()
        .filter_map(|p| std::fs::read_to_string(p).ok()?.trim().parse::<f64>().ok())
        .map(|milli| milli / 1000.0)
        .collect()
}

pub fn unix_now() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0.0, |d| d.as_secs_f64())
}

/// A new `<name>_<unix s>.<ext>` with its header, after deleting all but the newest `keep_files - 1` older ones.
fn open_new(
    dir: &Path,
    name: &str,
    ext: &str,
    header: &str,
    keep_files: usize,
) -> Option<(File, u64)> {
    let prefix = format!("{name}_");
    let suffix = format!(".{ext}");
    let mut old: Vec<PathBuf> = std::fs::read_dir(dir)
        .map(|entries| {
            entries
                .filter_map(|e| e.ok().map(|e| e.path()))
                .filter(|p| {
                    p.file_name()
                        .and_then(|n| n.to_str())
                        .is_some_and(|n| n.starts_with(&prefix) && n.ends_with(&suffix))
                })
                .collect()
        })
        .unwrap_or_default();
    // same-length unix seconds sort by time
    old.sort();
    let excess = (old.len() + 1).saturating_sub(keep_files.max(1));
    for path in &old[..excess] {
        if let Err(error) = std::fs::remove_file(path) {
            warn!(error = %error, path = %path.display(), "cannot delete an old black-box log");
        }
    }
    let path = dir.join(format!("{prefix}{}{suffix}", unix_now() as u64));
    let opened = OpenOptions::new()
        .create(true)
        .append(true)
        .open(&path)
        .and_then(|mut f| {
            f.write_all(header.as_bytes())
                .and_then(|()| f.sync_data())
                .map(|()| f)
        });
    match opened {
        Ok(f) => Some((f, header.len() as u64)),
        Err(error) => {
            warn!(error = %error, path = %path.display(), "cannot open a black-box log");
            None
        }
    }
}

fn expand_home(dir: &str) -> PathBuf {
    match (dir.strip_prefix("~/"), std::env::var_os("HOME")) {
        (Some(rest), Some(home)) => PathBuf::from(home).join(rest),
        _ => PathBuf::from(dir),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keeps_the_newest_files() {
        let dir = std::env::temp_dir().join(format!("blackbox_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        for n in 1000000001..1000000006u64 {
            std::fs::write(dir.join(format!("battery_{n}.csv")), "x").unwrap();
        }
        std::fs::write(dir.join("controller_1000000001.jsonl"), "x").unwrap();
        let (_, size) = open_new(&dir, "battery", "csv", BATTERY_HEADER, 3).unwrap();
        assert_eq!(size, BATTERY_HEADER.len() as u64);
        let names: Vec<_> = std::fs::read_dir(&dir)
            .unwrap()
            .map(|e| e.unwrap().file_name().into_string().unwrap())
            .collect();
        assert_eq!(names.len(), 4);
        assert!(names.contains(&"battery_1000000004.csv".into()));
        assert!(names.contains(&"battery_1000000005.csv".into()));
        assert!(names.contains(&"controller_1000000001.jsonl".into()));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn a_non_battery_frame_writes_nothing() {
        assert!(battery_lines(&BatteryFrame {
            unix_s: 0.0,
            frame: vec![0; 40]
        })
        .is_empty());
    }
}
