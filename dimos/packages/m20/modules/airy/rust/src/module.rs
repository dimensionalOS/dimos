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

//! RoboSense Airy native module: one raw PointCloud2 per sweep (x, y, z, intensity, offset_time, ring) and its IMU.

use crate::watchdog::{self, HttpReboot, Policy, PowerCycle};
use dimos_module::lcm_msgs::geometry_msgs::{Quaternion, Vector3};
use dimos_module::lcm_msgs::sensor_msgs::{Imu, PointCloud2, PointField};
use dimos_module::lcm_msgs::std_msgs::{Header, Time};
use dimos_module::{native_config, Builder, Frames, Module, ModuleTrait, Output};
use robosense_airy::{
    DecoderConfig, FilterConfig, ImuSample, Scan, Sensor, SensorConfig, SplitMode, StopHandle,
};
use serde::{Deserialize, Serialize};
use std::net::Ipv4Addr;
use std::sync::atomic::Ordering;
use tokio::runtime::Handle;

/// Python's `None`, sent as a JSON null under a key that is always present (a missing key stays an error).
#[derive(Debug, Clone, Serialize)]
#[serde(transparent)]
pub struct Nullable<T>(Option<T>);

impl<'de, T: serde::de::DeserializeOwned> Deserialize<'de> for Nullable<T> {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let value = serde_json::Value::deserialize(deserializer)?;
        if value.is_null() {
            return Ok(Nullable(None));
        }
        serde_json::from_value(value)
            .map(|inner| Nullable(Some(inner)))
            .map_err(serde::de::Error::custom)
    }
}

#[native_config]
#[derive(Clone)]
pub struct Config {
    /// Multicast group the lidar sends to; null listens for unicast.
    group: Nullable<String>,
    /// Address of the local NIC on the lidar's network (joins the group there); null = any.
    host_ip: Nullable<String>,
    /// The Python side derives host_ip from it; the no-scan watchdog reboots the lidar there (null = no watchdog).
    lidar_ip: Nullable<String>,
    msop_port: u16,
    difop_port: u16,
    imu_port: u16,
    enable_imu: bool,
    #[validate(range(min = 0.0))]
    min_distance: f32,
    #[validate(range(min = 0.0))]
    max_distance: f32,
    use_lidar_clock: bool,
    /// CPUs this driver runs on (every thread); empty leaves it where it was started
    cpus: Vec<usize>,
    /// true rounds x / y / z as the vendor's rs_driver build does (fused multiply-adds), for consumers that must match it
    fused_multiply_add: bool,
    start_angle: f32,
    end_angle: f32,
    split_angle: f32,
    #[validate(range(min = 1))]
    decimate_points: usize,
    #[validate(range(min = 1))]
    decimate_scans: usize,
    #[validate(range(min = 1))]
    scan_queue: usize,
    #[validate(range(min = 1))]
    imu_queue: usize,
    recv_buffer_bytes: Nullable<usize>,
    /// Seconds without a sweep before the lidar is rebooted (POST /soft_reset); 0 = off.
    #[validate(range(min = 0.0))]
    no_scan_reboot_s: f64,
    /// Seconds the watchdog's reboot request waits on the lidar's web server.
    #[validate(range(exclusive_min = 0.0))]
    reboot_request_timeout_s: f64,
    /// Before the first sweep, the seconds allowed instead of no_scan_reboot_s.
    #[validate(range(min = 0.0))]
    startup_grace_s: f64,
    /// Seconds after a reboot before the next one, doubling each attempt.
    #[validate(range(min = 0.0))]
    reboot_backoff_s: f64,
    /// Reboots per outage; sweeps coming back reset the count.
    reboot_max_attempts: u32,
    /// After the last reboot: seconds before the first power cycle, doubling each one.
    #[validate(range(min = 0.0))]
    power_cycle_backoff_s: f64,
    /// Power cycles ("<lidar frame id> cycle" on lidar_command) per outage once the reboots are spent; 0 = none.
    power_cycle_max_attempts: u32,
}

impl Config {
    fn sensor_config(&self, frame_id: &str) -> Result<SensorConfig, String> {
        let address = |name: &str, value: &str| {
            value
                .parse::<Ipv4Addr>()
                .map_err(|err| format!("invalid {name} {value:?}: {err}"))
        };
        Ok(SensorConfig {
            group: self
                .group
                .0
                .as_deref()
                .map(|g| address("group", g))
                .transpose()?,
            interface: self
                .host_ip
                .0
                .as_deref()
                .map(|ip| address("host_ip", ip))
                .transpose()?
                .unwrap_or(Ipv4Addr::UNSPECIFIED),
            msop_port: self.msop_port,
            difop_port: self.difop_port,
            imu_port: self.enable_imu.then_some(self.imu_port),
            frame_id: frame_id.to_string(),
            decoder: DecoderConfig {
                min_distance: self.min_distance,
                max_distance: self.max_distance,
                use_lidar_clock: self.use_lidar_clock,
                dense_points: true,
                // stamped with the first point, so every offset_time is >= 0
                ts_first_point: true,
                wait_for_difop: true,
                start_angle: self.start_angle,
                end_angle: self.end_angle,
                split: SplitMode::Angle(self.split_angle),
                transform: None,
                fused_multiply_add: self.fused_multiply_add,
            },
            filter: FilterConfig {
                voxel: 0.0,
                decimate_points: self.decimate_points,
                decimate_scans: self.decimate_scans,
            },
            scan_queue: self.scan_queue,
            imu_queue: self.imu_queue,
            // its USD stamps the samples with the lidar's frame (imu_link is lidar_link), so they go in its axes
            imu_in_lidar_frame: true,
            recv_buffer_bytes: self.recv_buffer_bytes.0,
        })
    }
}

/// Asks for the lidar's power cycle on `lidar_command` (the M20's ctrlmcu module switches it).
struct PublishPowerCycle {
    output: Output<dimos_module::lcm_msgs::std_msgs::String>,
    frame_id: String,
    handle: Handle,
}

impl PowerCycle for PublishPowerCycle {
    fn power_cycle(&self) -> Result<(), String> {
        let message = dimos_module::lcm_msgs::std_msgs::String {
            data: format!("{} cycle", self.frame_id),
        };
        self.handle
            .block_on(self.output.publish(&message))
            .map_err(|error| error.to_string())
    }
}

pub struct Airy {
    lidar: Output<PointCloud2>,
    imu: Output<Imu>,
    /// "<lidar frame id> cycle" when the no-scan watchdog wants the lidar's power cycled.
    lidar_command: Output<dimos_module::lcm_msgs::std_msgs::String>,
    /// Its USD's frame ids by role: lidar_link and imu_link.
    frames: Frames,
    config: Config,
    stopper: Option<StopHandle>,
    ended: std::sync::Arc<tokio::sync::Notify>,
    threads: Vec<std::thread::JoinHandle<()>>,
    /// Wakes the watchdog on each sweep; dropped (with the scan thread's clone) to stop it.
    watchdog_stop: Option<std::sync::mpsc::SyncSender<()>>,
}

// Written out rather than derived: the module ends when the sensor ends.
const _: &str = include_str!(concat!(env!("CARGO_MANIFEST_DIR"), "/Cargo.toml"));

impl Module for Airy {
    type Config = Config;

    const TRAITS: &'static [ModuleTrait] = &[
        dimos_module::tf::TF_MODULE,
        dimos_hardware_loader::HARDWARE_MODULE,
    ];

    fn build(builder: &mut Builder, config: Config) -> Self {
        Airy {
            lidar: builder.output("lidar", PointCloud2::encode),
            imu: builder.output("imu", Imu::encode),
            lidar_command: builder.output(
                "lidar_command",
                dimos_module::lcm_msgs::std_msgs::String::encode,
            ),
            frames: builder.frames(),
            config,
            stopper: None,
            ended: Default::default(),
            threads: Vec::new(),
            watchdog_stop: None,
        }
    }

    async fn setup(&mut self) {
        self.start().await
    }

    async fn handle(&mut self) {
        self.ended.notified().await
    }

    async fn teardown(&mut self) {
        self.stop().await
    }
}

impl Airy {
    async fn start(&mut self) {
        pin_to(&self.config.cpus);
        let lidar_frame = frame(&self.frames, "lidar_link");
        let imu_frame = frame(&self.frames, "imu_link");
        let sensor_config = self
            .config
            .sensor_config(&lidar_frame)
            .unwrap_or_else(|err| fatal(&err));
        let mut sensor = Sensor::open(sensor_config)
            .unwrap_or_else(|err| fatal(&format!("failed to open the Airy's sockets: {err}")));
        self.stopper = Some(
            sensor
                .stop_handle()
                .unwrap_or_else(|err| fatal(&format!("no stop handle for the Airy: {err}"))),
        );
        tracing::info!(group = ?self.config.group.0, host_ip = ?self.config.host_ip.0, lidar_ip = ?self.config.lidar_ip.0, msop = self.config.msop_port,
            frame_id = %lidar_frame, "airy listening");
        self.start_watchdog(sensor.stats_handle());
        let handle = Handle::current();
        let imu_rx = sensor.take_imu();
        {
            let (imu, handle) = (self.imu.clone(), handle.clone());
            self.threads.push(std::thread::spawn(move || {
                for sample in imu_rx.iter() {
                    if let Err(error) =
                        handle.block_on(imu.publish(&imu_message(&imu_frame, &sample)))
                    {
                        tracing::warn!(%error, "cannot publish the IMU sample");
                    }
                }
            }));
        }
        let (lidar, ended) = (self.lidar.clone(), self.ended.clone());
        let wake_watchdog = self.watchdog_stop.clone();
        self.threads.push(std::thread::spawn(move || {
            let stats = sensor.stats_handle();
            for framed in sensor.scans().iter() {
                // full means a wake is already pending; disconnected means the watchdog stopped
                if let Some(Err(std::sync::mpsc::TrySendError::Disconnected(()))) =
                    wake_watchdog.as_ref().map(|wake| wake.try_send(()))
                {
                    tracing::debug!("the airy watchdog has stopped");
                }
                let msg = cloud_message(&lidar_frame, &framed.scan);
                if let Err(error) = handle.block_on(lidar.publish(&msg)) {
                    tracing::warn!(%error, "cannot publish the scan");
                }
            }
            let get = |c: &std::sync::atomic::AtomicU64| c.load(Ordering::Relaxed);
            tracing::info!(
                scans = get(&stats.scans),
                dropped = get(&stats.scans_dropped),
                imu = get(&stats.imu_samples),
                imu_dropped = get(&stats.imu_dropped),
                decode_errors = get(&stats.decode_errors),
                "airy stopped"
            );
            ended.notify_one();
        }));
    }

    /// The no-scan watchdog on its own thread, when no_scan_reboot_s and lidar_ip are both set.
    fn start_watchdog(&mut self, stats: std::sync::Arc<robosense_airy::Stats>) {
        let c = &self.config;
        if c.no_scan_reboot_s <= 0.0 {
            return;
        }
        let Some(ip) = c.lidar_ip.0.as_deref() else {
            tracing::warn!("no_scan_reboot_s is set but lidar_ip is null: no watchdog");
            return;
        };
        let lidar_ip: Ipv4Addr = ip
            .parse()
            .unwrap_or_else(|err| fatal(&format!("invalid lidar_ip {ip:?}: {err}")));
        let policy = Policy {
            no_scan_s: c.no_scan_reboot_s,
            startup_grace_s: c.startup_grace_s,
            backoff_s: c.reboot_backoff_s,
            max_attempts: c.reboot_max_attempts,
            power_cycle_backoff_s: c.power_cycle_backoff_s,
            power_cycle_max_attempts: c.power_cycle_max_attempts,
        };
        tracing::info!(%lidar_ip, ?policy, "airy no-scan watchdog on");
        let scans = move || stats.scans.load(Ordering::Relaxed);
        let reboot = Box::new(HttpReboot {
            lidar_ip,
            timeout: std::time::Duration::from_secs_f64(c.reboot_request_timeout_s),
        });
        // one pending wake is enough: the watchdog reads the sweep count when it wakes
        let (tx, rx) = std::sync::mpsc::sync_channel(1);
        self.watchdog_stop = Some(tx);
        let lidar_frame = frame(&self.frames, "lidar_link");
        let label = format!("{lidar_frame} {lidar_ip}");
        let power_cycle = Box::new(PublishPowerCycle {
            output: self.lidar_command.clone(),
            frame_id: lidar_frame,
            handle: Handle::current(),
        });
        self.threads.push(std::thread::spawn(move || {
            watchdog::run(policy, scans, reboot, power_cycle, label, rx)
        }));
    }

    async fn stop(&mut self) {
        self.watchdog_stop = None;
        if let Some(stopper) = self.stopper.take() {
            stopper.stop();
        }
        // joined off the runtime: a publisher thread may be parked in a publish that needs this worker
        let threads = std::mem::take(&mut self.threads);
        let joined = tokio::task::spawn_blocking(move || {
            for t in threads {
                if t.join().is_err() {
                    tracing::warn!("an airy publisher thread panicked");
                }
            }
        })
        .await;
        if let Err(error) = joined {
            tracing::warn!(%error, "joining the airy threads failed");
        }
    }
}

/// The frame id of `role`, which the Python module always declares; exits if it did not.
fn frame(frames: &Frames, role: &str) -> String {
    frames
        .get(role)
        .unwrap_or_else(|| fatal(&format!("no tf role {role:?}")))
        .to_string()
}

/// A config the module cannot run with: logged, and the process exits non-zero as the module host does for its own errors.
fn fatal(message: &str) -> ! {
    tracing::error!("{message}");
    std::process::exit(1)
}

fn stamp(seconds: f64) -> Time {
    let ns = (seconds * 1e9).round().max(0.0) as u64;
    Time {
        sec: (ns / 1_000_000_000) as i32,
        nsec: (ns % 1_000_000_000) as i32,
    }
}

fn header(frame_id: &str, seconds: f64) -> Header {
    Header {
        seq: 0,
        stamp: stamp(seconds),
        frame_id: frame_id.to_string(),
    }
}

fn imu_message(frame_id: &str, sample: &ImuSample) -> Imu {
    let vector = |v: [f32; 3]| Vector3 {
        x: v[0] as f64,
        y: v[1] as f64,
        z: v[2] as f64,
    };
    let mut orientation_covariance = [0.0; 9];
    // orientation unknown: identity with -1 covariance to flag it
    orientation_covariance[0] = -1.0;
    Imu {
        header: header(frame_id, sample.timestamp),
        orientation: Quaternion {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            w: 1.0,
        },
        orientation_covariance,
        angular_velocity: vector(sample.gyro_rad_s),
        angular_velocity_covariance: [0.0; 9],
        linear_acceleration: vector(sample.accel_m_s2()),
        linear_acceleration_covariance: [0.0; 9],
    }
}

// Byte offsets within one packed point, shared by the field table and the packing loop.
const OFFSET_X: usize = 0;
const OFFSET_Y: usize = OFFSET_X + size_of::<f32>();
const OFFSET_Z: usize = OFFSET_Y + size_of::<f32>();
const OFFSET_INTENSITY: usize = OFFSET_Z + size_of::<f32>();
const OFFSET_TIME: usize = OFFSET_INTENSITY + size_of::<f32>();
const OFFSET_RING: usize = OFFSET_TIME + size_of::<u32>();
const POINT_STEP: usize = OFFSET_RING + size_of::<u16>();

fn cloud_fields() -> Vec<PointField> {
    let field = |name: &str, offset: usize, datatype: u8| PointField {
        name: name.into(),
        offset: offset as i32,
        datatype,
        count: 1,
    };
    let (f32t, u32t, u16t) = (
        PointField::FLOAT32 as u8,
        PointField::UINT32 as u8,
        PointField::UINT16 as u8,
    );
    vec![
        field("x", OFFSET_X, f32t),
        field("y", OFFSET_Y, f32t),
        field("z", OFFSET_Z, f32t),
        field("intensity", OFFSET_INTENSITY, f32t),
        field("offset_time", OFFSET_TIME, u32t),
        field("ring", OFFSET_RING, u16t),
    ]
}

// Copies `bytes` into `out` at `at`; the offsets above all fit in POINT_STEP, so nothing is ever left out.
fn put(out: &mut [u8], at: usize, bytes: &[u8]) {
    if let Some(dst) = out.get_mut(at..at + bytes.len()) {
        dst.copy_from_slice(bytes);
    }
}

fn cloud_message(frame_id: &str, scan: &Scan) -> PointCloud2 {
    let step = POINT_STEP;
    let mut data = vec![0u8; step * scan.points.len()];
    for (p, out) in scan.points.iter().zip(data.chunks_exact_mut(step)) {
        put(out, OFFSET_X, &p.x.to_le_bytes());
        put(out, OFFSET_Y, &p.y.to_le_bytes());
        put(out, OFFSET_Z, &p.z.to_le_bytes());
        // nanoseconds after the scan's stamp (its first point)
        let offset_ns = ((p.time - scan.timestamp) * 1e9).round().max(0.0) as u32;
        let intensity = p.intensity as f32;
        put(out, OFFSET_INTENSITY, &intensity.to_le_bytes());
        put(out, OFFSET_TIME, &offset_ns.to_le_bytes());
        put(out, OFFSET_RING, &p.ring.to_le_bytes());
    }
    let width = scan.points.len() as i32;
    PointCloud2 {
        header: header(frame_id, scan.timestamp),
        height: 1,
        width,
        fields: cloud_fields(),
        is_bigendian: false,
        point_step: step as i32,
        row_step: step as i32 * width,
        data,
        is_dense: true,
    }
}

/// Pin every thread of this process (the runtime's workers included) to `cpus`.
#[cfg(target_os = "linux")]
fn pin_to(cpus: &[usize]) {
    if cpus.is_empty() {
        return;
    }
    // SAFETY: a zeroed cpu_set_t is the empty set and CPU_SET writes within it
    let set = unsafe {
        let mut set: libc::cpu_set_t = std::mem::zeroed();
        for &cpu in cpus {
            libc::CPU_SET(cpu, &mut set);
        }
        set
    };
    let tids = std::fs::read_dir("/proc/self/task")
        .into_iter()
        .flatten()
        .flatten();
    for tid in tids.filter_map(|t| t.file_name().to_str()?.parse::<libc::pid_t>().ok()) {
        // SAFETY: set is a valid cpu_set_t of the size passed
        if unsafe { libc::sched_setaffinity(tid, std::mem::size_of::<libc::cpu_set_t>(), &set) }
            != 0
        {
            fatal(&format!(
                "cannot pin to cpus {cpus:?}: {}",
                std::io::Error::last_os_error()
            ));
        }
    }
    tracing::info!(?cpus, "pinned");
}

#[cfg(not(target_os = "linux"))]
fn pin_to(cpus: &[usize]) {
    if !cpus.is_empty() {
        tracing::warn!(?cpus, "cpus is Linux-only; ignored");
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use robosense_airy::Point;

    fn scan() -> Scan {
        let point = |x: f32, time: f64, ring: u16| Point {
            x,
            y: 2.0,
            z: 3.0,
            intensity: 7,
            ring,
            time,
            feature: 0,
        };
        Scan {
            seq: 0,
            timestamp: 1_700_000_000.5,
            rings: 96,
            points: vec![
                point(1.0, 1_700_000_000.5, 4),
                point(-1.0, 1_700_000_000.55, 95),
            ],
            complete: true,
        }
    }

    #[test]
    fn full_cloud_layout() {
        let cloud = cloud_message("front_lidar", &scan());
        assert_eq!(cloud.point_step, 22);
        assert_eq!(cloud.width, 2);
        assert_eq!(cloud.header.frame_id, "front_lidar");
        assert_eq!(
            (cloud.header.stamp.sec, cloud.header.stamp.nsec),
            (1_700_000_000, 500_000_000)
        );
        let names: Vec<&str> = cloud.fields.iter().map(|f| f.name.as_str()).collect();
        assert_eq!(names, ["x", "y", "z", "intensity", "offset_time", "ring"]);
        let second = &cloud.data[22..44];
        assert_eq!(f32::from_le_bytes(second[0..4].try_into().unwrap()), -1.0);
        assert_eq!(f32::from_le_bytes(second[12..16].try_into().unwrap()), 7.0);
        let offset = u32::from_le_bytes(second[16..20].try_into().unwrap());
        assert!((offset as i64 - 50_000_000).abs() < 1_000, "{offset}");
        assert_eq!(u16::from_le_bytes(second[20..22].try_into().unwrap()), 95);
    }

    #[test]
    fn imu_message_is_si_with_unknown_orientation() {
        let sample = ImuSample {
            timestamp: 5.5,
            accel_g: [1.0, 0.0, 0.0],
            gyro_rad_s: [0.1, 0.2, 0.3],
            cnt: 0,
        };
        let msg = imu_message("front_lidar", &sample);
        assert_eq!(
            (msg.header.stamp.sec, msg.header.stamp.nsec),
            (5, 500_000_000)
        );
        assert_eq!(msg.orientation_covariance[0], -1.0);
        assert!((msg.linear_acceleration.x - 9.80665).abs() < 1e-5);
        assert!((msg.angular_velocity.z - 0.3).abs() < 1e-6);
    }

    #[test]
    fn config_needs_every_key() {
        let json = serde_json::json!({
            "group": "224.10.10.201", "host_ip": null, "lidar_ip": null, "msop_port": 6691, "difop_port": 7781,
            "imu_port": 6681, "enable_imu": true, "min_distance": 0.2, "max_distance": 60.0,
            "use_lidar_clock": true, "cpus": [], "fused_multiply_add": false, "start_angle": 0.0, "end_angle": 360.0, "split_angle": 0.0,
            "decimate_points": 1, "decimate_scans": 1, "scan_queue": 1, "imu_queue": 1, "recv_buffer_bytes": null,
            "no_scan_reboot_s": 10.0, "reboot_request_timeout_s": 3.0, "startup_grace_s": 60.0, "reboot_backoff_s": 60.0, "reboot_max_attempts": 3,
            "power_cycle_backoff_s": 60.0, "power_cycle_max_attempts": 2
        });
        let config: Config = serde_json::from_value(json.clone()).unwrap();
        let sensor = config.sensor_config("front_lidar/lidar_link").unwrap();
        assert_eq!(sensor.group, Some("224.10.10.201".parse().unwrap()));
        assert_eq!(sensor.interface, Ipv4Addr::UNSPECIFIED);
        assert_eq!(sensor.imu_port, Some(6681));
        assert_eq!(sensor.decoder.split, SplitMode::Angle(0.0));
        let mut bad_group = json.clone();
        bad_group["group"] = serde_json::json!("224.10.10");
        let bad_group: Config = serde_json::from_value(bad_group).unwrap();
        // an unparsable address used to panic inside setup; now it is an error naming the field
        assert!(bad_group
            .sensor_config("front_lidar/lidar_link")
            .unwrap_err()
            .contains("group"));
        let mut missing = json;
        missing.as_object_mut().unwrap().remove("host_ip");
        assert!(serde_json::from_value::<Config>(missing).is_err());
    }
}
