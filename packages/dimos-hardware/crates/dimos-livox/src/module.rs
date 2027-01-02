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

//! Mid-360 native module: packet source -> pipeline -> PointCloud2/Imu.

use crate::live::{resolve_host_ip, LiveConfig, LiveSource, Ports};
use crate::pcap::PcapSource;
use crate::pipeline::{Frame, ImuRecord, PacketSource, Pipeline};
use crate::wire::{DataPacket, DataType};
use dimos_module::lcm_msgs::geometry_msgs::{Quaternion, Vector3};
use dimos_module::lcm_msgs::sensor_msgs::{Imu, PointCloud2, PointField};
use dimos_module::lcm_msgs::std_msgs::{Header, Time};
use dimos_module::{native_config, Frames, Module, Output};
use serde::{Deserialize, Serialize};
use std::net::Ipv4Addr;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use tokio::runtime::Handle;

/// Python's `None`, sent as a JSON null under a key that is always present.
/// The hand-written deserializer keeps a missing key an error, where anything
/// `Option`-shaped would silently read it as None.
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
    host_ip: Nullable<String>,
    lidar_ip: Nullable<String>,
    #[validate(range(exclusive_min = 0.0))]
    frequency: f64,
    enable_imu: bool,
    point_format: PointFormat,
    /// Replay this capture instead of a live sensor.
    pcap: Nullable<String>,
    /// Replay speed relative to capture time. Null runs flat-out.
    #[validate(custom(function = positive_replay_rate))]
    replay_rate: Nullable<f64>,
    /// Seconds a replay holds its first packet, so consumers can subscribe first.
    #[validate(range(min = 0.0))]
    replay_delay: f64,
    /// Multicast group the device streams data to. Null receives unicast
    /// only, the loopback/virtual arrangement.
    multicast_ip: Nullable<String>,
    cmd_data_port: u16,
    push_msg_port: u16,
    point_data_port: u16,
    imu_data_port: u16,
    host_cmd_data_port: u16,
    host_push_msg_port: u16,
    host_point_data_port: u16,
    host_imu_data_port: u16,
}

fn positive_replay_rate(rate: &Nullable<f64>) -> Result<(), validator::ValidationError> {
    match rate.0 {
        Some(r) if r <= 0.0 => Err(validator::ValidationError::new(
            "replay_rate must be > 0 (or null for flat-out replay)",
        )),
        _ => Ok(()),
    }
}

// Per-point wire layouts. The Python Mid360Config comment is the reference.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
enum PointFormat {
    Full,
    Minimal,
    Legacy,
}

impl PointFormat {
    fn point_step(self) -> i32 {
        match self {
            PointFormat::Full => (OFFSET_FULL_LINE + 1) as i32,
            PointFormat::Minimal | PointFormat::Legacy => (OFFSET_FOURTH + 4) as i32,
        }
    }
}

impl Config {
    fn ports(&self) -> Ports {
        Ports {
            cmd_data: self.cmd_data_port,
            push_msg: self.push_msg_port,
            point_data: self.point_data_port,
            imu_data: self.imu_data_port,
            host_cmd_data: self.host_cmd_data_port,
            host_push_msg: self.host_push_msg_port,
            host_point_data: self.host_point_data_port,
            host_imu_data: self.host_imu_data_port,
        }
    }
}

#[derive(Module)]
#[module(traits(dimos_module::tf::TF_MODULE, dimos_hardware_loader::HARDWARE_MODULE), setup = start, handle = wait, teardown = stop)]
pub struct Mid360 {
    #[output(encode = PointCloud2::encode)]
    lidar: Output<PointCloud2>,

    #[output(encode = Imu::encode)]
    imu: Output<Imu>,

    #[config]
    config: Config,

    // Its USD's frame ids by role: lidar_link and imu_link.
    #[frames]
    frames: Frames,

    stop: Arc<AtomicBool>,
    failed: Arc<tokio::sync::Notify>,
    threads: Vec<std::thread::JoinHandle<()>>,
}

impl Mid360 {
    async fn start(&mut self) {
        let source = self.build_source();
        let handle = Handle::current();
        let config = self.config.clone();
        let outputs = Outputs {
            lidar: self.lidar.clone(),
            lidar_frame: self.frames["lidar_link"].to_string(),
            imu: self.imu.clone(),
            imu_frame: self.frames["imu_link"].to_string(),
        };
        let stop = self.stop.clone();
        let failed = self.failed.clone();
        self.threads.push(std::thread::spawn(move || {
            run_pipeline(source, &config, &outputs, &handle, &stop, &failed);
        }));
    }

    /// Ends the module when the packet source dies, so the framework runs
    /// every teardown instead of the pipeline killing the process.
    async fn wait(&mut self) {
        self.failed.notified().await;
    }

    async fn stop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        // Joined off the runtime: the pipeline thread may be parked in a
        // publish that needs this worker to drain.
        let threads = std::mem::take(&mut self.threads);
        let _ = tokio::task::spawn_blocking(move || {
            for t in threads {
                let _ = t.join();
            }
        })
        .await;
    }

    fn build_source(&self) -> Box<dyn PacketSource + Send> {
        let config = &self.config;
        let (lidar_ip, host_ip) = match plan_source(config).unwrap_or_else(|err| panic!("{err}")) {
            Source::Live { lidar_ip, host_ip } => (lidar_ip, host_ip),
            Source::Pcap(path) => {
                let source = PcapSource::from_file(
                    path,
                    config.point_data_port,
                    config.imu_data_port,
                    config.replay_rate.0,
                    config.replay_delay,
                    self.stop.clone(),
                )
                .unwrap_or_else(|err| panic!("failed to open pcap '{path}': {err}"));
                tracing::info!(pcap = %path, rate = ?config.replay_rate.0, "replaying capture");
                return Box::new(source);
            }
        };
        let multicast_ip = config
            .multicast_ip
            .0
            .as_deref()
            .map(|ip| ip.parse().expect("invalid multicast_ip"));
        let source = LiveSource::start(
            LiveConfig {
                host_ip,
                lidar_ip,
                multicast_ip,
                enable_imu: config.enable_imu,
                ports: config.ports(),
            },
            self.stop.clone(),
        )
        .unwrap_or_else(|err| panic!("failed to start live capture: {err}"));
        Box::new(source)
    }
}

/// Where clouds and imu samples go, and the tf frame each is stamped with.
struct Outputs {
    lidar: Output<PointCloud2>,
    lidar_frame: String,
    imu: Output<Imu>,
    imu_frame: String,
}

fn run_pipeline(
    mut source: Box<dyn PacketSource + Send>,
    config: &Config,
    outputs: &Outputs,
    handle: &Handle,
    stop: &AtomicBool,
    failed: &tokio::sync::Notify,
) {
    let format = config.point_format;
    let mut pipeline = Pipeline::new(config.frequency);
    let mut buf = [0u8; 4096];
    while !stop.load(Ordering::Relaxed) {
        let Some(received) = source.recv(&mut buf) else {
            break;
        };
        let packet = match DataPacket::parse(&buf[..received.len]) {
            Ok(packet) => packet,
            Err(err) => {
                dimos_module::warn_throttled!(
                    std::time::Duration::from_secs(5),
                    %err,
                    "dropping undecodable data packet"
                );
                continue;
            }
        };
        if let Some(frame) = pipeline.push(&packet, received.arrival_secs) {
            let msg = cloud_message(format, &outputs.lidar_frame, &frame);
            if let Err(err) = handle.block_on(outputs.lidar.publish(&msg)) {
                tracing::info!(%err, "lidar output closed; the module is stopping");
                return;
            }
        }
        if packet.data_type == DataType::Imu && config.enable_imu {
            for record in pipeline.imu_records(&packet) {
                let msg = imu_message(&outputs.imu_frame, &record);
                if let Err(err) = handle.block_on(outputs.imu.publish(&msg)) {
                    tracing::info!(%err, "imu output closed; the module is stopping");
                    return;
                }
            }
        }
    }
    if let Some(reason) = source.failure() {
        tracing::error!("packet source failed: {reason}");
        failed.notify_one();
        return;
    }
    if let Some(frame) = pipeline.flush() {
        let msg = cloud_message(format, &outputs.lidar_frame, &frame);
        if let Err(err) = handle.block_on(outputs.lidar.publish(&msg)) {
            tracing::info!(%err, "lidar output closed before the last cloud");
        }
    }
    tracing::info!("packet source ended");
}

fn header(frame_id: &str, ts_ns: u64) -> Header {
    Header {
        seq: 0,
        stamp: Time {
            sec: (ts_ns / 1_000_000_000) as i32,
            nsec: (ts_ns % 1_000_000_000) as i32,
        },
        frame_id: frame_id.to_string(),
    }
}

fn imu_message(frame_id: &str, record: &ImuRecord) -> Imu {
    let vector = |v: [f64; 3]| Vector3 {
        x: v[0],
        y: v[1],
        z: v[2],
    };
    let mut orientation_covariance = [0.0; 9];
    // Orientation unknown: identity with -1 covariance to flag it.
    orientation_covariance[0] = -1.0;
    Imu {
        header: header(frame_id, record.ts_ns),
        orientation: Quaternion {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            w: 1.0,
        },
        orientation_covariance,
        angular_velocity: vector(record.gyro_rads),
        angular_velocity_covariance: [0.0; 9],
        linear_acceleration: vector(record.acc_ms2),
        linear_acceleration_covariance: [0.0; 9],
    }
}

// Byte offsets within one packed point, shared by the field table and the
// packing loop. Offset 12 holds intensity or offset_time depending on format.
const OFFSET_X: usize = 0;
const OFFSET_Y: usize = 4;
const OFFSET_Z: usize = 8;
const OFFSET_FOURTH: usize = 12;
const OFFSET_FULL_TIME: usize = 16;
const OFFSET_FULL_TAG: usize = 20;
const OFFSET_FULL_LINE: usize = 21;

fn cloud_fields(format: PointFormat) -> Vec<PointField> {
    let make_field = |name: &str, offset: usize, datatype: u8| PointField {
        name: name.into(),
        offset: offset as i32,
        datatype,
        count: 1,
    };
    let f32t = PointField::FLOAT32 as u8;
    let u32t = PointField::UINT32 as u8;
    let u8t = PointField::UINT8 as u8;
    let mut fields = vec![
        make_field("x", OFFSET_X, f32t),
        make_field("y", OFFSET_Y, f32t),
        make_field("z", OFFSET_Z, f32t),
    ];
    match format {
        PointFormat::Full => fields.extend([
            make_field("intensity", OFFSET_FOURTH, f32t),
            make_field("offset_time", OFFSET_FULL_TIME, u32t),
            make_field("tag", OFFSET_FULL_TAG, u8t),
            make_field("line", OFFSET_FULL_LINE, u8t),
        ]),
        PointFormat::Minimal => fields.push(make_field("offset_time", OFFSET_FOURTH, u32t)),
        PointFormat::Legacy => fields.push(make_field("intensity", OFFSET_FOURTH, f32t)),
    }
    fields
}

fn cloud_message(format: PointFormat, frame_id: &str, frame: &Frame) -> PointCloud2 {
    let step = format.point_step() as usize;
    let mut data = vec![0u8; step * frame.points.len()];
    for (i, p) in frame.points.iter().enumerate() {
        let base = &mut data[i * step..(i + 1) * step];
        base[OFFSET_X..OFFSET_X + 4].copy_from_slice(&p.xyz_m[0].to_le_bytes());
        base[OFFSET_Y..OFFSET_Y + 4].copy_from_slice(&p.xyz_m[1].to_le_bytes());
        base[OFFSET_Z..OFFSET_Z + 4].copy_from_slice(&p.xyz_m[2].to_le_bytes());
        match format {
            PointFormat::Full => {
                base[OFFSET_FOURTH..OFFSET_FOURTH + 4].copy_from_slice(&p.intensity.to_le_bytes());
                base[OFFSET_FULL_TIME..OFFSET_FULL_TIME + 4]
                    .copy_from_slice(&p.offset_ns.to_le_bytes());
                base[OFFSET_FULL_TAG] = p.tag;
                base[OFFSET_FULL_LINE] = 0; // Mid-360: single line
            }
            PointFormat::Minimal => {
                base[OFFSET_FOURTH..OFFSET_FOURTH + 4].copy_from_slice(&p.offset_ns.to_le_bytes());
            }
            PointFormat::Legacy => {
                base[OFFSET_FOURTH..OFFSET_FOURTH + 4].copy_from_slice(&p.intensity.to_le_bytes());
            }
        }
    }

    let point_count = frame.points.len() as i32;
    PointCloud2 {
        header: header(frame_id, frame.start_ns),
        height: 1,
        width: point_count,
        fields: cloud_fields(format),
        is_bigendian: false,
        point_step: format.point_step(),
        row_step: format.point_step() * point_count,
        data,
        is_dense: true,
    }
}

/// Where packets come from: a capture file, or the live lidar and the local address that reaches it.
enum Source<'a> {
    Pcap(&'a str),
    Live {
        lidar_ip: Ipv4Addr,
        host_ip: Ipv4Addr,
    },
}

/// Picks the packet source; only live capture looks up network addresses.
fn plan_source(config: &Config) -> Result<Source<'_>, String> {
    if let Nullable(Some(path)) = &config.pcap {
        if path.is_empty() {
            return Err("pcap replay selected but the path is empty".into());
        }
        return Ok(Source::Pcap(path));
    }
    let lidar_ip = parse_lidar_ip(config.lidar_ip.0.as_deref())?;
    let host_ip = resolve_host_ip(lidar_ip, config.host_ip.0.as_deref())?;
    Ok(Source::Live { lidar_ip, host_ip })
}

/// Live capture's lidar address, with how to set it when missing.
fn parse_lidar_ip(value: Option<&str>) -> Result<Ipv4Addr, String> {
    let value = value.filter(|ip| !ip.is_empty()).ok_or(
        "Mid360: lidar_ip is not set. Pass --mid360.lidar-ip, set it in the blueprint, \
         or set MID360__LIDAR_IP in the environment.",
    )?;
    value
        .parse()
        .map_err(|err| format!("Mid360: invalid lidar_ip {value:?}: {err}"))
}

#[cfg(test)]
mod tests {
    #[test]
    fn live_capture_needs_a_valid_lidar_ip() {
        assert!(super::parse_lidar_ip(None)
            .unwrap_err()
            .contains("MID360__LIDAR_IP"));
        assert!(super::parse_lidar_ip(Some(""))
            .unwrap_err()
            .contains("MID360__LIDAR_IP"));
        assert!(super::parse_lidar_ip(Some("nope"))
            .unwrap_err()
            .contains("invalid lidar_ip"));
        assert_eq!(
            super::parse_lidar_ip(Some("192.168.1.155")),
            Ok([192, 168, 1, 155].into())
        );
    }

    use super::*;
    use crate::pipeline::RawPoint;

    fn frame() -> Frame {
        Frame {
            start_ns: 1_700_000_000_123_000_000,
            points: vec![
                RawPoint {
                    xyz_m: [1.0, 2.0, 3.0],
                    intensity: 0.5,
                    offset_ns: 42,
                    tag: 7,
                },
                RawPoint {
                    xyz_m: [-1.0, 0.0, 0.5],
                    intensity: 1.0,
                    offset_ns: 50_000_000,
                    tag: 0,
                },
            ],
        }
    }

    #[test]
    fn full_cloud_layout_matches_cpp() {
        let cloud = cloud_message(PointFormat::Full, "lidar_link", &frame());
        assert_eq!(cloud.point_step, 22);
        assert_eq!(cloud.width, 2);
        assert_eq!(cloud.header.frame_id, "lidar_link");
        assert_eq!(cloud.header.stamp.sec, 1_700_000_000);
        assert_eq!(cloud.header.stamp.nsec, 123_000_000);
        let names: Vec<&str> = cloud.fields.iter().map(|f| f.name.as_str()).collect();
        assert_eq!(
            names,
            ["x", "y", "z", "intensity", "offset_time", "tag", "line"]
        );
        assert_eq!(
            f32::from_le_bytes(cloud.data[0..4].try_into().unwrap()),
            1.0
        );
        assert_eq!(
            u32::from_le_bytes(cloud.data[16..20].try_into().unwrap()),
            42
        );
        assert_eq!(cloud.data[20], 7);
        assert_eq!(cloud.data[21], 0);
    }

    #[test]
    fn minimal_cloud_packs_offset_at_12() {
        let cloud = cloud_message(PointFormat::Minimal, "lidar_link", &frame());
        assert_eq!(cloud.point_step, 16);
        let names: Vec<&str> = cloud.fields.iter().map(|f| f.name.as_str()).collect();
        assert_eq!(names, ["x", "y", "z", "offset_time"]);
        assert_eq!(
            u32::from_le_bytes(cloud.data[12..16].try_into().unwrap()),
            42
        );
    }

    #[test]
    fn legacy_cloud_is_xyzi() {
        let cloud = cloud_message(PointFormat::Legacy, "lidar_link", &frame());
        assert_eq!(cloud.point_step, 16);
        let names: Vec<&str> = cloud.fields.iter().map(|f| f.name.as_str()).collect();
        assert_eq!(names, ["x", "y", "z", "intensity"]);
        assert_eq!(
            f32::from_le_bytes(cloud.data[12..16].try_into().unwrap()),
            0.5
        );
    }

    #[test]
    fn imu_message_flags_unknown_orientation() {
        let record = ImuRecord {
            ts_ns: 5_500_000_000,
            gyro_rads: [0.1, 0.2, 0.3],
            acc_ms2: [0.0, 0.0, 9.8],
        };
        let msg = imu_message("imu_link", &record);
        assert_eq!(msg.header.stamp.sec, 5);
        assert_eq!(msg.header.stamp.nsec, 500_000_000);
        assert_eq!(msg.orientation_covariance[0], -1.0);
        assert_eq!(msg.orientation.w, 1.0);
        assert_eq!(msg.angular_velocity.z, 0.3);
        assert_eq!(msg.linear_acceleration.z, 9.8);
    }

    fn config_json() -> serde_json::Value {
        serde_json::json!({
            "host_ip": null,
            "lidar_ip": null,
            "frequency": 10.0,
            "enable_imu": true,
            "point_format": "minimal",
            "pcap": "x.pcap",
            "replay_rate": null,
            "replay_delay": 0.0,
            "multicast_ip": null,
            "cmd_data_port": 56100,
            "push_msg_port": 56200,
            "point_data_port": 56300,
            "imu_data_port": 56400,
            "host_cmd_data_port": 56101,
            "host_push_msg_port": 56201,
            "host_point_data_port": 56301,
            "host_imu_data_port": 56401
        })
    }

    #[test]
    fn pcap_replay_skips_the_network_lookup() {
        let mut json = config_json();
        json["pcap"] = "capture.pcap".into();
        json["lidar_ip"] = serde_json::Value::Null;
        json["host_ip"] = serde_json::Value::Null;
        let config: Config = serde_json::from_value(json).unwrap();
        assert!(matches!(
            super::plan_source(&config),
            Ok(super::Source::Pcap("capture.pcap"))
        ));
    }

    #[test]
    fn config_accepts_null_but_not_missing_nullable_keys() {
        let full = config_json();
        assert!(serde_json::from_value::<Config>(full.clone()).is_ok());
        // The wrapper always sends the key. An absent key is a bug, not a None.
        let mut missing = full;
        missing.as_object_mut().unwrap().remove("host_ip");
        assert!(serde_json::from_value::<Config>(missing).is_err());
    }

    #[test]
    fn replay_rate_zero_is_rejected_but_null_is_flat_out() {
        use validator::Validate;
        let null_rate: Config = serde_json::from_value(config_json()).unwrap();
        null_rate.validate().expect("null replay_rate is flat-out");

        let mut zero_rate = config_json();
        zero_rate["replay_rate"] = 0.0.into();
        let config: Config = serde_json::from_value(zero_rate).unwrap();
        assert!(config.validate().is_err());
    }
}
