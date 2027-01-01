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

//! Live UDP source: configures a Mid-360 over the control plane and receives
//! its point/IMU streams.
//!
//! The lidar address comes from config, so there is no passive discovery
//! phase: the handshake commands `lidar_ip:cmd_port` directly with retries,
//! the same information the SDK2 search step would produce.

use crate::pipeline::{unix_now_secs, PacketSource, Received};
use crate::wire::{
    self, build_param_set_body, host_ip_config_value, AsyncControlAck, ControlFrame, KeyValue,
};
use socket2::{Domain, Protocol, Socket, Type};
use std::io;
use std::net::{Ipv4Addr, SocketAddrV4, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc;
use std::sync::{Arc, OnceLock};
use std::time::{Duration, Instant};

/// The ports the live source speaks on: command plane, status push and the
/// two data streams, each as a device/host pair.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ports {
    pub cmd_data: u16,
    pub push_msg: u16,
    pub point_data: u16,
    pub imu_data: u16,
    pub host_cmd_data: u16,
    pub host_push_msg: u16,
    pub host_point_data: u16,
    pub host_imu_data: u16,
}

#[derive(Debug, Clone)]
pub struct LiveConfig {
    pub host_ip: Ipv4Addr,
    pub lidar_ip: Ipv4Addr,
    /// Multicast group the device streams data to. `None` receives unicast
    /// only, the loopback/virtual arrangement.
    pub multicast_ip: Option<Ipv4Addr>,
    pub enable_imu: bool,
    pub ports: Ports,
}

const HANDSHAKE_RETRY: Duration = Duration::from_millis(500);
const HANDSHAKE_TIMEOUT: Duration = Duration::from_secs(60);
const HANDSHAKE_ATTEMPTS: u32 =
    (HANDSHAKE_TIMEOUT.as_millis() / HANDSHAKE_RETRY.as_millis()) as u32;
const RECV_POLL: Duration = Duration::from_millis(200);
/// About two seconds of Mid-360 data. A stalled consumer drops packets at
/// this bound instead of growing memory without limit.
const QUEUE_DEPTH: usize = 4096;
/// Kernel receive buffer requested per data socket, the same figure SDK2
/// asks for. Linux clamps it to rmem_max, macOS refuses it outright.
const RECV_BUFFER_BYTES: usize = 200 * 1024 * 1024;

/// A fatal source error: the reason recorded for the module to act on, and
/// the stop flag tripped so every loop unwinds.
#[derive(Clone, Default)]
struct Failure {
    reason: Arc<OnceLock<String>>,
    stop: Arc<AtomicBool>,
}

impl Failure {
    fn set(&self, reason: String) {
        let _ = self.reason.set(reason);
        self.stop.store(true, Ordering::Relaxed);
    }
}

/// Receives the point and IMU streams after driving the config handshake.
pub struct LiveSource {
    rx: mpsc::Receiver<(f64, Vec<u8>)>,
    stop: Arc<AtomicBool>,
    failure: Failure,
    threads: Vec<std::thread::JoinHandle<()>>,
}

impl LiveSource {
    /// `stop` ends `recv` when set, e.g. from a module shutdown signal. The
    /// source also sets it itself when the handshake or a reader fails.
    pub fn start(config: LiveConfig, stop: Arc<AtomicBool>) -> io::Result<LiveSource> {
        let failure = Failure {
            reason: Arc::new(OnceLock::new()),
            stop: stop.clone(),
        };
        let (tx, rx) = mpsc::sync_channel::<(f64, Vec<u8>)>(QUEUE_DEPTH);
        let mut threads = Vec::new();

        // bind sockets before spawning threads
        let lidar_ip = config.lidar_ip;
        let point = data_socket(&config, config.ports.host_point_data)?;
        let imu = if config.enable_imu {
            Some(data_socket(&config, config.ports.host_imu_data)?)
        } else {
            None
        };
        let cmd = shared_socket()?;
        cmd.bind(&SocketAddrV4::new(config.host_ip, config.ports.host_cmd_data).into())?;
        let cmd: UdpSocket = cmd.into();

        threads.push(spawn_reader(
            "point",
            point,
            lidar_ip,
            tx.clone(),
            failure.clone(),
        ));
        if let Some(imu) = imu {
            threads.push(spawn_reader("imu", imu, lidar_ip, tx, failure.clone()));
        }
        let handshake_failure = failure.clone();
        threads.push(std::thread::spawn(move || {
            run_handshake(&config, &cmd, &handshake_failure)
        }));

        Ok(LiveSource {
            rx,
            stop,
            failure,
            threads,
        })
    }
}

impl PacketSource for LiveSource {
    fn recv(&mut self, buf: &mut [u8]) -> Option<Received> {
        loop {
            if self.stop.load(Ordering::Relaxed) {
                return None;
            }
            match self.rx.recv_timeout(RECV_POLL) {
                Ok((arrival_secs, packet)) => {
                    let len = packet.len().min(buf.len());
                    buf[..len].copy_from_slice(&packet[..len]);
                    return Some(Received { len, arrival_secs });
                }
                Err(mpsc::RecvTimeoutError::Timeout) => continue,
                Err(mpsc::RecvTimeoutError::Disconnected) => return None,
            }
        }
    }

    fn failure(&self) -> Option<String> {
        self.failure.reason.get().cloned()
    }
}

impl Drop for LiveSource {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        for thread in self.threads.drain(..) {
            let _ = thread.join();
        }
    }
}

/// `SO_REUSEADDR` (+ `SO_REUSEPORT` for macOS) so the ports can be shared with an SDK2 process, which binds the same way.
fn shared_socket() -> io::Result<Socket> {
    let raw = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP))?;
    raw.set_reuse_address(true)?;
    raw.set_reuse_port(true)?;
    Ok(raw)
}

/// Bind a data-plane receive socket, joining the multicast group when the
/// device streams to one.
fn data_socket(config: &LiveConfig, port: u16) -> io::Result<UdpSocket> {
    let raw = shared_socket()?;
    if let Err(err) = raw.set_recv_buffer_size(RECV_BUFFER_BYTES) {
        tracing::warn!(port, "kernel refused the receive buffer request: {err}");
    }
    raw.bind(&std::net::SocketAddr::V4(SocketAddrV4::new(Ipv4Addr::UNSPECIFIED, port)).into())?;
    let socket: UdpSocket = raw.into();
    if let Some(group) = config.multicast_ip {
        socket.join_multicast_v4(&group, &config.host_ip)?;
    }
    socket.set_read_timeout(Some(RECV_POLL))?;
    Ok(socket)
}

fn spawn_reader(
    label: &'static str,
    socket: UdpSocket,
    lidar_ip: Ipv4Addr,
    tx: mpsc::SyncSender<(f64, Vec<u8>)>,
    failure: Failure,
) -> std::thread::JoinHandle<()> {
    std::thread::spawn(move || {
        let mut buf = [0u8; 4096];
        let mut dropped = 0u64;
        while !failure.stop.load(Ordering::Relaxed) {
            match socket.recv_from(&mut buf) {
                Ok((len, from)) => {
                    // Only the configured sensor may feed the stream. Anything
                    // else on the ports or the multicast group is ignored.
                    if from.ip() != std::net::IpAddr::V4(lidar_ip) {
                        continue;
                    }
                    match tx.try_send((unix_now_secs(), buf[..len].to_vec())) {
                        Ok(()) => {}
                        Err(mpsc::TrySendError::Full(_)) => {
                            dropped += 1;
                            dimos_module::warn_throttled!(
                                Duration::from_secs(5),
                                label,
                                dropped,
                                "consumer backlogged, dropping packets"
                            );
                        }
                        Err(mpsc::TrySendError::Disconnected(_)) => return,
                    }
                }
                Err(err)
                    if err.kind() == io::ErrorKind::WouldBlock
                        || err.kind() == io::ErrorKind::TimedOut =>
                {
                    continue
                }
                Err(err) => {
                    failure.set(format!("{label} socket recv failed: {err}"));
                    return;
                }
            }
        }
    })
}

/// One param-set step of the handshake: what to send and how to log it.
struct Step {
    label: &'static str,
    key: u16,
    value: Vec<u8>,
}

fn handshake_steps(config: &LiveConfig) -> Vec<Step> {
    // SDK2 programs the multicast group as the destination of every stream
    // the device sends, status pushes included.
    let data_ip = config.multicast_ip.unwrap_or(config.host_ip);
    let mut steps = vec![
        Step {
            label: "point format",
            key: wire::param_key::PCL_DATA_TYPE,
            value: vec![wire::PCL_DATA_TYPE_CARTESIAN_HIGH],
        },
        Step {
            label: "status host cfg",
            key: wire::param_key::STATE_INFO_HOST_IP_CFG,
            value: host_ip_config_value(data_ip, config.ports.host_push_msg, config.ports.push_msg)
                .to_vec(),
        },
        Step {
            label: "point host cfg",
            key: wire::param_key::POINT_DATA_HOST_IP_CFG,
            value: host_ip_config_value(
                data_ip,
                config.ports.host_point_data,
                config.ports.point_data,
            )
            .to_vec(),
        },
        Step {
            label: "imu host cfg",
            key: wire::param_key::IMU_HOST_IP_CFG,
            value: host_ip_config_value(data_ip, config.ports.host_imu_data, config.ports.imu_data)
                .to_vec(),
        },
    ];
    if config.enable_imu {
        steps.push(Step {
            label: "imu enable",
            key: wire::param_key::IMU_DATA_EN,
            value: vec![1],
        });
    }
    steps.push(Step {
        label: "work mode normal",
        key: wire::param_key::WORK_MODE,
        value: vec![wire::WORK_MODE_NORMAL],
    });
    steps
}

/// Send each config step as its own request until the device ACKs it. The
/// work-mode step last starts streaming. A step the device never ACKs, or
/// explicitly rejects, fails the source.
fn run_handshake(config: &LiveConfig, cmd: &UdpSocket, failure: &Failure) {
    let device = SocketAddrV4::new(config.lidar_ip, config.ports.cmd_data);
    let mut seq: u32 = 0;
    for step in handshake_steps(config) {
        let mut acked = false;
        for _ in 0..HANDSHAKE_ATTEMPTS {
            if failure.stop.load(Ordering::Relaxed) {
                return;
            }
            seq = seq.wrapping_add(1);
            let body = build_param_set_body(&[KeyValue {
                key: step.key,
                value: &step.value,
            }]);
            let request = wire::build_control(
                seq,
                wire::cmd_id::PARAM_SET,
                wire::CMD_TYPE_REQUEST,
                wire::SENDER_HOST,
                &body,
            );
            if let Err(err) = cmd.send_to(&request, device) {
                tracing::warn!("control send to {device} failed: {err}");
                continue;
            }
            match wait_for_ack(cmd, device, seq, &failure.stop) {
                Ack::Ok => {
                    tracing::info!(step = step.label, "handshake step acked");
                    acked = true;
                    break;
                }
                Ack::Rejected(ack) => {
                    failure.set(format!(
                        "device {} rejected {} with ret_code {} error_key 0x{:04x}",
                        config.lidar_ip, step.label, ack.ret_code, ack.error_key
                    ));
                    return;
                }
                Ack::Timeout => {}
            }
        }
        if !acked {
            failure.set(format!(
                "device {} did not ack {} within {HANDSHAKE_ATTEMPTS} attempts",
                config.lidar_ip, step.label
            ));
            return;
        }
    }
    tracing::info!(lidar = %config.lidar_ip, "mid360 configured and streaming");
}

enum Ack {
    Ok,
    Rejected(AsyncControlAck),
    Timeout,
}

/// Wait at most one retry interval for the device's param-set ACK matching
/// `seq`. Datagrams from anyone but the device are ignored, and the deadline
/// holds even under a steady trickle of unrelated traffic.
fn wait_for_ack(cmd: &UdpSocket, device: SocketAddrV4, seq: u32, stop: &AtomicBool) -> Ack {
    let deadline = Instant::now() + HANDSHAKE_RETRY;
    let mut buf = [0u8; 2048];
    loop {
        if stop.load(Ordering::Relaxed) {
            return Ack::Timeout;
        }
        let remaining = deadline.saturating_duration_since(Instant::now());
        if remaining.is_zero() || cmd.set_read_timeout(Some(remaining)).is_err() {
            return Ack::Timeout;
        }
        let Ok((len, from)) = cmd.recv_from(&mut buf) else {
            return Ack::Timeout;
        };
        if from != std::net::SocketAddr::V4(device) {
            continue;
        }
        let Ok(frame) = ControlFrame::parse(&buf[..len]) else {
            continue;
        };
        if frame.cmd_type != wire::CMD_TYPE_ACK
            || frame.sender_type != wire::SENDER_LIDAR
            || frame.cmd_id != wire::cmd_id::PARAM_SET
            || frame.seq != seq
        {
            continue;
        }
        match AsyncControlAck::parse(frame.data) {
            Ok(ack) if ack.ret_code == 0 && ack.error_key == 0 => return Ack::Ok,
            Ok(ack) => return Ack::Rejected(ack),
            Err(_) => continue,
        }
    }
}

/// `configured` when it is a local IP, else the local IP whose network (by its netmask) holds the lidar.
pub fn pick_host_ip(
    lidar_ip: Ipv4Addr,
    configured: Option<&str>,
    local_ips: &[(Ipv4Addr, Ipv4Addr)],
) -> Result<Ipv4Addr, String> {
    let configured_ip = configured.and_then(|ip| ip.parse::<Ipv4Addr>().ok());
    if let Some(ip) = configured_ip.filter(|ip| local_ips.iter().any(|(local, _)| local == ip)) {
        return Ok(ip);
    }
    let same_network = |(ip, mask): &&(Ipv4Addr, Ipv4Addr)| {
        let mask = u32::from(*mask);
        u32::from(*ip) & mask == u32::from(lidar_ip) & mask
    };
    let Some(&(host_ip, _)) = local_ips.iter().find(same_network) else {
        let [a, b, c, _] = lidar_ip.octets();
        let found: Vec<String> = local_ips.iter().map(|(ip, _)| ip.to_string()).collect();
        let found = if found.is_empty() {
            "(none)".to_string()
        } else {
            found.join(", ")
        };
        return Err(format!(
            "Mid360: cannot resolve host_ip — no local IP on the lidar's subnet (lidar {lidar_ip}).\n  \
             Local IPs found: {found}\n  \
             → Bring up the lidar NIC, or set host_ip explicitly.\n  \
             → Check: ip addr | grep {a}.{b}.{c}\n  \
             → Or assign: sudo ip addr add {a}.{b}.{c}.5/24 dev <iface>\n"
        ));
    };
    if let Some(configured) = configured.filter(|ip| !ip.is_empty()) {
        tracing::warn!(
            "Mid360: host_ip={configured:?} not local; using {host_ip:?} (on lidar {lidar_ip}'s subnet)."
        );
    }
    Ok(host_ip)
}

/// Picks the SDK host IP from this machine's IPv4 addresses and bind-tests it.
pub fn resolve_host_ip(lidar_ip: Ipv4Addr, configured: Option<&str>) -> Result<Ipv4Addr, String> {
    let local_ips: Vec<(Ipv4Addr, Ipv4Addr)> = nix::ifaddrs::getifaddrs()
        .map_err(|err| format!("Mid360: cannot list local addresses: {err}"))?
        .filter_map(|ifaddr| {
            let ip = ifaddr.address?.as_sockaddr_in()?.ip();
            Some((ip, ifaddr.netmask?.as_sockaddr_in()?.ip()))
        })
        .collect();
    let host_ip = pick_host_ip(lidar_ip, configured, &local_ips).inspect_err(|msg| {
        tracing::error!("{msg}");
    })?;
    tracing::info!(%host_ip, %lidar_ip, ?local_ips, "Mid360 network check");
    if let Err(err) = UdpSocket::bind((host_ip, 0)) {
        tracing::error!(
            "Mid360: Cannot bind UDP socket on host_ip={host_ip}: {err}\n  \
             Another process may be using the Livox SDK ports.\n  \
             → Check: ss -ulnp | grep {host_ip}"
        );
        return Err(format!(
            "Mid360: Cannot bind UDP on {host_ip}: {err}. Check if another Livox process is running."
        ));
    }
    tracing::info!(%host_ip, %lidar_ip, "Mid360 network check passed");
    Ok(host_ip)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::{build_imu_samples, build_points_high, DataPacket, DataType, ImuSample};
    use serial_test::file_serial;
    use std::collections::HashSet;

    const TEST_PORTS: Ports = Ports {
        cmd_data: 10000,
        point_data: 10001,
        imu_data: 10002,
        host_cmd_data: 10003,
        host_point_data: 10004,
        host_imu_data: 10005,
        push_msg: 10006,
        host_push_msg: 10007,
    };

    /// A minimal in-test device: ACK every param-set, then stream one point
    /// packet and one IMU packet once work mode is set.
    fn spawn_fake_device(ports: Ports) -> std::thread::JoinHandle<Vec<u16>> {
        std::thread::spawn(move || {
            let loopback = Ipv4Addr::LOCALHOST;
            let cmd = UdpSocket::bind(SocketAddrV4::new(loopback, ports.cmd_data)).unwrap();
            cmd.set_read_timeout(Some(Duration::from_secs(10))).unwrap();
            let mut keys_seen = Vec::new();
            let mut buf = [0u8; 2048];
            loop {
                let (len, from) = cmd.recv_from(&mut buf).unwrap();
                let frame = ControlFrame::parse(&buf[..len]).unwrap();
                let params = wire::parse_param_set_body(frame.data).unwrap();
                let key = params[0].key;
                if keys_seen.last() != Some(&key) {
                    keys_seen.push(key);
                }
                let ack_body = AsyncControlAck {
                    ret_code: 0,
                    error_key: 0,
                }
                .build();
                let ack = wire::build_control(
                    frame.seq,
                    frame.cmd_id,
                    wire::CMD_TYPE_ACK,
                    wire::SENDER_LIDAR,
                    &ack_body,
                );
                cmd.send_to(&ack, from).unwrap();
                if key == wire::param_key::WORK_MODE {
                    break;
                }
            }

            let point_payload = build_points_high(&[crate::wire::PointHigh {
                x_mm: 1000,
                y_mm: 0,
                z_mm: 0,
                reflectivity: 128,
                tag: 0,
            }]);
            let point_packet = DataPacket {
                time_interval: 100,
                dot_num: 1,
                data_type: DataType::CartesianHigh,
                timestamp_ns: 1_000,
                payload: &point_payload,
            }
            .build();
            let point_socket =
                UdpSocket::bind(SocketAddrV4::new(loopback, ports.point_data)).unwrap();
            point_socket
                .send_to(
                    &point_packet,
                    SocketAddrV4::new(loopback, ports.host_point_data),
                )
                .unwrap();

            let imu_payload = build_imu_samples(&[ImuSample {
                gyro: [0.0; 3],
                acc_g: [0.0, 0.0, 1.0],
            }]);
            let imu_packet = DataPacket {
                time_interval: 0,
                dot_num: 1,
                data_type: DataType::Imu,
                timestamp_ns: 2_000,
                payload: &imu_payload,
            }
            .build();
            let imu_socket = UdpSocket::bind(SocketAddrV4::new(loopback, ports.imu_data)).unwrap();
            imu_socket
                .send_to(
                    &imu_packet,
                    SocketAddrV4::new(loopback, ports.host_imu_data),
                )
                .unwrap();

            keys_seen
        })
    }

    #[test]
    #[file_serial(livox_loopback)]
    fn handshake_and_stream_over_loopback() {
        let ports = TEST_PORTS;
        let device = spawn_fake_device(ports);

        let stop = Arc::new(AtomicBool::new(false));
        // A dropped loopback datagram fails the test instead of hanging it.
        let watchdog = stop.clone();
        std::thread::spawn(move || {
            std::thread::sleep(Duration::from_secs(10));
            watchdog.store(true, Ordering::Relaxed);
        });
        let mut source = LiveSource::start(
            LiveConfig {
                host_ip: Ipv4Addr::LOCALHOST,
                lidar_ip: Ipv4Addr::LOCALHOST,
                multicast_ip: None,
                enable_imu: true,
                ports,
            },
            stop,
        )
        .unwrap();

        let mut buf = [0u8; 4096];
        let mut types_seen = HashSet::new();
        for _ in 0..2 {
            let received = source.recv(&mut buf).expect("packet before shutdown");
            let packet = DataPacket::parse(&buf[..received.len]).unwrap();
            types_seen.insert(packet.data_type);
            // Live packets arrive on the host clock, the anchor for every stamp.
            assert!((received.arrival_secs - unix_now_secs()).abs() < 5.0);
        }
        assert!(types_seen.contains(&DataType::CartesianHigh));
        assert!(types_seen.contains(&DataType::Imu));

        let keys = device.join().unwrap();
        assert_eq!(
            keys,
            vec![
                wire::param_key::PCL_DATA_TYPE,
                wire::param_key::STATE_INFO_HOST_IP_CFG,
                wire::param_key::POINT_DATA_HOST_IP_CFG,
                wire::param_key::IMU_HOST_IP_CFG,
                wire::param_key::IMU_DATA_EN,
                wire::param_key::WORK_MODE,
            ]
        );
    }

    #[test]
    #[file_serial(livox_loopback)]
    fn recv_ends_on_stop() {
        let ports = TEST_PORTS;
        let stop = Arc::new(AtomicBool::new(false));
        let mut source = LiveSource::start(
            LiveConfig {
                host_ip: Ipv4Addr::LOCALHOST,
                lidar_ip: Ipv4Addr::LOCALHOST,
                multicast_ip: None,
                enable_imu: false,
                ports,
            },
            stop.clone(),
        )
        .unwrap();
        stop.store(true, Ordering::Relaxed);
        let mut buf = [0u8; 16];
        assert_eq!(source.recv(&mut buf), None);
        assert_eq!(source.failure(), None);
    }

    #[test]
    #[file_serial(livox_loopback)]
    fn rejected_handshake_fails_the_source() {
        let ports = TEST_PORTS;
        let device = std::thread::spawn(move || {
            let cmd =
                UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, ports.cmd_data)).unwrap();
            cmd.set_read_timeout(Some(Duration::from_secs(10))).unwrap();
            let mut buf = [0u8; 2048];
            let (len, from) = cmd.recv_from(&mut buf).unwrap();
            let frame = ControlFrame::parse(&buf[..len]).unwrap();
            let nack_body = AsyncControlAck {
                ret_code: 1,
                error_key: 0,
            }
            .build();
            let nack = wire::build_control(
                frame.seq,
                frame.cmd_id,
                wire::CMD_TYPE_ACK,
                wire::SENDER_LIDAR,
                &nack_body,
            );
            cmd.send_to(&nack, from).unwrap();
        });

        let mut source = LiveSource::start(
            LiveConfig {
                host_ip: Ipv4Addr::LOCALHOST,
                lidar_ip: Ipv4Addr::LOCALHOST,
                multicast_ip: None,
                enable_imu: false,
                ports,
            },
            Arc::new(AtomicBool::new(false)),
        )
        .unwrap();
        device.join().unwrap();

        let mut buf = [0u8; 16];
        assert_eq!(source.recv(&mut buf), None);
        let reason = source.failure().expect("rejection must fail the source");
        assert!(reason.contains("rejected"), "{reason}");
    }

    #[test]
    fn wait_for_ack_deadline_holds_under_unrelated_traffic() {
        let cmd = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();
        let target = cmd.local_addr().unwrap();
        let socket = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();
        let std::net::SocketAddr::V4(device) = socket.local_addr().unwrap() else {
            unreachable!();
        };
        let noisy = std::thread::spawn(move || {
            for _ in 0..20 {
                socket.send_to(b"junk", target).unwrap();
                std::thread::sleep(Duration::from_millis(50));
            }
        });

        let start = Instant::now();
        let acked = wait_for_ack(&cmd, device, 1, &AtomicBool::new(false));
        assert!(matches!(acked, Ack::Timeout));
        assert!(
            start.elapsed() < HANDSHAKE_RETRY + Duration::from_millis(200),
            "deadline overran: {:?}",
            start.elapsed()
        );
        noisy.join().unwrap();
    }

    #[test]
    fn acks_from_unexpected_senders_are_ignored() {
        let cmd = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();
        let target = cmd.local_addr().unwrap();
        let forger = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();
        let ack_body = AsyncControlAck {
            ret_code: 0,
            error_key: 0,
        }
        .build();
        let ack = wire::build_control(
            1,
            wire::cmd_id::PARAM_SET,
            wire::CMD_TYPE_ACK,
            wire::SENDER_LIDAR,
            &ack_body,
        );
        forger.send_to(&ack, target).unwrap();

        // A well-formed ACK from an address other than the device times out.
        let device = SocketAddrV4::new(Ipv4Addr::LOCALHOST, 1);
        let acked = wait_for_ack(&cmd, device, 1, &AtomicBool::new(false));
        assert!(matches!(acked, Ack::Timeout));
    }

    const MASK_24: Ipv4Addr = Ipv4Addr::new(255, 255, 255, 0);

    #[test]
    fn configured_local_host_ip_wins() {
        let local = [
            (Ipv4Addr::new(10, 0, 0, 1), MASK_24),
            (Ipv4Addr::new(192, 168, 1, 5), MASK_24),
        ];
        let lidar = Ipv4Addr::new(192, 168, 1, 155);
        assert_eq!(
            pick_host_ip(lidar, Some("10.0.0.1"), &local),
            Ok(local[0].0)
        );
    }

    #[test]
    fn host_ip_falls_back_to_the_lidar_subnet() {
        let local = [
            (Ipv4Addr::new(10, 0, 0, 1), MASK_24),
            (Ipv4Addr::new(192, 168, 1, 5), MASK_24),
        ];
        let lidar = Ipv4Addr::new(192, 168, 1, 155);
        assert_eq!(pick_host_ip(lidar, None, &local), Ok(local[1].0));
        assert_eq!(
            pick_host_ip(lidar, Some("10.9.9.9"), &local),
            Ok(local[1].0)
        );
    }

    #[test]
    fn host_ip_uses_each_interface_netmask() {
        let wide = [(Ipv4Addr::new(192, 168, 0, 9), Ipv4Addr::new(255, 255, 0, 0))];
        let lidar = Ipv4Addr::new(192, 168, 1, 155);
        assert_eq!(pick_host_ip(lidar, None, &wide), Ok(wide[0].0));
        let narrow = [(
            Ipv4Addr::new(192, 168, 1, 5),
            Ipv4Addr::new(255, 255, 255, 128),
        )];
        assert!(pick_host_ip(lidar, None, &narrow).is_err());
    }

    #[test]
    fn no_local_ip_on_the_lidar_subnet_is_an_error() {
        let lidar = Ipv4Addr::new(192, 168, 1, 155);
        let err = pick_host_ip(lidar, None, &[(Ipv4Addr::new(10, 0, 0, 1), MASK_24)]).unwrap_err();
        assert!(err.contains("Local IPs found: 10.0.0.1"), "{err}");
        assert!(err.contains("sudo ip addr add 192.168.1.5/24"), "{err}");
        assert!(pick_host_ip(lidar, None, &[])
            .unwrap_err()
            .contains("(none)"));
    }

    #[test]
    fn loopback_resolves_for_the_virtual_device() {
        let loopback = Ipv4Addr::LOCALHOST;
        assert_eq!(resolve_host_ip(loopback, Some("127.0.0.1")), Ok(loopback));
    }
}
