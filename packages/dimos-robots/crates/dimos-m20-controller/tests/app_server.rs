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

//! The vendor app server on loopback with a fake app over UDP and TCP.

mod common;

use std::io::{Read, Write};
use std::net::{TcpStream, UdpSocket};
use std::sync::Arc;

use m20_controller::app_commands::{error, Links};
use m20_controller::app_frame::{decode_datagram, Frame, Stream};
use m20_controller::app_reports::{RobotView, Snapshots};
use m20_controller::app_server::AppServer;
use m20_controller::config::AppServerConfig;
use m20_controller::operator::Operator;
use m20_controller::types::Target;
use serde_json::Value;

/// The TOML's server on loopback, on ports the OS picks; the test gives it the 1 kHz loop's ticks.
fn server() -> (AppServer, Arc<Operator>, AppServerConfig, Arc<Snapshots>) {
    let mut cfg = common::config().app_server;
    cfg.bind = "127.0.0.1".into();
    cfg.udp_port = 0;
    cfg.tcp_port = 0;
    let operator = Arc::new(Operator::default());
    let snapshots = Arc::new(Snapshots::default());
    let links = Links {
        operator: operator.clone(),
        usage: Arc::default(),
        dock: Arc::default(),
        snapshots: snapshots.clone(),
        velocity_limits: [2.0, 1.0, 2.0],
        joint_zero: Arc::default(),
        fill_light: Arc::default(),
    };
    let server = AppServer::start(&cfg, links).unwrap();
    (server, operator, cfg, snapshots)
}

/// m20tool's commandFrame: the JSON with the float fields written with a decimal point.
fn command(kind: i64, command: i64, items: &str, id: u16) -> Vec<u8> {
    let json = format!(
        r#"{{"PatrolDevice":{{"Type":{kind},"Command":{command},"Time":"2026-11-25 10:00:00","Items":{items}}}}}"#
    );
    Frame::json(id, json).encode()
}

fn device(frame: &Frame) -> Value {
    serde_json::from_slice::<Value>(&frame.payload).unwrap()["PatrolDevice"].clone()
}

fn recv(sock: &UdpSocket) -> Frame {
    let mut buf = vec![0u8; 65536];
    loop {
        let n = sock.recv(&mut buf).unwrap();
        if let Some(f) = decode_datagram(&buf[..n]) {
            return f;
        }
    }
}

/// A heartbeat, once its reply is back (the server reads a socket's datagrams in order, so all before it are handled).
fn heartbeat(sock: &UdpSocket, id: u16) -> Frame {
    sock.send(&command(100, 100, "{}", id)).unwrap();
    loop {
        let f = recv(sock);
        if f.message_id == id {
            return f;
        }
    }
}

/// One tick of the loop, once the server has handled it: the frames `watcher` got up to that tick's motion report.
fn tick(snapshots: &Snapshots, watcher: &UdpSocket) -> Vec<Frame> {
    snapshots.offer_robot(RobotView::default());
    let mut frames = Vec::new();
    loop {
        let f = recv(watcher);
        let motion = f.message_id == 0 && device(&f)["Command"] == 4;
        frames.push(f);
        if motion {
            return frames;
        }
    }
}

#[test]
fn a_udp_client_s_heartbeat_gets_reports_until_it_stops() {
    let (srv, operator, cfg, snapshots) = server();
    let app = UdpSocket::bind("127.0.0.1:0").unwrap();
    app.connect(srv.udp_addr).unwrap();
    let reply = heartbeat(&app, 9);
    let d = device(&reply);
    assert_eq!(
        (d["Type"].as_i64(), d["Command"].as_i64()),
        (Some(100), Some(100))
    );
    assert_eq!(d["Items"]["ErrorCode"], 0);
    assert_eq!(reply.message_id, 9);
    // the motion report each tick, the basic one every slow_report_every-th
    let first = tick(&snapshots, &app);
    let motion = first.last().unwrap();
    // pushed reports carry message id 0 and the heartbeat's header bytes
    assert_eq!(
        (motion.message_id, motion.from_type, motion.format),
        (0, 1, 1)
    );
    assert!(device(motion)["Items"]["MotionStatus"].is_object());
    let mut reports = first;
    for _ in 1..=cfg.slow_report_every {
        reports.extend(tick(&snapshots, &app));
    }
    let basic = reports
        .iter()
        .find(|f| device(f)["Command"] == 6)
        .expect("no basic report in slow_report_every ticks");
    assert!(device(basic)["Items"]["BasicStatus"].is_object());
    // a Steer reaches the operator (normalized, as the app's joystick), taken without a reply
    app.send(&command(
        2,
        21,
        r#"{"X":0.5,"Y":0.0,"Z":0.0,"Roll":0.0,"Pitch":0.0,"Yaw":-0.25}"#,
        10,
    ))
    .unwrap();
    heartbeat(&app, 11);
    let c = operator
        .take()
        .expect("the steer never reached the operator");
    assert_eq!((c.velocity, c.steer), (Some([0.5, 0.0, -0.25]), true));
    // kept by a heartbeat each tick across two checks
    let watcher = UdpSocket::bind("127.0.0.1:0").unwrap();
    watcher.connect(srv.udp_addr).unwrap();
    for _ in 0..2 * cfg.heartbeat_check_every {
        heartbeat(&app, 11);
        heartbeat(&watcher, 12);
        tick(&snapshots, &watcher);
    }
    assert_eq!(srv.clients.live().len(), 2, "kept by its heartbeats");
    // silent past two heartbeat checks (the watcher's heartbeats keep it): dropped
    let app_addr = app.local_addr().unwrap();
    for _ in 0..2 * cfg.heartbeat_check_every {
        heartbeat(&watcher, 12);
        tick(&snapshots, &watcher);
    }
    assert_eq!(
        srv.clients.live(),
        [watcher.local_addr().unwrap()],
        "a silent client was never dropped"
    );
    assert!(!srv.clients.live().contains(&app_addr));
    // no more reports: once the watcher has the next tick's, the app has every report it will ever get
    heartbeat(&watcher, 12);
    tick(&snapshots, &watcher);
    app.set_nonblocking(true).unwrap();
    let mut buf = vec![0u8; 65536];
    while app.recv(&mut buf).is_ok() {}
    heartbeat(&watcher, 12);
    tick(&snapshots, &watcher);
    assert!(app.recv(&mut buf).is_err(), "a report after the drop");
    srv.stop();
}

#[test]
fn a_tcp_client_s_split_and_merged_frames_are_answered_on_its_stream() {
    let (srv, operator, _, _snapshots) = server();
    let mut app = TcpStream::connect(srv.tcp_addr).unwrap();
    app.set_nodelay(true).unwrap();
    let mut wire = command(100, 100, "{}", 1);
    wire.extend(command(2, 22, r#"{"MotionParam":1}"#, 2));
    wire.extend(command(2, 23, r#"{"GaitParam":8194}"#, 3));
    let (a, b) = wire.split_at(20);
    // two writes, the first ending inside a frame
    app.write_all(a).unwrap();
    app.write_all(b).unwrap();
    let mut stream = Stream::default();
    let mut replies = Vec::new();
    let mut buf = vec![0u8; 65536];
    while replies.len() < 3 {
        let n = app.read(&mut buf).unwrap();
        assert!(n > 0, "the server closed before answering");
        let frames = stream.push(&buf[..n]);
        replies.extend(
            frames
                .into_iter()
                .filter(|f| (1..=3).contains(&f.message_id)),
        );
    }
    let codes: Vec<_> = replies
        .iter()
        .map(|f| {
            (
                f.message_id,
                device(f)["Items"]["ErrorCode"].as_i64().unwrap(),
            )
        })
        .collect();
    // the Extre jump (0x2002) needs the authorization code basic_server matches; the M20's is empty
    assert_eq!(codes, [(1, 0), (2, 0), (3, error::NO_PERMISSION as i64)]);
    assert_eq!(operator.take().unwrap().target, Target::Stand);
    assert_eq!(srv.clients.live().len(), 1);
    srv.stop();
}
