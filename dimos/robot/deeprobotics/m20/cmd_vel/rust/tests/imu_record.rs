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

//! m20_imu_record against a stand-in for yesense: a reliable rt/IMU_DATA writer (as the vendor's) on this machine
//! publishes samples; the recorder's lines carry each one bit for bit. Both sides wait for discovery to match them,
//! then each sample is written once the previous one's line is out.

use std::io::{BufRead, BufReader};
use std::process::Stdio;

use dimos_m20_cmd_vel::wire::{Header, ImuData};
use futures::StreamExt;
use rustdds::policy::{Durability, History, Reliability};
use rustdds::*;

fn sample(k: u32) -> ImuData {
    let f = |a: f32| a + k as f32 * 1e-3;
    ImuData {
        header: Header {
            frame_id: 0,
            // nsec stays below a second (k * 5 ms overflowed u32)
            sec: 1_795_470_600 + k as i32,
            nsec: (k % 200) * 5_000_000,
        },
        roll: f(-1.698143),
        pitch: f(-0.576693),
        yaw: f(-8.955583),
        omega_x: f(0.002021),
        omega_y: f(0.000316),
        omega_z: f(0.004633),
        acc_x: f(0.096795),
        acc_y: f(-0.293907),
        acc_z: f(9.834623),
    }
}

#[test]
fn records_every_sample_bit_for_bit() {
    // a domain of its own, so nothing else on the network is seen
    let domain = 77;
    // lines go to the pipe as they come, so each sample is checked the moment it is recorded
    let mut recorder = std::process::Command::new(env!("CARGO_BIN_EXE_m20_imu_record"))
        .args([
            "--out",
            "/dev/stdout",
            "--seconds",
            "3600",
            "--domain",
            "77",
            "--flush-every",
            "1",
        ])
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let mut lines = BufReader::new(recorder.stdout.take().unwrap()).lines();
    let mut log = BufReader::new(recorder.stderr.take().unwrap()).lines();
    let qos = QosPolicyBuilder::new()
        .reliability(Reliability::Reliable {
            max_blocking_time: rustdds::Duration::from_millis(100),
        })
        .durability(Durability::Volatile)
        .history(History::KeepLast { depth: 1 })
        .build();
    let participant = DomainParticipant::new(domain).unwrap();
    let topic = participant
        .create_topic(
            "rt/IMU_DATA".into(),
            "drdds::msg::dds_::ImuData_".into(),
            &qos,
            TopicKind::NoKey,
        )
        .unwrap();
    let writer = participant
        .create_publisher(&qos)
        .unwrap()
        .create_datawriter_no_key_cdr::<ImuData>(&topic, None)
        .unwrap();
    // the writer has found the recorder's reader, and the reader the writer (it says so)
    futures::executor::block_on(async {
        let mut events = writer.as_async_status_stream();
        while let Some(event) = events.next().await {
            if matches!(event, DataWriterStatus::PublicationMatched { .. }) {
                break;
            }
        }
    });
    loop {
        let line = log
            .next()
            .expect("recorder exited before matching")
            .unwrap();
        if line.starts_with("matched") {
            break;
        }
    }
    for k in 0..200 {
        writer.write(sample(k), None).unwrap();
        let line = lines.next().expect("recorder exited").unwrap();
        let v: Vec<&str> = line.split(' ').collect();
        assert_eq!(v.len(), 13, "{line}");
        let want = sample(k);
        assert_eq!(v[2].parse::<i32>().unwrap(), want.header.sec, "{line}");
        assert_eq!(v[3].parse::<u32>().unwrap(), want.header.nsec, "{line}");
        let got: Vec<f32> = v[4..].iter().map(|x| x.parse().unwrap()).collect();
        let exp = [
            want.roll,
            want.pitch,
            want.yaw,
            want.omega_x,
            want.omega_y,
            want.omega_z,
            want.acc_x,
            want.acc_y,
            want.acc_z,
        ];
        for (a, b) in got.iter().zip(exp) {
            assert_eq!(a.to_bits(), b.to_bits(), "{line}");
        }
    }
    // stopped as record.sh stops it (SIGTERM)
    let killed = std::process::Command::new("kill")
        .args(["-TERM", &recorder.id().to_string()])
        .status()
        .unwrap();
    assert!(killed.success());
    assert!(recorder.wait().unwrap().success());
    assert!(lines.next().is_none(), "a line nobody wrote");
}
