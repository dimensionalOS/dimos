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

//! Reads a message's capture stamp straight from its LCM bytes, without decoding the message.

// stamp_offset: where each type in packages/dimos-core/msgs keeps its stamp, by the fingerprint its payloads start with.
use std::time::Duration;

dimos_module_macros::stamp_offsets!();

/// Capture time in the active domain. Zero is a valid simulation stamp.
pub(crate) fn read(payload: &[u8], simulated: bool) -> Option<u64> {
    let (fingerprint, _) = payload.split_first_chunk::<{ std::mem::size_of::<u64>() }>()?;
    let fingerprint = u64::from_be_bytes(*fingerprint);
    if starts_with_sample_header(fingerprint) {
        if !simulated {
            return None;
        }
        // LCM string length includes the trailing NUL. Skip clock_id and epoch.
        let len = usize::try_from(int32_at(payload, 8)?).ok()?;
        let at = 12 + len + 8;
        let ns = i64::from_be_bytes(payload.get(at..at + 8)?.try_into().ok()?);
        return u64::try_from(ns).ok();
    }
    let at = stamp_offset(fingerprint)?;
    if let Some(count) = at.count {
        if int32_at(payload, count)? <= 0 {
            return None;
        }
    }
    let sec = u64::try_from(int32_at(payload, at.seconds)?).ok()?;
    let nsec = u32::try_from(int32_at(payload, at.seconds + std::mem::size_of::<i32>())?).ok()?;
    if (sec == 0 && !simulated) || nsec >= 1_000_000_000 {
        return None;
    }
    u64::try_from(Duration::new(sec, nsec).as_nanos()).ok()
}

fn int32_at(payload: &[u8], offset: usize) -> Option<i32> {
    let bytes = payload.get(offset..offset + std::mem::size_of::<i32>())?;
    Some(i32::from_be_bytes(bytes.try_into().ok()?))
}

#[cfg(test)]
mod tests {
    use dimos_module::lcm_msgs::{geometry_msgs, nav_msgs, sensor_msgs, std_msgs, tf2_msgs};

    use super::*;

    const SEC: i32 = 1_800_000_000;
    const NSEC: i32 = 250_000_000;
    const STAMP_NS: u64 = Duration::new(SEC as u64, NSEC as u32).as_nanos() as u64;

    fn header(sec: i32) -> std_msgs::Header {
        std_msgs::Header {
            stamp: std_msgs::Time { sec, nsec: NSEC },
            ..Default::default()
        }
    }

    #[test]
    fn reads_a_set_stamp_and_nothing_else() {
        let image = |sec| sensor_msgs::Image {
            header: header(sec),
            data: vec![5],
            ..Default::default()
        };
        assert_eq!(read(&image(SEC).encode(), false), Some(STAMP_NS));
        assert_eq!(read(&image(0).encode(), false), None);

        // A TFMessage's stamp is in its first transform, when it has one.
        let transform = geometry_msgs::TransformStamped {
            header: header(SEC),
            ..Default::default()
        };
        let tf = |transforms| tf2_msgs::TFMessage { transforms }.encode();
        assert_eq!(read(&tf(vec![transform]), false), Some(STAMP_NS));
        assert_eq!(read(&tf(vec![]), false), None);

        assert_eq!(
            read(&std_msgs::String { data: "a".into() }.encode(), false),
            None
        );
    }

    #[test]
    fn simulated_measurements_keep_zero_and_subsecond_stamps() {
        use dimos_module::lcm_msgs::{common_msgs, control_msgs, world_msgs};
        for ns in [0, 20_000_000] {
            let header = common_msgs::SampleHeader {
                clock_id: "physics".into(),
                time_ns: ns,
                ..Default::default()
            };
            let state = world_msgs::WorldState {
                header: header.clone(),
                acquired_at_wall_ns: 1_800_000_000_000_000_000,
                ..Default::default()
            };
            let command = control_msgs::ActionCommand {
                header: header.clone(),
                ..Default::default()
            };
            let mut imu = sensor_msgs::Imu::default();
            imu.header.stamp.nsec = ns as i32;
            for payload in [
                header.encode(),
                state.encode(),
                command.encode(),
                imu.encode(),
            ] {
                assert_eq!(read(&payload, true), Some(ns as u64));
                assert_eq!(read(&payload, false), None);
                assert_eq!(read(&payload[..10], true), None);
            }
        }
    }

    #[test]
    fn a_class_that_encodes_another_type_has_that_type_s_stamp() {
        // LineSegments3D publishes Path bytes under its own name, and the bytes say which layout they are.
        let path = nav_msgs::Path {
            header: header(SEC),
            ..Default::default()
        };
        assert_eq!(read(&path.encode(), false), Some(STAMP_NS));
    }
}
