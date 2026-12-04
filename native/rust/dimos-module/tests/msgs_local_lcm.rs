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

//! `messages!` with a crate's own .lcm files, as an out-of-tree module would define them.

dimos_module::messages!(
    dir = "../../../dimos/messages",
    "tests/fixtures/my_robot_msgs/Route.lcm",
    "tests/fixtures/my_robot_msgs/Waypoint.lcm"
);

use crate::lcm_msgs::my_robot_msgs::{Route, Waypoint};

// From lcm-gen --python on the same fixtures (with dimos/messages' Header, Time, Pose, Point, Quaternion).
const PYTHON_WAYPOINT_FINGERPRINT: u64 = 0xd0e6035366d98aa7;
const PYTHON_ROUTE_FINGERPRINT: u64 = 0x39456ef5cd7e7ff3;
// Python's Route(name="loop", waypoints=[Waypoint(header.frame_id="map", pose.orientation.w=1, tolerance=0.25)]).encode().
const PYTHON_ROUTE_BYTES: &str = "39456ef5cd7e7ff30000000000000000000000000000000100000000056c6f6f700000000001000000000000000000000000000000046d6170000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000003ff00000000000003fd0000000000000";

fn route() -> Route {
    let mut waypoint = Waypoint {
        tolerance: 0.25,
        ..Default::default()
    };
    waypoint.header.frame_id = "map".into();
    waypoint.pose.orientation.w = 1.0;
    Route {
        name: "loop".into(),
        waypoints: vec![waypoint],
        ..Default::default()
    }
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

#[test]
fn local_messages_fingerprint_like_lcm_gen() {
    let waypoint = Waypoint::default().encode();
    assert_eq!(
        u64::from_be_bytes(waypoint[..8].try_into().unwrap()),
        PYTHON_WAYPOINT_FINGERPRINT
    );
    let route = route().encode();
    assert_eq!(
        u64::from_be_bytes(route[..8].try_into().unwrap()),
        PYTHON_ROUTE_FINGERPRINT
    );
}

#[test]
fn local_messages_encode_like_python() {
    assert_eq!(hex(&route().encode()), PYTHON_ROUTE_BYTES);
}

#[test]
fn local_messages_round_trip() {
    let original = route();
    assert_eq!(Route::decode(&original.encode()).unwrap(), original);
}

#[test]
fn dimos_types_they_include_land_in_their_own_packages() {
    let header: crate::lcm_msgs::std_msgs::Header = route().waypoints[0].header.clone();
    assert_eq!(header.frame_id, "map");
    let _pose: crate::lcm_msgs::geometry_msgs::Pose = Waypoint::default().pose;
}
