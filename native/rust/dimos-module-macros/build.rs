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

//! Embeds the .lcm files of dimos-module's own messages, since a module's Nix build has no dimos checkout to read them from.

use std::fmt::Write as _;
use std::path::PathBuf;

/// DIMOS_MODULE_MESSAGES in src/messages.rs and every type they include; a test checks the two agree.
const DIMOS_MODULE_FILES: &[&str] = &[
    "geometry_msgs/Quaternion",
    "geometry_msgs/Transform",
    "geometry_msgs/TransformStamped",
    "geometry_msgs/Vector3",
    "sensor_msgs/PointCloud2",
    "sensor_msgs/PointField",
    "std_msgs/Header",
    "std_msgs/Time",
    "tf2_msgs/TFMessage",
];

fn main() {
    let manifest_dir = PathBuf::from(std::env::var("CARGO_MANIFEST_DIR").unwrap());
    let messages_dir = manifest_dir.join("../../../dimos/messages");
    let mut out = String::from("const DIMOS_MODULE_FILES: &[(&str, &str)] = &[\n");
    for key in DIMOS_MODULE_FILES {
        let path = messages_dir.join(format!("{key}.lcm"));
        let path = path.canonicalize().unwrap_or_else(|_| {
            panic!(
                "{} not found (dimos-module-macros reads dimos-module's messages from <dimos repo>/dimos/messages)",
                path.display()
            )
        });
        println!("cargo:rerun-if-changed={}", path.display());
        writeln!(
            out,
            "    ({key:?}, include_str!({:?})),",
            path.display().to_string()
        )
        .unwrap();
    }
    out += "];\n";
    let out_path = PathBuf::from(std::env::var("OUT_DIR").unwrap()).join("lcm_files.rs");
    std::fs::write(out_path, out).unwrap();
}
