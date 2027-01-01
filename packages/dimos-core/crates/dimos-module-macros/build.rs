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

//! Embeds every .lcm file of packages/dimos-core/msgs, since a module's Nix build has no dimos checkout to read them from.

use std::fmt::Write as _;
use std::path::PathBuf;

fn main() {
    let manifest_dir = PathBuf::from(std::env::var("CARGO_MANIFEST_DIR").unwrap());
    let manifest: toml::Table = std::fs::read_to_string(manifest_dir.join("Cargo.toml"))
        .unwrap()
        .parse()
        .unwrap();
    let messages_dir = manifest_dir.join(
        manifest["package"]["metadata"]["dimos"]["messages"]
            .as_str()
            .unwrap(),
    );
    let messages_dir = messages_dir.canonicalize().unwrap_or_else(|error| {
        panic!(
            "{}: {error} (dimos-module-macros reads the dimos messages from <dimos repo>/packages/dimos-core/msgs)",
            messages_dir.display()
        )
    });
    println!("cargo:rerun-if-changed={}", messages_dir.display());
    let mut files = Vec::new();
    for package in std::fs::read_dir(&messages_dir).unwrap() {
        let package = package.unwrap().path();
        for file in std::fs::read_dir(&package).into_iter().flatten() {
            let file = file.unwrap().path();
            if file.extension().is_some_and(|e| e == "lcm") {
                let key = format!(
                    "{}/{}",
                    package.file_name().unwrap().to_str().unwrap(),
                    file.file_stem().unwrap().to_str().unwrap()
                );
                files.push((key, file));
            }
        }
    }
    files.sort();
    let mut all = String::from("const ALL_FILES: &[(&str, &str)] = &[\n");
    for (key, path) in &files {
        writeln!(
            all,
            "    ({key:?}, include_str!({:?})),",
            path.display().to_string()
        )
        .unwrap();
    }
    all += "];\n";
    let out_dir = PathBuf::from(std::env::var("OUT_DIR").unwrap());
    std::fs::write(out_dir.join("all_lcm_files.rs"), all).unwrap();
}
