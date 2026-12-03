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

//! Embeds dimos/messages/*/*.lcm, since Nix builds a module crate where this checkout no longer exists.

use std::fmt::Write as _;
use std::path::PathBuf;

fn main() {
    let manifest_dir = PathBuf::from(std::env::var("CARGO_MANIFEST_DIR").unwrap());
    let messages_dir = manifest_dir.join("../../../dimos/messages");
    let messages_dir = messages_dir.canonicalize().unwrap_or_else(|_| {
        panic!(
            "dimos message definitions not found at {} (dimos-module-macros reads them from <dimos repo>/dimos/messages)",
            messages_dir.display()
        )
    });
    println!("cargo:rerun-if-changed={}", messages_dir.display());

    let mut files = Vec::new();
    for package in std::fs::read_dir(&messages_dir).unwrap() {
        let package = package.unwrap().path();
        if !package.is_dir() {
            continue;
        }
        for file in std::fs::read_dir(&package).unwrap() {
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

    let mut out = format!(
        "const MESSAGES_DIR: &str = {:?};\n",
        messages_dir.display().to_string()
    );
    out += "const LCM_FILES: &[(&str, &str)] = &[\n";
    for (key, path) in &files {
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
