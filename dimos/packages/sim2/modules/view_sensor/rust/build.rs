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

fn main() {
    // EMBREE_DIR is the Embree 4 install (crate.nix sets it to nixpkgs' embree).
    println!("cargo:rerun-if-env-changed=EMBREE_DIR");
    if let Ok(dir) = std::env::var("EMBREE_DIR") {
        println!("cargo:rustc-link-search=native={dir}/lib");
        // The extension loads from wherever Python finds it, so it carries Embree's path.
        println!("cargo:rustc-link-arg=-Wl,-rpath,{dir}/lib");
    }
    println!("cargo:rustc-link-lib=dylib=embree4");
    // An extension module leaves libpython's symbols to the interpreter that loads it (macOS needs telling).
    #[cfg(feature = "python")]
    pyo3_build_config::add_extension_module_link_args();
}
