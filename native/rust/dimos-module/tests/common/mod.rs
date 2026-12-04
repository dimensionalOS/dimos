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

//! What the tests share: a hardware USD served as a HardwareModule would, standing in for one.

use dimos_module::usd::{layers, ComposeError};

/// A raw hardware USD as a HardwareModule serves it (hardware_module.py `_hardware_files`): frame names for its `mounts` (`(prim path without '/', mount name)`, the mount's tf frame being `<namespace>/<mount name>`) on its default prim, then every root prim under `/<namespace>`.
pub fn served_usd(
    raw: &[u8],
    namespace: &str,
    mounts: &[(&str, &str)],
) -> Result<String, ComposeError> {
    let frames: Vec<(String, String)> = mounts
        .iter()
        .map(|(prim, name)| {
            (
                prim.to_string(),
                if namespace.is_empty() {
                    name.to_string()
                } else {
                    format!("{namespace}/{name}")
                },
            )
        })
        .collect();
    let named: Vec<(&str, &str)> = frames
        .iter()
        .map(|(prim, frame)| (prim.as_str(), frame.as_str()))
        .collect();
    let layer = layers::with_frame_names(&layers::parse(raw, namespace)?, namespace, &named)?;
    layers::export(&layers::under_namespace(&layer, namespace)?)
}
