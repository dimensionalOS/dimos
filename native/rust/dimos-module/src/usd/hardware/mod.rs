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

//! What a `hardware` kind module does with its USD, as Python's HardwareModule does: its tf frames and edges, the skeleton check, and the files it provides.

mod assets;
mod files;
mod joints;
mod model;
mod skeleton;

pub use assets::{asset_hash, files_version, is_url};
pub(crate) use assets::{named_assets, normpath, rename_assets};
pub use files::{HardwareFiles, FILES};
pub use model::{Hardware, HardwareUsd, TfEdge};

use std::fmt;

/// What a Git LFS pointer file starts with, where its content was never pulled.
const LFS_POINTER: &[u8] = b"version https://git-lfs.github.com/spec/v1";

/// Why a hardware USD cannot be read, checked or provided; the message says what to change, as Python's ValueError does.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UsdError(pub String);

impl fmt::Display for UsdError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for UsdError {}

impl From<String> for UsdError {
    fn from(message: String) -> Self {
        UsdError(message)
    }
}

pub type Result<T> = std::result::Result<T, UsdError>;

fn error(message: impl Into<String>) -> UsdError {
    UsdError(message.into())
}

/// Any openusd failure as a UsdError saying what was being done.
fn failed<E: fmt::Display>(doing: &'static str) -> impl Fn(E) -> UsdError {
    move |cause| UsdError(format!("{doing}: {cause}"))
}
