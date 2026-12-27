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

//! The M20 controller: the dimos module that owns the motor bus, with a built-in replacement for rl_deploy.

#![cfg_attr(
    not(test),
    deny(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::unreachable,
        clippy::todo,
        clippy::unimplemented
    )
)]

pub mod app_commands;
pub mod app_frame;
pub mod app_reports;
pub mod app_server;
pub mod basic_server;
pub mod battery;
#[cfg(feature = "ecan")]
pub mod blackbox;
pub mod commands;
pub mod config;
pub mod dock;
pub mod fill_light;
pub mod frames;
pub mod hardware;
#[cfg(feature = "module")]
pub mod hardware_files;
pub mod joint_zero;
pub mod led;
#[cfg(feature = "module")]
pub mod links;
#[cfg(feature = "module")]
pub mod module;
pub mod operator;
pub mod ort;
pub mod policy;
#[cfg(feature = "module")]
pub mod publish;
pub mod rt;
pub mod runner;
#[cfg(feature = "shadow")]
pub mod shadow;
pub mod state_machine;
pub mod status;
pub mod types;
