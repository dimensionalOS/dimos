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

// #[derive(Module)] and messages! emit ::dimos_module paths, which must resolve in here too.
extern crate self as dimos_module;

pub mod lcm;
pub mod log;
pub mod module;
pub mod pointcloud;
pub mod rpc;
pub mod tf;
pub mod time;
pub mod transport;
pub mod workers;
pub mod zenoh;

pub use dimos_module_macros::{messages, native_config, rpc_methods, Module};
pub use lcm::LcmTransport;
pub use module::{
    run, run_until, Builder, Input, Io, Module, ModuleConfig, ModuleTrait, NativeConfig, NoConfig,
    Output, TraitRuntime, TraitStart,
};
pub use rpc::{RpcAddress, RpcError, RpcInbox, RpcWire};
pub use tf::{Frames, Lookup, Tf, Transform};
pub use transport::Transport;
pub use workers::worker_pool;
pub use zenoh::ZenohTransport;

pub use nalgebra;
// The launch line a module trait reads, as `ModuleTrait::from_launch` takes it.
pub use serde_json;

// `lcm_msgs`: the messages dimos-module's APIs take (tf, point clouds, joint states, stamps, hardware file requests); module crates re-export these.
dimos_module_macros::__dimos_module_messages!(
    sensor_msgs::JointState,
    sensor_msgs::PointCloud2,
    std_msgs::String,
    std_msgs::Time,
    tf2_msgs::TFMessage
);

/// For code `messages!` generates.
#[doc(hidden)]
pub mod __private {
    pub use byteorder;
}

pub use lcm::LcmOptions;

/// Run module `M` over the transport named by the `DIMOS_TRANSPORT` env var.
///
/// Every transport is compiled in, so one binary follows whichever transport the
/// coordinator picks at runtime. The coordinator always sets the variable, so an
/// unset or unknown value is an error.
pub async fn run_with_transport<M: Module>() {
    crate::module::init_tracing();
    // Check the transport first so a missing variable fails loudly instead of
    // blocking on stdin.
    let use_zenoh = match std::env::var("DIMOS_TRANSPORT").as_deref() {
        Ok("lcm") => false,
        Ok("zenoh") => true,
        other => panic!("DIMOS_TRANSPORT must be 'lcm' or 'zenoh', got {other:?}"),
    };
    let launch = match crate::module::read_launch_config().await {
        Ok(launch) => launch,
        Err(e) => {
            tracing::error!("failed to read the launch config from stdin: {e}");
            std::process::exit(1);
        }
    };
    if use_zenoh {
        let transport = ZenohTransport::from_launch(&launch)
            .await
            .expect("failed to create zenoh transport");
        run::<M, _>(transport, launch).await
    } else {
        let transport = LcmTransport::new()
            .await
            .expect("failed to create lcm transport");
        run::<M, _>(transport, launch).await
    }
}
