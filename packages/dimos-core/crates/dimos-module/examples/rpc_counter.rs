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

//! A module with rpcs and start/stop hooks, driven from python by `dimos/core/test_native_rpc_e2e.py`.

use dimos_module::{native_config, rpc_methods, Module, RpcInbox};

#[native_config]
struct Config {
    stop_marker: String,
    fail_start: bool,
}

#[derive(Module)]
struct Counter {
    #[clock]
    clock: dimos_module::time::Clock,
    #[config]
    config: Config,
    #[rpc]
    rpc: RpcInbox,
    count: f64,
    is_started: bool,
}

#[rpc_methods]
impl Counter {
    async fn start(&mut self) -> Result<(), String> {
        if self.config.fail_start {
            return Err("refusing to start".into());
        }
        self.is_started = true;
        Ok(())
    }

    async fn stop(&mut self) -> Result<(), String> {
        std::fs::write(
            &self.config.stop_marker,
            format!("stopped at {}", self.count),
        )
        .map_err(|e| e.to_string())
    }

    async fn add(&mut self, amount: f64) -> Result<f64, String> {
        self.count += amount;
        Ok(self.count)
    }

    fn describe(&self, label: String, digits: usize) -> Result<String, String> {
        Ok(format!("{label}={:.digits$}", self.count))
    }

    fn fail(&self, message: String) -> Result<(), String> {
        Err(message)
    }

    fn clock_ns(&self) -> Result<i64, String> {
        Ok(if self.clock.ready() {
            self.clock.time_ns()
        } else {
            -1
        })
    }

    fn started(&self) -> Result<bool, String> {
        Ok(self.is_started)
    }
}

#[tokio::main]
async fn main() {
    dimos_module::run_with_transport::<Counter>().await;
}
