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

//! A module whose only interface is rpcs, driven from python by `dimos/core/test_native_rpc_e2e.py`.

use dimos_module::{rpc_methods, Module, RpcInbox};

#[derive(Module)]
#[module(name = "counter")]
struct Counter {
    #[rpc]
    rpc: RpcInbox,
    count: f64,
}

#[rpc_methods]
impl Counter {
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
}

#[tokio::main]
async fn main() {
    dimos_module::run_with_transport::<Counter>().await;
}
