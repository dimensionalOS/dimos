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

//! A rustdds participant on the G1's domain, with readers and writers QoS-compatible with Unitree's CycloneDDS defaults.

use rustdds::no_key::{DataReaderStream, DataWriter};
use rustdds::policy::{History, Reliability};
use rustdds::*;
use serde::de::DeserializeOwned;
use serde::Serialize;

pub struct Dds {
    participant: DomainParticipant,
    publisher: Publisher,
    subscriber: Subscriber,
}

// At 500 Hz only the newest sample matters, and a write must never stall the control loop.
const NEWEST_ONLY: History = History::KeepLast { depth: 1 };

fn qos(reliability: Reliability, history: History) -> QosPolicies {
    QosPolicyBuilder::new()
        .reliability(reliability)
        .history(history)
        .build()
}

// Unitree's writers are reliable and its readers best effort; these match both.
fn writer_qos(history: History) -> QosPolicies {
    qos(
        Reliability::Reliable {
            max_blocking_time: rustdds::Duration::ZERO,
        },
        history,
    )
}

fn reader_qos() -> QosPolicies {
    qos(Reliability::BestEffort, NEWEST_ONLY)
}

impl Dds {
    pub fn open(domain_id: u16) -> Result<Self, String> {
        let participant =
            DomainParticipant::new(domain_id).map_err(|e| format!("participant: {e:?}"))?;
        let publisher = participant
            .create_publisher(&writer_qos(NEWEST_ONLY))
            .map_err(|e| format!("publisher: {e:?}"))?;
        let subscriber = participant
            .create_subscriber(&reader_qos())
            .map_err(|e| format!("subscriber: {e:?}"))?;
        Ok(Self {
            participant,
            publisher,
            subscriber,
        })
    }

    /// The participant, whose status_listener() reports discovery and matching.
    pub fn participant(&self) -> &DomainParticipant {
        &self.participant
    }

    fn topic(&self, name: &str, type_name: &str) -> Result<Topic, String> {
        self.participant
            .create_topic(
                name.into(),
                type_name.into(),
                &writer_qos(NEWEST_ONLY),
                TopicKind::NoKey,
            )
            .map_err(|e| format!("topic {name}: {e:?}"))
    }

    /// A writer that keeps only its newest sample, for streams like rt/lowcmd.
    pub fn writer<T: Serialize>(
        &self,
        name: &str,
        type_name: &str,
    ) -> Result<DataWriter<T>, String> {
        self.writer_with(name, type_name, NEWEST_ONLY)
    }

    /// A writer that keeps every sample until it is acknowledged, so requests sent back to back are all delivered.
    pub fn request_writer<T: Serialize>(
        &self,
        name: &str,
        type_name: &str,
    ) -> Result<DataWriter<T>, String> {
        self.writer_with(name, type_name, History::KeepAll)
    }

    fn writer_with<T: Serialize>(
        &self,
        name: &str,
        type_name: &str,
        history: History,
    ) -> Result<DataWriter<T>, String> {
        let topic = self.topic(name, type_name)?;
        self.publisher
            .create_datawriter_no_key_cdr::<T>(&topic, Some(writer_qos(history)))
            .map_err(|e| format!("{name} writer: {e:?}"))
    }

    pub fn reader<T: DeserializeOwned + 'static>(
        &self,
        name: &str,
        type_name: &str,
    ) -> Result<DataReaderStream<T>, String> {
        let topic = self.topic(name, type_name)?;
        Ok(self
            .subscriber
            .create_datareader_no_key_cdr::<T>(&topic, Some(reader_qos()))
            .map_err(|e| format!("{name} reader: {e:?}"))?
            .async_sample_stream())
    }
}
