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

//! A client of one G1 service (rt/api/<service>/request, response); requests wait until the service is matched.

use std::collections::{HashMap, HashSet};

use rustdds::dds::statusevents::DomainParticipantStatusEvent;
use rustdds::no_key::{DataReaderStream, DataWriter};
use rustdds::{RTPSEntity, GUID};
use tracing::warn;

use crate::dds::Dds;
use crate::wire::{Request, RequestHeader, RequestIdentity, Response, REQUEST_TYPE, RESPONSE_TYPE};

/// A response to a request of this client: its api id, status code and JSON data.
#[derive(Clone, Debug, PartialEq)]
pub struct Reply {
    pub api_id: i64,
    pub code: i32,
    pub data: String,
}

pub struct ServiceClient {
    service: String,
    writer: DataWriter<Request>,
    pub responses: DataReaderStream<Response>,
    next_id: i64,
    pending: HashMap<i64, i64>,
    queued: Vec<Request>,
    // The service's readers matched with this client's writer.
    matched: HashSet<GUID>,
}

impl ServiceClient {
    pub fn open(dds: &Dds, service: &str) -> Result<Self, String> {
        Ok(Self {
            service: service.into(),
            writer: dds.writer(&format!("rt/api/{service}/request"), REQUEST_TYPE)?,
            responses: dds.reader(&format!("rt/api/{service}/response"), RESPONSE_TYPE)?,
            next_id: first_request_id(),
            pending: HashMap::new(),
            queued: Vec::new(),
            matched: HashSet::new(),
        })
    }

    /// Asks `api_id` (answered through `accept`), waiting for the service's reader if it is not matched yet.
    pub fn query(&mut self, api_id: i64, parameter: String) {
        let waiting = self
            .queued
            .iter()
            .any(|queued| queued.header.identity.api_id == api_id && queued.parameter == parameter);
        if waiting {
            return;
        }
        let request = self.request(api_id, parameter, true);
        self.queued.push(request);
        self.flush();
    }

    /// Sends an action to `api_id` now, or drops it while the service is not matched, so it never runs late.
    pub fn command(&mut self, api_id: i64, parameter: String, reply: bool) {
        if self.matched.is_empty() {
            warn!(service = %self.service, api_id, "the service is not up; command dropped");
            return;
        }
        let request = self.request(api_id, parameter, reply);
        self.write(request);
    }

    fn request(&mut self, api_id: i64, parameter: String, reply: bool) -> Request {
        let id = self.next_id;
        self.next_id += 1;
        Request {
            header: RequestHeader {
                identity: RequestIdentity { id, api_id },
                noreply: !reply,
                ..RequestHeader::default()
            },
            parameter,
            binary: Vec::new(),
        }
    }

    fn write(&mut self, request: Request) {
        let identity = request.header.identity;
        let reply = !request.header.noreply;
        match self.writer.write(request, None) {
            Ok(()) if reply => {
                self.pending.insert(identity.id, identity.api_id);
            }
            Ok(()) => {}
            Err(error) => {
                warn!(service = %self.service, api_id = identity.api_id, ?error, "cannot send a request")
            }
        }
    }

    /// Tracks which of the service's readers are matched, and sends what waited for one.
    pub fn on_event(&mut self, event: &DomainParticipantStatusEvent) {
        match event {
            DomainParticipantStatusEvent::RemoteReaderMatched {
                local_writer,
                remote_reader,
            } if *local_writer == self.writer.guid() => {
                self.matched.insert(*remote_reader);
            }
            DomainParticipantStatusEvent::ReaderLost { guid, .. } => {
                self.matched.remove(guid);
            }
            DomainParticipantStatusEvent::ParticipantLost { id, .. } => {
                self.matched.retain(|guid| guid.prefix != *id);
            }
            _ => {}
        }
        self.flush();
    }

    fn flush(&mut self) {
        if self.queued.is_empty() || self.matched.is_empty() {
            return;
        }
        for request in std::mem::take(&mut self.queued) {
            self.write(request);
        }
    }

    /// The reply to one of this client's requests, or None for another client's response.
    pub fn accept(&mut self, response: Response) -> Option<Reply> {
        let identity = response.header.identity;
        let api_id = self.pending.remove(&identity.id)?;
        if api_id != identity.api_id {
            warn!(service = %self.service, sent = api_id, answered = identity.api_id, "a reply names another api");
            return None;
        }
        Some(Reply {
            api_id,
            code: response.header.code,
            data: response.data,
        })
    }
}

/// Ids distinct from another client's, as Unitree's clients start theirs from a clock too.
fn first_request_id() -> i64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|since| since.as_nanos() as i64)
        .unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::ResponseHeader;

    fn response(id: i64, api_id: i64) -> Response {
        Response {
            header: ResponseHeader {
                identity: RequestIdentity { id, api_id },
                code: 0,
            },
            data: "{}".into(),
            binary: Vec::new(),
        }
    }

    #[test]
    fn commands_are_dropped_while_the_service_is_down() {
        let dds = Dds::open(232).unwrap();
        let mut client = ServiceClient::open(&dds, "test_service").unwrap();
        client.command(7105, "{}".into(), false);
        assert!(client.queued.is_empty() && client.pending.is_empty());
    }

    #[test]
    fn accepts_only_its_own_replies_once() {
        let dds = Dds::open(232).unwrap();
        let mut client = ServiceClient::open(&dds, "test_service").unwrap();
        client.query(7001, "{}".into());
        let id = client.next_id - 1;
        // no service is up, so the query waits rather than being lost
        assert_eq!(client.queued.len(), 1);
        // asking again while it waits does not queue a second copy
        client.query(7001, "{}".into());
        assert_eq!(client.queued.len(), 1);
        client.pending.insert(id, 7001);
        assert_eq!(client.accept(response(id + 100, 7001)), None);
        assert_eq!(
            client.accept(response(id, 7001)).map(|reply| reply.api_id),
            Some(7001)
        );
        assert_eq!(client.accept(response(id, 7001)), None);
    }
}
