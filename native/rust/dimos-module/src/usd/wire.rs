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

//! The hardware_file streams as dimos carries them: their channels, the `std_msgs.String` request, the `files.File` reply.

/// The uri a HardwareModule serves its USD as, and announces unprompted once it can answer (dimos/hardware/hardware_files.py).
pub const HARDWARE_USD: &str = "root.usda";
/// The stream a HardwareModule reads file requests (a `std_msgs.String` uri) on.
pub const REQUEST_STREAM: &str = "hardware_file_request";
/// The stream a HardwareModule publishes files (and its announcement) on.
pub const RESPONSE_STREAM: &str = "hardware_file_response";
/// The request stream's message name.
pub const REQUEST_MSG: &str = "std_msgs.String";
/// The response stream's message name.
pub const RESPONSE_MSG: &str = "files.File";
/// Where `<namespace>/` goes in a channel template (nothing at the top level).
pub const NAMESPACE_PLACEHOLDER: &str = "{namespace}";

/// The dimos topic of `stream` for the module in `namespace`: `/<namespace>/<stream>`, or `/<stream>` at the top level.
pub fn topic(namespace: &str, stream: &str) -> String {
    if namespace.is_empty() {
        format!("/{stream}")
    } else {
        format!("/{namespace}/{stream}")
    }
}

/// The request and response channels of every namespace, as templates holding [`NAMESPACE_PLACEHOLDER`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HardwareFileChannels {
    pub request: String,
    pub response: String,
}

impl HardwareFileChannels {
    /// LCM channels: `/<namespace>/<stream>#<msg_name>`.
    pub fn lcm() -> Self {
        let channel =
            |stream: &str, msg_name: &str| format!("/{NAMESPACE_PLACEHOLDER}{stream}#{msg_name}");
        Self {
            request: channel(REQUEST_STREAM, REQUEST_MSG),
            response: channel(RESPONSE_STREAM, RESPONSE_MSG),
        }
    }

    /// Zenoh keys under `key_prefix` (`dimos/` or `dimos-domains/<domain>/`): `<prefix><namespace>/<stream>/<msg_name>`.
    pub fn zenoh(key_prefix: &str) -> Option<Self> {
        if !(key_prefix.is_empty() || key_prefix.ends_with('/')) {
            return None;
        }
        let channel = |stream: &str, msg_name: &str| {
            format!("{key_prefix}{NAMESPACE_PLACEHOLDER}{stream}/{msg_name}")
        };
        Some(Self {
            request: channel(REQUEST_STREAM, REQUEST_MSG),
            response: channel(RESPONSE_STREAM, RESPONSE_MSG),
        })
    }

    /// The channel `namespace`'s module reads file requests on.
    pub fn request_channel(&self, namespace: &str) -> String {
        fill(&self.request, namespace)
    }

    /// The channel `namespace`'s module publishes files (and announcements) on.
    pub fn response_channel(&self, namespace: &str) -> String {
        fill(&self.response, namespace)
    }
}

fn fill(template: &str, namespace: &str) -> String {
    let prefix = if namespace.is_empty() {
        String::new()
    } else {
        format!("{namespace}/")
    };
    template.replace(NAMESPACE_PLACEHOLDER, &prefix)
}

/// A request for `uri`, as dimos encodes a `std_msgs.String`.
pub fn encode_request(uri: &str) -> Vec<u8> {
    lcm_msgs::std_msgs::String {
        data: uri.to_string(),
    }
    .encode()
}

/// The uri a request asks for, or None when the bytes are not a `std_msgs.String`.
pub fn decode_request(bytes: &[u8]) -> Option<String> {
    lcm_msgs::std_msgs::String::decode(bytes)
        .ok()
        .map(|request| request.data)
}

/// A `files.File`: the uri it answers and the whole file (empty: the module does not provide it).
#[derive(Debug, Clone, PartialEq)]
pub struct File {
    pub ts: f64,
    pub uri: String,
    pub data: Vec<u8>,
}

/// A `files.File` as dimos encodes it (dimos/msgs/files/File.py): f64 ts and u32 uri length (little-endian), the uri, then the data.
pub fn encode_file(file: &File) -> Vec<u8> {
    let mut out = Vec::with_capacity(12 + file.uri.len() + file.data.len());
    out.extend_from_slice(&file.ts.to_le_bytes());
    out.extend_from_slice(&(file.uri.len() as u32).to_le_bytes());
    out.extend_from_slice(file.uri.as_bytes());
    out.extend_from_slice(&file.data);
    out
}

/// The `files.File` in `bytes`, or None when they are too short or the uri is not UTF-8.
pub fn decode_file(bytes: &[u8]) -> Option<File> {
    let ts = f64::from_le_bytes(bytes.get(..8)?.try_into().ok()?);
    let uri_length = u32::from_le_bytes(bytes.get(8..12)?.try_into().ok()?) as usize;
    let uri = std::str::from_utf8(bytes.get(12..12 + uri_length)?)
        .ok()?
        .to_string();
    let data = bytes.get(12 + uri_length..)?.to_vec();
    Some(File { ts, uri, data })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn channels_follow_the_dimos_topic_and_message_name() {
        let zenoh = HardwareFileChannels::zenoh("dimos/").expect("a valid prefix");
        assert_eq!(
            zenoh.request_channel("m20/left_arm"),
            "dimos/m20/left_arm/hardware_file_request/std_msgs.String"
        );
        let domain = HardwareFileChannels::zenoh("dimos-domains/7/").expect("a valid prefix");
        assert_eq!(
            domain.response_channel(""),
            "dimos-domains/7/hardware_file_response/files.File"
        );
        let lcm = HardwareFileChannels::lcm();
        assert_eq!(
            lcm.request_channel("g1/head"),
            "/g1/head/hardware_file_request#std_msgs.String"
        );
        assert_eq!(
            lcm.response_channel(""),
            "/hardware_file_response#files.File"
        );
        assert_eq!(HardwareFileChannels::zenoh("dimos"), None);
        assert_eq!(topic("m20", REQUEST_STREAM), "/m20/hardware_file_request");
    }

    #[test]
    fn a_request_encodes_as_dimos_python_does() {
        // `String("root.usda").lcm_encode()` from dimos's Python.
        let hex: String = encode_request(HARDWARE_USD)
            .iter()
            .map(|byte| format!("{byte:02x}"))
            .collect();
        assert_eq!(hex, "21bf37099b9d5e150000000a726f6f742e7573646100");
        assert_eq!(
            decode_request(&encode_request(HARDWARE_USD)).as_deref(),
            Some(HARDWARE_USD)
        );
        assert_eq!(decode_request(b"short"), None);
    }

    #[test]
    fn a_file_round_trips() {
        let file = File {
            ts: 2.5,
            uri: HARDWARE_USD.into(),
            data: b"#usda 1.0".to_vec(),
        };
        assert_eq!(decode_file(&encode_file(&file)), Some(file));
    }
}
