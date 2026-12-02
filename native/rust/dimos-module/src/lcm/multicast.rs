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

//! Pure Rust LCM UDP multicast transport: publish/subscribe without the system LCM library.

use byteorder::{BigEndian, ByteOrder};
use socket2::{Domain, Protocol, Socket, Type};
use std::collections::HashMap;
use std::io;
use std::net::{Ipv4Addr, SocketAddr, SocketAddrV4};
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::Mutex;
use tokio::net::UdpSocket;

const MAGIC_SHORT: u32 = 0x4c433032; // "LC02"
const MAGIC_LONG: u32 = 0x4c433033; // "LC03"
const SHORT_HEADER_SIZE: usize = 8;
const FRAGMENT_HEADER_SIZE: usize = 20;
const MAX_DATAGRAM_SIZE: usize = 65507;

/// Default LCM multicast group address.
pub const DEFAULT_MULTICAST_GROUP: Ipv4Addr = Ipv4Addr::new(239, 255, 76, 67);
/// Default LCM multicast port.
pub const DEFAULT_PORT: u16 = 7667;

static SEQ: AtomicU32 = AtomicU32::new(0);

struct FragmentBuffer {
    channel: String,
    num_fragments: u16,
    received: u16,
    data: Vec<u8>,
}

/// Configuration for an LCM transport instance.
#[derive(Debug, Clone)]
pub struct LcmOptions {
    /// Multicast group address (default: 239.255.76.67).
    pub multicast_group: Ipv4Addr,
    /// UDP port (default: 7667).
    pub port: u16,
    /// Multicast TTL (default: 1).
    pub ttl: u32,
    /// Network interface to bind to (default: any).
    pub interface: Ipv4Addr,
}

impl Default for LcmOptions {
    fn default() -> Self {
        Self {
            multicast_group: DEFAULT_MULTICAST_GROUP,
            port: DEFAULT_PORT,
            ttl: 1,
            interface: Ipv4Addr::UNSPECIFIED,
        }
    }
}

/// A received LCM message.
#[derive(Debug, Clone)]
pub struct ReceivedMessage {
    /// Channel name.
    pub channel: String,
    /// Encoded message payload.
    pub data: Vec<u8>,
}

/// Returns the first and subsequent payload sizes, and the number of fragments
fn fragment_params(msg_size: usize, channel_len: usize) -> (usize, usize, usize) {
    let first_payload_size = MAX_DATAGRAM_SIZE - FRAGMENT_HEADER_SIZE - channel_len - 1;
    let subsequent_payload_size = MAX_DATAGRAM_SIZE - FRAGMENT_HEADER_SIZE;
    let num_fragments = if msg_size <= first_payload_size {
        1
    } else {
        1 + msg_size
            .saturating_sub(first_payload_size)
            .div_ceil(subsequent_payload_size)
    };
    (first_payload_size, subsequent_payload_size, num_fragments)
}

/// Datagram `fragment_no` of an LC03 (fragmented) message.
fn encode_fragment(channel_bytes: &[u8], data: &[u8], seqno: u32, fragment_no: usize) -> Vec<u8> {
    let msg_size = data.len();
    let (first_payload_size, subsequent_payload_size, num_fragments) =
        fragment_params(msg_size, channel_bytes.len());
    let is_first = fragment_no == 0;
    let payload_offset = if is_first {
        0
    } else {
        first_payload_size + (fragment_no - 1) * subsequent_payload_size
    };
    let channel_size = if is_first { channel_bytes.len() + 1 } else { 0 };
    let max_payload = if is_first {
        first_payload_size
    } else {
        subsequent_payload_size
    };
    let payload_len = (msg_size - payload_offset).min(max_payload);

    let mut buf = vec![0u8; FRAGMENT_HEADER_SIZE + channel_size + payload_len];
    BigEndian::write_u32(&mut buf[0..4], MAGIC_LONG);
    BigEndian::write_u32(&mut buf[4..8], seqno);
    BigEndian::write_u32(&mut buf[8..12], msg_size as u32);
    BigEndian::write_u32(&mut buf[12..16], payload_offset as u32);
    BigEndian::write_u16(&mut buf[16..18], fragment_no as u16);
    BigEndian::write_u16(&mut buf[18..20], num_fragments as u16);

    let mut offset = FRAGMENT_HEADER_SIZE;
    if is_first {
        buf[offset..offset + channel_bytes.len()].copy_from_slice(channel_bytes);
        // null terminator already 0
        offset += channel_bytes.len() + 1;
    }
    buf[offset..].copy_from_slice(&data[payload_offset..payload_offset + payload_len]);
    buf
}

/// Add one LC03 fragment to `reassembly`; returns the message once its last fragment arrives.
fn process_fragment(
    reassembly: &mut HashMap<(SocketAddr, u32), FragmentBuffer>,
    sender: SocketAddr,
    buf: &[u8],
) -> Option<ReceivedMessage> {
    if buf.len() < FRAGMENT_HEADER_SIZE {
        return None;
    }

    let seqno = BigEndian::read_u32(&buf[4..8]);
    let total_size = BigEndian::read_u32(&buf[8..12]) as usize;
    let fragment_offset = BigEndian::read_u32(&buf[12..16]) as usize;
    let fragment_no = BigEndian::read_u16(&buf[16..18]);
    let num_fragments = BigEndian::read_u16(&buf[18..20]);

    let mut offset = FRAGMENT_HEADER_SIZE;

    // First fragment carries the channel name
    let channel = if fragment_no == 0 {
        let channel_end = match buf[offset..].iter().position(|&b| b == 0) {
            Some(pos) => offset + pos,
            None => return None,
        };
        let ch = String::from_utf8_lossy(&buf[offset..channel_end]).into_owned();
        offset = channel_end + 1;
        Some(ch)
    } else {
        None
    };

    let payload = &buf[offset..];

    let key = (sender, seqno);

    // The message size is the one the first-seen fragment declared.
    let message_size = reassembly.get(&key).map_or(total_size, |e| e.data.len());
    let fits = fragment_offset
        .checked_add(payload.len())
        .is_some_and(|end| end <= message_size);
    if !fits {
        tracing::warn!(
            %sender, seqno, fragment_offset, len = payload.len(), message_size,
            "dropping LCM fragment that runs past its message"
        );
        return None;
    }

    let entry = reassembly.entry(key).or_insert_with(|| FragmentBuffer {
        channel: channel.clone().unwrap_or_default(),
        num_fragments,
        received: 0,
        data: vec![0u8; total_size],
    });

    // First fragment also sets the channel name on an existing entry
    if let Some(ch) = channel {
        entry.channel = ch;
    }

    entry.data[fragment_offset..fragment_offset + payload.len()].copy_from_slice(payload);
    entry.received += 1;

    if entry.received == entry.num_fragments {
        let complete = reassembly.remove(&key).unwrap();
        return Some(ReceivedMessage {
            channel: complete.channel,
            data: complete.data,
        });
    }

    None
}

/// Pure Rust LCM UDP multicast transport.
pub struct Lcm {
    socket: UdpSocket,
    multicast_addr: SocketAddrV4,
    reassembly: Mutex<HashMap<(SocketAddr, u32), FragmentBuffer>>,
}

impl Lcm {
    /// Create a new LCM transport with custom options.
    pub async fn with_options(opts: LcmOptions) -> io::Result<Self> {
        let s2 = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP))?;
        s2.set_reuse_address(true)?;
        #[cfg(not(target_os = "windows"))]
        s2.set_reuse_port(true)?;

        let bind_addr = SocketAddrV4::new(Ipv4Addr::UNSPECIFIED, opts.port);
        s2.bind(&bind_addr.into())?;

        let std_socket: std::net::UdpSocket = s2.into();
        std_socket.set_nonblocking(true)?;
        let socket = UdpSocket::from_std(std_socket)?;

        socket.join_multicast_v4(opts.multicast_group, opts.interface)?;
        socket.set_multicast_ttl_v4(opts.ttl)?;

        Ok(Self {
            socket,
            multicast_addr: SocketAddrV4::new(opts.multicast_group, opts.port),
            reassembly: Mutex::new(HashMap::new()),
        })
    }

    /// Publish encoded message data on the given channel.
    pub async fn publish(&self, channel: &str, data: &[u8]) -> io::Result<()> {
        let channel_bytes = channel.as_bytes();
        let total = SHORT_HEADER_SIZE + channel_bytes.len() + 1 + data.len();
        let seqno = SEQ.fetch_add(1, Ordering::Relaxed);

        if total > MAX_DATAGRAM_SIZE {
            self.publish_fragmented(channel_bytes, data, seqno).await
        } else {
            self.publish_small(channel_bytes, data, seqno).await
        }
    }

    async fn publish_small(&self, channel_bytes: &[u8], data: &[u8], seqno: u32) -> io::Result<()> {
        let total = SHORT_HEADER_SIZE + channel_bytes.len() + 1 + data.len();
        let mut buf = vec![0u8; total];

        BigEndian::write_u32(&mut buf[0..4], MAGIC_SHORT);
        BigEndian::write_u32(&mut buf[4..8], seqno);

        buf[SHORT_HEADER_SIZE..SHORT_HEADER_SIZE + channel_bytes.len()]
            .copy_from_slice(channel_bytes);
        // null terminator already 0 from vec![0u8; ..]
        let payload_start = SHORT_HEADER_SIZE + channel_bytes.len() + 1;
        buf[payload_start..].copy_from_slice(data);

        self.socket.send_to(&buf, self.multicast_addr).await?;
        Ok(())
    }

    async fn publish_fragmented(
        &self,
        channel_bytes: &[u8],
        data: &[u8],
        seqno: u32,
    ) -> io::Result<()> {
        let (_, _, num_fragments) = fragment_params(data.len(), channel_bytes.len());
        for fragment_no in 0..num_fragments {
            let buf = encode_fragment(channel_bytes, data, seqno, fragment_no);
            self.socket.send_to(&buf, self.multicast_addr).await?;
        }
        Ok(())
    }

    /// Receive one LCM message asynchronously.
    ///
    /// Waits until a complete message arrives, reassembling fragments if necessary.
    pub async fn recv(&self) -> io::Result<ReceivedMessage> {
        let mut buf = vec![0u8; MAX_DATAGRAM_SIZE];
        loop {
            let (n, sender) = self.socket.recv_from(&mut buf).await?;
            let pkt = &buf[..n];

            if pkt.len() < 4 {
                continue;
            }
            let magic = BigEndian::read_u32(&pkt[0..4]);

            if magic == MAGIC_SHORT {
                if let Some(msg) = Self::decode_small(pkt)? {
                    return Ok(msg);
                }
            } else if magic == MAGIC_LONG {
                let mut reassembly = self.reassembly.lock().unwrap();
                if let Some(msg) = process_fragment(&mut reassembly, sender, pkt) {
                    return Ok(msg);
                }
            }
            // Unknown magic or incomplete fragment — wait for the next datagram
        }
    }

    fn decode_small(buf: &[u8]) -> io::Result<Option<ReceivedMessage>> {
        if buf.len() < SHORT_HEADER_SIZE || BigEndian::read_u32(&buf[0..4]) != MAGIC_SHORT {
            return Ok(None);
        }
        let channel_start = SHORT_HEADER_SIZE;
        let channel_end = match buf[channel_start..].iter().position(|&b| b == 0) {
            Some(pos) => channel_start + pos,
            None => return Ok(None),
        };
        let channel = String::from_utf8_lossy(&buf[channel_start..channel_end]).into_owned();
        let data = buf[channel_end + 1..].to_vec();
        Ok(Some(ReceivedMessage { channel, data }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TEST_CHANNEL_LEN: usize = 13; // "/test_channel"
    const FIRST_PAYLOAD: usize = MAX_DATAGRAM_SIZE - FRAGMENT_HEADER_SIZE - TEST_CHANNEL_LEN - 1;
    const SUBSEQUENT_PAYLOAD: usize = MAX_DATAGRAM_SIZE - FRAGMENT_HEADER_SIZE;

    #[test]
    fn fragment_count_fits_in_one() {
        let (_, _, n) = fragment_params(FIRST_PAYLOAD, TEST_CHANNEL_LEN);
        assert_eq!(n, 1);
    }

    #[test]
    fn fragment_count_spills_into_two() {
        let (_, _, n) = fragment_params(FIRST_PAYLOAD + 1, TEST_CHANNEL_LEN);
        assert_eq!(n, 2);
    }

    #[test]
    fn fragment_count_spills_into_three() {
        let (_, _, n) = fragment_params(FIRST_PAYLOAD + SUBSEQUENT_PAYLOAD + 1, TEST_CHANNEL_LEN);
        assert_eq!(n, 3);
    }

    #[test]
    fn fragment_count_one_mb() {
        let (_, _, n) = fragment_params(1024 * 1024, TEST_CHANNEL_LEN);
        assert_eq!(n, 17);
    }

    fn make_small_packet(channel: &[u8], payload: &[u8]) -> Vec<u8> {
        let mut buf = vec![0u8; SHORT_HEADER_SIZE + channel.len() + 1 + payload.len()];
        BigEndian::write_u32(&mut buf[0..4], MAGIC_SHORT);
        BigEndian::write_u32(&mut buf[4..8], 0);
        buf[SHORT_HEADER_SIZE..SHORT_HEADER_SIZE + channel.len()].copy_from_slice(channel);
        buf[SHORT_HEADER_SIZE + channel.len() + 1..].copy_from_slice(payload);
        buf
    }

    #[test]
    fn decode_small_known_good() {
        let buf = make_small_packet(b"CHAN", &[1, 2, 3]);
        let msg = Lcm::decode_small(&buf).unwrap().unwrap();
        assert_eq!(msg.channel, "CHAN");
        assert_eq!(msg.data, [1u8, 2, 3]);
    }

    #[test]
    fn decode_small_empty_payload() {
        let buf = make_small_packet(b"CHAN", &[]);
        let msg = Lcm::decode_small(&buf).unwrap().unwrap();
        assert_eq!(msg.channel, "CHAN");
        assert!(msg.data.is_empty());
    }

    #[test]
    fn decode_small_wrong_magic() {
        let mut buf = make_small_packet(b"CHAN", &[1, 2, 3]);
        BigEndian::write_u32(&mut buf[0..4], 0xDEADBEEF);
        assert!(Lcm::decode_small(&buf).unwrap().is_none());
    }

    #[test]
    fn decode_small_truncated() {
        // Shorter than SHORT_HEADER_SIZE
        let buf = vec![0x4C, 0x43, 0x30, 0x32, 0x00];
        assert!(Lcm::decode_small(&buf).unwrap().is_none());
    }

    fn fragments_of(channel: &[u8], data: &[u8], seqno: u32) -> Vec<Vec<u8>> {
        let (_, _, n) = fragment_params(data.len(), channel.len());
        (0..n)
            .map(|i| encode_fragment(channel, data, seqno, i))
            .collect()
    }

    fn sender() -> SocketAddr {
        SocketAddr::from(([127, 0, 0, 1], DEFAULT_PORT))
    }

    #[test]
    fn fragments_fit_in_a_datagram() {
        let data: Vec<u8> = (0..1024 * 1024).map(|i| (i % 251) as u8).collect();
        let fragments = fragments_of(b"/test_channel", &data, 7);
        assert_eq!(fragments.len(), 17);
        assert!(fragments.iter().all(|f| f.len() <= MAX_DATAGRAM_SIZE));
    }

    #[test]
    fn reassembles_one_mb_in_order() {
        let data: Vec<u8> = (0..1024 * 1024).map(|i| (i % 251) as u8).collect();
        let fragments = fragments_of(b"/test_channel", &data, 7);
        let mut reassembly = HashMap::new();
        let (last, rest) = fragments.split_last().unwrap();
        for fragment in rest {
            assert!(process_fragment(&mut reassembly, sender(), fragment).is_none());
        }
        let msg = process_fragment(&mut reassembly, sender(), last).unwrap();
        assert_eq!(msg.channel, "/test_channel");
        assert_eq!(msg.data, data);
        assert!(reassembly.is_empty());
    }

    #[test]
    fn reassembles_out_of_order_and_interleaved() {
        let a: Vec<u8> = (0..1024 * 1024).map(|i| (i % 251) as u8).collect();
        let b: Vec<u8> = (0..200_000).map(|i| (i % 13) as u8).collect();
        let mut a_fragments = fragments_of(b"A", &a, 1);
        let b_fragments = fragments_of(b"B", &b, 2);
        // Channel-carrying fragment 0 arrives last for A.
        a_fragments.rotate_left(1);
        let mut reassembly = HashMap::new();
        let mut done = Vec::new();
        let mut b_iter = b_fragments.iter();
        for fragment in &a_fragments {
            done.extend(process_fragment(&mut reassembly, sender(), fragment));
            if let Some(fragment) = b_iter.next() {
                done.extend(process_fragment(&mut reassembly, sender(), fragment));
            }
        }
        assert_eq!(done.len(), 2);
        assert_eq!((done[0].channel.as_str(), &done[0].data), ("B", &b));
        assert_eq!((done[1].channel.as_str(), &done[1].data), ("A", &a));
        assert!(reassembly.is_empty());
    }

    #[test]
    fn missing_fragment_never_completes() {
        let data = vec![0x2Au8; 1024 * 1024];
        let mut fragments = fragments_of(b"/test_channel", &data, 3);
        fragments.remove(5);
        let mut reassembly = HashMap::new();
        for fragment in &fragments {
            assert!(process_fragment(&mut reassembly, sender(), fragment).is_none());
        }
    }

    #[tracing_test::traced_test]
    #[test]
    fn fragment_past_its_message_is_dropped() {
        let data = vec![0x2Au8; 200_000];
        let fragments = fragments_of(b"/test_channel", &data, 9);
        let mut reassembly = HashMap::new();
        assert!(process_fragment(&mut reassembly, sender(), &fragments[0]).is_none());

        let mut bad_offset = fragments[1].clone();
        BigEndian::write_u32(&mut bad_offset[12..16], u32::MAX);
        assert!(process_fragment(&mut reassembly, sender(), &bad_offset).is_none());

        let mut too_long = fragments[1].clone();
        BigEndian::write_u32(&mut too_long[12..16], (data.len() - 10) as u32);
        assert!(process_fragment(&mut reassembly, sender(), &too_long).is_none());

        let mut first_too_long = fragments[0].clone();
        BigEndian::write_u32(&mut first_too_long[4..8], 10);
        BigEndian::write_u32(&mut first_too_long[8..12], 100);
        assert!(process_fragment(&mut reassembly, sender(), &first_too_long).is_none());
        assert!(!reassembly.contains_key(&(sender(), 10)));
        assert!(logs_contain("dropping LCM fragment"));

        // The real fragments still complete the message.
        let mut done = None;
        for fragment in &fragments[1..] {
            done = process_fragment(&mut reassembly, sender(), fragment);
        }
        assert_eq!(done.unwrap().data, data);
    }

    #[test]
    fn decode_small_missing_null_terminator() {
        // Valid header but channel bytes have no null terminator
        let mut buf = vec![0u8; SHORT_HEADER_SIZE + 4];
        BigEndian::write_u32(&mut buf[0..4], MAGIC_SHORT);
        BigEndian::write_u32(&mut buf[4..8], 0);
        buf[SHORT_HEADER_SIZE..SHORT_HEADER_SIZE + 4].copy_from_slice(b"CHAN");
        assert!(Lcm::decode_small(&buf).unwrap().is_none());
    }
}

#[cfg(test)]
mod loopback_tests {
    use super::{Lcm, LcmOptions};
    use tokio::time::Duration;

    const TIMEOUT: Duration = Duration::from_secs(2);

    async fn recv_channel(receiver: &mut Lcm, channel: &str) -> Vec<u8> {
        loop {
            let msg = receiver.recv().await.unwrap();
            if msg.channel == channel {
                return msg.data;
            }
        }
    }

    #[tokio::test]
    async fn test_small_message_round_trip() {
        let sender = Lcm::with_options(LcmOptions::default()).await.unwrap();
        let mut receiver = Lcm::with_options(LcmOptions::default()).await.unwrap();
        let payload = b"hello lcm transport".to_vec();
        let expected = payload.clone();

        tokio::spawn(async move {
            tokio::time::sleep(Duration::from_millis(10)).await;
            sender.publish("SMALL_TRIP", &payload).await.unwrap();
        });

        tokio::time::timeout(TIMEOUT, async {
            assert_eq!(recv_channel(&mut receiver, "SMALL_TRIP").await, expected);
        })
        .await
        .expect("timed out waiting for SMALL_TRIP");
    }

    #[tokio::test]
    async fn test_binary_payload_round_trip() {
        let sender = Lcm::with_options(LcmOptions::default()).await.unwrap();
        let mut receiver = Lcm::with_options(LcmOptions::default()).await.unwrap();
        let payload: Vec<u8> = (0u8..=255).collect();
        let expected = payload.clone();

        tokio::spawn(async move {
            tokio::time::sleep(Duration::from_millis(10)).await;
            sender.publish("BIN_TRIP", &payload).await.unwrap();
        });

        tokio::time::timeout(TIMEOUT, async {
            assert_eq!(recv_channel(&mut receiver, "BIN_TRIP").await, expected);
        })
        .await
        .expect("timed out waiting for BIN_TRIP");
    }

    #[tokio::test]
    async fn test_publish_raw_bytes_and_receive() {
        let sender = Lcm::with_options(LcmOptions::default()).await.unwrap();
        let mut receiver = Lcm::with_options(LcmOptions::default()).await.unwrap();

        let raw = vec![0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x02, 0x03];
        let expected = raw.clone();

        tokio::spawn(async move {
            tokio::time::sleep(Duration::from_millis(10)).await;
            sender.publish("RAW_TEST", &raw).await.unwrap();
        });

        tokio::time::timeout(TIMEOUT, async {
            assert_eq!(recv_channel(&mut receiver, "RAW_TEST").await, expected);
        })
        .await
        .expect("timed out waiting for RAW_TEST");
    }

    #[tokio::test]
    async fn test_empty_payload_round_trip() {
        let sender = Lcm::with_options(LcmOptions::default()).await.unwrap();
        let mut receiver = Lcm::with_options(LcmOptions::default()).await.unwrap();

        tokio::spawn(async move {
            tokio::time::sleep(Duration::from_millis(10)).await;
            sender.publish("EMPTY_TEST", &[]).await.unwrap();
        });

        tokio::time::timeout(TIMEOUT, async {
            assert!(recv_channel(&mut receiver, "EMPTY_TEST").await.is_empty());
        })
        .await
        .expect("timed out waiting for EMPTY_TEST");
    }

    #[tokio::test]
    async fn test_multiple_sequential_messages() {
        let sender = Lcm::with_options(LcmOptions::default()).await.unwrap();
        let receiver = Lcm::with_options(LcmOptions::default()).await.unwrap();

        tokio::spawn(async move {
            tokio::time::sleep(Duration::from_millis(10)).await;
            for i in 0u8..5 {
                sender.publish("MULTI_TEST", &[i]).await.unwrap();
            }
        });

        tokio::time::timeout(TIMEOUT, async {
            let mut received = Vec::new();
            while received.len() < 5 {
                let msg = receiver.recv().await.unwrap();
                if msg.channel == "MULTI_TEST" {
                    received.push(msg.data[0]);
                }
            }
            assert_eq!(received, vec![0, 1, 2, 3, 4]);
        })
        .await
        .expect("timed out waiting for MULTI_TEST");
    }
}
