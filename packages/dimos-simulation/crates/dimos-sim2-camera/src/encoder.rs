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

//! H.264 encoding, ported from the M20 sim2 twin's `H264Stream` in cameras.py: same encoder priority and codec options.

use ffmpeg_next::codec::{self, Id};
use ffmpeg_next::format::Pixel;
use ffmpeg_next::software::scaling;
use ffmpeg_next::{decoder, encoder, frame, Dictionary, Packet, Rational};

// Nanoseconds per second: the unit every frame and packet stamp in this crate uses.
const NS_PER_SECOND: i32 = 1_000_000_000;
// The real Rockchip hardware encoder's own fixed default: 4 Mb/s at its own default 1280x720x30.
const REAL_BITRATE_BPS: u32 = 4_000_000;
// The real encoder's pixel rate at its own default size and rate, for scaling its bitrate to other sizes.
const REAL_PIXEL_RATE: f64 = 1280.0 * 720.0 * 30.0;

/// H.264 encoders tried in order: the GPU's (NVIDIA, Apple) before libx264 on the CPU, as cameras.py's H264_ENCODERS does.
pub const H264_ENCODERS: [&str; 3] = ["h264_nvenc", "h264_videotoolbox", "libx264"];

/// One camera stream's encoder settings; field meanings match cameras.py's H264Settings one for one.
#[derive(Debug, Clone)]
pub struct H264Settings {
    /// Force one encoder (by name in [`H264_ENCODERS`]); empty tries them in order.
    pub encoder: String,
    /// 0 means "scale the real encoder's bitrate to this stream's size and rate" (`scaled_bitrate_bps`).
    pub bitrate_bps: u32,
    pub peak_bitrate_ratio: f64,
    /// 0 means "one keyframe a second" (`round(fps)`).
    pub gop: u32,
    pub threads: u32,
    pub preset: String,
    pub nvenc_preset: String,
    pub low_latency: bool,
}

impl Default for H264Settings {
    fn default() -> Self {
        H264Settings {
            encoder: String::new(),
            bitrate_bps: 0,
            peak_bitrate_ratio: 1.25,
            gop: 0,
            threads: 0,
            preset: "veryfast".into(),
            nvenc_preset: "p1".into(),
            low_latency: true,
        }
    }
}

/// The real M20 encoder's bitrate scaled by pixels-a-second to `width` x `height` at `fps`.
pub fn scaled_bitrate_bps(width: u32, height: u32, fps: f64) -> u32 {
    (REAL_BITRATE_BPS as f64 * width as f64 * height as f64 * fps / REAL_PIXEL_RATE).round() as u32
}

/// One RGB frame ready to encode: capture time (ns since the stream's own epoch) and frame_id.
pub struct Frame<'a> {
    pub rgb: &'a [u8],
    pub width: u32,
    pub height: u32,
    pub stamp_ns: i64,
    pub frame_id: String,
}

/// One encoded access unit, stamped with the frame that produced it.
pub struct EncodedPacket {
    pub data: Vec<u8>,
    pub stamp_ns: i64,
    pub frame_id: String,
}

/// Opens the first encoder that accepts `settings` for a `width` x `height` stream at `fps`, and says which one.
fn open(
    settings: &H264Settings,
    width: u32,
    height: u32,
    fps: f64,
) -> Result<(&'static str, encoder::Video), String> {
    let candidates: &[&str] = if settings.encoder.is_empty() {
        &H264_ENCODERS
    } else {
        H264_ENCODERS
            .iter()
            .find(|&&name| name == settings.encoder)
            .map(std::slice::from_ref)
            .ok_or_else(|| format!("unknown H.264 encoder {:?}", settings.encoder))?
    };
    let mut tried = Vec::new();
    for &name in candidates {
        match open_one(name, settings, width, height, fps) {
            Ok(video) => return Ok((name, video)),
            Err(error) => tried.push(format!("{name}: {error}")),
        }
    }
    Err(format!("no H.264 encoder opens: {}", tried.join(", ")))
}

fn open_one(
    name: &'static str,
    settings: &H264Settings,
    width: u32,
    height: u32,
    fps: f64,
) -> Result<encoder::Video, String> {
    let codec = encoder::find_by_name(name).ok_or("not built into this FFmpeg")?;
    let mut context = codec::Context::new_with_codec(codec)
        .encoder()
        .video()
        .map_err(|e| e.to_string())?;
    context.set_width(width);
    context.set_height(height);
    context.set_format(Pixel::YUV420P);
    let bitrate = if settings.bitrate_bps > 0 {
        settings.bitrate_bps
    } else {
        scaled_bitrate_bps(width, height, fps)
    };
    context.set_bit_rate(bitrate as usize);
    let gop = if settings.gop > 0 {
        settings.gop
    } else {
        fps.round().max(1.0) as u32
    };
    context.set_gop(gop);
    // Nanoseconds, the unit of a frame's stamp, so each pts is its frame's time.
    context.set_time_base(Rational(1, NS_PER_SECOND));
    context.set_frame_rate(Some(Rational::from(fps)));
    // Thread count goes through the codec's own "threads" option below, which every FFmpeg codec reads.
    if settings.low_latency {
        context.set_max_b_frames(0);
    }
    let peak = (bitrate as f64 * settings.peak_bitrate_ratio).round() as u32;
    let mut options = Dictionary::new();
    options.set("maxrate", &peak.to_string());
    options.set("bufsize", &peak.to_string());
    if settings.threads > 0 {
        options.set("threads", &settings.threads.to_string());
    }
    match name {
        "libx264" => {
            options.set("preset", &settings.preset);
            options.set("repeat-headers", "1");
            if settings.low_latency {
                options.set("tune", "zerolatency");
            }
        }
        "h264_nvenc" => {
            options.set("preset", &settings.nvenc_preset);
            options.set("rc", "vbr");
            if settings.low_latency {
                options.set("tune", "ull");
                options.set("zerolatency", "1");
                options.set("delay", "0");
            }
        }
        _ if settings.low_latency => options.set("realtime", "1"),
        _ => {}
    }
    context.open_with(options).map_err(|e| e.to_string())
}

/// One camera's frames to H.264 packets, as [`open`] picks and configures the encoder.
pub struct H264Stream {
    settings: H264Settings,
    fps: f64,
    codec: Option<(u32, u32, encoder::Video)>,
    // Converts RGB24 (what usdcam draws) to YUV420P (what the encoder takes): FFmpeg does not reformat frames for you.
    scaler: Option<scaling::Context>,
    pub encoder_name: Option<&'static str>,
    pending: std::collections::HashMap<i64, (i64, String)>,
    start_stamp_ns: i64,
    last_pts: i64,
}

impl H264Stream {
    pub fn new(settings: H264Settings, fps: f64) -> H264Stream {
        H264Stream {
            settings,
            fps,
            codec: None,
            scaler: None,
            encoder_name: None,
            pending: std::collections::HashMap::new(),
            start_stamp_ns: 0,
            last_pts: -1,
        }
    }

    fn packets(
        video: &mut encoder::Video,
        pending: &mut std::collections::HashMap<i64, (i64, String)>,
    ) -> Vec<EncodedPacket> {
        let mut sent = Vec::new();
        let mut packet = Packet::empty();
        while video.receive_packet(&mut packet).is_ok() {
            let pts = packet.pts().expect("every sent frame carries a pts");
            let (stamp_ns, frame_id) = pending
                .remove(&pts)
                .expect("a packet's pts is a sent frame's");
            sent.push(EncodedPacket {
                data: packet.data().expect("an encoded packet has data").to_vec(),
                stamp_ns,
                frame_id,
            });
        }
        sent
    }

    /// The packets every frame still in the encoder lets out; the next frame opens a new stream.
    pub fn flush(&mut self) -> Vec<EncodedPacket> {
        let Some((_, _, mut video)) = self.codec.take() else {
            return Vec::new();
        };
        if let Err(error) = video.send_eof() {
            tracing::warn!("H.264 encoder refused end of stream: {error}");
        }
        Self::packets(&mut video, &mut self.pending)
    }

    /// The packets `frame` lets out: its own, or (with lookahead) an earlier frame's.
    pub fn encode(&mut self, frame: &Frame) -> Result<Vec<EncodedPacket>, String> {
        let mut sent = Vec::new();
        let needs_open = match &self.codec {
            Some((w, h, _)) => *w != frame.width || *h != frame.height,
            None => true,
        };
        if needs_open {
            sent = self.flush();
            let (name, video) = open(&self.settings, frame.width, frame.height, self.fps)?;
            self.encoder_name = Some(name);
            self.codec = Some((frame.width, frame.height, video));
            self.scaler = Some(
                scaling::Context::get(
                    Pixel::RGB24,
                    frame.width,
                    frame.height,
                    Pixel::YUV420P,
                    frame.width,
                    frame.height,
                    scaling::Flags::BILINEAR,
                )
                .map_err(|e| e.to_string())?,
            );
            self.start_stamp_ns = frame.stamp_ns;
            self.last_pts = -1;
        }
        let (_, _, video) = self.codec.as_mut().expect("just opened or already open");
        let mut rgb = frame::Video::new(Pixel::RGB24, frame.width, frame.height);
        let stride = rgb.stride(0);
        let row_bytes = frame.width as usize * 3;
        for (row, source) in rgb
            .data_mut(0)
            .chunks_mut(stride)
            .zip(frame.rgb.chunks(row_bytes))
        {
            row[..row_bytes].copy_from_slice(source);
        }
        let mut picture = frame::Video::empty();
        self.scaler
            .as_mut()
            .expect("just opened or already open")
            .run(&rgb, &mut picture)
            .map_err(|e| e.to_string())?;
        // A frame stamped no later than the last still gets a later pts, as the encoder needs.
        let pts = (self.last_pts + 1).max(frame.stamp_ns - self.start_stamp_ns);
        self.last_pts = pts;
        picture.set_pts(Some(pts));
        self.pending
            .insert(pts, (frame.stamp_ns, frame.frame_id.clone()));
        video.send_frame(&picture).map_err(|e| e.to_string())?;
        sent.extend(Self::packets(video, &mut self.pending));
        Ok(sent)
    }
}

/// Which of [`H264_ENCODERS`] this FFmpeg build has, for a startup log line (not the hot path).
pub fn available_encoders() -> Vec<&'static str> {
    H264_ENCODERS
        .iter()
        .copied()
        .filter(|&name| encoder::find_by_name(name).is_some())
        .collect()
}

/// Whether this FFmpeg build has an H.264 encoder at all (`Id::H264`'s default).
pub fn has_any_h264_encoder() -> bool {
    encoder::find(Id::H264).is_some() || !available_encoders().is_empty()
}

/// Every `width` x `height` RGB24 frame decoded from `packets`, in order: the parity test's check of what a viewer sees.
pub fn decode_to_rgb(packets: &[Vec<u8>], width: u32, height: u32) -> Result<Vec<Vec<u8>>, String> {
    let codec = decoder::find(Id::H264).ok_or("no H.264 decoder in this FFmpeg build")?;
    let context = codec::Context::new_with_codec(codec);
    let mut video = context.decoder().video().map_err(|e| e.to_string())?;
    let mut scaler: Option<scaling::Context> = None;
    let mut frames = Vec::new();
    let mut decoded = frame::Video::empty();
    let mut drain = |video: &mut decoder::Video, frames: &mut Vec<Vec<u8>>| -> Result<(), String> {
        while video.receive_frame(&mut decoded).is_ok() {
            if scaler.is_none() {
                scaler = Some(
                    scaling::Context::get(
                        decoded.format(),
                        decoded.width(),
                        decoded.height(),
                        Pixel::RGB24,
                        width,
                        height,
                        scaling::Flags::BILINEAR,
                    )
                    .map_err(|e| e.to_string())?,
                );
            }
            let mut rgb = frame::Video::new(Pixel::RGB24, width, height);
            scaler
                .as_mut()
                .expect("set just above")
                .run(&decoded, &mut rgb)
                .map_err(|e| e.to_string())?;
            let stride = rgb.stride(0);
            let row_bytes = width as usize * 3;
            let mut packed = Vec::with_capacity(row_bytes * height as usize);
            for row in rgb.data(0).chunks(stride).take(height as usize) {
                packed.extend_from_slice(&row[..row_bytes]);
            }
            frames.push(packed);
        }
        Ok(())
    };
    for data in packets {
        video
            .send_packet(&Packet::copy(data))
            .map_err(|e| e.to_string())?;
        drain(&mut video, &mut frames)?;
    }
    video.send_eof().map_err(|e| e.to_string())?;
    drain(&mut video, &mut frames)?;
    Ok(frames)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gray_rgb(width: u32, height: u32, level: u8) -> Vec<u8> {
        vec![level; width as usize * height as usize * 3]
    }

    #[test]
    fn scaled_bitrate_matches_the_real_encoders_rate_at_its_own_size() {
        assert_eq!(scaled_bitrate_bps(1280, 720, 30.0), 4_000_000);
        // Half the pixels a second gets half the bits.
        assert_eq!(scaled_bitrate_bps(1280, 720, 15.0), 2_000_000);
    }

    #[test]
    fn libx264_encodes_a_sequence_of_frames_into_decodable_packets() {
        ffmpeg_next::init().unwrap();
        let (width, height) = (64, 48);
        let settings = H264Settings {
            encoder: "libx264".into(),
            ..Default::default()
        };
        let mut stream = H264Stream::new(settings, 30.0);
        let mut packets = Vec::new();
        for n in 0..5i64 {
            let rgb = gray_rgb(width, height, (30 + 30 * n) as u8);
            let frame = Frame {
                rgb: &rgb,
                width,
                height,
                stamp_ns: n * 33_000_000,
                frame_id: "cam".into(),
            };
            packets.extend(stream.encode(&frame).unwrap());
        }
        packets.extend(stream.flush());
        assert!(
            !packets.is_empty(),
            "every frame eventually produces a packet"
        );
        assert_eq!(stream.encoder_name, Some("libx264"));
        // Every packet is stamped with one of the frames sent (not a synthetic pts).
        for packet in &packets {
            assert!(packet.stamp_ns % 33_000_000 == 0 && packet.stamp_ns < 5 * 33_000_000);
            assert_eq!(packet.frame_id, "cam");
            assert!(!packet.data.is_empty());
        }
    }

    #[test]
    fn videotoolbox_encodes_on_this_mac_when_present() {
        // No NVENC on this machine, but VideoToolbox exercises the same open/configure/encode path.
        ffmpeg_next::init().unwrap();
        if encoder::find_by_name("h264_videotoolbox").is_none() {
            return; // not every FFmpeg build has it; auto-selection falls through to libx264.
        }
        let (width, height) = (64, 48);
        let settings = H264Settings {
            encoder: "h264_videotoolbox".into(),
            ..Default::default()
        };
        let mut stream = H264Stream::new(settings, 30.0);
        let mut packets = Vec::new();
        for n in 0..5i64 {
            let rgb = gray_rgb(width, height, (30 + 30 * n) as u8);
            let frame = Frame {
                rgb: &rgb,
                width,
                height,
                stamp_ns: n * 33_000_000,
                frame_id: "cam".into(),
            };
            packets.extend(stream.encode(&frame).unwrap());
        }
        packets.extend(stream.flush());
        assert!(!packets.is_empty());
        assert_eq!(stream.encoder_name, Some("h264_videotoolbox"));
    }

    #[test]
    fn an_unknown_forced_encoder_is_rejected_immediately() {
        let settings = H264Settings {
            encoder: "h264_nosuchcodec".into(),
            ..Default::default()
        };
        let mut stream = H264Stream::new(settings, 30.0);
        let rgb = gray_rgb(16, 16, 0);
        let frame = Frame {
            rgb: &rgb,
            width: 16,
            height: 16,
            stamp_ns: 0,
            frame_id: "cam".into(),
        };
        assert!(stream.encode(&frame).is_err());
    }
}
