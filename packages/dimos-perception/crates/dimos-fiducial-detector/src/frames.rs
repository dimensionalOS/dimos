// Copyright 2026-2027 Dimensional Inc.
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

//! Grayscale frames from raw `Image`s and from H.264 or H.265 `CompressedVideo`.

use dimos_module::lcm_msgs::foxglove_msgs::CompressedVideo;
use dimos_module::lcm_msgs::sensor_msgs::Image;
use dimos_module::lcm_msgs::std_msgs::Time;
use ffmpeg_next::codec::{self, Id};
use ffmpeg_next::format::Pixel;
use ffmpeg_next::{decoder, frame, Packet};

/// One 8-bit grayscale frame, rows packed.
pub struct Gray {
    pub pixels: Vec<u8>,
    pub width: usize,
    pub height: usize,
    /// Capture time.
    pub stamp: Time,
    pub frame_id: String,
}

impl Gray {
    /// Capture time, seconds.
    pub fn seconds(&self) -> f64 {
        seconds(&self.stamp)
    }
}

/// `stamp` in seconds, for rate arithmetic.
pub fn seconds(stamp: &Time) -> f64 {
    stamp.sec as f64 + stamp.nsec as f64 * 1e-9
}

/// The frame's luma, from a mono8, rgb8, bgr8, rgba8 or bgra8 image.
pub fn from_image(image: &Image) -> Result<Gray, String> {
    let [width, height, step] =
        [image.width, image.height, image.step].map(|size| usize::try_from(size).unwrap_or(0));
    let channels = match image.encoding.as_str() {
        "mono8" => 1,
        "rgb8" | "bgr8" => 3,
        "rgba8" | "bgra8" => 4,
        other => return Err(format!("unsupported image encoding {other:?}")),
    };
    let empty = width == 0 || height == 0;
    if empty || step < width * channels || image.data.len() < step * height {
        return Err(format!(
            "{}x{} {} image with step {} has {} bytes",
            image.width,
            image.height,
            image.encoding,
            image.step,
            image.data.len()
        ));
    }
    let (r, b) = if image.encoding.starts_with("bgr") {
        (2, 0)
    } else {
        (0, 2)
    };
    let mut pixels = Vec::with_capacity(width * height);
    for row in image.data.chunks(step).take(height) {
        let row = &row[..width * channels];
        if channels == 1 {
            pixels.extend_from_slice(row);
        } else {
            pixels.extend(row.chunks_exact(channels).map(|px| {
                ((77 * px[r] as u32 + 150 * px[1] as u32 + 29 * px[b] as u32) >> 8) as u8
            }));
        }
    }
    Ok(Gray {
        pixels,
        width,
        height,
        stamp: image.header.stamp.clone(),
        frame_id: image.header.frame_id.clone(),
    })
}

const NANOS_PER_SEC: i64 = 1_000_000_000;

/// Decodes an H.264 or H.265 stream one access unit at a time. Every packet must be fed, in order.
pub struct VideoDecoder {
    /// The decoder for the stream's format, made on its first packet.
    decoder: Option<(String, decoder::Video)>,
    /// The last picture decoded.
    picture: frame::Video,
    /// Where the decoder writes, swapped with `picture` once it holds one.
    scratch: frame::Video,
}

impl VideoDecoder {
    pub fn new() -> Self {
        Self {
            decoder: None,
            picture: frame::Video::empty(),
            scratch: frame::Video::empty(),
        }
    }

    /// The picture `packet` gave, if it completed one.
    pub fn decode<'a>(
        &'a mut self,
        packet: &'a CompressedVideo,
    ) -> Result<Option<Decoded<'a>>, String> {
        if self
            .decoder
            .as_ref()
            .is_none_or(|(format, _)| *format != packet.format)
        {
            self.decoder = Some((packet.format.clone(), open(&packet.format)?));
        }
        let (_, decoder) = self.decoder.as_mut().unwrap();
        let mut input = Packet::copy(&packet.data);
        // a picture comes out with the stamp of the packet that held it, which a reordered stream completes later
        let stamp = &packet.timestamp;
        input.set_pts(Some(
            stamp.sec as i64 * NANOS_PER_SEC + stamp.nanosec as i64,
        ));
        decoder.send_packet(&input).map_err(|e| e.to_string())?;
        let mut decoded = false;
        // a receive that finds no picture clears the frame it was given
        while decoder.receive_frame(&mut self.scratch).is_ok() {
            std::mem::swap(&mut self.picture, &mut self.scratch);
            decoded = true;
        }
        if !decoded {
            return Ok(None);
        }
        let nanos = self
            .picture
            .pts()
            .ok_or("decoded picture has no timestamp")?;
        Ok(Some(Decoded {
            picture: &self.picture,
            stamp: Time {
                sec: nanos.div_euclid(NANOS_PER_SEC) as i32,
                nsec: nanos.rem_euclid(NANOS_PER_SEC) as i32,
            },
            frame_id: &packet.frame_id,
        }))
    }
}

/// A decoded picture with its capture time.
pub struct Decoded<'a> {
    picture: &'a frame::Video,
    stamp: Time,
    frame_id: &'a str,
}

impl Decoded<'_> {
    /// Capture time.
    pub fn stamp(&self) -> Time {
        self.stamp.clone()
    }

    pub fn luma(&self) -> Result<Gray, String> {
        let (pixels, width, height) = luma_of(self.picture)?;
        Ok(Gray {
            pixels,
            width,
            height,
            stamp: self.stamp(),
            frame_id: self.frame_id.to_string(),
        })
    }
}

fn open(format: &str) -> Result<decoder::Video, String> {
    let id = match format {
        "h264" => Id::H264,
        "h265" | "hevc" => Id::HEVC,
        other => return Err(format!("unsupported video format {other:?}")),
    };
    let found = decoder::find(id).ok_or_else(|| format!("no {format} decoder in FFmpeg"))?;
    let mut context = codec::Context::new_with_codec(found);
    context.set_flags(codec::Flags::LOW_DELAY);
    context.decoder().video().map_err(|e| e.to_string())
}

/// The frame's 8-bit luma plane, rows packed.
fn luma_of(frame: &frame::Video) -> Result<(Vec<u8>, usize, usize), String> {
    match frame.format() {
        Pixel::YUV420P
        | Pixel::YUVJ420P
        | Pixel::YUV422P
        | Pixel::YUVJ422P
        | Pixel::YUV444P
        | Pixel::YUVJ444P
        | Pixel::NV12
        | Pixel::NV21
        | Pixel::GRAY8 => {}
        other => return Err(format!("unsupported decoded pixel format {other:?}")),
    }
    let (width, height, stride) = (
        frame.width() as usize,
        frame.height() as usize,
        frame.stride(0),
    );
    let plane = frame.data(0);
    let mut pixels = Vec::with_capacity(width * height);
    for row in plane.chunks(stride).take(height) {
        pixels.extend_from_slice(&row[..width]);
    }
    Ok((pixels, width, height))
}

impl Default for VideoDecoder {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use dimos_module::lcm_msgs::builtin_interfaces::Time as VideoTime;
    use ffmpeg_next::{encoder, Dictionary, Rational};

    /// A capture second of today's size, where an f64 of seconds no longer holds the nanoseconds.
    pub(crate) const SEC: i32 = 1_765_300_000;
    pub(crate) const FRAME_NSEC: i32 = 33_000_000;

    /// `frames` (luma planes under gray chroma) as H.264 packets in stream order, frame n captured n * FRAME_NSEC into SEC.
    pub(crate) fn h264(
        width: usize,
        height: usize,
        frames: &[Vec<u8>],
        b_frames: usize,
    ) -> Vec<CompressedVideo> {
        let codec = encoder::find_by_name("libx264").expect("FFmpeg has libx264");
        let mut context = codec::Context::new_with_codec(codec)
            .encoder()
            .video()
            .unwrap();
        context.set_width(width as u32);
        context.set_height(height as u32);
        context.set_format(Pixel::YUV420P);
        context.set_time_base(Rational(1, 30));
        context.set_max_b_frames(b_frames);
        let mut options = Dictionary::new();
        options.set("preset", "ultrafast");
        options.set("crf", "10");
        let mut encoder = context.open_with(options).unwrap();

        let mut packets = Vec::new();
        let mut drain = |encoder: &mut encoder::Video| {
            let mut packet = Packet::empty();
            while encoder.receive_packet(&mut packet).is_ok() {
                packets.push(CompressedVideo {
                    timestamp: VideoTime {
                        sec: SEC,
                        nanosec: packet.pts().unwrap() as i32 * FRAME_NSEC,
                    },
                    frame_id: "front_camera_optical".into(),
                    data: packet.data().unwrap().to_vec(),
                    format: "h264".into(),
                });
            }
        };
        for (n, luma) in frames.iter().enumerate() {
            let mut picture = frame::Video::new(Pixel::YUV420P, width as u32, height as u32);
            let stride = picture.stride(0);
            for (row, pixels) in picture
                .data_mut(0)
                .chunks_mut(stride)
                .zip(luma.chunks(width))
            {
                row[..width].copy_from_slice(pixels);
            }
            picture.data_mut(1).fill(128);
            picture.data_mut(2).fill(128);
            picture.set_pts(Some(n as i64));
            encoder.send_frame(&picture).unwrap();
            drain(&mut encoder);
        }
        encoder.send_eof().unwrap();
        drain(&mut encoder);
        packets
    }

    #[test]
    fn an_image_without_pixels_is_refused() {
        let image = Image {
            encoding: "mono8".into(),
            ..Default::default()
        };
        assert!(from_image(&image).is_err());
    }

    #[test]
    fn a_truncated_image_and_an_unknown_encoding_are_refused() {
        let image = |encoding: &str, bytes: usize| Image {
            width: 4,
            height: 2,
            step: 12,
            encoding: encoding.into(),
            data: vec![0; bytes],
            ..Default::default()
        };
        assert!(from_image(&image("rgb8", 24)).is_ok());
        assert!(from_image(&image("rgb8", 23)).is_err());
        assert!(from_image(&image("yuv422", 24)).is_err());
    }

    #[test]
    fn a_reordered_picture_keeps_the_stamp_of_the_packet_that_held_it() {
        let (width, height) = (64, 48);
        // frame n is a flat gray of level 30 + 30 n
        let frames: Vec<Vec<u8>> = (0..7).map(|n| vec![30 + 30 * n; width * height]).collect();
        let packets = h264(width, height, &frames, 1);
        let captured: Vec<i32> = packets.iter().map(|p| p.timestamp.nanosec).collect();
        assert!(!captured.is_sorted(), "the stream reorders its frames");

        let mut decoder = VideoDecoder::new();
        let mut shown = Vec::new();
        for packet in &packets {
            if let Some(decoded) = decoder.decode(packet).unwrap() {
                let frame = decoded.luma().unwrap();
                let level =
                    frame.pixels.iter().map(|p| *p as usize).sum::<usize>() / frame.pixels.len();
                shown.push(((level - 15) / 30, (frame.stamp.nsec / FRAME_NSEC) as usize));
            }
        }
        assert!(shown.len() >= 5, "{shown:?}");
        for (n, pair) in shown.into_iter().enumerate() {
            assert_eq!(pair, (n, n));
        }
    }

    #[test]
    fn a_video_format_other_than_h264_or_h265_is_refused() {
        let packet = CompressedVideo {
            format: "vp9".into(),
            ..Default::default()
        };
        assert!(VideoDecoder::new().decode(&packet).is_err());
    }
}
