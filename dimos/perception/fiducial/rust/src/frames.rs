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

//! Grayscale frames from raw `Image`s and from H.264 `CompressedVideo`.

use lcm_msgs::foxglove_msgs::CompressedVideo;
use lcm_msgs::sensor_msgs::Image;
use rusty_h264_decoder::Decoder;

/// One 8-bit grayscale frame, rows packed.
pub struct Gray {
    pub pixels: Vec<u8>,
    pub width: usize,
    pub height: usize,
    /// Capture time, seconds.
    pub stamp: f64,
    pub frame_id: String,
}

/// The frame's luma, from a mono8, rgb8, bgr8, rgba8 or bgra8 image.
pub fn from_image(image: &Image) -> Result<Gray, String> {
    let (width, height, step) = (
        image.width as usize,
        image.height as usize,
        image.step as usize,
    );
    let channels = match image.encoding.as_str() {
        "mono8" => 1,
        "rgb8" | "bgr8" => 3,
        "rgba8" | "bgra8" => 4,
        other => return Err(format!("unsupported image encoding {other:?}")),
    };
    if step < width * channels || image.data.len() < step * height {
        return Err(format!(
            "{width}x{height} {} image with step {step} has {} bytes",
            image.encoding,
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
        stamp: image.header.stamp.sec as f64 + image.header.stamp.nsec as f64 * 1e-9,
        frame_id: image.header.frame_id.clone(),
    })
}

/// Decodes an H.264 stream one access unit at a time. Every packet must be fed, in order.
pub struct VideoDecoder {
    decoder: Decoder,
}

impl VideoDecoder {
    pub fn new() -> Self {
        Self {
            decoder: Decoder::new(),
        }
    }

    /// The packet's picture as luma, None for a packet without one.
    pub fn decode(&mut self, packet: &CompressedVideo) -> Result<Option<Gray>, String> {
        if packet.format != "h264" {
            return Err(format!("unsupported video format {:?}", packet.format));
        }
        let Some(frame) = self
            .decoder
            .decode(&packet.data)
            .map_err(|e| e.to_string())?
        else {
            return Ok(None);
        };
        Ok(Some(Gray {
            pixels: frame.y,
            width: frame.width,
            height: frame.height,
            stamp: packet.timestamp.sec as f64 + packet.timestamp.nanosec as f64 * 1e-9,
            frame_id: packet.frame_id.clone(),
        }))
    }
}

impl Default for VideoDecoder {
    fn default() -> Self {
        Self::new()
    }
}
