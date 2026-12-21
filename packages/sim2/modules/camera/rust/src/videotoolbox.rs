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

//! macOS's hardware H.264 encoder (VideoToolbox), taking NV12 frames and giving Annex-B access units as openh264 does: SPS and PPS before each keyframe, no B-frames.

use std::ffi::c_void;
use std::ptr::NonNull;
use std::sync::Mutex;

use objc2_core_foundation::{CFBoolean, CFDictionary, CFNumber, CFRetained, CFString, CFType};
use objc2_core_media::{
    kCMSampleAttachmentKey_NotSync, kCMTimeInvalid, kCMVideoCodecType_H264, CMSampleBuffer, CMTime,
    CMVideoFormatDescriptionGetH264ParameterSetAtIndex,
};
use objc2_core_video::{
    kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange, CVPixelBuffer, CVPixelBufferCreate,
    CVPixelBufferGetBaseAddressOfPlane, CVPixelBufferGetBytesPerRowOfPlane,
    CVPixelBufferLockBaseAddress, CVPixelBufferLockFlags, CVPixelBufferUnlockBaseAddress,
};
use objc2_video_toolbox::{
    kVTCompressionPropertyKey_AllowFrameReordering, kVTCompressionPropertyKey_AverageBitRate,
    kVTCompressionPropertyKey_ExpectedFrameRate, kVTCompressionPropertyKey_MaxKeyFrameInterval,
    kVTCompressionPropertyKey_ProfileLevel, kVTCompressionPropertyKey_RealTime,
    kVTProfileLevel_H264_ConstrainedBaseline_AutoLevel, VTCompressionSession, VTEncodeInfoFlags,
    VTSessionSetProperty,
};

/// What the encoder's callback hands back for the frame just encoded.
type Output = Mutex<Option<Result<Vec<u8>, String>>>;

pub struct Encoder {
    session: CFRetained<VTCompressionSession>,
    output: Box<Output>,
    width: usize,
    height: usize,
    frame: i64,
    rate: i32,
}

// The session is used from one thread at a time; VideoToolbox sessions may move between threads.
unsafe impl Send for Encoder {}

const START: [u8; 4] = [0, 0, 0, 1];

/// An AVCC sample (4-byte big-endian lengths) as Annex-B, with the stream's SPS and PPS first when it is a keyframe.
unsafe fn annex_b(sample: &CMSampleBuffer) -> Result<Vec<u8>, String> {
    let mut out = Vec::new();
    let keyframe = unsafe {
        sample
            .sample_attachments_array(false)
            .is_none_or(|attachments| {
                attachments.count() == 0 || {
                    let first = attachments.value_at_index(0) as *const CFDictionary;
                    first.is_null()
                        || !(*first).contains_ptr_key(
                            (kCMSampleAttachmentKey_NotSync as *const CFString).cast(),
                        )
                }
            })
    };
    if keyframe {
        let description = unsafe { sample.format_description() }.ok_or("no format description")?;
        let mut count = 0usize;
        let mut index = 0usize;
        loop {
            let (mut pointer, mut size) = (std::ptr::null::<u8>(), 0usize);
            let status = unsafe {
                CMVideoFormatDescriptionGetH264ParameterSetAtIndex(
                    &description,
                    index,
                    &mut pointer,
                    &mut size,
                    &mut count,
                    std::ptr::null_mut(),
                )
            };
            if status != 0 {
                return Err(format!("no H.264 parameter set {index}: {status}"));
            }
            out.extend_from_slice(&START);
            out.extend_from_slice(unsafe { std::slice::from_raw_parts(pointer, size) });
            index += 1;
            if index >= count {
                break;
            }
        }
    }
    let block = unsafe { sample.data_buffer() }.ok_or("no data")?;
    let (mut total, mut pointer) = (0usize, std::ptr::null_mut());
    let status = unsafe { block.data_pointer(0, std::ptr::null_mut(), &mut total, &mut pointer) };
    if status != 0 || pointer.is_null() {
        return Err(format!("the encoded data is not contiguous: {status}"));
    }
    let data = unsafe { std::slice::from_raw_parts(pointer as *const u8, total) };
    let mut at = 0;
    while at + 4 <= data.len() {
        let length =
            u32::from_be_bytes([data[at], data[at + 1], data[at + 2], data[at + 3]]) as usize;
        at += 4;
        let nal = data
            .get(at..at + length)
            .ok_or("a NAL unit runs past its sample")?;
        out.extend_from_slice(&START);
        out.extend_from_slice(nal);
        at += length;
    }
    Ok(out)
}

unsafe extern "C-unwind" fn encoded(
    output: *mut c_void,
    _frame: *mut c_void,
    status: i32,
    _flags: VTEncodeInfoFlags,
    sample: *mut CMSampleBuffer,
) {
    let output = unsafe { &*(output as *const Output) };
    let result = if status != 0 {
        Err(format!("VideoToolbox could not encode the frame: {status}"))
    } else if sample.is_null() {
        Err("VideoToolbox dropped the frame".into())
    } else {
        unsafe { annex_b(&*sample) }
    };
    *output.lock().unwrap_or_else(|p| p.into_inner()) = Some(result);
}

fn set(session: &VTCompressionSession, key: &CFString, value: &CFType) -> Result<(), String> {
    let status = unsafe { VTSessionSetProperty(session.as_ref(), key, Some(value)) };
    if status == 0 {
        Ok(())
    } else {
        Err(format!("VideoToolbox refused {key}: {status}"))
    }
}

impl Encoder {
    /// A real-time hardware session: `bitrate_bps` on average, a keyframe every `gop` frames, `rate` frames a second, no B-frames (each packet is the frame just drawn).
    pub fn new(
        width: u32,
        height: u32,
        bitrate_bps: u32,
        gop: u32,
        rate: f64,
    ) -> Result<Encoder, String> {
        let output: Box<Output> = Box::new(Mutex::new(None));
        let mut session: *mut VTCompressionSession = std::ptr::null_mut();
        let status = unsafe {
            VTCompressionSession::create(
                None,
                width as i32,
                height as i32,
                kCMVideoCodecType_H264,
                None,
                None,
                None,
                Some(encoded),
                (&*output as *const Output).cast_mut().cast(),
                NonNull::from(&mut session),
            )
        };
        let session = NonNull::new(session)
            .filter(|_| status == 0)
            .ok_or_else(|| format!("no VideoToolbox H.264 session: {status}"))?;
        let session = unsafe { CFRetained::from_raw(session) };
        unsafe {
            set(
                &session,
                kVTCompressionPropertyKey_RealTime,
                CFBoolean::new(true),
            )?;
            set(
                &session,
                kVTCompressionPropertyKey_AllowFrameReordering,
                CFBoolean::new(false),
            )?;
            set(
                &session,
                kVTCompressionPropertyKey_ProfileLevel,
                kVTProfileLevel_H264_ConstrainedBaseline_AutoLevel,
            )?;
            set(
                &session,
                kVTCompressionPropertyKey_AverageBitRate,
                &CFNumber::new_i64(i64::from(bitrate_bps)),
            )?;
            set(
                &session,
                kVTCompressionPropertyKey_MaxKeyFrameInterval,
                &CFNumber::new_i64(i64::from(gop)),
            )?;
            set(
                &session,
                kVTCompressionPropertyKey_ExpectedFrameRate,
                &CFNumber::new_f64(rate),
            )?;
        }
        Ok(Encoder {
            session,
            output,
            width: width as usize,
            height: height as usize,
            frame: 0,
            rate: rate.round().max(1.0) as i32,
        })
    }

    /// One NV12 frame (Y, then interleaved UV) as an Annex-B access unit.
    pub fn encode(&mut self, nv12: &[u8]) -> Result<Vec<u8>, String> {
        let (w, h) = (self.width, self.height);
        if nv12.len() != w * h * 3 / 2 {
            return Err(format!(
                "an NV12 frame of {} bytes, not {}",
                nv12.len(),
                w * h * 3 / 2
            ));
        }
        let mut buffer: *mut CVPixelBuffer = std::ptr::null_mut();
        let status = unsafe {
            CVPixelBufferCreate(
                None,
                w,
                h,
                kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange,
                None,
                NonNull::from(&mut buffer),
            )
        };
        let buffer = NonNull::new(buffer)
            .filter(|_| status == 0)
            .ok_or_else(|| format!("no pixel buffer: {status}"))?;
        let buffer: CFRetained<CVPixelBuffer> = unsafe { CFRetained::from_raw(buffer) };
        unsafe {
            CVPixelBufferLockBaseAddress(&buffer, CVPixelBufferLockFlags(0));
            for (plane, rows, bytes) in [(0usize, h, &nv12[..w * h]), (1, h / 2, &nv12[w * h..])] {
                let base = CVPixelBufferGetBaseAddressOfPlane(&buffer, plane) as *mut u8;
                let stride = CVPixelBufferGetBytesPerRowOfPlane(&buffer, plane);
                for (row, line) in bytes.chunks_exact(w).take(rows).enumerate() {
                    std::ptr::copy_nonoverlapping(line.as_ptr(), base.add(row * stride), w);
                }
            }
            CVPixelBufferUnlockBaseAddress(&buffer, CVPixelBufferLockFlags(0));
        }
        let at = unsafe { CMTime::new(self.frame, self.rate) };
        self.frame += 1;
        let status = unsafe {
            self.session.encode_frame(
                &buffer,
                at,
                kCMTimeInvalid,
                None,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
            )
        };
        if status != 0 {
            return Err(format!("VideoToolbox would not take the frame: {status}"));
        }
        // Real time with no reordering: the frame comes out now.
        unsafe { self.session.complete_frames(kCMTimeInvalid) };
        self.output
            .lock()
            .unwrap_or_else(|p| p.into_inner())
            .take()
            .unwrap_or_else(|| Err("VideoToolbox gave nothing for the frame".into()))
    }
}

impl Drop for Encoder {
    fn drop(&mut self) {
        unsafe { self.session.invalidate() };
    }
}

#[cfg(test)]
mod tests {
    use super::Encoder;

    /// NAL unit types in an Annex-B stream.
    fn nal_types(stream: &[u8]) -> Vec<u8> {
        stream
            .windows(5)
            .filter(|w| w[..4] == [0, 0, 0, 1])
            .map(|w| w[4] & 0x1f)
            .collect()
    }

    #[test]
    fn frames_come_out_as_annex_b_with_parameter_sets_before_each_keyframe() {
        let (w, h) = (320usize, 240usize);
        let mut encoder = Encoder::new(w as u32, h as u32, 2_000_000, 10, 30.0).unwrap();
        let mut stream = Vec::new();
        for i in 0..25 {
            let mut nv12 = vec![0u8; w * h * 3 / 2];
            for (at, y) in nv12[..w * h].iter_mut().enumerate() {
                *y = ((at % w + i * 4) % 220 + 16) as u8;
            }
            nv12[w * h..].fill(128);
            let unit = encoder.encode(&nv12).unwrap();
            let types = nal_types(&unit);
            assert!(!types.is_empty(), "frame {i} has no NAL units");
            if types.contains(&5) {
                assert!(
                    types.starts_with(&[7, 8]),
                    "keyframe {i} without SPS and PPS first: {types:?}"
                );
            }
            stream.extend_from_slice(&unit);
        }
        let keyframes = nal_types(&stream).iter().filter(|&&t| t == 5).count();
        assert!(
            keyframes >= 2,
            "a keyframe every 10 frames, got {keyframes} in 25"
        );
        if let Ok(path) = std::env::var("VT_TEST_OUT") {
            std::fs::write(path, &stream).unwrap();
        }
    }
}
