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

//! `pgo-eval --keyframe-clouds` file, per keyframe LE: time f64, pressure f32, count u32 (MAX = none), xyz f32s.

use std::io::{self, Read, Write};

/// A keyframe's data time, GSC's pressure when it was made, and its body-frame cloud (the one GSC publishes on `keyframe_cloud`).
#[derive(Debug, Clone, PartialEq)]
pub struct KeyframeCloud {
    pub time: f64,
    pub pressure: f32,
    pub cloud: Option<Vec<[f32; 3]>>,
}

/// Append one keyframe's record.
pub fn write_keyframe(
    out: &mut impl Write,
    time: f64,
    pressure: f32,
    cloud: Option<&[[f32; 3]]>,
) -> io::Result<()> {
    out.write_all(&time.to_le_bytes())?;
    out.write_all(&pressure.to_le_bytes())?;
    let Some(cloud) = cloud else {
        return out.write_all(&u32::MAX.to_le_bytes());
    };
    out.write_all(&(cloud.len() as u32).to_le_bytes())?;
    let mut bytes = Vec::with_capacity(cloud.len() * POINT_BYTES);
    for point in cloud {
        for value in point {
            bytes.extend(value.to_le_bytes());
        }
    }
    out.write_all(&bytes)
}

/// A record's time, pressure and point count.
const HEADER_BYTES: usize = size_of::<f64>() + size_of::<f32>() + size_of::<u32>();
/// One xyz point.
const POINT_BYTES: usize = size_of::<[f32; 3]>();

/// Every record of a keyframe-cloud file, in order.
pub fn read_keyframes(input: &mut impl Read) -> io::Result<Vec<KeyframeCloud>> {
    let mut bytes = Vec::new();
    input.read_to_end(&mut bytes)?;
    let short = || {
        io::Error::new(
            io::ErrorKind::UnexpectedEof,
            "keyframe-cloud file cut short",
        )
    };
    let mut keyframes = Vec::new();
    let mut rest = &bytes[..];
    while !rest.is_empty() {
        if rest.len() < HEADER_BYTES {
            return Err(short());
        }
        let time = f64::from_le_bytes(rest[..8].try_into().expect("8 bytes"));
        let pressure = f32::from_le_bytes(rest[8..12].try_into().expect("4 bytes"));
        let count = u32::from_le_bytes(rest[12..16].try_into().expect("4 bytes"));
        rest = &rest[HEADER_BYTES..];
        let cloud = if count == u32::MAX {
            None
        } else {
            let length = count as usize * POINT_BYTES;
            if rest.len() < length {
                return Err(short());
            }
            let value =
                |i: usize| f32::from_le_bytes(rest[4 * i..4 * i + 4].try_into().expect("4 bytes"));
            let cloud = (0..count as usize)
                .map(|p| [value(3 * p), value(3 * p + 1), value(3 * p + 2)])
                .collect();
            rest = &rest[length..];
            Some(cloud)
        };
        keyframes.push(KeyframeCloud {
            time,
            pressure,
            cloud,
        });
    }
    Ok(keyframes)
}

#[cfg(test)]
mod tests {
    /// Records with and without a cloud read back as written.
    #[test]
    fn round_trips() {
        let mut bytes = Vec::new();
        super::write_keyframe(
            &mut bytes,
            1.5,
            0.25,
            Some(&[[1.0, -2.0, 3.5], [0.0, 0.25, -0.0]]),
        )
        .unwrap();
        super::write_keyframe(&mut bytes, 2.5, 0.0, None).unwrap();
        let read = super::read_keyframes(&mut &bytes[..]).unwrap();
        assert_eq!(read.len(), 2);
        assert_eq!(read[0].cloud.as_ref().unwrap()[1], [0.0, 0.25, -0.0]);
        assert_eq!(read[0].pressure, 0.25);
        assert_eq!((read[1].time, read[1].cloud.is_none()), (2.5, true));
        assert!(super::read_keyframes(&mut &bytes[..20]).is_err());
    }
}
