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

//! Reads a message's capture stamp straight from its LCM bytes, without decoding the message.

// stamp_offset: where each type in dimos/messages keeps its stamp and what its payloads start
// with, worked out from its definition.
dimos_module_macros::stamp_offsets!();

const FINGERPRINT_BYTES: usize = 8;

/// Names with no definition of their own, and the type whose bytes they carry.
const ALIASES: [(&str, &str); 1] = [("nav_msgs.LineSegments3D", "nav_msgs.Path")];

/// Where the LCM type `message_name` (`sensor_msgs.Image`) keeps its stamp, if it has one.
pub(crate) fn offset(message_name: &str) -> Option<StampOffset> {
    let defined = ALIASES
        .iter()
        .find(|(alias, _)| *alias == message_name)
        .map_or(message_name, |(_, defined)| defined);
    stamp_offset(defined)
}

/// The stamp in Unix nanoseconds. None when it is unset, or the payload has none, or the
/// payload is not laid out as the type: a class may encode its own layout under a type's name.
pub(crate) fn read(payload: &[u8], at: StampOffset) -> Option<u64> {
    if payload.get(..FINGERPRINT_BYTES)? != at.fingerprint.to_be_bytes() {
        return None;
    }
    if let Some(count) = at.count {
        if int32_at(payload, count)? <= 0 {
            return None;
        }
    }
    let sec = int32_at(payload, at.seconds)?;
    let nsec = int32_at(payload, at.seconds + 4)?;
    if sec <= 0 {
        return None;
    }
    u64::try_from(i64::from(sec) * 1_000_000_000 + i64::from(nsec)).ok()
}

fn int32_at(payload: &[u8], offset: usize) -> Option<i32> {
    let bytes = payload.get(offset..offset + 4)?;
    Some(i32::from_be_bytes(bytes.try_into().ok()?))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn payload(of: StampOffset, int32s: &[i32]) -> Vec<u8> {
        let mut payload = of.fingerprint.to_be_bytes().to_vec();
        for value in int32s {
            payload.extend(value.to_be_bytes());
        }
        payload
    }

    #[test]
    fn reads_a_set_stamp_and_nothing_else() {
        // An Image starts with data_length, then its header: seq, seconds, nanoseconds.
        let image = offset("sensor_msgs.Image").unwrap();
        let stamped = payload(image, &[3, 7, 1_800_000_000, 250_000_000, 5]);
        assert_eq!(read(&stamped, image), Some(1_800_000_000_250_000_000));
        let unset = payload(image, &[3, 7, 0, 250_000_000, 5]);
        assert_eq!(read(&unset, image), None);

        // A TFMessage is transforms_length, then each transform, header first.
        let tf = offset("tf2_msgs.TFMessage").unwrap();
        let one_transform = payload(tf, &[1, 7, 1_800_000_000, 250_000_000]);
        assert_eq!(read(&one_transform, tf), Some(1_800_000_000_250_000_000));
        let no_transforms = payload(tf, &[0, 7, 1_800_000_000, 250_000_000]);
        assert_eq!(read(&no_transforms, tf), None);
        // The same bytes under another type's fingerprint are some other layout.
        assert_eq!(read(&one_transform, image), None);

        assert_eq!(offset("nav_msgs.LineSegments3D"), offset("nav_msgs.Path"));
        assert_eq!(offset("std_msgs.String"), None);
    }
}
