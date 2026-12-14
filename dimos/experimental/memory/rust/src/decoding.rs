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

use crate::lcm_msgs::foxglove_msgs::CompressedVideo;
use crate::lcm_msgs::geometry_msgs::{
    PointStamped, PoseArray, PoseStamped, PoseWithCovarianceStamped, TwistStamped,
    TwistWithCovarianceStamped, WrenchStamped,
};
use crate::lcm_msgs::nav_msgs::{OccupancyGrid, Odometry, Path};
use crate::lcm_msgs::sensor_msgs::{
    BatteryState, CameraInfo, CompressedImage, Image, Imu, JointState, Joy, PointCloud2,
};
use crate::lcm_msgs::std_msgs::Header;
use crate::lcm_msgs::tf2_msgs::TFMessage;
use crate::lcm_msgs::vision_msgs::{Detection2D, Detection2DArray, Detection3D, Detection3DArray};
use anyhow::{Context, Result};

use crate::{Codec, StreamConfig, IMAGE_PAYLOAD_TYPE};

/// Transport-decoded payload consumed by storage codecs.
#[derive(Debug)]
pub(crate) enum DecodedPayload {
    /// An LCM payload whose storage codecs operate on its canonical wire form.
    Lcm(Vec<u8>),
    /// UTF-8 JSON after removing the existing String transport envelope.
    Json(Vec<u8>),
    /// Images stay typed so JPEG encoding reuses the transport decode.
    Image(Image),
}

/// One decoded and timestamped observation before storage encoding.
#[derive(Debug)]
pub(crate) struct DecodedObservation {
    pub(crate) ts: f64,
    pub(crate) payload: DecodedPayload,
}

/// Decode a transport packet once and normalize it into storage observations.
pub(crate) fn decode(
    stream: &StreamConfig,
    data: &[u8],
    reception_ts: f64,
) -> Result<Vec<DecodedObservation>> {
    if stream.codec == Codec::Json {
        anyhow::ensure!(
            stream.payload_type == "dimos.msgs.std_msgs.String.String",
            "JSON codec requires std_msgs.String"
        );
        let message =
            crate::lcm_msgs::std_msgs::String::decode(data).context("invalid String envelope")?;
        let document: serde_json::Value =
            serde_json::from_str(&message.data).context("invalid JSON document")?;
        let ts = if let Some(field) = &stream.timestamp_field {
            let ts = document
                .get(field)
                .and_then(serde_json::Value::as_f64)
                .context("JSON timestamp field must be a number")?;
            anyhow::ensure!(ts.is_finite(), "JSON timestamp must be finite");
            ts
        } else {
            reception_ts
        };
        return Ok(vec![DecodedObservation {
            ts,
            payload: DecodedPayload::Json(message.data.into_bytes()),
        }]);
    }
    if stream.is_tf() {
        return decode_tf(data);
    }
    if stream.payload_type == IMAGE_PAYLOAD_TYPE {
        let image = Image::decode(data).context("invalid LCM Image")?;
        let ts = header_timestamp(image.header.stamp.sec, image.header.stamp.nsec);
        return Ok(vec![DecodedObservation {
            ts,
            payload: DecodedPayload::Image(image),
        }]);
    }

    let ts = source_timestamp(&stream.payload_type, data, reception_ts)?;
    Ok(vec![DecodedObservation {
        ts,
        payload: DecodedPayload::Lcm(data.to_vec()),
    }])
}

fn decode_tf(data: &[u8]) -> Result<Vec<DecodedObservation>> {
    let message = TFMessage::decode(data).context("invalid LCM TFMessage")?;
    Ok(message
        .transforms
        .into_iter()
        .map(|transform| DecodedObservation {
            ts: header_timestamp(transform.header.stamp.sec, transform.header.stamp.nsec),
            payload: DecodedPayload::Lcm(
                TFMessage {
                    transforms: vec![transform],
                }
                .encode(),
            ),
        })
        .collect())
}

/// Read source time while transport-decoding common stamped LCM payloads.
///
/// Unknown wire formats remain opaque and use reception time.
fn source_timestamp(payload_type: &str, data: &[u8], reception_ts: f64) -> Result<f64> {
    macro_rules! stamped {
        ($message_type:ty) => {{
            let message = <$message_type>::decode(data)
                .with_context(|| format!("invalid LCM {payload_type}"))?;
            (message.header.stamp.sec, message.header.stamp.nsec)
        }};
    }

    let (sec, nsec) = match payload_type {
        "dimos.msgs.geometry_msgs.PointStamped.PointStamped" => stamped!(PointStamped),
        "dimos.msgs.geometry_msgs.PoseArray.PoseArray" => stamped!(PoseArray),
        "dimos.msgs.geometry_msgs.PoseStamped.PoseStamped"
        | "dimos.robot.unitree.type.odometry.Odometry" => stamped!(PoseStamped),
        "dimos.msgs.geometry_msgs.PoseWithCovarianceStamped.PoseWithCovarianceStamped" => {
            stamped!(PoseWithCovarianceStamped)
        }
        "dimos.msgs.geometry_msgs.TwistStamped.TwistStamped" => stamped!(TwistStamped),
        "dimos.msgs.geometry_msgs.TwistWithCovarianceStamped.TwistWithCovarianceStamped" => {
            stamped!(TwistWithCovarianceStamped)
        }
        "dimos.msgs.geometry_msgs.WrenchStamped.WrenchStamped" => stamped!(WrenchStamped),
        "dimos.msgs.nav_msgs.LineSegments3D.LineSegments3D" | "dimos.msgs.nav_msgs.Path.Path" => {
            stamped!(Path)
        }
        "dimos.msgs.nav_msgs.OccupancyGrid.OccupancyGrid" => stamped!(OccupancyGrid),
        "dimos.msgs.nav_msgs.Odometry.Odometry" => stamped!(Odometry),
        "dimos.msgs.std_msgs.Header.Header" => {
            let header = Header::decode(data).context("invalid LCM Header")?;
            (header.stamp.sec, header.stamp.nsec)
        }
        "dimos.msgs.sensor_msgs.BatteryState.BatteryState" => stamped!(BatteryState),
        "dimos.msgs.sensor_msgs.CameraInfo.CameraInfo" => stamped!(CameraInfo),
        "dimos.msgs.sensor_msgs.CompressedImage.CompressedImage" => stamped!(CompressedImage),
        "dimos.msgs.sensor_msgs.Imu.Imu" => stamped!(Imu),
        "dimos.msgs.sensor_msgs.JointState.JointState" => stamped!(JointState),
        "dimos.msgs.sensor_msgs.Joy.Joy" => stamped!(Joy),
        "dimos.msgs.sensor_msgs.PointCloud2.PointCloud2" => stamped!(PointCloud2),
        "dimos.msgs.vision_msgs.Detection2D.Detection2D" => stamped!(Detection2D),
        "dimos.msgs.vision_msgs.Detection2DArray.Detection2DArray" => {
            stamped!(Detection2DArray)
        }
        "dimos.msgs.vision_msgs.Detection3D.Detection3D" => stamped!(Detection3D),
        "dimos.msgs.vision_msgs.Detection3DArray.Detection3DArray" => {
            stamped!(Detection3DArray)
        }
        "dimos.msgs.foxglove_msgs.CompressedVideo.CompressedVideo" => {
            let message = CompressedVideo::decode(data)
                .context("invalid LCM foxglove_msgs.CompressedVideo")?;
            (message.timestamp.sec, message.timestamp.nanosec)
        }
        "dimos.msgs.geometry_msgs.Transform.Transform" => {
            let message = TFMessage::decode(data).context("invalid LCM TFMessage")?;
            let Some(transform) = message.transforms.first() else {
                return Ok(reception_ts);
            };
            (transform.header.stamp.sec, transform.header.stamp.nsec)
        }
        _ => return Ok(reception_ts),
    };
    Ok(header_timestamp(sec, nsec))
}

pub(crate) fn header_timestamp(sec: i32, nsec: i32) -> f64 {
    f64::from(sec) + f64::from(nsec) / 1_000_000_000.0
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lcm_msgs::std_msgs::String as LcmString;
    use crate::lcm_msgs::std_msgs::{Header, Time};

    #[test]
    fn pose_arrays_preserve_source_time_including_zero_and_subsecond_stamps() {
        let stream = StreamConfig {
            port: "pgo_keyframes".into(),
            name: "pgo_keyframes".into(),
            payload_type: "dimos.msgs.geometry_msgs.PoseArray.PoseArray".into(),
            codec: Codec::Lcm,
            timestamp_field: None,
            json_schema: None,
        };
        for (sec, nsec, expected) in [
            (42, 250_000_000, 42.25),
            (0, 0, 0.0),
            (0, 250_000_000, 0.25),
        ] {
            let message = PoseArray {
                header: Header {
                    stamp: Time { sec, nsec },
                    ..Default::default()
                },
                poses: vec![Default::default()],
            };
            let encoded = message.encode();
            let result = decode(&stream, &encoded, 99.0).unwrap();
            assert_eq!(result.len(), 1);
            assert_eq!(result[0].ts, expected);
            let DecodedPayload::Lcm(data) = &result[0].payload else {
                panic!("not LCM")
            };
            assert_eq!(data, &encoded);
        }
    }

    fn json_stream(field: Option<&str>) -> StreamConfig {
        StreamConfig {
            port: "events".into(),
            name: "events".into(),
            payload_type: "dimos.msgs.std_msgs.String.String".into(),
            codec: Codec::Json,
            timestamp_field: field.map(str::to_string),
            json_schema: None,
        }
    }

    #[test]
    fn json_codec_preserves_document_and_explicit_source_time() {
        let text = r#"{"sent":42.25,"label":"拿起积木","counter":2147483647}"#;
        let message = LcmString { data: text.into() };
        let mut result = decode(&json_stream(Some("sent")), &message.encode(), 99.0).unwrap();
        let obs = result.pop().unwrap();
        assert_eq!(obs.ts, 42.25);
        let DecodedPayload::Json(data) = obs.payload else {
            panic!("not JSON")
        };
        assert_eq!(data, text.as_bytes());
        assert_eq!(
            decode(&json_stream(None), &message.encode(), 99.0).unwrap()[0].ts,
            99.0
        );
    }

    #[test]
    fn json_codec_rejects_malformed_or_invalid_explicit_time() {
        for data in ["not json", r#"{"sent":"42"}"#, "{}", r#"{"sent":NaN}"#] {
            let message = LcmString { data: data.into() };
            assert!(decode(&json_stream(Some("sent")), &message.encode(), 99.0).is_err());
        }
    }

    #[test]
    fn ordinary_strings_remain_opaque_and_use_reception_time() {
        let mut stream = json_stream(None);
        stream.codec = Codec::Lcm;
        for data in ["not json", r#"{"ts":42.25}"#] {
            let message = LcmString { data: data.into() };
            let result = decode(&stream, &message.encode(), 99.0).unwrap();
            assert_eq!(result[0].ts, 99.0);
        }
    }
}
