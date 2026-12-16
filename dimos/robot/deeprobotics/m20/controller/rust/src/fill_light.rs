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

//! basic_server's fill lights (front and back headlights): DeviceControl's held /LED/FILL value, each set sent to m20_ctrlmcu.

use std::sync::atomic::{AtomicI32, Ordering};
use std::sync::Mutex;

use serde::Serialize;
use tracing::info;

/// The two halves of /LED/FILL's int32 as basic_server packs it: `back | front << 16`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize)]
pub struct Sides {
    pub front: u16,
    pub back: u16,
}

impl Sides {
    pub fn from_vendor(value: i32) -> Sides {
        Sides {
            front: (value as u32 >> 16) as u16,
            back: value as u16,
        }
    }

    pub fn to_vendor(self) -> i32 {
        (u32::from(self.back) | u32::from(self.front) << 16) as i32
    }
}

type Sink = Box<dyn Fn(i32) + Send + Sync>;

/// The held /LED/FILL value (0 at start, as DeviceControl's) and where a set one is sent.
#[derive(Default)]
pub struct FillLight {
    held: AtomicI32,
    sink: Mutex<Option<Sink>>,
}

impl FillLight {
    /// Where each set value goes (the module's fill_light output).
    pub fn connect(&self, sink: impl Fn(i32) + Send + Sync + 'static) {
        *self.sink.lock().unwrap_or_else(|p| p.into_inner()) = Some(Box::new(sink));
    }

    /// SetLED_FILL: held first, then sent (basic_server reports the requested value, not the MCU's answer).
    pub fn set(&self, value: i32) {
        self.held.store(value, Ordering::Relaxed);
        info!(fill_light = ?Sides::from_vendor(value), "fill lights");
        if let Some(sink) = self.sink.lock().unwrap_or_else(|p| p.into_inner()).as_ref() {
            sink(value);
        }
    }

    pub fn held(&self) -> Sides {
        Sides::from_vendor(self.held.load(Ordering::Relaxed))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;

    #[test]
    fn sides_pack_back_low_front_high_as_basic_server() {
        let both = Sides { front: 1, back: 1 };
        assert_eq!(both.to_vendor(), 0x0001_0001);
        assert_eq!(Sides { front: 1, back: 0 }.to_vendor(), 0x0001_0000);
        assert_eq!(Sides::from_vendor(0x0001_0000), Sides { front: 1, back: 0 });
        assert_eq!(
            Sides::from_vendor(-1),
            Sides {
                front: 0xffff,
                back: 0xffff
            }
        );
    }

    #[test]
    fn a_set_value_is_held_and_sent() {
        let light = FillLight::default();
        assert_eq!(light.held(), Sides::default());
        let sent = Arc::new(Mutex::new(Vec::new()));
        let into = sent.clone();
        light.connect(move |value| into.lock().unwrap().push(value));
        light.set(0x0001_0000);
        assert_eq!(light.held(), Sides { front: 1, back: 0 });
        assert_eq!(*sent.lock().unwrap(), [0x0001_0000]);
    }
}
