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

/// a set value, and the id of the request it came from (none for the app's LED command)
type Sink = Box<dyn Fn(i32, Option<String>) + Send + Sync>;

/// The held /LED/FILL value (0 at start, as DeviceControl's) and where a set one is sent.
#[derive(Default)]
pub struct FillLight {
    /// a copy of the held value for readers that must not wait (the 1 kHz loop)
    held: AtomicI32,
    /// the sink; held through each read, change and send so concurrent changes land in order
    sink: Mutex<Option<Sink>>,
}

impl FillLight {
    /// Where each set value goes (the module's fill_light output).
    pub fn connect(&self, sink: impl Fn(i32, Option<String>) + Send + Sync + 'static) {
        *self.sink.lock().unwrap_or_else(|p| p.into_inner()) = Some(Box::new(sink));
    }

    /// SetLED_FILL for request `id`: held, then sent (basic_server reports the requested value, not the MCU's answer).
    pub fn request(&self, value: i32, id: String) {
        self.change(|_| Sides::from_vendor(value), Some(id));
    }

    /// The held sides changed by `change` and sent, as one step against other changes.
    pub fn update(&self, change: impl FnOnce(Sides) -> Sides) {
        self.change(change, None);
    }

    fn change(&self, change: impl FnOnce(Sides) -> Sides, id: Option<String>) {
        let sink = self.sink.lock().unwrap_or_else(|p| p.into_inner());
        let sides = change(self.held());
        let value = sides.to_vendor();
        self.held.store(value, Ordering::Relaxed);
        info!(fill_light = ?sides, "fill lights");
        if let Some(sink) = sink.as_ref() {
            sink(value, id);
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
        light.connect(move |value, id| into.lock().unwrap().push((value, id)));
        light.request(0x0001_0000, "a".into());
        light.update(|held| Sides { back: 1, ..held });
        assert_eq!(light.held(), Sides { front: 1, back: 1 });
        assert_eq!(
            *sent.lock().unwrap(),
            [(0x0001_0000, Some("a".into())), (0x0001_0001, None)]
        );
    }

    #[test]
    fn one_side_changes_from_many_threads_all_land_and_the_last_send_is_the_held_value() {
        let light = Arc::new(FillLight::default());
        let sent = Arc::new(Mutex::new(Vec::new()));
        let into = sent.clone();
        light.connect(move |value, _| into.lock().unwrap().push(value));
        let threads: Vec<_> = [true, false]
            .into_iter()
            .map(|front| {
                let light = light.clone();
                std::thread::spawn(move || {
                    for _ in 0..1000 {
                        light.update(|held| {
                            if front {
                                Sides {
                                    front: held.front + 1,
                                    ..held
                                }
                            } else {
                                Sides {
                                    back: held.back + 1,
                                    ..held
                                }
                            }
                        });
                    }
                })
            })
            .collect();
        for thread in threads {
            thread.join().unwrap();
        }
        assert_eq!(
            light.held(),
            Sides {
                front: 1000,
                back: 1000
            }
        );
        assert_eq!(sent.lock().unwrap().last(), Some(&light.held().to_vendor()));
    }
}
