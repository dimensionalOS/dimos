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

//! basic_server's status LEDs (LEDControlThread 0x14e268): the robot's state -> led_status for m20_ctrlmcu.

use crate::app_reports::{motion_state, PackView, RobotView};

/// One LedStatusLight entry; basic_server pushes one colour at most, so color1 is always 0.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Entry {
    pub kind: u8,
    pub dir: u8,
    pub num: u8,
    pub cycle: u8,
    pub color: u8,
}

const fn lit(kind: u8, num: u8, cycle: u8, color: u8) -> Entry {
    Entry {
        kind,
        dir: 0,
        num,
        cycle,
        color,
    }
}

/// Everything the vendor's rules read. Ours has no sleep, indication timer, OOA or planner error: false here.
#[derive(Debug, Clone, Default)]
pub struct LedInputs {
    /// onIndicationLed's flag (battery-low fault, nav exceptions, auto sleep pending)
    pub indication: bool,
    pub asleep: bool,
    /// /HES_STATUS == 1
    pub hard_stop: bool,
    /// /MOTION_INFO's motion state (-1 before the controller runs)
    pub motion_state: i32,
    /// /MOTION_STATUS common_error bit 4
    pub common_error_bit4: bool,
    /// /OOA_STATUS 3, or /PLANNER_STATUS 1002 / 2004 / 2005
    pub navigation_error: bool,
    /// /CHARGE_STATUS state (2 = charging)
    pub charger_state: i32,
    /// /BATTERY_DATA in its order: (battery_level, mos_state bit 0)
    pub batteries: Vec<(u8, bool)>,
    /// any app packet ever parsed (ParseData sets it, nothing clears it)
    pub app_talked: bool,
    pub usage_mode: i32,
    pub gait: u32,
    pub direction: i32,
}

impl LedInputs {
    /// What the controller knows at one snapshot.
    pub fn of(robot: &RobotView, packs: Option<&[PackView; 2]>, app_talked: bool) -> LedInputs {
        LedInputs {
            hard_stop: robot.hard_stop == Some(1),
            motion_state: motion_state(robot.state),
            charger_state: robot.charger_state,
            batteries: packs
                .map(|p| {
                    p.iter()
                        .map(|b| (b.level_percent, b.charge_mos_on))
                        .collect()
                })
                .unwrap_or_default(),
            app_talked,
            usage_mode: robot.usage_mode,
            gait: robot.gait,
            direction: robot.direction,
            ..LedInputs::default()
        }
    }
}

/// One battery's entry while charging: level 0 -> off, charge MOS off -> 4 of colour 1, else level/25 of colour 2.
fn battery_entry(level: u8, mos_on: bool) -> Entry {
    if level == 0 {
        lit(1, 0, 1, 0)
    } else if !mos_on {
        lit(1, 4, 1, 1)
    } else {
        lit(1, level / 25, 1, 2)
    }
}

/// Entries A and B, the first rule that matches (in the vendor's order).
pub fn entries(i: &LedInputs) -> (Option<Entry>, Option<Entry>) {
    let both = |e: Entry| (Some(e), Some(e));
    if i.indication {
        return both(lit(5, 0, 1, 4));
    }
    if i.asleep {
        return both(lit(4, 0, 4, 1));
    }
    if i.hard_stop || i.motion_state == 2 {
        return both(lit(0, 0, 1, 4));
    }
    if i.common_error_bit4 {
        return both(lit(5, 0, 1, 5));
    }
    if i.navigation_error {
        return both(lit(5, 0, 1, 4));
    }
    if i.charger_state == 2 {
        // index 1 -> A, index 0 (and any later one, overwriting) -> B; none at all leaves both empty
        let mut a = None;
        let mut b = None;
        for (index, &(level, mos)) in i.batteries.iter().enumerate() {
            let entry = Some(battery_entry(level, mos));
            if index == 1 {
                a = entry;
            } else {
                b = entry;
            }
        }
        return (a, b);
    }
    if matches!(i.motion_state, 0 | 4) {
        return both(lit(0, 0, 1, 1));
    }
    if !i.app_talked {
        return (
            Some(lit(2, 0, 1, 1)),
            Some(Entry {
                dir: 1,
                ..lit(2, 0, 1, 1)
            }),
        );
    }
    if matches!(i.usage_mode, 1 | 2) {
        return (Some(lit(0, 0, 1, 3)), None);
    }
    if (0x2001..=0x2004).contains(&i.gait) {
        return (Some(lit(4, 0, 1, 1)), None);
    }
    if i.motion_state == 17 {
        return (Some(lit(0, 0, 1, 1)), None);
    }
    (None, None)
}

/// The `led_status` message: 6 bytes per entry, [A, B] (direction 0) or [B, A]; an empty entry is all zeros.
pub fn led_status(i: &LedInputs) -> [u8; 12] {
    let (a, b) = entries(i);
    let (first, second) = if i.direction == 0 { (a, b) } else { (b, a) };
    let bytes =
        |e: Option<Entry>| e.map_or([0u8; 6], |e| [e.kind, e.dir, e.num, e.cycle, e.color, 0]);
    let mut out = [0u8; 12];
    out[..6].copy_from_slice(&bytes(first));
    out[6..].copy_from_slice(&bytes(second));
    out
}

/// The 16 payload bytes ctrlmcu_node puts on the wire for `led_status` (entry i -> [i+1, type, dir, num, cycle, c0, c1, 0]).
pub fn wire_payload(status: &[u8; 12]) -> [u8; 16] {
    let mut out = [0u8; 16];
    for i in 0..2 {
        out[i * 8] = i as u8 + 1;
        out[i * 8 + 1..i * 8 + 7].copy_from_slice(&status[i * 6..i * 6 + 6]);
    }
    out
}

/// Publish-on-change, as LEDControlThread compares with the last message sent (none at first: the first always goes).
#[derive(Default)]
pub struct LedChanges {
    last: Option<[u8; 12]>,
}

impl LedChanges {
    pub fn next(&mut self, inputs: &LedInputs) -> Option<[u8; 12]> {
        let status = led_status(inputs);
        (self.last != Some(status)).then(|| {
            self.last = Some(status);
            status
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(text: &str) -> Vec<u8> {
        text.split_whitespace()
            .map(|b| u8::from_str_radix(b, 16).unwrap())
            .collect()
    }

    fn talked(motion_state: i32) -> LedInputs {
        LedInputs {
            app_talked: true,
            motion_state,
            ..LedInputs::default()
        }
    }

    /// Every distinct LED payload ctrlmcu_node logged (m20-ctrlmcu's vendor_sent_frames.tsv), with a state that makes it.
    #[test]
    fn the_logged_vendor_led_frames() {
        let cases: Vec<(LedInputs, &str)> = vec![
            // usage mode 1 (navigation): 197 frames
            (
                LedInputs {
                    usage_mode: 1,
                    motion_state: 17,
                    ..talked(17)
                },
                "01 00 00 00 01 03 00 00 02 00 00 00 00 00 00 00",
            ),
            // lying / passive: 173
            (talked(4), "01 00 00 00 01 01 00 00 02 00 00 00 01 01 00 00"),
            (talked(0), "01 00 00 00 01 01 00 00 02 00 00 00 01 01 00 00"),
            // RL control, regular mode: 110
            (
                talked(17),
                "01 00 00 00 01 01 00 00 02 00 00 00 00 00 00 00",
            ),
            // standing up: both empty
            (talked(1), "01 00 00 00 00 00 00 00 02 00 00 00 00 00 00 00"),
            // no app yet
            (
                talked(17).with_app(false),
                "01 02 00 00 01 01 00 00 02 02 01 00 01 01 00 00",
            ),
            // asleep
            (
                LedInputs {
                    asleep: true,
                    ..talked(4)
                },
                "01 04 00 00 04 01 00 00 02 04 00 00 04 01 00 00",
            ),
            // charging: battery 1 at 73% with its MOS on -> A, battery 0 at 50% -> B
            (
                LedInputs {
                    charger_state: 2,
                    batteries: vec![(50, true), (73, true)],
                    ..talked(4)
                },
                "01 01 00 02 01 02 00 00 02 01 00 02 01 02 00 00",
            ),
            // charging with a pack's MOS off
            (
                LedInputs {
                    charger_state: 2,
                    batteries: vec![(90, false), (90, true)],
                    ..talked(4)
                },
                "01 01 00 03 01 02 00 00 02 01 00 04 01 01 00 00",
            ),
        ];
        for (inputs, wire) in cases {
            assert_eq!(
                wire_payload(&led_status(&inputs)).to_vec(),
                hex(wire),
                "{inputs:?}"
            );
        }
    }

    impl LedInputs {
        fn with_app(mut self, talked: bool) -> Self {
            self.app_talked = talked;
            self
        }
    }

    /// Every LED payload in m20-ctrlmcu's vendor_sent_frames.tsv (25 distinct of 618) comes out of these rules.
    #[test]
    fn every_logged_vendor_led_payload_is_produced() {
        let logged = [
            "01 00 00 00 00 00 00 00 02 00 00 00 00 00 00 00",
            "01 00 00 00 01 01 00 00 02 00 00 00 00 00 00 00",
            "01 00 00 00 01 01 00 00 02 00 00 00 01 01 00 00",
            "01 00 00 00 01 03 00 00 02 00 00 00 00 00 00 00",
            "01 01 00 00 01 00 00 00 02 01 00 00 01 02 00 00",
            "01 01 00 00 01 00 00 00 02 01 00 01 01 02 00 00",
            "01 01 00 00 01 00 00 00 02 01 00 02 01 02 00 00",
            "01 01 00 00 01 00 00 00 02 01 00 03 01 02 00 00",
            "01 01 00 00 01 00 00 00 02 01 00 04 01 02 00 00",
            "01 01 00 01 01 02 00 00 02 01 00 02 01 02 00 00",
            "01 01 00 02 01 02 00 00 02 01 00 00 01 00 00 00",
            "01 01 00 02 01 02 00 00 02 01 00 01 01 02 00 00",
            "01 01 00 02 01 02 00 00 02 01 00 02 01 02 00 00",
            "01 01 00 02 01 02 00 00 02 01 00 03 01 02 00 00",
            "01 01 00 03 01 02 00 00 02 01 00 00 01 00 00 00",
            "01 01 00 03 01 02 00 00 02 01 00 02 01 02 00 00",
            "01 01 00 03 01 02 00 00 02 01 00 03 01 02 00 00",
            "01 01 00 03 01 02 00 00 02 01 00 04 01 02 00 00",
            "01 01 00 04 01 01 00 00 02 01 00 04 01 01 00 00",
            "01 01 00 04 01 02 00 00 02 01 00 00 01 00 00 00",
            "01 01 00 04 01 02 00 00 02 01 00 03 01 02 00 00",
            "01 01 00 04 01 02 00 00 02 01 00 04 01 02 00 00",
            "01 02 00 00 01 01 00 00 02 02 01 00 01 01 00 00",
            "01 04 00 00 04 01 00 00 02 04 00 00 04 01 00 00",
            "01 05 00 00 01 04 00 00 02 05 00 00 01 04 00 00",
        ];
        let mut made = std::collections::BTreeSet::new();
        let levels = [0u8, 10, 30, 55, 80, 100];
        for ms in [-1, 0, 1, 2, 3, 4, 17] {
            for usage in [0, 1, 2] {
                for app in [false, true] {
                    for asleep in [false, true] {
                        for nav_error in [false, true] {
                            let base = LedInputs {
                                usage_mode: usage,
                                asleep,
                                navigation_error: nav_error,
                                ..talked(ms).with_app(app)
                            };
                            made.insert(wire_payload(&led_status(&base)).to_vec());
                            for &l0 in &levels {
                                for &l1 in &levels {
                                    for (m0, m1) in
                                        [(true, true), (true, false), (false, true), (false, false)]
                                    {
                                        let charging = LedInputs {
                                            charger_state: 2,
                                            batteries: vec![(l0, m0), (l1, m1)],
                                            ..base.clone()
                                        };
                                        made.insert(wire_payload(&led_status(&charging)).to_vec());
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        for frame in logged {
            assert!(made.contains(&hex(frame)), "not produced: {frame}");
        }
    }

    #[test]
    fn direction_1_swaps_the_entries_and_hard_stop_beats_charging() {
        let forward = led_status(&LedInputs {
            usage_mode: 1,
            ..talked(17)
        });
        let back = led_status(&LedInputs {
            usage_mode: 1,
            direction: 1,
            ..talked(17)
        });
        assert_eq!(forward[..6], back[6..]);
        assert_eq!(forward[6..], back[..6]);
        let stopped = LedInputs {
            hard_stop: true,
            charger_state: 2,
            batteries: vec![(50, true)],
            ..talked(4)
        };
        assert_eq!(
            entries(&stopped),
            (Some(lit(0, 0, 1, 4)), Some(lit(0, 0, 1, 4)))
        );
    }

    #[test]
    fn publishes_the_first_and_then_only_changes() {
        let mut changes = LedChanges::default();
        assert!(changes.next(&talked(4)).is_some());
        assert!(changes.next(&talked(4)).is_none());
        assert!(changes.next(&talked(0)).is_none(), "same entries as lying");
        assert!(changes.next(&talked(17)).is_some());
    }
}
