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

//! The CRC-32 (poly 0x04c11db7, MSB first) Unitree's firmware checks on every rt/lowcmd, over its C struct's words.

use crate::wire::LowCmd;

const POLYNOMIAL: u32 = 0x04c1_1db7;

/// CRC-32 over `words`, most significant bit first.
pub fn crc32(words: &[u32]) -> u32 {
    let mut crc = u32::MAX;
    for &word in words {
        for bit in (0..u32::BITS).rev() {
            let carry = crc >> (u32::BITS - 1) == 1;
            crc <<= 1;
            if carry {
                crc ^= POLYNOMIAL;
            }
            if word >> bit & 1 == 1 {
                crc ^= POLYNOMIAL;
            }
        }
    }
    crc
}

/// The words of `unitree_hg::LowCmd_` as its C struct lays them out (each motor padded to 4 bytes), crc excluded.
fn low_cmd_words(cmd: &LowCmd) -> Vec<u32> {
    let mut words = vec![u32::from(cmd.mode_pr) | u32::from(cmd.mode_machine) << 8];
    for motor in &cmd.motor_cmd {
        words.push(u32::from(motor.mode));
        words.extend([motor.q, motor.dq, motor.tau, motor.kp, motor.kd].map(f32::to_bits));
        words.push(motor.reserve);
    }
    words.extend(cmd.reserve);
    words
}

/// `cmd` with its crc set.
pub fn sign(mut cmd: LowCmd) -> LowCmd {
    cmd.crc = crc32(&low_cmd_words(&cmd));
    cmd
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_unitree_on_its_reference_command() {
        let bytes = crate::wire::tests::unhex(include_str!("../tests/fixtures/lowcmd.hex"));
        let (cmd, _) =
            rustdds::cdr_encoding::from_bytes::<LowCmd, byteorder::LittleEndian>(&bytes[4..])
                .unwrap();
        let unsigned = LowCmd { crc: 0, ..cmd };
        assert_eq!(sign(unsigned).crc, cmd.crc);
    }
}
