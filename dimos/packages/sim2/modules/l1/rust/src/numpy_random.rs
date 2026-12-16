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

//! numpy's np.random.default_rng(seed).uniform: a SeedSequence's state seeding PCG64 (XSL RR 128/64), and doubles from its 53 high bits, so a seed draws the numbers numpy draws.

const INIT_A: u32 = 0x43b0_d7e5;
const MULT_A: u32 = 0x931e_8875;
const INIT_B: u32 = 0x8b51_f9dd;
const MULT_B: u32 = 0x58f3_8ded;
const MIX_MULT_L: u32 = 0xca01_f9dd;
const MIX_MULT_R: u32 = 0x4973_f715;
const XSHIFT: u32 = 16;
/// SeedSequence's DEFAULT_POOL_SIZE, in 32-bit words.
const POOL_SIZE: usize = 4;
/// PCG's 128-bit default multiplier.
const MULTIPLIER: u128 = (2_549_297_995_355_413_924 << 64) | 4_865_540_595_714_422_341;

fn hashmix(value: u32, hash: &mut u32) -> u32 {
    let mut value = value ^ *hash;
    *hash = hash.wrapping_mul(MULT_A);
    value = value.wrapping_mul(*hash);
    value ^ (value >> XSHIFT)
}

fn mix(x: u32, y: u32) -> u32 {
    let result = MIX_MULT_L
        .wrapping_mul(x)
        .wrapping_sub(MIX_MULT_R.wrapping_mul(y));
    result ^ (result >> XSHIFT)
}

/// SeedSequence(seed).generate_state(4, uint64).
fn seed_state(seed: u64) -> [u64; 4] {
    // The seed as little-endian 32-bit words, at least one.
    let mut entropy = vec![seed as u32];
    if seed >> 32 != 0 {
        entropy.push((seed >> 32) as u32);
    }
    let mut hash = INIT_A;
    let mut pool = [0u32; POOL_SIZE];
    for (i, slot) in pool.iter_mut().enumerate() {
        *slot = hashmix(entropy.get(i).copied().unwrap_or(0), &mut hash);
    }
    for source in 0..POOL_SIZE {
        for destination in 0..POOL_SIZE {
            if source != destination {
                pool[destination] = mix(pool[destination], hashmix(pool[source], &mut hash));
            }
        }
    }
    for &word in entropy.iter().skip(POOL_SIZE) {
        for slot in pool.iter_mut() {
            *slot = mix(*slot, hashmix(word, &mut hash));
        }
    }
    let mut hash = INIT_B;
    let mut words = [0u32; 8];
    for (i, word) in words.iter_mut().enumerate() {
        let mut value = pool[i % POOL_SIZE] ^ hash;
        hash = hash.wrapping_mul(MULT_B);
        value = value.wrapping_mul(hash);
        *word = value ^ (value >> XSHIFT);
    }
    std::array::from_fn(|i| u64::from(words[2 * i]) | (u64::from(words[2 * i + 1]) << 32))
}

/// numpy's PCG64 bit generator.
pub struct NumpyRandom {
    state: u128,
    increment: u128,
}

impl NumpyRandom {
    /// np.random.default_rng(seed).
    pub fn new(seed: u64) -> NumpyRandom {
        let [s0, s1, i0, i1] = seed_state(seed);
        let (initial, sequence) = (
            (u128::from(s0) << 64) | u128::from(s1),
            (u128::from(i0) << 64) | u128::from(i1),
        );
        let mut random = NumpyRandom {
            state: 0,
            increment: (sequence << 1) | 1,
        };
        random.step();
        random.state = random.state.wrapping_add(initial);
        random.step();
        random
    }

    fn step(&mut self) {
        self.state = self
            .state
            .wrapping_mul(MULTIPLIER)
            .wrapping_add(self.increment);
    }

    fn next_u64(&mut self) -> u64 {
        self.step();
        let state = self.state;
        ((state >> 64) as u64 ^ state as u64).rotate_right((state >> 122) as u32)
    }

    /// The next double in [0, 1), from the top 53 bits.
    fn next_f64(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 * (1.0 / 9_007_199_254_740_992.0)
    }

    /// Generator.uniform(low, high, count).
    pub fn uniform(&mut self, low: f64, high: f64, count: usize) -> Vec<f64> {
        let range = high - low;
        (0..count).map(|_| low + range * self.next_f64()).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_seed_draws_what_numpy_draws() {
        // numpy 2.3: SeedSequence(0).generate_state(4, uint64), default_rng(0).uniform(0, 1, 3), then uniform(0, 2 pi, 1).
        assert_eq!(
            seed_state(0),
            [
                0xdb2cd7e7b0f478be,
                0xabf4641a2c71ba49,
                0x20c6ed6d9d7b8d41,
                0x2c4099de223c39d4
            ]
        );
        let mut random = NumpyRandom::new(0);
        let drawn: Vec<f64> = random.uniform(0.0, 1.0, 3);
        let expected: Vec<f64> = vec![
            f64::from_bits(0x3FE461FD79FB3850),
            f64::from_bits(0x3FD1442F7E20B674),
            f64::from_bits(0x3FA4FA7B529D9BD0),
        ];
        assert_eq!(drawn, expected);
        let turned = random.uniform(0.0, std::f64::consts::TAU, 1);
        assert_eq!(turned, vec![f64::from_bits(0x3FBA95AA12B4C1C2)]);
    }
}
