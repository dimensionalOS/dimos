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

//! O(1)-snapshot stores for the off-scan-thread jobs: `Appended<T>` (append-only chunked arena read without locks),
//! `KeyFrames`/`Closures` (fixed data appended; the adopted solve's poses/weights swapped in as an `Arc`).

use crate::candidates::similarity_discovery::Descriptor;
use crate::gsc_pgo::{CommittedClosure, KeyPoseWithCloud};
use crate::mat3::{self, Mat3, Vec3};
use crate::pointcloud::PointCloud;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock};

/// One arena segment: segment k holds slots 2^k - 1 .. 2^(k+1) - 1, so `usize::BITS` segments cover every index.
type Segment<T> = Box<[OnceLock<T>]>;

/// A segmented arena, each slot set once; readers only read slots below a length they were handed. Segments double
/// in size (Dechev et al. 2006's lock-free vector layout), so it has no capacity limit and no chunk size to pick.
struct Arena<T> {
    segments: [OnceLock<Segment<T>>; usize::BITS as usize],
}

/// (segment, slot in it) of `index`: index + 1 = 2^segment + slot.
fn locate(index: usize) -> (usize, usize) {
    let position = index + 1;
    let segment = (usize::BITS - 1 - position.leading_zeros()) as usize;
    (segment, position - (1 << segment))
}

impl<T> Arena<T> {
    fn new() -> Arena<T> {
        Arena {
            segments: std::array::from_fn(|_| OnceLock::new()),
        }
    }
    fn set(&self, index: usize, value: T) {
        let (segment, slot) = locate(index);
        let segment = self.segments[segment]
            .get_or_init(|| (0..1usize << segment).map(|_| OnceLock::new()).collect());
        if segment[slot].set(value).is_err() {
            panic!("arena slot {index} set twice");
        }
    }
    fn get(&self, index: usize) -> &T {
        let (segment, slot) = locate(index);
        self.segments[segment]
            .get()
            .and_then(|segment| segment[slot].get())
            .expect("arena slot read before it was set")
    }
}

/// An append-only sequence: the shared arena and how much of it this handle sees. Cloning it is a snapshot.
pub struct Appended<T> {
    arena: Arc<Arena<T>>,
    len: usize,
}

impl<T> Clone for Appended<T> {
    fn clone(&self) -> Self {
        Appended {
            arena: self.arena.clone(),
            len: self.len,
        }
    }
}

impl<T> Default for Appended<T> {
    fn default() -> Self {
        Appended {
            arena: Arc::new(Arena::new()),
            len: 0,
        }
    }
}

impl<T> Appended<T> {
    pub fn len(&self) -> usize {
        self.len
    }
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
    pub fn get(&self, index: usize) -> &T {
        assert!(
            index < self.len,
            "index {index} past the {} appended",
            self.len
        );
        self.arena.get(index)
    }
    pub fn last(&self) -> Option<&T> {
        self.len.checked_sub(1).map(|k| self.arena.get(k))
    }
    /// Append (only through the one handle that owns the sequence; snapshots never see past their length).
    pub(crate) fn push(&mut self, value: T) {
        self.arena.set(self.len, value);
        self.len += 1;
    }
}

impl<T> std::ops::Index<usize> for Appended<T> {
    type Output = T;
    fn index(&self, index: usize) -> &T {
        self.get(index)
    }
}

/// What a keyframe never changes after it is made, except that graph simplification may drop its cloud and descriptor.
pub struct KeyFixed {
    pub rotation_local: Mat3,
    pub translation_local: Vec3,
    pub time: f64,
    /// Box (min xyz, max xyz) in this keyframe's frame around every scan since the previous keyframe; empty is +inf / -inf.
    pub scan_box: [f32; 6],
    heavy: Mutex<Heavy>,
    /// The removal stamp it was simplified away at (`KeyFrames::remove`); `u64::MAX` while it keeps its cloud.
    removed_at: AtomicU64,
}

/// A keyframe's memory-heavy parts: its body-frame cloud and scan-context descriptor.
struct Heavy {
    body_cloud: Option<Arc<PointCloud>>,
    descriptor: Arc<Descriptor>,
}

impl KeyFixed {
    pub fn new(
        rotation_local: Mat3,
        translation_local: Vec3,
        time: f64,
        body_cloud: Option<Arc<PointCloud>>,
        descriptor: Arc<Descriptor>,
    ) -> KeyFixed {
        KeyFixed {
            rotation_local,
            translation_local,
            time,
            scan_box: EMPTY_BOX,
            heavy: Mutex::new(Heavy {
                body_cloud,
                descriptor,
            }),
            removed_at: AtomicU64::new(u64::MAX),
        }
    }
    pub fn with_scan_box(mut self, scan_box: [f32; 6]) -> KeyFixed {
        self.scan_box = scan_box;
        self
    }
}

/// A box with nothing in it: min +inf, max -inf.
pub const EMPTY_BOX: [f32; 6] = [
    f32::INFINITY,
    f32::INFINITY,
    f32::INFINITY,
    f32::NEG_INFINITY,
    f32::NEG_INFINITY,
    f32::NEG_INFINITY,
];

/// The newest adopted solve's global poses (the first `rotations.len()` keyframes), built on its thread.
#[derive(Default)]
pub struct SolvedPoses {
    pub rotations: Vec<Mat3>,
    pub positions: Vec<Vec3>,
}

/// The keyframes (see the module). Cloning is a snapshot: it never sees a keyframe simplified away after it was taken lose its cloud.
#[derive(Clone)]
pub struct KeyFrames {
    fixed: Appended<KeyFixed>,
    solved: Arc<SolvedPoses>,
    ride_rotation: Mat3,
    ride_translation: Vec3,
    /// Removals this snapshot sees (`removed_at <= removals` reads as removed), and the guard its removals' clouds wait on.
    removals: u64,
    guard: Arc<()>,
}

impl Default for KeyFrames {
    fn default() -> Self {
        KeyFrames {
            fixed: Appended::default(),
            solved: Arc::new(SolvedPoses::default()),
            ride_rotation: mat3::identity(),
            ride_translation: [0.0; 3],
            removals: 0,
            guard: Arc::new(()),
        }
    }
}

impl KeyFrames {
    pub fn len(&self) -> usize {
        self.fixed.len()
    }
    pub fn is_empty(&self) -> bool {
        self.fixed.is_empty()
    }
    pub fn fixed(&self, k: usize) -> &KeyFixed {
        self.fixed.get(k)
    }
    /// Keyframe `k`'s global pose: the newest solve's, or its odometry pose ridden on that solve's newest correction.
    /// Keyframe `k`'s box around its scans, in its own frame (`KeyFixed::scan_box`).
    pub fn scan_box(&self, k: usize) -> [f32; 6] {
        self.fixed.get(k).scan_box
    }
    pub fn global(&self, k: usize) -> (Mat3, Vec3) {
        if k < self.solved.rotations.len() {
            return (self.solved.rotations[k], self.solved.positions[k]);
        }
        let fixed = self.fixed.get(k);
        (
            mat3::mat_mul(&self.ride_rotation, &fixed.rotation_local),
            mat3::add(
                &mat3::mat_vec(&self.ride_rotation, &fixed.translation_local),
                &self.ride_translation,
            ),
        )
    }
    /// Keyframes the newest adopted solve placed (the rest ride its correction).
    pub fn solved_len(&self) -> usize {
        self.solved.rotations.len()
    }
    pub fn position(&self, k: usize) -> Vec3 {
        self.global(k).1
    }
    pub fn rotation(&self, k: usize) -> Mat3 {
        self.global(k).0
    }
    /// Keyframe `k` whole (its cloud shared).
    pub fn get(&self, k: usize) -> KeyPoseWithCloud {
        let fixed = self.fixed.get(k);
        let (rotation_global, translation_global) = self.global(k);
        KeyPoseWithCloud {
            rotation_local: fixed.rotation_local,
            translation_local: fixed.translation_local,
            rotation_global,
            translation_global,
            time: fixed.time,
            body_cloud: self.body_cloud(k),
        }
    }
    /// Whether keyframe `k` was simplified away as this snapshot sees it (its cloud and descriptor gone).
    pub fn is_removed(&self, k: usize) -> bool {
        self.fixed.get(k).removed_at.load(Ordering::Acquire) <= self.removals
    }
    /// Keyframe `k`'s body-frame cloud; None without one or once simplified away (as this snapshot sees it).
    pub fn body_cloud(&self, k: usize) -> Option<Arc<PointCloud>> {
        if self.is_removed(k) {
            return None;
        }
        self.fixed.get(k).heavy.lock().unwrap().body_cloud.clone()
    }
    /// Keyframe `k`'s scan-context descriptor; empty without a cloud or once simplified away (as this snapshot sees it).
    pub fn descriptor(&self, k: usize) -> Arc<Descriptor> {
        if self.is_removed(k) {
            return Arc::new(Descriptor::empty());
        }
        self.fixed.get(k).heavy.lock().unwrap().descriptor.clone()
    }
    /// Simplify keyframe `k` away: newer snapshots no longer see its cloud or descriptor. Returns the guard older snapshots hold;
    /// `release` the keyframe once no one else holds it.
    pub(crate) fn remove(&mut self, k: usize) -> Arc<()> {
        self.removals += 1;
        self.fixed
            .get(k)
            .removed_at
            .store(self.removals, Ordering::Release);
        std::mem::replace(&mut self.guard, Arc::new(()))
    }
    /// Free a removed keyframe's cloud and descriptor (no snapshot that could read them is left).
    pub(crate) fn release(&self, k: usize) {
        let mut heavy = self.fixed.get(k).heavy.lock().unwrap();
        heavy.body_cloud = None;
        heavy.descriptor = Arc::new(Descriptor::empty());
    }
    pub fn last(&self) -> Option<KeyPoseWithCloud> {
        self.len().checked_sub(1).map(|k| self.get(k))
    }
    pub fn iter(&self) -> impl Iterator<Item = KeyPoseWithCloud> + '_ {
        (0..self.len()).map(|k| self.get(k))
    }
    pub fn range(
        &self,
        range: std::ops::Range<usize>,
    ) -> impl Iterator<Item = KeyPoseWithCloud> + '_ {
        range.map(|k| self.get(k))
    }
    pub(crate) fn push(&mut self, fixed: KeyFixed) {
        self.fixed.push(fixed);
    }
    /// Adopt a solve's poses (its first keyframes) and the correction the rest ride on: an `Arc` swap.
    pub(crate) fn adopt(
        &mut self,
        solved: Arc<SolvedPoses>,
        ride_rotation: Mat3,
        ride_translation: Vec3,
    ) {
        self.solved = solved;
        self.ride_rotation = ride_rotation;
        self.ride_translation = ride_translation;
    }
}

/// What a committed closure never changes: its pair, relative pose and fitness, and the search's confidence and yank.
#[derive(Clone, Copy)]
pub struct ClosureFixed {
    pub source_id: usize,
    pub target_id: usize,
    pub rotation_offset: Mat3,
    pub translation_offset: Vec3,
    pub score: f64,
    /// The closure's noise in `Edge` order (`GscPgo::commit_closure_with_noise`).
    pub noise: crate::solve::Noise,
    pub fit_confidence: f64,
    pub yank_stdevs: f64,
}

/// The committed closures (see the module). Cloning is a snapshot.
#[derive(Clone, Default)]
pub struct Closures {
    fixed: Appended<ClosureFixed>,
    weights: Arc<Vec<f64>>,
}

impl Closures {
    pub fn len(&self) -> usize {
        self.fixed.len()
    }
    pub fn is_empty(&self) -> bool {
        self.fixed.is_empty()
    }
    pub fn fixed(&self, i: usize) -> &ClosureFixed {
        self.fixed.get(i)
    }
    /// Closure `i`'s weight from the newest adopted solve (NaN until a solve has judged it).
    pub fn weight(&self, i: usize) -> f64 {
        self.weights.get(i).copied().unwrap_or(f64::NAN)
    }
    pub fn get(&self, i: usize) -> CommittedClosure {
        let fixed = self.fixed.get(i);
        CommittedClosure {
            source_id: fixed.source_id,
            target_id: fixed.target_id,
            rotation_offset: fixed.rotation_offset,
            translation_offset: fixed.translation_offset,
            score: fixed.score,
            noise: fixed.noise,
            gnc_weight: self.weight(i),
        }
    }
    pub fn iter(&self) -> impl Iterator<Item = CommittedClosure> + '_ {
        (0..self.len()).map(|i| self.get(i))
    }
    pub(crate) fn push(&mut self, fixed: ClosureFixed) {
        self.fixed.push(fixed);
    }
    /// Adopt a solve's weights (the closures dispatched to it): an `Arc` swap.
    pub(crate) fn adopt(&mut self, weights: Arc<Vec<f64>>) {
        self.weights = weights;
    }
}

#[cfg(test)]
mod arena_tests {
    use super::{locate, Appended};

    /// Segments tile the indices with no gap or overlap, and an appended sequence reads back what it was given.
    #[test]
    fn segments_tile_every_index() {
        assert_eq!(locate(0), (0, 0));
        assert_eq!((locate(1), locate(2), locate(3)), ((1, 0), (1, 1), (2, 0)));
        for index in 1..5000usize {
            let ((a, i), (b, j)) = (locate(index - 1), locate(index));
            assert!(
                (b == a && j == i + 1) || (b == a + 1 && j == 0 && i + 1 == 1 << a),
                "{index}"
            );
        }
        assert_eq!(
            locate(usize::MAX - 1),
            (usize::BITS as usize - 1, (1 << (usize::BITS - 1)) - 1)
        );
        let mut sequence = Appended::default();
        for k in 0..3000usize {
            sequence.push(k * 7);
        }
        let snapshot = sequence.clone();
        sequence.push(1);
        assert_eq!(snapshot.len(), 3000);
        assert!((0..3000).all(|k| snapshot[k] == k * 7));
        assert_eq!(sequence[3000], 1);
    }
}
