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

//! `GraphSimplify`: folded edges and closures against the chained steps, riding nodes, the per-pair cap.

use super::*;
use crate::solve::odometry_edges;
use crate::store::KeyFixed;

fn chain(poses: &[(f64, f64, f64)]) -> KeyFrames {
    let mut key_poses = KeyFrames::default();
    for (i, &(x, y, yaw)) in poses.iter().enumerate() {
        key_poses.push(KeyFixed::new(
            mat3::rot_z(yaw),
            [x, y, 0.1 * i as f64],
            i as f64,
            None,
            Arc::new(crate::candidates::similarity_discovery::Descriptor::empty()),
        ));
    }
    key_poses
}

fn close(a: &Pose, b: &Pose) -> bool {
    (0..3).all(|i| {
        (a.1[i] - b.1[i]).abs() < 1e-9 && (0..3).all(|j| (a.0[i][j] - b.0[i][j]).abs() < 1e-9)
    })
}

/// A closure folded onto a node through an offset carries its covariance through the offset's lever: a small error
/// (φ, δt) on the closure moves the node edge's residual by J (φ, δt), and the node edge's covariance is J Σ Jᵀ.
#[test]
fn a_folded_closure_carries_its_covariance_through_the_offset() {
    let mut simplify = GraphSimplify::default();
    let offset: Pose = (
        mat3::mat_mul(
            &mat3::rot_z(0.4),
            &crate::solve::residuals::exp([0.2, 0.0, 0.0]),
        ),
        [2.3, -1.2, 0.4],
    );
    for k in 0..2 {
        simplify.kept.push(k);
        simplify.placements.push(Placement::Node(k));
    }
    simplify.placements.push(Placement::Anchored {
        node: 0,
        offset,
        spread: Spread::default(),
        place: 0,
    });
    let measured: Pose = (
        mat3::mat_mul(
            &mat3::rot_z(-1.1),
            &crate::solve::residuals::exp([0.0, 0.3, 0.0]),
        ),
        [4.0, 1.0, 0.2],
    );
    let sd = [1e-3, 2e-3, 3e-3, 0.01, 0.02, 0.03];
    let covariance =
        std::array::from_fn(|i| std::array::from_fn(|j| if i == j { sd[i] * sd[i] } else { 0.0 }));
    let mut closures = Closures::default();
    closures.push(crate::store::ClosureFixed {
        source_id: 2,
        target_id: 1,
        rotation_offset: measured.0,
        translation_offset: measured.1,
        score: 0.01,
        noise: crate::solve::Noise::from_covariance(&covariance).unwrap(),
        fit_confidence: 1.0,
        yank_stdevs: 0.0,
    });
    let config = Config {
        graph_simplify_closures_per_pair: 0,
        ..Config::default()
    };
    let (_, edge) = simplify.closures(&closures, 1, &config)[0];
    // each closure component nudged by its sd: the node edge's residual at the poses that nudged closure implies
    let mut want = [[0.0; 6]; 6];
    for k in 0..6 {
        let h = 1e-4;
        let mut delta = [0.0; 6];
        delta[k] = h;
        let nudge = crate::solve::residuals::exp([delta[0], delta[1], delta[2]]);
        let nudged: Pose = (
            mat3::mat_mul(&measured.0, &nudge),
            mat3::add(&measured.1, &[delta[3], delta[4], delta[5]]),
        );
        // node 1 at identity, keyframe 2 where the nudged closure puts it, node 0 = keyframe 2 without its offset
        let node0 = compose(&nudged, &invert(&offset));
        let r = crate::solve::residuals::edge_residual(
            &edge,
            (&mat3::identity(), &[0.0; 3]),
            (&node0.0, &node0.1),
        );
        for i in 0..6 {
            for j in 0..6 {
                want[i][j] += sd[k] * sd[k] * r[i] * r[j] / (h * h);
            }
        }
    }
    for i in 0..6 {
        for j in 0..6 {
            let got = edge.noise.unwrap().covariance[i][j];
            assert!(
                (got - want[i][j]).abs() < 1e-3 * (want[i][i] * want[j][j]).sqrt(),
                "{i} {j}: {got:e} vs {:e}",
                want[i][j]
            );
        }
    }
}

/// Keyframes riding a node by their odometry fold into one edge equal to the chained steps, variances summed (both walks).
#[test]
fn a_folded_edge_equals_the_chained_steps() {
    for chain_odometry in [Some(f64::INFINITY), None] {
        folded_edge_equals_the_chained_steps(chain_odometry);
    }
}

fn folded_edge_equals_the_chained_steps(chain_odometry: Option<f64>) {
    let key_poses = chain(&[
        (0.0, 0.0, 0.0),
        (1.0, 0.2, 0.3),
        (1.8, 1.0, 0.9),
        (2.0, 2.2, 1.4),
        (2.5, 3.0, 1.0),
    ]);
    let config = Config::default();
    let mut simplify = GraphSimplify::default();
    // 0 kept; 1 and 2 removed, riding node 0 at their odometry offsets; 3 kept
    let mut offset = identity();
    for k in 0..4 {
        let (kept, place) = if k == 0 || k == 3 {
            simplify.kept.push(k);
            (Some(simplify.kept.len() - 1), None)
        } else {
            offset = compose(&offset, &odometry_step(&key_poses, k - 1, k).0);
            (None, Some((0, offset)))
        };
        let placement = simplify.place_next(&key_poses, k, kept, place, chain_odometry);
        simplify.placements.push(placement);
        if let (
            Placement::Anchored {
                node,
                offset: rode,
                spread,
                ..
            },
            Some(_),
        ) = (placement, chain_odometry)
        {
            // a chain-placed keyframe rides the walk's node by its odometry, its spread that odometry's
            assert_eq!(node, 0);
            assert!(close(&rode, &offset));
            assert!(spread.distance > 0.0 && !spread.frozen);
        }
    }
    assert_eq!(simplify.edges.len(), 1);
    let steps = odometry_edges(&key_poses, &config, [1.0; 4]);
    let chained = steps[..3].iter().fold(identity(), |pose, e| {
        compose(&pose, &(e.rotation, e.translation))
    });
    let folded = simplify.edges[0].edge(&config, [1.0; 4]);
    assert_eq!((folded.from, folded.to), (0, 1));
    assert!(close(&(folded.rotation, folded.translation), &chained));
    for axis in 0..6 {
        let summed: f64 = steps[..3].iter().map(|e| e.variances[axis]).sum();
        assert!(
            (folded.variances[axis] - summed).abs() < 1e-15 * summed.max(1.0),
            "axis {axis}"
        );
    }
    // keyframe 4 is the frontier: its own node, joined to node 1 by its plain step
    let odometry = simplify.odometry(&key_poses, 5);
    assert_eq!(odometry.len(), 2);
    assert_eq!((odometry[1].from, odometry[1].to), (1, 2));
    assert!(close(
        &odometry[1].relative,
        &(steps[3].rotation, steps[3].translation)
    ));
}

/// A closure onto a removed keyframe rides its node: the node-to-node edge reproduces the same keyframe poses.
#[test]
fn a_closure_on_a_removed_keyframe_rides_its_node() {
    let mut simplify = GraphSimplify::default();
    let offset: Pose = (mat3::rot_z(0.4), [0.3, -0.2, 0.05]);
    simplify.kept.push(0);
    simplify.placements.push(Placement::Node(0));
    simplify.kept.push(1);
    simplify.placements.push(Placement::Node(1));
    simplify.placements.push(Placement::Anchored {
        node: 0,
        offset,
        spread: Spread {
            frozen: true,
            ..Spread::default()
        },
        place: 0,
    });
    // closure: source 2 seen from target 1
    let mut closures = Closures::default();
    let measured: Pose = (mat3::rot_z(-1.1), [4.0, 1.0, 0.2]);
    closures.push(crate::store::ClosureFixed {
        source_id: 2,
        target_id: 1,
        rotation_offset: measured.0,
        translation_offset: measured.1,
        score: 0.01,
        noise: crate::solve::Noise::isotropic(0.01).unwrap(),
        fit_confidence: 1.0,
        yank_stdevs: 0.0,
    });
    let config = Config {
        graph_simplify_closures_per_pair: 0,
        ..Config::default()
    };
    let edges = simplify.closures(&closures, 1, &config);
    assert_eq!(edges.len(), 1);
    let (index, edge) = edges[0];
    assert_eq!((index, edge.from, edge.to), (0, 1, 0));
    // any node poses that satisfy the node edge put keyframe 2 where the original closure says
    let node1: Pose = (mat3::rot_z(0.7), [5.0, -2.0, 0.3]);
    let node0 = compose(&node1, &(edge.rotation, edge.translation));
    let keyframe2 = compose(&node0, &offset);
    assert!(close(&compose(&node1, &measured), &keyframe2));
    // a closure between two keyframes of one node drops out
    closures.push(crate::store::ClosureFixed {
        source_id: 2,
        target_id: 0,
        ..*closures.fixed(0)
    });
    assert_eq!(simplify.closures(&closures, 2, &config).len(), 1);
}

/// Past the per-pair cap, closures folded onto the same nodes wait out of the solve and keep their verdicts; closures
/// between kept keyframes always go in.
#[test]
fn closures_past_the_per_pair_cap_keep_their_verdict() {
    let mut simplify = GraphSimplify::default();
    for k in 0..2 {
        simplify.kept.push(k);
        simplify.placements.push(Placement::Node(k));
    }
    // keyframe 2 rides node 1
    simplify.placements.push(Placement::Anchored {
        node: 1,
        offset: (mat3::rot_z(0.1), [0.2, 0.0, 0.0]),
        spread: Spread {
            frozen: true,
            ..Spread::default()
        },
        place: 1,
    });
    let mut closures = Closures::default();
    for i in 0..4 {
        closures.push(crate::store::ClosureFixed {
            source_id: if i == 0 { 1 } else { 2 },
            target_id: 0,
            rotation_offset: mat3::identity(),
            translation_offset: [1.0, 0.0, 0.0],
            score: 0.01,
            noise: crate::solve::Noise::isotropic(0.01).unwrap(),
            fit_confidence: 1.0,
            yank_stdevs: 0.0,
        });
    }
    closures.adopt(Arc::new(vec![1.0, 1.0, 0.0, 1.0]));
    let config = Config {
        graph_simplify_closures_per_pair: 2,
        ..Config::default()
    };
    let edges = simplify.closures(&closures, 4, &config);
    assert_eq!(edges.iter().map(|e| e.0).collect::<Vec<_>>(), vec![0, 1]);
    let mut unfolded = Closures::default();
    for _ in 0..4 {
        unfolded.push(crate::store::ClosureFixed {
            source_id: 1,
            ..*closures.fixed(0)
        });
    }
    assert_eq!(simplify.closures(&unfolded, 4, &config).len(), 4);
    let expansion = Expansion {
        placements: simplify.placements.clone(),
        key_poses: KeyFrames::default(),
        kept: 2,
        keyframes: 3,
        closure_index: vec![0, 1],
        closures: closures.clone(),
        closure_count: 4,
    };
    let solution = Solution {
        rotations: vec![mat3::identity(); 2],
        positions: vec![[0.0; 3], [1.0, 0.0, 0.0]],
        closure_weights: vec![0.0, 1.0],
        prior_weights: Vec::new(),
        world_alignment: Vec::new(),
        landmarks: Vec::new(),
        landmark_rotations: Vec::new(),
        sighting_weights: Vec::new(),
        error: 0.0,
        relative_position_covariance: Vec::new(),
        converged: true,
        gnc_rounds: 0,
        odometry_error_estimate_evidence: None,
        trace: None,
        seeded: false,
    };
    let expanded = expansion.expand(solution);
    assert_eq!(expanded.closure_weights, vec![0.0, 1.0, 0.0, 1.0]);
    // the removed keyframe rides node 1
    assert!(close(
        &(expanded.rotations[2], expanded.positions[2]),
        &(mat3::rot_z(0.1), [1.2, 0.0, 0.0])
    ));
}
