# Sim2 state delivery on the G1 kitchen replay

14 December 2026 · M4 Max · Python 3.12.13 · MuJoCo 4.0.1 · NumPy 2.3.5 · Zenoh 1.10.2

## Integrated Sim2 stack

The [revised #5041](https://github.com/dimensionalOS/dimos/commit/210e0b7a767fa1ad0a36b67b63ef5e72f0a48b27) matched the original [value digest](verified_full.json) across all 5,200 kitchen frames, 54 bodies and 33 joints. That covers 5,850,000 doubles, including accelerations and efforts. The complete sample includes names. The median packet measured 12,349 bytes, close to the original 12,336. The flat arrays reduce construction cost while preserving a self-contained snapshot.

| Scene | Moving props | Complete, bytes | Optional stream, bytes | Complete local median / p95, ms |
|---|---:|---:|---:|---:|
| Recorded kitchen | Recorded motion | 12,349 | 12,349 | 0.224 / 0.271 |
| 128 props | 1% | 28,626 | 7,396 | 0.527 / 0.582 |
| 2,048 props | 1% | 352,234 | 10,561 | 6.362 / 6.709 |
| 2,048 props | 100% | 352,234 | 352,066 | 6.383 / 6.804 |

These [results](integrated.jsonl) show median packet sizes on each stream and a single run on MuJoCo 4.0.1. The four synthetic cases also passed on the stack's locked MuJoCo 4.1.0. The optional stream runs alongside complete observations, so only a subscriber to the changes topic alone realizes those bandwidth savings. Use complete samples for local sensors. In the kitchen trace every numeric row changed, so the changes topic sent full packets. At 2,048 mostly stationary props the full capture still costs more than a 2 ms step budget.

The [replay](demo_integrated.py) times capture, validation on the producer, encoding, decoding and extraction of all numeric rows after ten warmup frames. It excludes physics integration, transport, optional property acquisition and the extra work of producing and folding changes. It measures the numeric path without mounted-device metadata. The previous comparison below uses a different readout and interleaved trial protocol.

A complete keyframe is sent every 100 publications. Dropping two packets in each 200-frame synthetic case forced two snapshot recoveries. Every delivered view matched the corresponding complete packet byte for byte. The kitchen missed 34 packets and recovered from subsequent complete frames without an RPC.

To rerun from this directory, activate an environment with the integrated stack's sim dependencies and run the following commands. The synthetic scenes require no private inputs or legacy message package. Set `KITCHEN` to a directory with the matching private model and recording to include that workload. The binary model requires MuJoCo 4.0.1.

```bash
git fetch origin 210e0b7a767fa1ad0a36b67b63ef5e72f0a48b27
./run_integrated.sh
```

## Original comparison and array prototype

A subscriber decoded the message and produced the same 15 root pose, velocity and acceleration rows and 33 joint position, velocity and actuator effort rows in every case. The sender's coverage varies by design. The kitchen has 54 bodies, including 12 movable objects, and a G1 with Dex1 grippers. Body rows include pose, twist and acceleration.

| Version | Local median, ms | Median payload, bytes | TCP p95, 4 readers, 200 Hz, ms |
|---|---:|---:|---:|
| Pim [018ef87f](https://github.com/dimensionalOS/dimos/commit/018ef87f6cd9503f529d05e1f83e3f4410e24d78) | 0.586 | 12,336 | 0.889 |
| Jeff [#5778](https://github.com/dimensionalOS/dimos/pull/5778) | 0.211 | 2,180 | 0.492 |
| Compact complete sample, experiment only | 0.147 | 9,181 | 0.396 |

These are the second, interleaved comparison runs in [control](control.jsonl) and [control_tcp](control_tcp.jsonl). Each TCP result includes 1,920 received observations. All three kept up with 200 Hz. None exceeded 5 ms in this case. At 500 Hz with one reader, the respective p95 values were 0.766, 0.387 and 0.300 ms. These are short local delivery measurements. They exclude the dynamics solve, policy, camera rendering, desktop, other sensor processing and the headset network.

### Why the results differ

- In the first sweep, sending every tracked entity through the #5778 codec took 0.215 ms locally versus 0.211 ms with unchanged entities suppressed. With four readers the corresponding p95s were 0.448 and 0.453 ms. The difference is too small to establish a kitchen latency advantage for suppression. The median payload fell from 3,620 to 2,180 bytes.
- In the second sweep, the #5778 format with all 54 bodies took 0.509 ms. Sending the usual 15 roots without suppression took 0.214 ms. Most of the gain relative to the original 54-body export came from reducing exported body rows. Recovering other link poses from joints at a consumer would add work. The nested hand layout emits 37 joint rows for 33 unique joints on the Jeff path. The reader selects unique names.
- The compact experiment resolved the name-to-row layout once by model revision, cached joint indices, batched the numeric fields, and used DimOS's LCM generator. It preserved the acquisition header and revision. It uses a known layout and no optional CBOR values in this workload. A production version needs layout distribution, validation on changes, compatibility and sensor tests. No benchmark type was added to DimOS.

## Where changes-only delivery helps

| 2,048 free objects and a 29-joint chain | Every tracked entity | Incremental |
|---|---:|---:|
| 1% moving, median bytes | 328,804 | 4,324 |
| 1% moving, local median ms | 18.23 | 13.33 |
| 100% moving, local median ms | 18.30 | 21.30 |

This comparison holds the #5778 schema and entity selection fixed. Suppression saves about 98.7% of the bytes and 27% of processing time in the sparse case. When every object moves, it costs about 16% more time. The November comparison used different implementations and machine conditions.

At 50 Hz with one TCP reader in the sparse 2,048-object case, the second comparison measured 5.69 ms p95 with compact complete samples and 13.45 ms with deltas. The compact sample was 317,341 bytes. That is roughly 127 Mbit/s of application payload per reader at 50 Hz, versus 1.73 Mbit/s for 4,324-byte deltas. These bandwidth estimates exclude packet overhead. No WAN test was performed.

## Correctness and recovery

All 23,976 timed TCP deliveries arrived in order across the two sweeps. The synthetic [omission test](gap.txt) deliberately withheld a known tin's last movement. Its mirror retained x = 0 while the world had x = 0.6. Publisher-side merging preserved the change, and sending full state again restored it. Specify the required base sequence for each incremental frame so a receiver can distinguish a valid coalesced frame from a missed update. Recover from a complete snapshot before declaring a stale mirror current. This experiment provides no evidence that dropped observations caused a particular fall.

[Complete replay check](verified_full.json) compares every body and scalar joint value, in order, against the decoded #5041 output on all 5,200 frames. The maximum absolute difference was zero. In the timed Jeff incremental kitchen sample the largest absolute differences from the selected reference were 1.86e-11 in pose, 1.42e-8 in velocity and 7.71e-6 in acceleration. The current [suppression check](https://github.com/dimensionalOS/dimos/blob/52e4d32a0255844078d8bb3eac2aa1e4a1e62f1c/dimos/packages/sim2/modules/mujoco/backend.py#L269-L303) checks pose and velocity for body updates. Joint values matched.

## Method and evidence

- [Pim 018ef87f](https://github.com/dimensionalOS/dimos/blob/018ef87f6cd9503f529d05e1f83e3f4410e24d78/dimos/sim2/module.py#L193-L212) and [Jeff 52e4d32a](https://github.com/dimensionalOS/dimos/blob/52e4d32a0255844078d8bb3eac2aa1e4a1e62f1c/dimos/packages/sim2/protocols/sim.py#L204-L297) ran in isolated interpreters with identical native dependencies. The timed code imports each PR's own writer and codec. Pim uses dimos-lcm e63ced40. Jeff uses generated package messages. Startup and USD compilation were excluded. The initial attempt to mix native USD versions failed before measurement. Both workers then used the same 4.0.1 environment.
- A fresh offline replay of locally recorded inputs on the kitchen integration checkout 7e721717 with its existing local changes produced 5,200 two-millisecond physics states through hold, three-point tracking, walking and tracking again. The same saved model and integration states, including actuator parameters, fed each version. The harness refreshed derived quantities before timing. Hardware, policies and scene startup were not run on the two PRs. The scaling fixtures were the [November experiment](https://github.com/dimensionalOS/dimos/tree/f19fe56ff1c73e8e98a12db36b1f83b03a9e4adc/dimos/sim2/experiments) XMLs with controlled movement.
- [Local results](state-summary.csv) use the median of five warm trial medians, with branch order shuffled and input position/velocity hashes checked. Capture through encode, decode and common array reconstruction were timed. The primary sweep uses 270 kitchen frames per window, the controls use 240. Across both, 17,750 local samples were timed. [TCP results](delivery-summary.csv) use pooled percentiles from three trials per condition through isolated DimOS Zenoh peers over loopback with reliable blocking QoS and a 32-byte timing header. Readers received a baseline before timing. The Mac was on battery under normal background load. Absolute timings are machine-specific.
- Keys in the data files are `pfull` for the measured revision of #5041, `jdelta` for the measured revision of #5778, `jfull` for the always-send control with caches cleared outside timing, `jall` for that control expanded to every body, and `packed` for the compact experiment. [Raw local trials](state.jsonl) and [raw delivery trials](delivery.jsonl) record individual samples. Local rows contain capture, encode, read, elapsed and thread CPU times in nanoseconds followed by bytes, body count and joint count. TCP receiver rows contain sequence, total age in nanoseconds, receiver time in nanoseconds and mean-root-x error. Run `python demo_summary.py` with NumPy to regenerate both CSVs and check trial counts, hashes and delivery ordering.

## Reproduction

The archived summaries can be recomputed without either checkout. With NumPy 2.3.5, run `python demo_summary.py` here. It validates position and velocity hashes across variants and each subscriber’s sequence before writing the CSVs. [Full-sample verification](verified_full.json) records the hash over all replayed values.

To repeat the synthetic runs, use a clone containing both pinned commits and a Python 3.12 environment with DimOS simulation dependencies (including MuJoCo 4.0.1, NumPy 2.3.5 and eclipse-zenoh 1.10.2). The historical #5041 source needs its original dimos-lcm revision. For example, from this directory in a full clone with that environment active, run

```bash
git fetch origin 018ef87f6cd9503f529d05e1f83e3f4410e24d78 52e4d32a0255844078d8bb3eac2aa1e4a1e62f1c
legacy=$(mktemp -d)
uv pip install --no-deps --target "$legacy" "dimos-lcm @ git+https://github.com/dimensionalOS/dimos-lcm.git@e63ced404498e82e77963ab81649204054e80473"
DIMOS_LCM="$legacy/dimos_lcm" ./rerun.sh
```

The runner extracts both snapshots into a temporary directory, generates the message bindings there and checks every synthetic scene’s SHA-256 against the recorded input. It exercises warm capture and loopback delivery for each synthetic size, plus a missed final movement. It never connects to a robot. The scratch directory is printed at startup and left available for analysis.

The kitchen’s compiled model, private recording and integration states are excluded. The archived results include all its timing trials and input hashes. To repeat that workload locally as well, set `KITCHEN` to a directory containing the matching MuJoCo 4.0.1 `kitchen.mjb`, `kitchen.json` (scene, root and joint mapping), and `trajectory.npz` (scene, integration states, actuator gains and biases). Synthetic results and the kitchen replay are separate workloads. The compact probe assumes a shared row layout. Measure the actual production representation separately.
