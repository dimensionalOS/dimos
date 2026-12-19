# A privileged first grasp over SONIC

This is a simulation practice example. It asks whether a correction made from an exact state actually improves a physical pickup. The controller reads the simulated pose of one designated bottle and wrist. It has no hardware entry point.

The reference is the first right-hand Amber01 reach from the empty-tote experiment. The existing camera and packing programs supply one nominal motion. During practice we replay its **body requests**. At every tick the current simulated encoders, IMU and grippers feed the ordinary G1 coordinator. Wrist IK, frozen SONIC, Dex1 and all ten MuJoCo substeps run again. The replay omits the camera, mapping and action-selection loop. This can test the action a teacher proposes for a particular reach. It cannot test how a robot chooses a bottle or estimates its pose.

## Owners

* [The delivery example](../g1_pickup/delivery.py) optionally saves a full-precision tape at the body reference boundary. The original delivery path has no new dependency.
* [The headless loop](sonic_branch.py) reuses the existing stepped G1 evaluator, communications and clock. A mark belongs to one process and one compiled plant. It preserves the solver warm start, motor gains, pending planner response, SONIC history, IK continuity, held requests and finger ramp. It uses private controller fields, so recheck exact replay after controller revisions. Reset options in this example are spatial offsets only.
* [The grasp](grasp.py) owns the reference indices, physical targets, feature and action units, excitation and probe score. [The comparison](compare_teacher.py) owns the physical readout. Every cutoff here belongs to the experiment.
* [Branch search](branch_search.py) takes restoration, rollout and score callables. [The optional learner](privileged.py) uses DimOS [ResponseModel](../../dimos/autoresearch/sequence.py) and the pinned SuperMimic CPU learners. It accepts complete episodes, a differentiable reward and an optional known transition. Neither tool knows about SONIC, a wrist or a bottle. The NumPy actor can run in a simulator without importing the training library. The learning recipe and reward live in [train_teacher.py](train_teacher.py).

## Reproduce

Use the installed Sim2 packing environment, local surveyed USDZ and matching SONIC assets from [the delivery example](../g1_pickup/README.md). Run each command in its own local simulation process. Use a fresh output directory per experiment. Keep these tapes private. They contain scene and model provenance.

```bash
export DIMOS_SIMULATION=mujoco SIMULATION=mujoco DIMOS_TRANSPORT=lcm LCM_DEFAULT_URL=memq://
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
python examples/g1_pickup/delivery.py --root "$INPUT" --assets "$PROGRAM" --case "$NOMINAL" \
    --method wrist --output "$REF" --trace --save-reference
tool=examples/g1_teacher/compare_teacher.py
python "$tool" benchmark "$REF"
python "$tool" collect "$REF" --split train.json --output data
python "$tool" collect "$REF" --split valid.json --output data
```

The benchmark requires the replayed 1,290 steps to match every position, velocity and applied actuator command, then repeats the last 605 from a restored branch. For a longer recording, add `--branch-tick N` to benchmark the entire capture and repeat from control tick N. For example, the full delivery recording starts its tote approach at tick 9421. Find the corresponding `tote_over` time in your own `stages.jsonl` and multiply by the control rate. The clocks run at 50 Hz control and 500 Hz physics. This benchmark uses wall nanoseconds because the synchronous simulator replaces the ordinary control clock.

Use the delivery split format, a JSON object mapping unique names like `train00`, `valid00`, `dev00` and `held00` to spatial overrides. Keep the two-digit suffix for excitation seeding. Use disjoint robot XY, start heading and target XY, with the other five bottles loose. Parallel workers may use disjoint `--case` lists. Generate splits before collecting. For this fixture the capture must contain the same phase timing, with lowering starting at tick 520, closing at 853, lift at 972, move at 1186, release at 1592 and withdrawal completed by 1980. A new task needs its own phase alignment and score.

Use the [carry example's SuperMimic pin and CPU patch](../g1_carry/README.md) with the declared [training environment](../g1_pickup/requirements-training.txt). Point `SUPERMIMIC` at that checkout. Training runs on CPU and requires DimOS on the import path. The inference process only needs NumPy and the simulator.

```bash
export TORCH_COMPILE_DISABLE=1
trainer=examples/g1_teacher/train_teacher.py
PYTHONPATH="$SUPERMIMIC/src:$PWD" python "$trainer" fit1 data
python "$tool" refresh "$REF" --split train.json --actor sm1=fit1/actor.npz --output refresh
PYTHONPATH="$SUPERMIMIC/src:$PWD" python "$trainer" fit2 data refresh
python "$tool" compare "$REF" --split dev.json --output dev \
    --actor sm1=fit1/actor.npz --actor sm2=fit2/actor.npz
python "$tool" grade "$REF" --output dev
```

Select on development only. Freeze the actions, reference, inputs and score before testing. In the recorded study the refreshed actor won the development comparison between learned actors. A second capture of the same approach extended through withdrawal provided the common test template.

```bash
python "$tool" place "$FULL_REF" --split held.json --output held --actor sm2=fit2/actor.npz
python "$tool" grade "$FULL_REF" --output held
```

## Interpretation

Every trial begins from standing. The shared prefix ends at tick 450. Each corrected arm can change the right wrist's horizontal offset at 10 Hz for four seconds. The command scale is 90 mm per axis, filtered at 50 Hz. The offset is held from tick 650 through the rest of the reference. The gripper command, pitch and gait remain those of the captured motion.

The simple teacher tracks the nominal wrist pivot relative to the bottle. Search uses the same feedback law with five possible target offsets. It physically simulates each through tick 1100, ranks height and two-pad support over the final half second, restores the common start and re-executes the best. Its full probe must reproduce exactly. This costs 3,250 extra control ticks per attempt. The learned actor sees the pivot error, its change, bottle tilt and displacement, elapsed phase and filtered command. It trains on eight-step response rollouts with 950 dynamics updates and 450 policy updates per round. It optimizes alignment and reduced disturbance during approach. Only the real physics test can establish lift and placement.

The independent hold score requires both pads exerting positive normal force on the bottle and the base above rim height at each of 115 control samples during movement. The placement check uses the delivery example's tote interior and requires no robot contact with the loads after withdrawal. Report both. This example does not train a retry, an insertion controller, a camera student or a six-bottle routine.
