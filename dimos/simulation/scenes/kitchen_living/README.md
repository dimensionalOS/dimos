# Kitchen/living tote scene

Select this scene in the existing G1 whole-body composition:

```bash
dimos --transport zenoh run unitree-g1-sonic-wbc --choice backend=mujoco --choice scene=kitchen_living --choice policy=humanoid_gpt
```

`policy=sonic` uses the same scene, camera renderer, grippers, recording and
operator-control streams. The office remains the default. The apartment's TF
root is `apartment`; its `main` floor spawn determines robot attachment and
the mapping world frame. This is a scene choice, not another robot blueprint.

For the provisional 300 × 200 × 150 mm totes, append
`--kitchenliving.tote-scale='[0.75,0.6666666666666666,0.75]'` to the same
blueprint. The default retains the original 400 × 300 × 200 mm totes.
This changes all four tote envelopes while preserving the 15 mm rim width
and stacking-foot section. It retains the original 0.85 kg mass; COM and
inertia are approximate scaled values, not measured product specifications.
The robot, furniture and gripper limits are unchanged. Use a separately
declared evaluation protocol when changing geometry. See the
[smaller-tote grasp results](../../../../docs/benchmarks/robot-loop-20261212-small-totes/README.md).

The current integration checkout resolves the ready-to-load USD and textures
from an existing cached archive named `kitchen_living_usd.tar.gz`. Its loader
still has the legacy `LfsPath` name. DimOS has moved asset distribution to S3;
do not add or publish new Git LFS assets. Publication and clean installation of
this scene through the team's S3 migration remain unverified. A cached local
run does not establish that a fresh checkout can obtain the asset.

Once the asset is installed, runtime needs no sibling checkout, Blender or
absolute path into `outputs`. The archive preserves the authored
`dimos-kitchen-living-scene` 0.2.0 geometry,
physics and license/asset lock. `prepare.py` externalizes mesh arrays into
referenced USD files and stamps content hashes, as required by sim2's existing
hardware-file contract. It compares all composed properties before and after
conversion and runs the normal skeleton-USD validator. `provenance.json`
records the source wheel hash and conversion checks. The source wheel SHA-256 is
`7963271df5646ec5f241556fb23ca1bc1214aed652fbe95010a7c4c7d412dd25`.

Rebuild the runtime archive from that pinned source package:

```bash
python -m dimos.simulation.scenes.kitchen_living.prepare /path/to/dimos_kitchen_living_scene-0.2.0-py3-none-any.whl /tmp/kitchen_living_usd.tar.gz
```

The 8 by 6 metre room contains four independent dynamic totes, eight loose
objects, static furniture, and three floor spawns. Tote mass, friction and
geometry are authored assumptions, not measurements of the physical study
equipment. Original scene work is Apache-2.0; the referenced Poly Haven assets
are CC0, with individual attribution in `assets.lock.json`.

The archive's README documents contact-fixture and renderer validation. Those
checks do not establish G1 grasping, stacking, or headset acceptance. Scene
authoring sources remain in the original scene project and must be preserved
with the final contribution; this runtime-asset import does not finish that
source ownership work.
