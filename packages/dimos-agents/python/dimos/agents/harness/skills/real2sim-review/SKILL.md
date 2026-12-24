---
name: real2sim-review
description: Independently inspect and improve a frozen Real2Sim draft on matched fit photos, survey measurements and physical probes. Work in a fresh conversation.
---

# Independent scene review

Work offline in the supplied workspace. Open brief.txt if present. Use the source observations
and the exported USDZ as your starting point. Ignore the previous author's conclusions until
you have inspected the evidence yourself. No robot, downloads, uploads or other projects.
Leave all held-out images for a later audit. Do not edit the inventory history, survey,
fit panel, camera calibration, probe definitions or a saved review.

Open overview.jpg for a labelled sample of fit images across the sweep.
Inspect individual original images and crops for details and measurements.

1. Read workspace.json and reviews/initial/{inventory,review}.json. Survey the original fit
   photos by zone. Find omissions before reading the model's list of parts. Reconcile
   independent observations with stable inventory IDs. Check uncertain and occluded items.
2. Inspect reviews/initial/fit/index.html or the full-size *.photo.png, *.sim.png and
   *.overlay.png files. Read fit/scores.json, especially unexplained, objects, proposals
   and support distances. Inspect different angles and close crops. A discrepancy common
   to many surfaces may indicate registration trouble. Separate it from object shape errors.
   Read object_alignment in review.json. The signed translation and yaw errors
   include parent transforms. Check any measured IDs without a matching prim.
   Review the camera and object residuals before moving a measured object.
3. Check gaps, penetration, contact proxies, blocked openings and every passage test. A
   render cannot certify a contact. Use dimos real2sim tools --workspace . for helpers.
4. Save your initial findings in review.md, citing concrete view names and object IDs.
   Then read the construction code. Edit the working build.py, tools/ and inventory.json
   and regenerate scene.usda. Preserve editable geometry, units, labels and task semantics.
   Prioritize measured geometry, support and missing parts before materials and lighting.
   Record each repaired or deferred item with evidence and reasoning. For uncertain changes
   retain the better-supported model. Never hide problems by deleting inventory entries.
5. For intermediate candidates use dimos real2sim review . trialA --parent initial with
   a new name each time. Recheck the same views and probes. Compare delta.view_rgb_mae
   (negative is better), coverage_changes and probe_changes with the original. Inspect the
   actual images and regressions before choosing an edit. A lower color error alone is insufficient.
   Document what regressed or remains unknown. Leave your selected working scene in scene.usda.

If the host is freezing refined, return here. Otherwise run
`dimos real2sim review . refined --parent initial`. Read reviews/refined/review.json
and report both outcomes. Selection for held-out audit belongs to the caller.
