---
name: real2sim
description: Reconstruct an editable Sim2 workspace from phone video or review an existing USD. Use for calibrated RGB and depth comparison, correcting object placement, material and light fitting, or physical validation.
---

Work locally in a fresh directory. Use the same `dimos real2sim` commands as an operator. No robot connection is needed. Use Python 3.12 with the real2sim extra. Keep captures and generated assets private. The checkout guide is `docs/usage/real2sim.md`.

First identify the intended interaction. For a transfer, name what must move, what supports it, which surfaces touch and what needs to remain open. Record uncertainties. A review of an existing USD with a capture and metric camera file can start directly at camera comparison. Preserve the baseline.

## Recorded LiDAR

For a closed MID-360 and Point-LIO recording, start with `dimos real2sim inspect-walk memory.db`. Use `--odometry-stream lio_sensor_odometry` when the blueprint records sensor odometry under that name. Keep body odometry separate. Check the reported channel names, frame IDs, overlap, gaps and map lag. Inspect camera coverage separately before using recorded images. A successful inspection alone says nothing about the alignment with the phone or the accuracy of the map.

## Metric authoring without a transfer task

The installed recipe is also available with `dimos real2sim guide`. Work in a fresh directory. Recover the cameras with `dimos real2sim register walk.mp4 capture --hz 3 --revisits 6`. To keep evaluation private the curator can pass `--exclude intervals.json` containing inclusive zero-based frame number pairs before any fit. Use the resulting fit-only directory. A short arc may need a higher sampling rate.

If an entire section failed to register but `cameras.json` and `features.db` exist, try `dimos real2sim recover capture retry`. It reuses descriptors to search for new matches across visits. Keep both camera solutions. Check coverage, RMS error and the unused length before accepting the retry. Recalibrate against the selected folder and rebind all dependent comparisons.

For horizontal printed tags run `dimos real2sim calibrate capture anchors.json photos.json`. Example `{"family":"DICT_APRILTAG_36h11","reference":1,"width_m":0.1,"verify":2,"verify_width_m":0.1,"others":[3,4]}`. Measure the black border. IDs differ. Require at least three registered observations per tag. In `frame.markers` the four `corners_m` per ID are ordered top-left, top-right, bottom-right, bottom-left in the printed code orientation. Average the corners for position. The reference centre is the origin, X follows its top edge and Y points up the print. Fit the floor separately when a tag is on a raised support. Check all sides and the independent `check_error_m` before using this result.

Write ordinary editable metre-scale Z-up USDA, or place measured assets in a supplied template. Preserve each object's prim path, visual geometry and independent collision shapes. Never fit a single hull across a cavity. To test passage run `dimos real2sim probe scene.usda path.json trial.json`. Example `{"subject":"/world/item","support":"/world/bin","waypoints":[[0,0,0.3],[0,0,0.08]]}`. Waypoints are absolute positions of the moving body origin in metres. The last point releases it just above its support. Exit 1 means a failed or uncertain test. Inspect the specific collider pair and the landing. Correct the cause in the scene, preserve the original result and retest to a new file without changing the grade. Static photos cannot establish mass.

## Recover the cameras and scale

1. Run `dimos real2sim draft VIDEO CAPTURE`. Inspect clip.json, cameras.json, draft.json and the overlays. Check registration, missing views, floor, supports and occlusions. Coordinates are relative. Reserve check_images. They participated in camera recovery.
2. Copy suggestions.json to an edits file. Inspect the original fit images at capture resolution. Correct mismatches and delete occluded observations. For a missed top mark four corners counterclockwise from local (−x,−y), e.g. desk_0 through desk_3. Give each at least three registered filenames and raw [x,y] marks with lateral parallax. Run `dimos real2sim refine CAPTURE EDITS ITERATION`. Inspect fit.json, rejected tracks and overlays. If scale is unavailable deliver a relative draft.
3. For metric export create CAPTURE/review.json. Include accepted training observations, an independently known segment in references and another measurement in checks. Each has start, end, length_m and source. Do not infer scale from an object name. Freeze the fit before marking visible corners on reserved images in image_checks, keyed by frame then label. Every task corner needs a check. Retire a check used to revise a candidate.
4. Bind the task in a separate plan using RoomPlan.model_json_schema() in dimos.perception.survey.room. Use distinct entity IDs for the item, source and destination. Supply four corner labels, optional patch, support and sourced or explicitly assumed mass. Record obstacles, route, envelope, uncertainty and omissions. Run `dimos real2sim export CAPTURE PLAN OUTPUT`. Review report.json, room.json and paired views. The export currently builds solid proxies. For an open tote author a base and separate walls under a movable root. Bind its visual geometry and collision shapes to the same body. Preserve individual contents as separate bodies. Retain the editable source.

## Compare a candidate with the capture

Use the exported room.json or a reviewed PhotoSet as CALIBRATION. Check camera axes, metres and the fit/check split first. Never choose geometry or light values from the check split.

- Run `dimos real2sim compare CAPTURE CALIBRATION USD RUN --stereo` for a phone walkthrough. With registered sensor or predicted depth use `--depth-set REFERENCES` instead. For RGB alone omit both. Read scores.json and open index.html or the per-frame PNGs. Start with review_order and region.xywh, then look for the same object from a different angle. Select a tolerance in metres appropriate to the task. Record paired coverage and reference provenance. A missing return says nothing about clearance. Stereo shares pose errors with the photographs.
- Check silhouettes, depth edges and support first. Orange is simulated geometry in front of the reference. Violet is behind and yellow indicates missing simulated returns. Opposing signs near an edge suggest displacement. A mismatch in width across views suggests a shape or calibration problem. Verify with original images before editing. A single high RGB error can be caused by glare or a moving person.
- To correct rigid placement on a horizontal support, use PosePlan.model_json_schema() from dimos.simulation.scenes.pose_fit. Copy the input revision and calibration hash from scores.json. For three or more non-collinear local landmarks mark each in at least two original fit images. Overlay PNGs are rectified and use different pixels. Run `dimos real2sim fit-pose CAPTURE CALIBRATION USD PLAN SIBLING.usda`. Inspect the .pose.json residuals, support and other objects. The command adjusts XY and yaw only. Moving a shelf will not move independent bodies resting on it. Keep the prior scene if a change fails review.
- When the edges agree, inspect illumination and surface colors. Use `bake` for rectified swatches and bind accepted textures to UVs. Use `relight` for grouped light powers. Both require the optional appearance helpers described in the guide. Compare rerenders on the same fit views. Reuse an existing references.json with `--depth-set` for consistent rays. Do not improve the score by masking disagreement or hiding an opening.

## Validate and hand off

Run `dimos real2sim verify OUTPUT REVISION` for the exported proxy. Its checks and map cover only that revision. For custom USD verify the composed geometry, spawn, collisions, settling, support, openings and object motion in Sim2. Recheck affected contacts and routes after each geometry change. After selection use `compare ... --check` once for independent review. An image score cannot validate mass, friction or policy transfer.

Return paths to editable assets, scores, evidence, scene revision, remaining assumptions and failed cases. Use load_room for the exported scene or reviewed_usd for a separately reviewed asset. Only the exact validated asset and task scope are qualified. No deployment follows from reconstruction.
