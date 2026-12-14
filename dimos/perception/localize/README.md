# Perception localize

Text queries in, verified 3D object instances out, from calibrated cameras posed by tf,
lifted through aligned depth or, for a camera without it, a lidar. A rig with neither
lifts by silhouettes ([RGB-only rigs](#rgb-only-rigs)).
`PerceptionLocalize` (`module.py`) runs it live on a robot's ports;
`tools/tool_localize.py` runs it offline on a recording. Agents calling `state` and
`localize` over MCP: [`SKILL.md`](SKILL.md).

## Pipeline

| stage | where | model |
|---|---|---|
| index | `localize.embed_index` | embedder: sharpest posed frames, 1 Hz or 3 Hz on a mobile rig, to embeddings |
| retrieve | `localize.retrieve` | embedder: query to similarity peaks to candidate frames |
| support plane | `localize.support_planes` | one plane per camera and 2 m cell, fit from the call's candidates, for the surface-patch gate |
| detect | `localize.detect` | detector: candidate frame and queries to boxes x query scores |
| segment | `localize.segment` | segmenter: boxes to masks |
| lift | `rig.lift` | aligned depth, or the window's lidar scans merged, + tf to one cloud per sighting, gated in `localize._lift`, as a `memento.Sighting` in `localize.lift` |
| remember | `memento.Memento` | every sighting by label, read params and time in sqlite; a window detects only its unread frames |
| associate | `localize._finalize` | the window's sightings to objects by centroid distance in `association.Groups`, clouds fused |
| verify | `localize._finalize` | score, distinct views, rivals to `Localization` |

`localize.localize` asks the memento for the window. Retrieve picks over the whole window and
keeps only frames a label has not detected; they go through support plane once, then detect,
segment and lift frame by frame, so one frame's masks are in memory at a time; the sightings
are stored and the detected frame spans marked read in one transaction. The window's sightings, stored and new, are then associated and verified, so an
answer holds only what was seen inside the window.

## Swapping a model

`localize` sees three interfaces only, all in `dandetect.py`:

| stage | interface | registered |
|---|---|---|
| embedder | dimos `EmbeddingModel`: `embed(*images)`, `embed_text(*texts)` | `siglip`, `clip`, `none` |
| detector | `Detector.query_score_rows(image, queries, threshold) -> (boxes, scores)` | `owlv2`, `omdet`, `gdino`, `sam3` |
| segmenter | `Segmenter.segment(detections) -> detections` | `edgetam`, `yoloe`, `sam3`, `none` |

`boxes` are pixel `(x1, y1, x2, y2)` of every box whose best query clears `threshold`;
`scores` is `(n_boxes, n_queries)`. Every model also has `stop()`. A `MaskDetector`
(`query_masks(image, queries, threshold, boxes=None)`) segments as it detects; its masks
are kept, so it needs segmenter `none`. Embedder `none` refuses to embed, for an RGB-only rig.

Detector and segmenter `sam3` (`Option.on_segmentation`) run on a segmentation module the
blueprint holds, a `PromptedSegmentationSpec` (`dimos/models/segmentation/prompted.py`):
`Sam3Segmentation(model_path=...)`, or `FakeSam3Segmentation` in tests. `PerceptionLocalize`
hands it to `DanDetector(..., segmentation=ref)`; without one these stages raise.

The `yoloe` segmenter needs the `yolo` extra (`uv sync --extra yolo --inexact`). Ultralytics is
AGPL-3.0, so no other extra installs it.

Each stage takes a registry name, a `module:attr` path to a class or factory, or a built
model. One line:

```
python -m dimos.perception.localize.tools.tool_localize ... --detector gdino --embedder clip
PerceptionLocalize.blueprint(detector="gdino", embedder="clip")
DanDetector(detector="my_pkg.my_detector:MyDetector")
```

To bring a model from outside, wrap it so it has the stage's methods and pass its path.
To register it by name, add an `Option` to `EMBEDDERS`, `DETECTORS` or `SEGMENTERS`.

## Parameters

`LocalizeParams` (`types.py`) names every threshold and what it gates. Its defaults are
desk scale, fit with SigLIP + OWLv2 + EdgeTAM on the xArm recordings; each robot
blueprint sets its own `LocalizeParams` on `PerceptionLocalize.blueprint(params=...)`
(such as `GO2_PARAMS` in `dimos/robot/unitree/go2/blueprints/smart/go2_localize.py`).

For offline benchmarking on recordings, `tools/tool_localize.py` defines `PRESETS`:

| preset | constant | rig | differs from `LocalizeParams()` (`xarm`) |
|---|---|---|---|
| `xarm` | `XARM_PARAMS` | wrist camera over a desk (`LocalizeParams()`) | |
| `dual_yam` | `DUAL_YAM_PARAMS` | dual OpenYAM, D405 wrist cameras | `min_camera_range_m` 0.07: the D405s see objects from 7 cm |
| `go2` | `GO2_PARAMS` | walking robot, room scale, 5 cm lidar map | `candidate_floor` 0.18, `accept_score` 0.32, `cluster_radius_m` 0.30, `embed_hz` 3.0, `verify_radius_m` 5.0, `max_object_extent_m` 2.0, `surface_patch_max_rise_m` 0.08, `surface_patch_min_drop_m` -0.06, `min_points` 13, `min_camera_range_m` 0.5, `fuse_voxel_m` 0.03 |
| `g1` | `G1_PARAMS` | walking robot with dense depth instead of a 5 cm lidar map | `go2` with `min_points` 30 |

Params originate on the blueprint and can be overridden per call:

- `PerceptionLocalize` takes its rig's `LocalizeParams` at construction on the blueprint,
  defaulting to `LocalizeParams()` when not given:
  `PerceptionLocalize.blueprint(geometry="lidar", mobile=True, params=GO2_PARAMS)`.
- A live `localize` call's `params` argument overrides fields on the module's params for
  that call only via a JSON object: `'{"accept_score": 0.45}'`. The next call without
  one is back on the module's params.
- `tools/tool_localize --params` takes a preset name from `PRESETS` (`xarm` when omitted),
  or a JSON object of fields set on `xarm` or on the preset its `"base"` key names:
  `'{"base": "go2", "min_points": 30}'`.

The score fields are in the models' own units:

| model | fields on its scale |
|---|---|
| embedder | `peak_prominence` |
| detector | `candidate_floor`, `accept_score` |

`DanDetector.shifted(base, fields)` applies each chosen model's registered score delta
(`Option.shift` in `dandetect.py`) relative to OWLv2 on `base`, then `fields`.
A shift puts any rig's scores on the chosen model's scale; explicit overrides in `fields`
take precedence.

| model | shift (delta vs OWLv2) | from the xArm and YAM recordings |
|---|---|---|
| `owlv2` | none | the presets' own |
| `omdet` | `candidate_floor` -0.10, `accept_score` -0.10 | its matches score 0.29 to 0.73, below OWLv2 on most objects |
| `gdino` | `candidate_floor` +0.10, `accept_score` +0.15 | its matches score about 0.2 above OWLv2; 0.35 is its published box threshold on desk scale |
| `sam3` | `candidate_floor` +0.15 | untuned: puts the floor at SAM 3's own instance threshold, 0.40 |
| `siglip`, `clip` | none | CLIP peaks like SigLIP at the default prominence |
| `edgetam`, `yoloe`, `none` | none | |

Every combination needs its own params, tuned on the target scene before deploying:

1. Record the scene. Run `tools/tool_localize` on it with the combination and the closest
   `--params` preset, adjusting fields with `--params '{"base": ..., ...}'`. Every
   `verification` log line lists each group's best score, distinct views and sightings; the
   `.rrd` shows what was answered and from where.
2. Deploy the combination and the `LocalizeParams` that answered right on the robot's
   blueprint:
   `PerceptionLocalize.blueprint(detector="gdino", params=LocalizeParams(accept_score=0.6))`.
   The `localize` skill's `params` argument still overrides fields per call.

## Cameras

`PerceptionLocalize` listens to one camera on `color_image`, `camera_info` and
`depth_image`. For more, a subclass declares each camera's `In` ports and `cameras` names
them, one `LocalizeCamera(color=..., info=..., depth=...)` each; every camera's colour is
embedded and paired with its own depth.

## RGB-only rigs

`geometry=RgbLocalizeConfig(support_z=...)` is a rig without depth or lidar (`rgb.py`).
Nothing is embedded: `localize` answers from the pictures every camera took at the
window's newest common moment, and `locate_views` / `locate_things` from any moment.
Objects rest on the level support at `support_z`; with two or more views each is measured
from its silhouettes (`hull.py`: centre, size along its yaw, top, box or round shape), with
one the height is a flagged guess. `RgbLocalizeConfig` also sets the moment's tolerances,
the overview camera matching starts from, and `self_mask`, the robot's own links
(`self_mask.py`, from its URDF, posed by tf), whose pixels are blind.

The steps are plain functions over posed pictures, for callers that pose cameras
themselves (`camera_view.CameraView`):

| step | function |
|---|---|
| blind pixels | `LinkHulls.mask(camera, link_poses)`, or `LinkHulls.tf_mask(camera, tf, ts, ...)` |
| outlines | `detect_views(pictures, queries, *, detector, threshold, ...) -> list[Outline]`, best first; outlines more than `hull.MAX_BLIND_SHARE` blind are the robot |
| objects | `lift_views(outlines, queries, *, support_z, first=overview) -> list[list[Sighted]]`, several views first, then by world x |
| one object | `measure_outlines(outlines, support_z) -> Sighted` |

`RgbLocalizer` runs them on a tf-posed `Rig`.

## Tools

`tools/tool_localize.py` runs the stack offline on a recording, to tune params before
deploying them. `--help` lists the flags.

```
OMP_NUM_THREADS=1 uv run python -m dimos.perception.localize.tools.tool_localize \
    "label a" "label b" out.rrd --dataset <recording.db> --from <s> --duration <s> \
    --multi --params <preset or JSON>
uv run dimos-viewer out.rrd
```

- `--from` and `--duration` are seconds from the recording's first colour frame.
- `--multi` gives the labels one shared detection pass, as a live call does; without
  it each label runs alone.
- It prints the params it runs (`params: go2 {'min_points': 30}`), one `hit` line per
  verified object, and `no verified detection of ...` per miss. Exit code 0 when any
  label verified.
- `OMP_NUM_THREADS=1` makes the support-plane fit repeatable, so two runs compare.
