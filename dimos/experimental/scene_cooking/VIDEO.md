# Measuring a local task from video

This is an offline authoring workflow. A standard single-lens walkaround
gives relative shape. It needs one independently known metric distance.
Keep private clips and recovered scenes outside version control.

## Record the space

Use a normal 1× lens, good light and a still workspace. Move sideways in an
arc, keeping overlapping views of the work surface, objects, approach
aisle and floor contacts. See the same features from both sides. A pan
from one spot gives poor depth. Avoid zoom, lens switches and digital
stabilization that changes the field of view. Leave a ruler or tape along a
long edge and include its ends. A known tabletop width can work too.
A second independent dimension is useful for checking the scale.

## Recover camera views

```sh
uv sync --extra scene-video --inexact --locked
```

```python
from pathlib import Path
from dimos.experimental.scene_cooking.video import extract_views, reconstruct, sha256

folder = Path("review")
clip = extract_views(Path("walkthrough.mov"), folder)
solution = reconstruct(folder)
print(sha256(folder / "cameras.json"))
print(sorted(solution.views))
```

Use a new folder for a new attempt. The frame index, presentation time,
rotation, sharpness and image hash are retained in `clip.json`. The unscaled
sparse model and database can be opened in COLMAP. Camera positions and
orientations correspond to the extracted images. The camera convention
is X right, Y down, Z forward. The model uses a shared SIMPLE_RADIAL lens.
See [COLMAP capture and reconstruction](https://colmap.github.io/tutorial.html)
and [Schönberger and Frahm](https://www.cv-foundation.org/openaccess/content_cvpr_2016/html/Schonberger_Structure-From-Motion_Revisited_CVPR_2016_paper.html).

## Review scale and geometry

Use pixel coordinates (column, row) from the extracted JPEGs. Give each
distinctive physical corner one label across at least three registered
views. Favor five or more well-separated angles. Skip occluded corners.
Put the reviewed correspondences and reference lengths in `review.json`
alongside `cameras.json`. Illustrative data follows.

```json
{
  "camera_sha256": "<digest printed above>",
  "observations": {
    "rule_start": {"frame_00000003.jpg": [451, 320], "frame_00000047.jpg": [228, 407], "frame_00000103.jpg": [430, 335]},
    "rule_end": {"frame_00000003.jpg": [725, 322], "frame_00000047.jpg": [442, 511], "frame_00000103.jpg": [601, 263]}
  },
  "references": [
    {"start": "rule_start", "end": "rule_end", "length_m": 1.0, "source": "Tape from 0 to 100 cm"}
  ]
}
```

```python
from dimos.experimental.scene_cooking.landmarks import measure

survey = measure(folder)
(folder / "survey.json").write_text(survey.model_dump_json(indent=2))
```

The first checks require a connected reconstruction covering at least
three quarters of the selected frames with sufficient structure. Each
point needs parallax, positive depth and at most 4 px reprojection error.
Review the named view on a failure. The reported sensitivity is the
maximum displacement when one selected view is left out. It measures
internal agreement. A wrong reference, a warped map or lens changes can
still produce biased estimates. The scale reference cannot double as an
independent test of the result. Inspect the remaining lengths.

Metric positions still have arbitrary orientation and origin. Each
scene author is responsible for defining its own axes, checking required
geometry and choosing explicit collision and material assumptions.
Only the prepared scene goes into a simulation. This procedure does not
estimate object mass, friction or robot dynamics.
