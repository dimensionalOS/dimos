# Copyright 2026 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Choose the bar to pick from the overhead photo: a vision model marks its two ends.

Backends:
  file  the policy saves runs/<run>/pick_<k>.jpg and waits for runs/<run>/pick_<k>.json:
        {"ends": [[u1, v1], [u2, v2]], "colour": "purple"}  or  {"none": "why"}
The ends are pixel coordinates in the 848x480 colour image. Depth turns them into a bar
pose; check_single() refuses a span that is not one bar at one height.
"""

import base64
import json
import os
from pathlib import Path
import time

# Run data (rows, logs, results, the picker's API key) lives outside the repo.
DATA = Path(os.environ.get("BAR_SORT_DATA", Path.home() / "barsort_xarm6"))

import cv2
import numpy as np


def grid_image(rgb, path, keep=None):
    """The photo with a 50 px grid and labels, so a model can give pixel coordinates.
    keep: bool HxW, pixels left bright (the clutter basket); the rest is darkened."""
    im = rgb.copy()
    if keep is not None:
        im[~keep] = (im[~keep] * 0.2).astype(im.dtype)
    H, W = im.shape[:2]
    for x in range(0, W, 50):
        cv2.line(im, (x, 0), (x, H), (255, 255, 255), 1)
        cv2.putText(im, str(x), (x + 2, 12), 0, 0.35, (255, 255, 0), 1)
    for y in range(0, H, 50):
        cv2.line(im, (0, y), (W, y), (255, 255, 255), 1)
        cv2.putText(im, str(y), (2, y + 12), 0, 0.35, (255, 255, 0), 1)
    cv2.imwrite(str(path), cv2.cvtColor(im, cv2.COLOR_RGB2BGR))


def ask_file(rgb, run_dir: Path, k: int, timeout=600, note=None):
    img = run_dir / f"pick_{k:02d}.jpg"
    ans = run_dir / f"pick_{k:02d}.json"
    grid_image(rgb, img)
    print(
        json.dumps(
            {"step": "await_pick", "image": str(img), "answer": str(ans), "previous_refused": note}
        ),
        flush=True,
    )
    t0 = time.time()
    while time.time() - t0 < timeout:
        if ans.exists():
            time.sleep(0.2)
            a = json.loads(ans.read_text())
            return {"cands": [a]} if "ends" in a else a
        time.sleep(0.5)
    return {"none": "no answer"}


API_MODEL = "claude-opus-5-5"
ENV_FILES = (DATA / ".env", Path.home() / "Documents/dimos/.env")  # user OK 11-30

PICK_PROMPT = """You are the eyes of a robot arm that sorts protein bars. The photo is from a camera
looking straight down at a basket of loose bars. Only that basket is shown bright; everything
darkened is out of bounds (bars there are already sorted - never choose one). A white grid with pixel labels is drawn on it
(848x480 image; labels every 50 px on the top and left edges).

List up to 4 bars that are easiest to pick, best first, with a two-finger gripper that comes
straight down and closes across the bar's width:
- nothing lies on top of it, not even its end;
- in a pile, choose a bar on TOP of the pile: no other bar may touch or lean over its long sides
  (a bar whose neighbour lies higher, partly over it, cannot be gripped). A top bar leaning
  gently (up to about 20 degrees) on others is fine; one standing on its end is not;
- both of its long edges are fully visible along their whole length. Bars with free space
  (about 1 cm) beside them for the fingers go first; a bar pressed side by side against
  another may still be listed after them: the depth check decides, and the robot can slide
  it apart from its neighbour. Never list a bar with another bar's edge over it.
- prefer bars lying flat on the counter, apart from the pile; a bar resting across other bars
  tips and slides out of the fingers, so list those last;
- prefer bars away from the basket's walls.
For each, give the pixel coordinates of the middle of its two SHORT ends (the crimped seals), as
precisely as you can, using the grid. The line between them must stay on that one bar.

Also give each bar's type, which decides the basket it is sorted into: its brand, lowercase,
one or two words, the same name every time for the same kind of bar (e.g. "nature valley",
"david", "kirkland", "barebells"). If the brand cannot be read, name the wrapper the way you
would name it next time (e.g. "plain white").

If bars are lying in the basket, always list at least one (a bar only pressed against
another counts; list the one on top). Set none to a short reason and leave bars empty only if
the basket is empty or every bar is covered by another. Otherwise set none to "". "empty" must be the first word of the reason ONLY if there are no bars at all in the basket;
if bars are there but all were refused, never use the word "empty".
{extra}"""

BAR_SCHEMA = {
    "type": "object",
    "properties": {
        "ends": {"type": "array", "items": {"type": "array", "items": {"type": "number"}}},
        "colour": {"type": "string", "description": "the bar's type: its brand, lowercase"},
        "reason": {"type": "string"},
    },
    "required": ["ends", "colour", "reason"],
    "additionalProperties": False,
}
PICK_SCHEMA = {
    "type": "object",
    "properties": {"bars": {"type": "array", "items": BAR_SCHEMA}, "none": {"type": "string"}},
    "required": ["bars", "none"],
    "additionalProperties": False,
}


def _client():
    import anthropic

    if not (os.environ.get("ANTHROPIC_API_KEY") or os.environ.get("ANTHROPIC_AUTH_TOKEN")):
        from dotenv import load_dotenv

        for f in ENV_FILES:
            if f.exists():
                load_dotenv(f, override=False)
    return anthropic.Anthropic(max_retries=4, timeout=120.0)


def ask_api(rgb, run_dir: Path, k: int, note=None, refused=(), keep=None, hint=""):
    """The same question as ask_file, answered by a vision model: no agent in the loop.
    `refused` lists earlier picks this cycle (pixel ends and why) so it picks another bar."""
    img = run_dir / f"pick_{k:02d}.jpg"
    grid_image(rgb, img, keep)
    extra = "\n" + hint if hint else ""
    if refused:
        extra += (
            "\nThese picks were already refused by the robot's depth and reach checks; choose a different bar:\n"
            + "\n".join(f"- ends {e}: {why}" for e, why in refused)
        )
    data = base64.standard_b64encode(img.read_bytes()).decode()
    t0 = time.time()
    r = _client().messages.create(
        model=API_MODEL,
        max_tokens=16000,
        output_config={"effort": "low", "format": {"type": "json_schema", "schema": PICK_SCHEMA}},
        messages=[
            {
                "role": "user",
                "content": [
                    {
                        "type": "image",
                        "source": {"type": "base64", "media_type": "image/jpeg", "data": data},
                    },
                    {"type": "text", "text": PICK_PROMPT.format(extra=extra)},
                ],
            }
        ],
    )
    if r.stop_reason == "refusal":
        ans = {"none": "model refused"}
    else:
        text = next((b.text for b in r.content if b.type == "text"), "{}")
        out = json.loads(text)
        cands = [b for b in out.get("bars", []) if len(b.get("ends", [])) == 2][:4]
        ans = {"cands": cands} if cands else {"none": out.get("none") or "no ends given"}
    ans["api_s"] = round(time.time() - t0, 1)
    ans["model"] = API_MODEL
    (run_dir / f"pick_{k:02d}.json").write_text(json.dumps(ans))
    print(json.dumps({"step": "api_pick", "k": k, **ans}), flush=True)
    return ans


def _world(xyz, u, v, r=4):
    """Median world point in a small window round pixel (u, v)."""
    win = xyz[max(0, v - r) : v + r + 1, max(0, u - r) : u + r + 1].reshape(-1, 3)
    win = win[~np.isnan(win[:, 2])]
    return np.median(win, 0) if len(win) else None


def bar_from_ends(xyz, ends, width=0.046, extend=True):
    bar, err = _bar_from_ends(xyz, ends, width)
    if err or not extend:
        return bar, err
    new, covered = extend_ends(xyz, bar)
    if new != bar["ends_px"]:
        b2, err2 = _bar_from_ends(xyz, new, width)
        if not err2:
            b2["extended_from"] = bar["ends_px"]
            bar = b2
    bar["covered_ends"] = covered
    return bar, None


def _bar_from_ends(xyz, ends, width=0.046):
    """Bar pose from its two end pixels; samples depth along the middle 60% of the span."""
    (u1, v1), (u2, v2) = [(round(a), round(b)) for a, b in ends]
    p1, p2 = _world(xyz, u1, v1), _world(xyz, u2, v2)
    if p1 is None or p2 is None:
        return None, "no depth at an end"
    ax = p2[:2] - p1[:2]
    L = float(np.linalg.norm(ax))
    ax = ax / max(L, 1e-6)
    zs, ss = [], []
    for t in np.linspace(0.2, 0.8, 25):
        u = round(u1 + (u2 - u1) * t)
        v = round(v1 + (v2 - v1) * t)
        w = _world(xyz, u, v, r=3)
        if w is not None:
            zs.append(w[2])
            ss.append((t - 0.5) * L)
    if len(zs) < 10:
        return None, "too little depth along the bar"
    zs, ss = np.array(zs), np.array(ss)
    # A bar on a pile leans: fit its top as a line along it (s from the centre, m).
    slope, top0 = np.polyfit(ss, zs, 1)
    res = zs - (top0 + slope * ss)
    centre = (p1[:2] + p2[:2]) / 2
    bar = dict(
        cx=float(centre[0]),
        cy=float(centre[1]),
        yaw=float(np.arctan2(ax[1], ax[0])),
        L=L,
        W=width,
        top=float(top0 + np.percentile(res, 80)),
        slope=float(slope),
        z_spread=float(zs.max() - zs.min()),
        z_bumps=float(res.max() - res.min()),
        z_step=float(np.abs(np.diff(zs)).max()),
        ends_px=[[u1, v1], [u2, v2]],
    )
    return bar, None


def extend_ends(xyz, bar, step_px=3, max_px=70, tol=0.012):
    """The picker's ends often fall short of the bar's real ends. Walk outward along the
    span in the image while the height stays on the bar's top line; stop where it drops
    (the real end). A rise means something lies on that end: returned as covered."""
    (u1, v1), (u2, v2) = bar["ends_px"]
    d = np.array([u2 - u1, v2 - v1], float)
    d /= max(np.linalg.norm(d), 1e-6)
    L = bar["L"]
    px_len = max(np.hypot(u2 - u1, v2 - v1), 1.0)
    # never past ~14 cm in all: beyond that it runs onto a bar lying end to end with this one
    max_px = int(min(max_px, max(0.0, (0.14 - L) / 2) * px_len / max(L, 1e-3)))
    new, covered = [], []
    for (u, v), sgn, s0 in (((u1, v1), -1, -L / 2), ((u2, v2), 1, L / 2)):
        last = (u, v)
        p0 = _world(xyz, u, v, r=2)
        for i in range(1, max_px // step_px + 1):
            uu, vv = (
                round(u + sgn * d[0] * step_px * i),
                round(v + sgn * d[1] * step_px * i),
            )
            if not (0 <= uu < xyz.shape[1] and 0 <= vv < xyz.shape[0]):
                break
            w = _world(xyz, uu, vv, r=2)
            if (
                w is None or w[2] > 0.15
            ):  # 12-01: over 15 cm is the gripper's own finger in view (seen at ~20 cm)
                continue
            s = s0 + sgn * (np.linalg.norm(w[:2] - p0[:2]) if p0 is not None else 0)
            line = bar["top"] + bar.get("slope", 0.0) * s
            if w[2] > line + tol:
                covered.append([uu, vv])
                break
            if w[2] < line - tol:
                break
            last = (uu, vv)
        new.append([int(last[0]), int(last[1])])
    return new, covered


def check_single(bar, L_range=(0.095, 0.17), max_bumps=0.015, max_step=0.008, max_slope=0.45):
    """One bar: the right length, no step along it, straight (it may lean, up to 24 deg: 12-01, the top bars of a pile lean)."""
    if not (L_range[0] <= bar["L"] <= L_range[1]):
        return f"length {bar['L']:.3f} m is not one bar"
    if bar.get("covered_ends"):
        return f"another bar lies on its end at pixel {bar['covered_ends'][0]}"
    if bar["z_step"] > max_step:
        return f"height steps {bar['z_step']:.3f} m along the span: two bars, or one over another"
    if abs(bar.get("slope", 0.0)) > max_slope:
        return f"leans {np.degrees(np.arctan(abs(bar['slope']))):.0f} deg: standing on its end"
    if bar.get("z_bumps", bar["z_spread"]) > max_bumps:
        return f"height off a straight line by {bar.get('z_bumps', bar['z_spread']):.3f} m: bent, or two bars"
    return None


def draw_choice(rgb, bar, path, ok=True):
    im = rgb.copy()
    (u1, v1), (u2, v2) = bar["ends_px"]
    cv2.line(im, (u1, v1), (u2, v2), (0, 255, 0) if ok else (255, 0, 0), 3)
    for u, v in ((u1, v1), (u2, v2)):
        cv2.circle(im, (u, v), 6, (255, 255, 0), 2)
    cv2.imwrite(str(path), cv2.cvtColor(im, cv2.COLOR_RGB2BGR))
