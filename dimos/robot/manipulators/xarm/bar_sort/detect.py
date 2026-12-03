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

"""Find bars in a basket from one top-down RGB-D capture (world xyz per pixel)."""

import cv2
import numpy as np

BAR_L = (0.110, 0.165)  # long side, m (David 13.5, IQ 15 cm); longer is two bars end to end
BAR_W = (0.035, 0.058)  # short side, m (4.5-5 cm)


def basket_floor(xyz, box):
    x0, x1, y0, y1 = box
    X, Y, Z = xyz[..., 0], xyz[..., 1], xyz[..., 2]
    m = (X > x0) & (X < x1) & (Y > y0) & (Y < y1) & ~np.isnan(Z)
    return float(np.nanpercentile(Z[m], 8)), m


def find_bars(rgb, xyz, box, rim_z=0.075):
    """box = inner (x0,x1,y0,y1). Returns list of dict sorted by top height, highest first."""
    floor, inside = basket_floor(xyz, box)
    Z = np.nan_to_num(xyz[..., 2], nan=-1)
    obj = inside & (Z > floor + 0.008) & (Z < rim_z + 0.05)
    # Height steps between overlapping bars: text on the wrappers does not change depth.
    zf = cv2.medianBlur(np.where(obj, Z, floor).astype(np.float32), 5)
    step = np.zeros_like(obj)
    for dy, dx in ((0, 3), (3, 0), (3, 3), (3, -3)):
        sh = np.roll(np.roll(zf, dy, 0), dx, 1)
        step |= np.abs(zf - sh) > 0.007
    cut = cv2.dilate(step.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
    seg = (obj & ~cut).astype(np.uint8)
    seg = cv2.morphologyEx(seg, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, lab_img, stats, _ = cv2.connectedComponentsWithStats(seg, 8)
    bars = []
    for i in range(1, n):
        if stats[i, cv2.CC_STAT_AREA] < 400:
            continue
        pm = lab_img == i
        # grow back over the cut lines a little so the rectangle is the whole bar face
        pm = cv2.dilate(pm.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool) & obj
        P = xyz[pm]
        P = P[~np.isnan(P[:, 2])]
        if len(P) < 300:
            continue
        top = float(np.percentile(P[:, 2], 90))
        face = P[P[:, 2] > top - 0.012]
        if len(face) < 200:
            continue
        (cx, cy), (a, b), ang = cv2.minAreaRect((face[:, :2] * 1000).astype(np.float32))
        L, W = max(a, b) / 1000, min(a, b) / 1000
        yaw = np.radians(ang if a >= b else ang + 90)  # long axis direction
        col = rgb[pm].reshape(-1, 3).mean(0)
        hsv = cv2.cvtColor(np.uint8([[col]]), cv2.COLOR_RGB2HSV)[0, 0]
        bars.append(
            dict(
                cx=cx / 1000,
                cy=cy / 1000,
                top=top,
                L=L,
                W=W,
                yaw=float(yaw),
                flat=float(np.std(face[:, 2])),
                rgb=col.round().tolist(),
                hsv=hsv.tolist(),
                floor=floor,
                mask=pm,
                ok_size=BAR_L[0] <= L <= BAR_L[1] and BAR_W[0] <= W <= BAR_W[1],
            )
        )
    bars.sort(key=lambda b: -b["top"])
    return bars, floor


def clear_for_fingers(b, xyz, finger_open, depth, finger_w=0.015, per_side=False):
    """per_side: (height beside +v, height beside -v), v across the bar (left of its yaw)."""
    """Height under the two finger pads as they come down: 75th percentile, since depth
    smears off the bar's own edges."""
    c, s = np.cos(b["yaw"]), np.sin(b["yaw"])
    rel = xyz[..., :2] - [b["cx"], b["cy"]]
    u = rel[..., 0] * c + rel[..., 1] * s  # along bar
    v = -rel[..., 0] * s + rel[..., 1] * c  # across bar
    Z = xyz[..., 2]
    sides = []
    for sgn in (1, -1):
        zone = (
            (np.abs(u) < 0.02)
            & (sgn * v > finger_open / 2 - 0.003)
            & (sgn * v < finger_open / 2 + finger_w)
            & ~np.isnan(Z)
            & (Z < 0.25)  # 12-02: not the gripper's own fingers, seen over a bar right below them
        )
        # 12-02: 90, not 75: a bar edge under the inner face (5.1 cm bar, 5.6 cm opening) passed
        sides.append(float(np.percentile(Z[zone], 90)) if zone.sum() > 20 else -1.0)
    return tuple(sides) if per_side else max(sides)


def find_top_bar(
    rgb,
    xyz,
    box,
    inset=0.02,
    rim_z=0.075,
    exclude=(),
    col_thr=28,
    grow="colour",
    drop=0.012,
    seed_mask=None,
):
    """The highest bar in the basket: seed on its top face, grow over its own colour.

    exclude: list of (x, y, r) discs to ignore (bars already tried and failed).
    Returns (bar dict or None, debug mask)."""
    x0, x1, y0, y1 = box
    floor, _ = basket_floor(xyz, box)
    X, Y, Z = xyz[..., 0], xyz[..., 1], np.nan_to_num(xyz[..., 2], nan=-1)
    inner = (X > x0 + inset) & (X < x1 - inset) & (Y > y0 + inset) & (Y < y1 - inset)
    obj = inner & (Z > floor + 0.006) & (Z < rim_z - 0.01)
    for ex, ey, r in exclude:
        obj &= np.hypot(X - ex, Y - ey) > r
    if obj.sum() < 300:
        return None, obj
    if seed_mask is not None:
        seed = seed_mask & obj
        if seed.sum() < 30:
            return None, obj
    else:
        zmax = float(np.percentile(Z[obj], 99))
        seed = (obj & (Z > zmax - 0.006)).astype(np.uint8)
        n, lab, st, _ = cv2.connectedComponentsWithStats(seed, 8)
        if n < 2:
            return None, obj
        k = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
        seed = lab == k
    labc = cv2.cvtColor(cv2.GaussianBlur(rgb, (7, 7), 0), cv2.COLOR_RGB2LAB).astype(np.float32)
    ref = np.median(labc[seed], 0)
    dcol = np.linalg.norm(labc - ref, axis=-1)
    zlo = float(np.percentile(Z[seed], 10)) - 0.015
    if grow == "height":
        # follow the top face down to the bar's edges, whatever the print on it
        zlo = float(np.percentile(Z[seed], 10)) - drop
        cand = obj & (Z > zlo)
    else:
        cand = obj & (Z > zlo) & (dcol < col_thr)
    cand = cv2.morphologyEx(cand.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(cand, 8)
    ids = set(np.unique(lab[seed])) - {0}
    if not ids:
        return None, obj
    k = max(ids, key=lambda i: st[i, cv2.CC_STAT_AREA])
    m = (lab == k) & obj
    P = xyz[m]
    P = P[~np.isnan(P[:, 2])]
    S = xyz[seed]
    S = S[~np.isnan(S[:, 2])]
    c0 = S[:, :2].mean(0)
    # Long axis from the grown region; length only along a 6 cm strip through the seed,
    # so a neighbour the colour match leaked into does not widen or lengthen the bar.
    ev, evec = np.linalg.eigh(np.cov((P[:, :2] - P[:, :2].mean(0)).T))
    ax = evec[:, 1]
    rel = P[:, :2] - c0
    u = rel @ ax
    v = rel @ np.array([-ax[1], ax[0]])
    strip = np.abs(v) < 0.03
    u0, u1 = np.percentile(u[strip], [2, 98])
    vs = v[strip & (u > u0) & (u < u1)]
    v0, v1 = np.percentile(vs, [5, 95])
    L, W = float(u1 - u0), float(min(v1 - v0, 0.06))
    centre = c0 + ax * (u0 + u1) / 2 + np.array([-ax[1], ax[0]]) * (v0 + v1) / 2
    yaw = float(np.arctan2(ax[1], ax[0]))
    col = rgb[m].reshape(-1, 3).astype(float)
    # how much of the fitted rectangle the region covers, and how much of the region it holds
    rel_all = xyz[..., :2] - centre
    uu = rel_all[..., 0] * ax[0] + rel_all[..., 1] * ax[1]
    vv = -rel_all[..., 0] * ax[1] + rel_all[..., 1] * ax[0]
    inr = (np.abs(uu) < L / 2) & (np.abs(vv) < W / 2) & ~np.isnan(xyz[..., 2])
    fill = float((m & inr).sum() / max(inr.sum(), 1))
    held = float((m & inr).sum() / max(m.sum(), 1))
    bar = dict(
        cx=float(centre[0]),
        cy=float(centre[1]),
        top=float(np.percentile(S[:, 2], 90)),
        L=L,
        W=W,
        yaw=yaw,
        floor=floor,
        rgb=np.median(col, 0).round().tolist(),
        mask=m,
        n=int(m.sum()),
        fill=fill,
        held=held,
        ok_size=BAR_L[0] <= L <= BAR_L[1]
        and BAR_W[0] <= W <= BAR_W[1]
        and fill > 0.7
        and held > 0.6,
    )
    if bar["ok_size"]:
        # final pose from a nominal-size rectangle: steadier angle than the region's PCA
        tx, ty, tyaw, tfill = template_fit(xyz, m, centre)
        # along the bar, centre on the midpoint of its ends: the template can slide that way
        tax = np.array([np.cos(tyaw), np.sin(tyaw)])
        tnx = np.array([-tax[1], tax[0]])
        rel = P[:, :2] - [tx, ty]
        uu2, vv2 = rel @ tax, rel @ tnx
        band = np.abs(vv2) < BAR_NOMINAL[1] / 2
        if band.sum() > 50:
            a0, a1 = np.percentile(uu2[band], [2, 98])
            tx, ty = np.array([tx, ty]) + tax * (a0 + a1) / 2
            bar["L"] = float(a1 - a0)
        bar.update(cx=float(tx), cy=float(ty), yaw=tyaw, tfill=tfill)
        bar["ok_size"] = tfill > 0.65
    return bar, obj


def best_top_bar(rgb, xyz, box, exclude=()):
    """find_top_bar, tightening the colour match until the outline is bar-sized."""
    last = None
    for drop in (0.012, 0.008, 0.005):
        b, _ = find_top_bar(rgb, xyz, box, exclude=exclude, grow="height", drop=drop)
        if b is None:
            break
        last = b
        if b["ok_size"]:
            b["grow"] = f"height {drop}"
            return b
    for thr in (28, 22, 17, 13):
        b, _ = find_top_bar(rgb, xyz, box, exclude=exclude, col_thr=thr)
        if b is None:
            return last
        last = b
        if b["ok_size"]:
            b["col_thr"] = thr
            return b
    return last


BAR_NOMINAL = (0.140, 0.046)


def template_fit(xyz, m, centre0, nominal=BAR_NOMINAL):
    """Rectangle of the nominal bar size placed to cover the most of region m.
    Returns (cx, cy, yaw, fill) — fill: share of the rectangle's seen pixels in m."""
    P = xyz[m][:, :2]
    P = P[~np.isnan(P[:, 0])]
    V = xyz[..., :2][~np.isnan(xyz[..., 2])]
    hl, hw = nominal[0] / 2, nominal[1] / 2
    best = None
    c = np.array(centre0, dtype=float)
    for yaw in np.radians(np.arange(0, 180, 3)):
        ax = np.array([np.cos(yaw), np.sin(yaw)])
        nx = np.array([-ax[1], ax[0]])
        cc = c.copy()
        for _ in range(3):
            rel = P - cc
            u = rel @ ax
            v = rel @ nx
            inside = (np.abs(u) < hl) & (np.abs(v) < hw)
            if inside.sum() < 50:
                break
            cc = cc + ax * np.median(u[inside]) * 0.5 + nx * np.median(v[inside]) * 0.5
        rel = P - cc
        u = rel @ ax
        v = rel @ nx
        n_in = int(((np.abs(u) < hl) & (np.abs(v) < hw)).sum())
        if best is None or n_in > best[0]:
            best = (n_in, cc, yaw)
    n_in, cc, yaw = best
    ax = np.array([np.cos(yaw), np.sin(yaw)])
    nx = np.array([-ax[1], ax[0]])
    rv = V - cc
    n_all = int(((np.abs(rv @ ax) < hl) & (np.abs(rv @ nx) < hw)).sum())
    return float(cc[0]), float(cc[1]), float(yaw), n_in / max(n_all, 1)


def seeds(xyz, box, inset=0.02, rim_z=0.075, exclude=(), n=5):
    """Local height plateaus, highest first: each a place a bar's top face may start."""
    x0, x1, y0, y1 = box
    floor, _ = basket_floor(xyz, box)
    X, Y, Z = xyz[..., 0], xyz[..., 1], np.nan_to_num(xyz[..., 2], nan=-1)
    obj = (
        (X > x0 + inset)
        & (X < x1 - inset)
        & (Y > y0 + inset)
        & (Y < y1 - inset)
        & (Z > floor + 0.006)
        & (Z < rim_z - 0.01)
    )
    for ex, ey, r in exclude:
        obj &= np.hypot(X - ex, Y - ey) > r
    out = []
    taken = np.zeros_like(obj)
    for _ in range(n):
        left = obj & ~taken
        if left.sum() < 200:
            break
        zmax = float(np.percentile(Z[left], 99))
        s = (left & (Z > zmax - 0.006)).astype(np.uint8)
        k_n, lab, st, _ = cv2.connectedComponentsWithStats(s, 8)
        if k_n < 2:
            break
        k = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
        sm = lab == k
        out.append((zmax, sm))
        # this plateau and everything within 4 cm of it is done
        dil = cv2.dilate(sm.astype(np.uint8), np.ones((41, 41), np.uint8)) > 0
        taken |= dil & (Z > zmax - 0.012)
        taken |= sm
    return out


def best_bar(rgb, xyz, box, exclude=()):
    """The highest seed that grows into a bar-shaped region."""
    tried = []
    for zmax, sm in seeds(xyz, box, exclude=exclude):
        for drop in (0.012, 0.008, 0.005):
            b, _ = find_top_bar(
                rgb, xyz, box, exclude=exclude, grow="height", drop=drop, seed_mask=sm
            )
            if b is None:
                continue
            tried.append((round(zmax, 3), drop, round(b["L"], 3), round(b["W"], 3), b["ok_size"]))
            if b["ok_size"]:
                b["grow"] = f"height {drop}"
                b["tried"] = tried
                return b
    return {"none": True, "tried": tried}


def pile_top(xyz, sx, sy, min_px=300):
    """Top of what lies in a sort slot (long along x), from a look photo: p90 height over the
    slot's footprint; None when too little of it is in view. A rough estimate: bars that land
    crooked spread out rather than stack (12-03: 3 a slot read only 1.5-3.5 cm)."""
    X, Y, Z = xyz[..., 0], xyz[..., 1], xyz[..., 2]
    m = ~np.isnan(Z) & (np.abs(X - sx) < 0.05) & (np.abs(Y - sy) < 0.015) & (Z < 0.2)
    return float(np.percentile(Z[m], 90)) if m.sum() >= min_px else None
