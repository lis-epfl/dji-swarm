"""
Automatic building-obstacle map (numpy + OpenCV)
================================================
Turns Swiss open data (swiss_geodata.py) into the polygon obstacles the flock
avoids. Run as a SUBPROCESS of the GUI server (swarm_gui.py -> automap.py):
the GUI must stay stdlib-only and must never stall or crash while it hosts
the Stop button, so every numpy/OpenCV step happens in this separate process.

Three steps, matching the operator's workflow (build once, verify, confirm):

  prepare  (background, BEFORE the button is pressed) - download/cache the
           cadastral footprints + LiDAR surface + terrain for an area and
           compute, per building: its outline, height above ground, roof top
           and ground elevation. Written as a "site index" JSON. Nothing in
           shapes.json changes.
  merge    (on Confirm) - the buildings the operator kept -> obstacle blocks:
           buffered, touching/near buildings merged (separate row-house
           polygons TRAP a drone on the party wall - measured), courtyards
           filled, outlines simplified OUTWARD to <= 64 vertices.
  snap     (on demand, "Snap to LiDAR") - find the structure a rectangle drawn
           on LEANING imagery was meant to cover, allowing for the lean, and
           propose its true outline + height.

Heights and parallax. The LiDAR surface (DSM) is a true-orthographic surface:
every roof is where it really is, unlike satellite tiles, which lean tall
buildings off their footprints (SWISSIMAGE: up to ~0.42 m per metre of
height, mostly N-S). Footprints come from the cadastral survey (true ground
walls) - or, as a fallback, OSM, whose outlines are sometimes traced from
leaning imagery and are therefore shifted onto the LiDAR here.

Rules that keep it conservative (a wrong number here is a drone in a wall):
  - A height counts as KNOWN only if >= 80 % of the (eroded) footprint is
    elevated in the LiDAR. A building newer than the LiDAR flight, or one the
    LiDAR disagrees with, gets NO height - which every consumer reads as an
    infinite vertical column.
  - The DSM is interpolated, not a per-cell maximum, so heights are a high
    percentile of a 3x3-maximum-filtered surface.
  - Smooth elevated structures that NO footprint source covers are kept as
    "structure" candidates (a cadastre gap must not mean an unprotected
    building). Rough elevated areas (tree canopy) are not: buildings only.
  - Outlines are simplified outward, and every outline is checked by raster
    to contain the mask it came from.

    python auto_obstacles.py selftest
    python auto_obstacles.py prepare --lat LAT --lon LON --radius 250 [--offline]
    python auto_obstacles.py prefetch LAT LON RADIUS        (office: fill the cache)
    python auto_obstacles.py job IN.json OUT.json           (what the GUI runs)
"""

import json
import math
import os
import sys
import time

import numpy as np
import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import swiss_geodata as sg                                    # noqa: E402
from olfati_saber import (                                    # noqa: E402
    MAX_POLY_VERTICES, normalize_polygon_obstacle)

SITE_VERSION = sg.SITE_FORMAT_VERSION
GSD = 0.5                    # DSM pixel (m)
MARGIN_M = 12.0              # raster margin around a prepared area
ELEVATED_M = 2.0             # "this cell is above the ground"
KNOWN_FRACTION = 0.80        # of the eroded footprint, for a known height
STRUCT_MIN_H = 3.0           # unmatched LiDAR structure: min height (m)
STRUCT_MIN_AREA_M2 = 25.0
SMOOTH_LAP_M = 0.6           # |Laplacian| below this = locally planar
SMOOTH_FRACTION = 0.6        # of a structure's cells, to count as built
OVERHANG_M = 4.0
MAX_AREA_KM2 = 1.5

DEFAULT_OPTS = {"buffer_m": 0.5, "gap_m": 2.0, "min_height_m": 0.0}


def _progress(stage, frac=None):
    """One JSON line on stdout - the GUI's progress channel."""
    sys.stdout.write(json.dumps({"progress": {"stage": stage,
                                              "frac": frac}}) + "\n")
    sys.stdout.flush()


# ---------------------------------------------------------------------------
# raster helpers
# ---------------------------------------------------------------------------

def _disk(r_px):
    r = max(1, int(round(r_px)))
    return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))


def _to_px(ring, west, north, g, shift=4):
    """LV95 ring -> OpenCV fixed-point polygon (pixel centres at integers)."""
    k = 1 << shift
    pts = [[int(round(((e - west) / g - 0.5) * k)),
            int(round(((north - n) / g - 0.5) * k))] for e, n in ring]
    return np.array(pts, dtype=np.int32).reshape(-1, 1, 2)


def _fill(mask, rings, west, north, g, value=1):
    polys = [_to_px(r, west, north, g) for r in rings if len(r) >= 3]
    if polys:
        cv2.fillPoly(mask, polys, value, lineType=cv2.LINE_8, shift=4)
    return mask


def _px_to_lv95(pts, west, north, g):
    return [(west + (float(x) + 0.5) * g, north - (float(y) + 0.5) * g)
            for x, y in pts]


def _max3(a):
    """3x3 maximum filter that ignores NaN (NaN stays NaN)."""
    nan = np.isnan(a)
    b = np.where(nan, np.float32(-1e9), a).astype(np.float32)
    b = cv2.dilate(b, np.ones((3, 3), np.uint8))
    b[nan] = np.nan
    return b


def _roughness(dsm):
    """|Laplacian| of the surface, median-filtered: ~0 on any plane (a roof of
    any pitch), large on tree canopy; thin ridges are filtered out."""
    filled = np.where(np.isnan(dsm), np.nanmedian(dsm) if np.isfinite(
        dsm).any() else 0.0, dsm).astype(np.float32)
    lap = np.abs(cv2.Laplacian(filled, cv2.CV_32F, ksize=1))
    return cv2.medianBlur(lap, 3)


def _resample_to(src, sw, sn, sg_, shape, dw, dn, dg):
    """Bilinear resample of grid (sw, sn, sg_) onto (dw, dn, dg, shape) by
    pixel CENTRES - the 2 m terrain onto the 0.5 m surface grid."""
    h, w = shape
    xs = (dw + (np.arange(w) + 0.5) * dg - sw) / sg_ - 0.5
    ys = (sn - (dn - (np.arange(h) + 0.5) * dg)) / sg_ - 0.5
    mx, my = np.meshgrid(xs.astype(np.float32), ys.astype(np.float32))
    filled = np.where(np.isnan(src), np.nanmedian(src) if np.isfinite(
        src).any() else 0.0, src).astype(np.float32)
    return cv2.remap(filled, mx, my, cv2.INTER_LINEAR,
                     borderMode=cv2.BORDER_REPLICATE)


def _pct(vals, q):
    vals = vals[np.isfinite(vals)]
    return float(np.percentile(vals, q)) if vals.size else None


def _keyhole_join(outer, holes):
    """One ring from an outer ring and hole rings (Nx2 arrays), each hole
    spliced in through a zero-width bridge to the closest vertex of the ring
    built so far. Even-odd point-in-polygon (the controller's), Leaflet's
    evenodd fill and OpenCV's fillPoly all read the hole as OUTSIDE; the
    bridge is traversed twice, so it adds nothing to the parity."""
    ring = [tuple(p) for p in outer]
    for h in holes:
        h = [tuple(p) for p in h]
        best = None
        for i, a in enumerate(ring):
            for j, b in enumerate(h):
                d = (a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2
                if best is None or d < best[0]:
                    best = (d, i, j)
        _, i, j = best
        ring = ring[:i + 1] + h[j:] + h[:j + 1] + ring[i:]
    return np.array(ring, dtype=np.float64)


HOLE_FILL_M2 = 400.0     # smaller enclosed spaces are filled (unflyable)


EPS_MAX_M = 1.0          # coarsest outline tolerated before a block is split
# Vertex budget per PIECE of a split block. Lower than the file-format cap:
# the controller scans every vertex of every obstacle near the swarm each
# tick, so smaller pieces keep that scan short where it is not prefiltered.
PIECE_MAX_VERTICES = 128


def block_ring(mask, g, max_vertices=MAX_POLY_VERTICES, eps0=0.3,
               fill_holes_m2=HOLE_FILL_M2, eps_max=8.0, fallback=True):
    """The outline of one merged block as ONE ring (pixel coords of `mask`'s
    frame) that contains every cell of `mask`, keeps enclosed spaces of at
    least fill_holes_m2 OPEN (as keyhole holes) and fills smaller ones.
    Simplified outward: the solid is dilated by eps before Douglas-Peucker at
    eps, so the outer boundary only moves out and each hole only shrinks.
    Returns (pts, eps_m, holes_kept, filled_m2). When no eps <= eps_max fits
    the vertex cap: None if not `fallback`, else every hole is filled
    (outward_polygon)."""
    pad = int(math.ceil(12.0 / g)) + 4
    m = cv2.copyMakeBorder(mask.astype(np.uint8), pad, pad, pad, pad,
                           cv2.BORDER_CONSTANT, value=0)
    solid = m.copy()
    filled = 0.0
    cnts, hier = cv2.findContours(m, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
    if hier is not None:
        for c, hrow in zip(cnts, hier[0]):
            if hrow[3] >= 0:                                    # a hole
                a = cv2.contourArea(c) * g * g
                if a < fill_holes_m2:
                    cv2.drawContours(solid, [c], -1, 1, thickness=-1)
                    filled += a
    n_in = int(solid.sum())
    eps = eps0
    while eps <= eps_max + 1e-9:
        dil = cv2.dilate(solid, _disk(eps / g + 1))
        cnts, hier = cv2.findContours(dil, cv2.RETR_CCOMP,
                                      cv2.CHAIN_APPROX_NONE)
        if not cnts or hier is None:
            break
        outer_i = max((i for i, hr in enumerate(hier[0]) if hr[3] < 0),
                      key=lambda i: cv2.contourArea(cnts[i]))
        holes = [cnts[i] for i, hr in enumerate(hier[0])
                 if hr[3] == outer_i
                 and cv2.contourArea(cnts[i]) * g * g >= 0.25 * fill_holes_m2]
        outer_ap = cv2.approxPolyDP(cnts[outer_i], eps / g, True).reshape(-1, 2)
        hole_aps = [cv2.approxPolyDP(h, eps / g, True).reshape(-1, 2)
                    for h in holes]
        hole_aps = [h for h in hole_aps if len(h) >= 3]
        total = len(outer_ap) + sum(len(h) + 2 for h in hole_aps)
        if 3 <= len(outer_ap) and total <= max_vertices:
            ring = _keyhole_join(outer_ap, hole_aps)
            test = np.zeros_like(m)
            cv2.fillPoly(test, [np.round(ring).astype(np.int32)
                                .reshape(-1, 1, 2)], 1)
            missing = int((solid & (1 - test)).sum())
            if missing <= max(1, int(0.001 * n_in)):
                return ring - pad, eps, len(hole_aps), filled
        eps *= 1.5
    if not fallback:
        return None
    pts, e2 = outward_polygon(solid[pad:-pad, pad:-pad], g, max_vertices)
    return pts, e2, 0, filled + 1e9          # 1e9 = "holes could not be kept"


def split_block(comp, g, eps_max=EPS_MAX_M, min_tile_m=12.0):
    """Outline pieces for one merged block: [(pts, eps, holes, filled, x0,
    y0, piece_mask)], pts in the piece's own pixel frame offset by (x0, y0).

    A campus-scale block cannot be outlined as one ring within the vertex
    cap without a coarse tolerance - EPFL's 63-building core needed 7.7 m,
    which closes streets. So a block that does not fit at eps_max is cut into
    quadrants, recursively, and each piece is outlined on its own. Pieces
    overlap by their outward tolerance and abut only inside building
    material, so no gap opens between them; the controller's prefilter then
    only ever evaluates the pieces near the swarm."""
    out = []
    stack = [(comp, 0, 0)]
    while stack:
        m, x0, y0 = stack.pop()
        if not m.any():
            continue
        n_c, lab = cv2.connectedComponents(m.astype(np.uint8), connectivity=8)
        if n_c > 2:                         # the cut separated it: one by one
            for k in range(1, n_c):
                ys, xs = np.nonzero(lab == k)
                sub = (lab[ys.min():ys.max() + 1, xs.min():xs.max() + 1] == k)
                stack.append((sub.astype(np.uint8), x0 + xs.min(),
                              y0 + ys.min()))
            continue
        h, w = m.shape
        small = max(h, w) * g <= min_tile_m
        res = block_ring(m, g, max_vertices=PIECE_MAX_VERTICES,
                         eps_max=eps_max if not small else 8.0,
                         fallback=small)
        if res is not None:
            out.append(res + (x0, y0, m))
            continue
        if w >= h:
            cut = w // 2
            stack.append((m[:, :cut], x0, y0))
            stack.append((m[:, cut:], x0 + cut, y0))
        else:
            cut = h // 2
            stack.append((m[:cut, :], x0, y0))
            stack.append((m[cut:, :], x0, y0 + cut))
    return out


def outward_polygon(mask, g, max_vertices=MAX_POLY_VERTICES, eps0=0.3):
    """A polygon (pixel coords of `mask`'s frame) with <= max_vertices that
    CONTAINS `mask`: dilate by eps (+1 px, contours run through boundary
    pixel centres), Douglas-Peucker at eps, verify containment by raster,
    grow eps until it fits. Falls back to the rotated bounding rectangle.
    Returns (pts Nx2 float, eps_m)."""
    pad = int(math.ceil(12.0 / g)) + 4
    m = cv2.copyMakeBorder(mask.astype(np.uint8), pad, pad, pad, pad,
                           cv2.BORDER_CONSTANT, value=0)
    n_in = int(m.sum())
    eps = eps0
    while eps <= 8.0:
        dil = cv2.dilate(m, _disk(eps / g + 1))
        cnts, _ = cv2.findContours(dil, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_NONE)
        if not cnts:
            break
        c = max(cnts, key=cv2.contourArea)
        ap = cv2.approxPolyDP(c, eps / g, True)
        if 3 <= len(ap) <= max_vertices:
            test = np.zeros_like(m)
            cv2.fillPoly(test, [ap], 1)
            missing = int((m & (1 - test)).sum())
            if missing <= max(1, int(0.001 * n_in)):
                pts = ap.reshape(-1, 2).astype(np.float64) - pad
                return pts, eps
        eps *= 1.5
    ys, xs = np.nonzero(cv2.dilate(m, _disk(1.0 / g + 1)))
    box = cv2.boxPoints(cv2.minAreaRect(
        np.stack([xs, ys], 1).astype(np.float32)))
    return box.astype(np.float64) - pad, eps


# ---------------------------------------------------------------------------
# prepare: footprints + rasters -> per-building records (pure, testable)
# ---------------------------------------------------------------------------

def _align_to_lidar(ring, elevated, west, north, g):
    """Shift an OSM ring onto the LiDAR building it describes (OSM outlines
    are sometimes traced from leaning imagery). Returns (ring, shift_m)."""
    es = [p[0] for p in ring]
    ns = [p[1] for p in ring]
    r_m = 12.0
    c0 = int((min(es) - r_m - west) / g)
    c1 = int((max(es) + r_m - west) / g) + 1
    r0 = int((north - max(ns) - r_m) / g)
    r1 = int((north - min(ns) + r_m) / g) + 1
    h, w = elevated.shape
    if c0 < 0 or r0 < 0 or c1 > w or r1 > h:
        return ring, 0.0
    win = elevated[r0:r1, c0:c1].astype(np.float32)
    fp = np.zeros((r1 - r0, c1 - c0), np.uint8)
    _fill(fp, [ring], west + c0 * g, north - r0 * g, g)
    ys, xs = np.nonzero(fp)
    if xs.size < 8:
        return ring, 0.0
    tpl = fp[ys.min():ys.max() + 1, xs.min():xs.max() + 1].astype(np.float32)
    if tpl.shape[0] >= win.shape[0] or tpl.shape[1] >= win.shape[1]:
        return ring, 0.0
    score = cv2.matchTemplate(win, tpl, cv2.TM_CCORR)      # overlap counts
    base = score[ys.min(), xs.min()]
    _, best, _, (bx, by) = cv2.minMaxLoc(score)
    n_fp = float(tpl.sum())
    n_el = float(win.sum())
    iou = lambda ov: ov / max(1.0, n_fp + min(n_el, n_fp) - ov)
    dx, dy = bx - xs.min(), by - ys.min()
    shift = math.hypot(dx, dy) * g
    if shift >= 1.0 and iou(best) - iou(base) >= 0.10:
        return [(e + dx * g, n - dy * g) for e, n in ring], shift
    return ring, 0.0


def process_site(footprints, dsm, dtm, west, north, years, osm=False,
                 progress=None):
    """footprints: [{"id", "egid", "ring": [(e, n)...], "provider", "label"}]
    in LV95; dsm/dtm: 0.5 m arrays on the SAME grid (west, north). Returns
    the list of per-building records of the site index (LV95 + WGS84)."""
    g = GSD
    h_img, w_img = dsm.shape
    ndsm = dsm - dtm
    ndsm3 = _max3(ndsm)
    dsm3 = _max3(dsm)
    rough = _roughness(dsm)
    smooth = rough < SMOOTH_LAP_M
    elevated = (ndsm >= ELEVATED_M) & np.isfinite(ndsm)
    year = max(years.values()) if years else None
    out = []
    # Pass 1: final rings (OSM ones shifted onto the LiDAR) and the union of
    # every footprint - overhang growth below must never enter a NEIGHBOUR's
    # footprint (touching row houses share a roofline, so roof continuity
    # alone would grow each house 4 m into the next).
    union = np.zeros((h_img, w_img), np.uint8)
    rings = []
    for fp in footprints:
        ring = fp["ring"]
        aligned = 0.0
        if osm:
            ring, aligned = _align_to_lidar(ring, elevated & smooth,
                                            west, north, g)
        rings.append((ring, aligned))
        _fill(union, [ring], west, north, g)
    for k, fp in enumerate(footprints):
        if progress and k % 25 == 0:
            progress("heights %d/%d" % (k, len(footprints)),
                     k / max(1, len(footprints)))
        ring, aligned = rings[k]
        es = [p[0] for p in ring]
        ns = [p[1] for p in ring]
        pad = OVERHANG_M + 2 * g
        c0 = max(0, int((min(es) - pad - west) / g))
        c1 = min(w_img, int((max(es) + pad - west) / g) + 2)
        r0 = max(0, int((north - max(ns) - pad) / g))
        r1 = min(h_img, int((north - min(ns) + pad) / g) + 2)
        if c0 >= c1 or r0 >= r1:
            continue
        lw, ln = west + c0 * g, north - r0 * g
        m = np.zeros((r1 - r0, c1 - c0), np.uint8)
        _fill(m, [ring], lw, ln, g)
        if m.sum() == 0:
            continue
        core = cv2.erode(m, np.ones((3, 3), np.uint8))
        if core.sum() < 4:
            core = m
        sl = (slice(r0, r1), slice(c0, c1))
        nd = ndsm[sl]
        valid = core.astype(bool) & np.isfinite(nd)
        frac = float((nd[valid] >= ELEVATED_M).mean()) if valid.any() else 0.0
        rec = {"bid": "%s:%s" % (fp.get("provider", "src"), fp["id"]),
               "egid": fp.get("egid"), "provider": fp.get("provider"),
               "label": fp.get("label"), "footprint_lv95": [list(p) for p in ring],
               "aligned_m": round(aligned, 2), "lidar_year": year,
               "class": "building", "elevated_frac": round(frac, 2)}
        outline_rings = [ring]
        if frac >= KNOWN_FRACTION:
            sel = m.astype(bool)
            h = _pct(ndsm3[sl][sel], 99)
            top = _pct(dsm3[sl][sel], 99)
            gnd = _pct(dtm[sl][sel], 50)
            rec.update({"height_m": round(h, 2) if h is not None else None,
                        "top_amsl_m": round(top, 2) if top is not None else None,
                        "ground_amsl_m": round(gnd, 2) if gnd is not None else None,
                        "height_source": "lidar" if h is not None else "unknown"})
            if h is not None and h > ELEVATED_M:
                # Overhangs/cantilevers: the ground footprint is the WALL
                # line, the roof can reach past it. Grow outward (<= 4 m) by
                # ROOF CONTINUITY: a cell at roof height is taken only if its
                # surface is within 1 m of an already-taken neighbour. An
                # eave continues the roof plane and passes; canopy against
                # the wall steps down from the roofline (or is rough) and
                # does not. (A Laplacian smoothness test cannot do this: a
                # 1-3 px eave sits right on the roof-to-ground step.)
                zone = cv2.dilate(m, _disk(OVERHANG_M / g)).astype(bool)
                lo, hi = max(2.5, 0.5 * h), h + 2.0
                surf = dsm[sl]
                others = union[sl].astype(bool) & ~m.astype(bool)
                cand = (zone & (nd >= lo) & (nd <= hi) & np.isfinite(surf)
                        & ~m.astype(bool) & ~others)
                keep = m.astype(bool).copy()
                k3 = np.ones((3, 3), np.uint8)
                for _ in range(int(OVERHANG_M / g) + 1):
                    hi_nb = cv2.dilate(np.where(keep, surf, -1e9)
                                       .astype(np.float32), k3)
                    lo_nb = -cv2.dilate(np.where(keep, -surf, -1e9)
                                        .astype(np.float32), k3)
                    step = cand & ~keep & (hi_nb > -1e8) & (
                        (np.abs(surf - hi_nb) <= 1.0)
                        | (np.abs(surf - lo_nb) <= 1.0))
                    if not step.any():
                        break
                    keep |= step
                over = keep & ~m.astype(bool)
                if over.sum() * g * g >= 1.0:
                    cnts, _ = cv2.findContours(
                        keep.astype(np.uint8), cv2.RETR_EXTERNAL,
                        cv2.CHAIN_APPROX_SIMPLE)
                    outline_rings = [ring] + [
                        _px_to_lv95(c.reshape(-1, 2), lw, ln, g)
                        for c in cnts if len(c) >= 3]
                    rec["overhang_m2"] = round(float(over.sum()) * g * g, 1)
        else:
            rec.update({"height_m": None, "top_amsl_m": None,
                        "ground_amsl_m": _pct(dtm[sl][m.astype(bool)], 50),
                        "height_source": "unknown",
                        "note": ("not in the LiDAR (%s) - built since?"
                                 % year if frac < 0.2 else
                                 "the LiDAR (%s) disagrees with the outline"
                                 % year)})
        rec["outline_lv95"] = [[list(p) for p in r] for r in outline_rings]
        rec["area_m2"] = round(float(m.sum()) * g * g, 1)
        out.append(rec)

    # Safety net: smooth, elevated, building-sized structures that no
    # footprint covers (a building missing from the cadastre/OSM). Rough
    # canopy is not kept - buildings only.
    near = cv2.dilate(union, _disk(1.5 / g)).astype(bool)
    cand = ((ndsm >= STRUCT_MIN_H) & np.isfinite(ndsm) & ~near).astype(np.uint8)
    cand = cv2.morphologyEx(cand, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n_c, lab, stats, _ = cv2.connectedComponentsWithStats(cand, connectivity=8)
    for k in range(1, n_c):
        area = stats[k, cv2.CC_STAT_AREA] * g * g
        if area < STRUCT_MIN_AREA_M2:
            continue
        x, y, w, h = (stats[k, cv2.CC_STAT_LEFT], stats[k, cv2.CC_STAT_TOP],
                      stats[k, cv2.CC_STAT_WIDTH], stats[k, cv2.CC_STAT_HEIGHT])
        comp = lab[y:y + h, x:x + w] == k
        sm = float(smooth[y:y + h, x:x + w][comp].mean())
        if sm < SMOOTH_FRACTION:
            continue
        cnts, _ = cv2.findContours(comp.astype(np.uint8), cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
        lw, ln = west + x * g, north - y * g
        rings = [_px_to_lv95(c.reshape(-1, 2), lw, ln, g)
                 for c in cnts if len(c) >= 3]
        if not rings:
            continue
        sel = comp
        hgt = _pct(ndsm3[y:y + h, x:x + w][sel], 99)
        out.append({
            "bid": "lidar:%d-%d" % (int(lw), int(ln)), "egid": None,
            "provider": "lidar", "class": "structure",
            "label": "LiDAR structure (in no footprint source)",
            "footprint_lv95": [list(p) for p in max(rings, key=len)],
            "outline_lv95": [[list(p) for p in r] for r in rings],
            "height_m": round(hgt, 2) if hgt is not None else None,
            "top_amsl_m": _round(_pct(dsm3[y:y + h, x:x + w][sel], 99)),
            "ground_amsl_m": _round(_pct(dtm[y:y + h, x:x + w][sel], 50)),
            "height_source": "lidar", "lidar_year": year,
            "area_m2": round(area, 1), "smooth_frac": round(sm, 2),
            "note": "not in the cadastre - check it on the imagery"})
    return out


def _round(v, nd=2):
    return round(v, nd) if v is not None else None


def _wgs(ring):
    out = []
    for e, n in ring:
        la, lo = sg.lv95_to_wgs84(e, n)
        out.append([round(la, 7), round(lo, 7)])
    return out


def prepare(gd, box, area=None, progress=None):
    """Fetch + process an LV95 box -> site index dict (not yet saved)."""
    e0, n0, e1, n1 = box
    if (e1 - e0) * (n1 - n0) > MAX_AREA_KM2 * 1e6:
        raise ValueError("area too large (%.2f km2, max %.1f) - draw a smaller "
                         "geofence or zoom in" % ((e1 - e0) * (n1 - n0) / 1e6,
                                                  MAX_AREA_KM2))
    prog = progress or (lambda s, f=None: None)
    prog("cadastral footprints", 0.05)
    fps, report = gd.cadastre_buildings(
        e0, n0, e1, n1, progress=lambda k, n, s: prog(s, 0.05 + 0.2 * k / max(1, n)))
    for f in fps:
        f["label"] = ("Building EGID %s" % f["egid"]) if f.get("egid") else "Building"
    osm = False
    if not fps:
        prog("no cadastral buildings - trying OpenStreetMap", 0.25)
        la0, lo0, la1, lo1 = sg.wgs84_bbox_of_lv95(e0, n0, e1, n1)
        try:
            for b in gd.osm_buildings(la0, lo0, la1, lo1):
                fps.append({"id": b["id"], "egid": None, "provider": "osm",
                            "label": b.get("label") or "Building",
                            "ring": [sg.wgs84_to_lv95(v[0], v[1])
                                     for v in b["ring_wgs84"]]})
            osm = True
            report["osm"] = "ok"
        except sg.GeoDataError as e:
            report["osm"] = str(e)
    prog("LiDAR surface (swissSURFACE3D)", 0.3)
    m = MARGIN_M
    dsm, west, north, g, ydsm = gd.raster_window(
        sg.DSM_COLLECTION, GSD, e0 - m, n0 - m, e1 + m, n1 + m,
        progress=lambda k, n, s: prog("LiDAR tile %s" % s, 0.3 + 0.3 * k / max(1, n)))
    prog("terrain (swissALTI3D)", 0.6)
    dtm2, w2, n2, g2, ydtm = gd.raster_window(
        sg.DTM_COLLECTION, 2.0, e0 - m - 4, n0 - m - 4, e1 + m + 4, n1 + m + 4)
    if not ydsm:
        raise sg.GeoDataError("no swisstopo LiDAR here (outside Switzerland?)")
    dtm = _resample_to(dtm2, w2, n2, 2.0, dsm.shape, west, north, GSD)
    prog("heights", 0.65)
    recs = process_site(fps, dsm, dtm, west, north, ydsm, osm=osm,
                        progress=lambda s, f: prog(s, 0.65 + 0.3 * (f or 0)))
    for r in recs:
        r["footprint_wgs84"] = _wgs(r["footprint_lv95"])
        r["outline_wgs84"] = [_wgs(o) for o in r["outline_lv95"]]
    sid = "site-%d-%d-%d-%d" % (round(e0), round(n0), round(e1), round(n1))
    return {"version": SITE_VERSION, "id": sid, "created": time.time(),
            "box_lv95": [e0, n0, e1, n1],
            "bbox_wgs84": list(sg.wgs84_bbox_of_lv95(e0, n0, e1, n1)),
            "area_wgs84": area,
            "sources": {"dsm_years": ydsm, "dtm_years": ydtm,
                        "cadastre": report, "osm_fallback": osm},
            "terrain": {"west": w2, "north": n2, "gsd": 2.0,
                        "shape": list(dtm2.shape)},
            "buildings": recs}, dtm2


def save_site(gd, site, dtm2):
    d = os.path.join(gd.cache_dir, "sites")
    os.makedirs(d, exist_ok=True)
    sg._atomic_write(os.path.join(d, site["id"] + ".json"),
                     json.dumps(site).encode("utf-8"))
    np.save(os.path.join(d, site["id"] + ".dtm.npy"), dtm2)
    site["terrain"]["file"] = site["id"] + ".dtm.npy"
    sg._atomic_write(os.path.join(d, site["id"] + ".json"),
                     json.dumps(site).encode("utf-8"))
    # Keep the newest 40 sites.
    files = sorted((os.path.getmtime(os.path.join(d, f)), f)
                   for f in os.listdir(d)
                   if f.endswith(".json") and f != "index.json")
    for _, f in files[:-40]:
        for suffix in (".json", ".dtm.npy"):
            try:
                os.remove(os.path.join(d, f[:-5] + suffix))
            except OSError:
                pass
    # A small index the GUI server reads instead of parsing every site file.
    index = []
    for _, f in files[-40:]:
        try:
            with open(os.path.join(d, f), "r", encoding="utf-8") as fh:
                s = json.load(fh)
            index.append({"id": s["id"], "version": s.get("version"),
                          "box_lv95": s["box_lv95"],
                          "bbox_wgs84": s["bbox_wgs84"], "created": s["created"],
                          "file": f, "buildings": len(s.get("buildings") or []),
                          "sources": s.get("sources")})
        except (OSError, ValueError, KeyError):
            continue
    sg._atomic_write(os.path.join(d, "index.json"),
                     json.dumps(index).encode("utf-8"))
    return os.path.join(d, site["id"] + ".json")


# ---------------------------------------------------------------------------
# merge: kept buildings -> obstacle blocks
# ---------------------------------------------------------------------------

def merge(buildings, opts=None, survey_id=None):
    """Kept site-index records -> obstacle records ready for
    shapes_sync.ShapesWriter.add_obstacles. Returns (obstacles, report)."""
    o = dict(DEFAULT_OPTS)
    o.update(opts or {})
    buf, gap = float(o["buffer_m"]), float(o["gap_m"])
    if not buildings:
        return [], {"blocks": 0}
    rings = [[tuple(p) for p in r] for b in buildings for r in b["outline_lv95"]]
    es = [p[0] for r in rings for p in r]
    ns = [p[1] for r in rings for p in r]
    pad = buf + gap + 3.0
    g = 0.25
    if (max(es) - min(es) + 2 * pad) * (max(ns) - min(ns) + 2 * pad) / g / g > 40e6:
        g = 0.5
    west = math.floor((min(es) - pad) / g) * g
    north = math.ceil((max(ns) + pad) / g) * g
    w = int(math.ceil((max(es) + pad - west) / g))
    h = int(math.ceil((north - (min(ns) - pad)) / g))
    owner = np.zeros((h, w), np.uint16)
    for i, b in enumerate(buildings):
        _fill(owner, [[tuple(p) for p in r] for r in b["outline_lv95"]],
              west, north, g, value=i + 1)
    base = (owner > 0).astype(np.uint8)
    grown = cv2.dilate(base, _disk(buf / g)) if buf > 0 else base
    closed = (cv2.morphologyEx(grown, cv2.MORPH_CLOSE, _disk(gap / 2.0 / g))
              if gap > 0 else grown)
    n_c, lab, stats, _ = cv2.connectedComponentsWithStats(closed, connectivity=8)
    out, flags = [], []
    for k in range(1, n_c):
        x, y, cw, chh = (stats[k, cv2.CC_STAT_LEFT], stats[k, cv2.CC_STAT_TOP],
                         stats[k, cv2.CC_STAT_WIDTH],
                         stats[k, cv2.CC_STAT_HEIGHT])
        comp = (lab[y:y + chh, x:x + cw] == k).astype(np.uint8)
        own = owner[y:y + chh, x:x + cw]
        if not (own[comp > 0] > 0).any():
            continue
        all_members = sorted(set(int(v) - 1 for v in np.unique(own[comp > 0])
                                 if v > 0))
        pieces = split_block(comp, g)
        for pi, (pts, eps, holes_kept, court, px0, py0, pmask) in \
                enumerate(pieces):
            lw = west + (x + px0) * g
            ln = north - (y + py0) * g
            ring = [(lw + (px + 0.5) * g, ln - (py + 0.5) * g) for px, py in pts]
            # Raster proof: the simplified ring contains every cell it stands
            # for (small courtyards filled; kept holes are, correctly, outside).
            test = np.zeros_like(pmask)
            _fill(test, [ring], lw, ln, g)
            missing = int((pmask & (1 - test)).sum())
            sub = own[py0:py0 + pmask.shape[0], px0:px0 + pmask.shape[1]]
            members = sorted(set(int(v) - 1 for v in np.unique(sub[pmask > 0])
                                 if v > 0)) or all_members
            mem = [buildings[i] for i in members]
            heights = [b.get("height_m") for b in mem]
            known = all(v is not None for v in heights)
            tops = [b.get("top_amsl_m") for b in mem
                    if b.get("top_amsl_m") is not None]
            gnds = [b.get("ground_amsl_m") for b in mem
                    if b.get("ground_amsl_m") is not None]
            egids = sorted(set(b["egid"] for b in mem if b.get("egid")))
            provs = sorted(set(b.get("provider") or "?" for b in mem))
            years = [b.get("lidar_year") for b in mem if b.get("lidar_year")]
            structure = all(b.get("class") == "structure" for b in mem)
            n_all = len(all_members)
            if n_all == 1:
                label = mem[0].get("label") or "Building"
            else:
                label = "Block of %d buildings" % n_all
            if len(pieces) > 1:
                label += " - part %d/%d" % (pi + 1, len(pieces))
            if holes_kept and court < 1e9:
                label += " (%d open space%s kept)" % (
                    holes_kept, "" if holes_kept == 1 else "s")
            meta = {"origin": "auto",
                    "class": "structure" if structure else "building",
                    "height_source": "lidar" if known else "unknown",
                    "egids": egids or None, "survey": survey_id,
                    "lidar_year": min(years) if years else None,
                    "buffer_m": buf, "parts": len(mem),
                    "simplify_m": round(eps, 2),
                    "aligned_m": max([b.get("aligned_m") or 0.0 for b in mem])}
            if known:
                meta["height_m"] = max(heights)
                if tops:
                    meta["top_amsl_m"] = max(tops)
            if gnds:
                meta["ground_amsl_m"] = min(gnds)
            rec = normalize_polygon_obstacle(
                _wgs(ring), label[:80], ("+".join(provs) + "+lidar")[:120],
                meta)
            if rec is None:
                flags.append("%s dropped: invalid outline" % label)
                continue
            rec["members"] = [b["bid"] for b in mem]
            if missing > max(1, int(0.001 * pmask.sum())):
                flags.append("'%s': %d cells outside its outline"
                             % (label, missing))
            if court >= 1e9:
                flags.append("'%s': too complex to keep its open spaces - "
                             "they were FILLED" % label)
            if eps > EPS_MAX_M + 1e-9:
                flags.append("'%s': outline tolerance %.1f m (coarse)"
                             % (label, eps))
            out.append(rec)
    return out, {"blocks": len(out), "buildings": len(buildings),
                 "flags": flags}


# ---------------------------------------------------------------------------
# snap: rectangle drawn on leaning imagery -> the true outline
# ---------------------------------------------------------------------------

def snap(gd, drawn_wgs84, site=None, max_lean=0.5):
    """The true outline of what a ring drawn on leaning imagery was traced
    around, allowing a lean shift of up to max_lean * height + 1 m.

    Candidates, best overlap after the shift wins: the prepared CADASTRAL
    buildings first (separate true outlines with their own LiDAR heights),
    then raw LiDAR components (anything tall - the fallback for a structure
    in no footprint source; on its own it joins touching buildings and trees
    into blobs, which is why it is not first). Returns a suggestion dict
    with a ready-to-store "obstacle", or {"ok": False, "error"}."""
    ring = [sg.wgs84_to_lv95(v[0], v[1]) for v in drawn_wgs84]
    es = [p[0] for p in ring]
    ns = [p[1] for p in ring]
    m = 32.0
    e0, n0, e1, n1 = min(es) - m, min(ns) - m, max(es) + m, max(ns) + m
    dsm, west, north, g, yd = gd.raster_window(sg.DSM_COLLECTION, GSD,
                                               e0, n0, e1, n1)
    dtm2, w2, n2, _, _ = gd.raster_window(sg.DTM_COLLECTION, 2.0, e0 - 4,
                                          n0 - 4, e1 + 4, n1 + 4)
    if not yd:
        return {"ok": False, "error": "no LiDAR here"}
    dtm = _resample_to(dtm2, w2, n2, 2.0, dsm.shape, west, north, GSD)
    cands = []
    for b in (site or {}).get("buildings") or []:
        fp = b["footprint_lv95"]
        bes = [p[0] for p in fp]
        bns = [p[1] for p in fp]
        if max(bes) < e0 or min(bes) > e1 or max(bns) < n0 or min(bns) > n1:
            continue
        cands.append(b)
    res = snap_arrays(ring, dsm, dtm, west, north, max_lean, cands)
    if not res.get("ok"):
        return res
    res["lidar_year"] = max(yd.values())
    res["outline_wgs84"] = [_wgs(o) for o in res["outline_lv95"]]
    # The obstacle itself: the matched outline through the same outward
    # simplification as the automatic map, but owned by the operator
    # (origin manual - "Clear auto" must not remove a shape they drew).
    pseudo = {"bid": "snap", "outline_lv95": res["outline_lv95"],
              "height_m": res.get("height_m"), "top_amsl_m": res.get("top_amsl_m"),
              "provider": "snap", "lidar_year": res.get("lidar_year"),
              "class": "building", "egid": res.get("egid"),
              "label": res.get("label") or "Snapped structure"}
    obs, _ = merge([pseudo], {"buffer_m": DEFAULT_OPTS["buffer_m"],
                              "gap_m": DEFAULT_OPTS["gap_m"]}, None)
    if obs:
        rec = max(obs, key=lambda o: (o["lat_max"] - o["lat_min"])
                  * (o["lon_max"] - o["lon_min"]))
        rec.pop("members", None)
        rec.pop("survey", None)
        rec["origin"] = "manual"
        rec["label"] = (res.get("label") or "Snapped structure")[:80]
        rec["source"] = ("snap:" + (res.get("source") or "lidar"))[:120]
        res["obstacle"] = rec
    return res


def _point_in(x, y, ring):
    inside = False
    j = len(ring) - 1
    for i in range(len(ring)):
        xi, yi = ring[i]
        xj, yj = ring[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            inside = not inside
        j = i
    return inside


def _best_shift(drawn_f, n_d, cand, x, y, r_px, g):
    """Overlap of `cand` (a mask whose top-left sits at (x, y) in the drawn
    mask's frame) shifted by up to r_px in each direction. Returns
    (iou, dx_m, dy_m) with imaged = true + (dx, dy), or None."""
    h, w = cand.shape
    img = cv2.copyMakeBorder(drawn_f, r_px, r_px, r_px, r_px,
                             cv2.BORDER_CONSTANT, value=0)
    win = img[y:y + h + 2 * r_px, x:x + w + 2 * r_px]
    if win.shape[0] < h or win.shape[1] < w:
        return None
    sc = cv2.matchTemplate(win, cand, cv2.TM_CCORR)
    _, ov, _, (bx, by) = cv2.minMaxLoc(sc)
    if ov <= 0:
        return None
    n_c = float(cand.sum())
    iou = ov / (n_d + n_c - ov)
    # cov: how much of the structure the drawn shape covers; prec: how much
    # of the drawn shape is that structure. A rectangle drawn round an
    # L-shaped building covers all of it but is partly empty - fine.
    return iou, (bx - r_px) * g, -(by - r_px) * g, ov / n_c, ov / n_d


def snap_arrays(ring, dsm, dtm, west, north, max_lean=0.5, buildings=None):
    """Pure core of snap(). `buildings` = prepared site records (cadastral
    candidates, tried first); LiDAR components are the fallback."""
    g = GSD
    ndsm = dsm - dtm
    ndsm3 = _max3(ndsm)
    H, W = dsm.shape
    drawn = np.zeros((H, W), np.uint8)
    _fill(drawn, [ring], west, north, g)
    n_d = float(drawn.sum())
    if n_d < 4:
        return {"ok": False, "error": "drawn shape too small"}
    drawn_f = drawn.astype(np.float32)
    cands = []
    # 1) Cadastral buildings (and LiDAR-only structures) of the prepared site,
    # matched on their FOOTPRINT: what the operator traces is the building,
    # and the outline-with-overhang can reach terraces and walkways at roof
    # height, which makes a small building look several times its size. The
    # stored obstacle still gets the full outline.
    for b in buildings or []:
        m = np.zeros((H, W), np.uint8)
        _fill(m, [[tuple(p) for p in b["footprint_lv95"]]], west, north, g)
        ys, xs = np.nonzero(m)
        if xs.size < 4:
            continue
        x, y = int(xs.min()), int(ys.min())
        cand = m[y:ys.max() + 1, x:xs.max() + 1].astype(np.float32)
        hgt = b.get("height_m") or _pct(ndsm3[m > 0], 95) or 10.0
        r_px = int(math.ceil((max_lean * hgt + 1.0) / g))
        best = _best_shift(drawn_f, n_d, cand, x, y, r_px, g)
        if best:
            cands.append({"iou": best[0], "dx": best[1], "dy": best[2],
                          "cov": best[3], "prec": best[4],
                          "height": hgt, "bonus": 0.05, "b": b,
                          "x": x, "y": y, "mask": cand})
    # 2) Raw LiDAR components (anything >= 2.5 m tall).
    tall = ((ndsm >= 2.5) & np.isfinite(ndsm)).astype(np.uint8)
    tall = cv2.morphologyEx(tall, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n_c, lab, stats, _ = cv2.connectedComponentsWithStats(tall, connectivity=8)
    for k in range(1, n_c):
        if stats[k, cv2.CC_STAT_AREA] * g * g < 10.0:
            continue
        x, y, w, h = (stats[k, cv2.CC_STAT_LEFT], stats[k, cv2.CC_STAT_TOP],
                      stats[k, cv2.CC_STAT_WIDTH], stats[k, cv2.CC_STAT_HEIGHT])
        comp = (lab[y:y + h, x:x + w] == k).astype(np.float32)
        hgt = _pct(ndsm3[y:y + h, x:x + w][comp > 0], 95) or 0.0
        r_px = int(math.ceil((max_lean * hgt + 1.0) / g))
        best = _best_shift(drawn_f, n_d, comp, x, y, r_px, g)
        if best:
            cands.append({"iou": best[0], "dx": best[1], "dy": best[2],
                          "cov": best[3], "prec": best[4],
                          "height": hgt, "bonus": 0.0, "b": None,
                          "x": x, "y": y, "mask": comp})
    if not cands:
        return {"ok": False, "error": "nothing tall in the LiDAR near the "
                                      "drawn shape"}
    def good(c):
        return c["iou"] >= 0.35 or (c["cov"] >= 0.7 and c["prec"] >= 0.35)
    cands.sort(key=lambda c: (not good(c), -(c["iou"] + c["bonus"])))
    c = cands[0]
    if not good(c):
        return {"ok": False, "iou": round(c["iou"], 2),
                "error": "nothing in the cadastre or the LiDAR matches the "
                         "drawn shape (best overlap %.0f%%)" % (100 * c["iou"])}
    shift = math.hypot(c["dx"], c["dy"])
    bearing = (math.degrees(math.atan2(c["dx"], c["dy"])) + 360.0) % 360.0
    hgt = c["height"]
    out = {"ok": True, "iou": round(c["iou"], 2), "height_m": round(hgt, 1),
           "lean": {"shift_m": round(shift, 1), "bearing_deg": round(bearing),
                    "m_per_m": round(shift / hgt, 2) if hgt > 0.5 else None},
           "alternatives": [{"iou": round(a["iou"], 2),
                             "height_m": round(a["height"], 1)}
                            for a in cands[1:4]]}
    b = c["b"]
    if b is not None:
        out.update({"outline_lv95": b["outline_lv95"], "egid": b.get("egid"),
                    "source": "%s+lidar" % b.get("provider"),
                    "label": b.get("label"),
                    "top_amsl_m": b.get("top_amsl_m"),
                    "height_m": (round(b["height_m"], 1)
                                 if b.get("height_m") is not None else None)})
    else:
        cnts, _ = cv2.findContours(c["mask"].astype(np.uint8),
                                   cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        lw, ln = west + c["x"] * g, north - c["y"] * g
        rings = [_px_to_lv95(q.reshape(-1, 2), lw, ln, g)
                 for q in cnts if len(q) >= 3]
        sel = c["mask"] > 0
        tops = dsm[c["y"]:c["y"] + sel.shape[0], c["x"]:c["x"] + sel.shape[1]][sel]
        out.update({"outline_lv95": [[list(p) for p in r] for r in rings],
                    "source": "lidar", "top_amsl_m": _round(_pct(tops, 99))})
    return out


# ---------------------------------------------------------------------------
# job runner (the GUI's entry point) + CLI
# ---------------------------------------------------------------------------

def run_job(job):
    gd = sg.GeoData(cache_dir=job.get("cache_dir") or sg.DEFAULT_CACHE_DIR,
                    offline=bool(job.get("offline")),
                    contact=job.get("contact") or "",
                    log=lambda m: _progress(m))
    kind = job.get("kind")
    if kind == "prepare":
        site, dtm2 = prepare(gd, tuple(job["box_lv95"]), job.get("area_wgs84"),
                             progress=_progress)
        path = save_site(gd, site, dtm2)
        b = site["buildings"]
        return {"site": site["id"], "path": path, "buildings": len(b),
                "unknown": sum(1 for x in b if x.get("height_source") == "unknown"),
                "structures": sum(1 for x in b if x.get("class") == "structure"),
                "sources": site["sources"]}
    if kind == "merge":
        with open(job["site_path"], "r", encoding="utf-8") as f:
            site = json.load(f)
        keep = set(job["selected"])
        blds = [b for b in site["buildings"] if b["bid"] in keep]
        obstacles, report = merge(blds, job.get("opts"), job.get("survey_id"))
        return {"obstacles": obstacles, "report": report}
    if kind == "snap":
        site = None
        if job.get("site_path") and os.path.isfile(job["site_path"]):
            with open(job["site_path"], "r", encoding="utf-8") as f:
                site = json.load(f)
        return snap(gd, job["ring_wgs84"], site)
    raise ValueError("unknown job kind %r" % kind)


def _main(argv):
    if not argv or argv[0] == "selftest":
        return _selftest()
    if argv[0] == "job" and len(argv) == 3:
        with open(argv[1], "r", encoding="utf-8") as f:
            job = json.load(f)
        try:
            res = {"ok": True, "result": run_job(job)}
        except Exception as e:            # reported to the GUI, never raised
            res = {"ok": False, "error": "%s: %s" % (type(e).__name__, e)}
        sg._atomic_write(argv[2], json.dumps(res).encode("utf-8"))
        return 0 if res["ok"] else 1
    if argv[0] in ("prepare", "prefetch"):
        if argv[0] == "prefetch":
            lat, lon, radius = float(argv[1]), float(argv[2]), float(argv[3])
            offline = False
        else:
            a = {argv[i]: argv[i + 1] for i in range(1, len(argv) - 1, 2)}
            lat, lon = float(a["--lat"]), float(a["--lon"])
            radius = float(a.get("--radius", 250))
            offline = "--offline" in argv
        e, n = sg.wgs84_to_lv95(lat, lon)
        box = (e - radius, n - radius, e + radius, n + radius)
        gd = sg.GeoData(offline=offline, log=lambda m: print("  ..", m))
        t0 = time.time()
        site, dtm2 = prepare(gd, box, None,
                             progress=lambda s, f=None: print("  [%3.0f%%] %s"
                                                              % (100 * (f or 0), s)))
        path = save_site(gd, site, dtm2)
        b = site["buildings"]
        known = [x for x in b if x.get("height_m") is not None]
        print("site %s: %d buildings (%d with LiDAR height, %d unknown, %d "
              "LiDAR-only structures) in %.1f s -> %s"
              % (site["id"], len(b), len(known),
                 sum(1 for x in b if x.get("height_source") == "unknown"),
                 sum(1 for x in b if x.get("class") == "structure"),
                 time.time() - t0, path))
        print("sources:", json.dumps(site["sources"]))
        t0 = time.time()
        obs, rep = merge([x for x in b], survey_id="cli")
        print("merge (everything kept): %d blocks from %d buildings in %.1f s; "
              "flags: %s" % (rep["blocks"], rep["buildings"], time.time() - t0,
                             rep["flags"][:5]))
        return 0
    print(__doc__)
    return 2


# ---------------------------------------------------------------------------
# self-check (synthetic rasters, no network)
# ---------------------------------------------------------------------------

def _selftest():
    ok = [True]

    def check(name, cond, detail=""):
        print("  {:<58} {}{}".format(name, "PASS" if cond else "FAIL",
                                     "" if cond else "  <- " + str(detail)))
        if not cond:
            ok[0] = False

    rng = np.random.RandomState(3)
    g = GSD
    W = H = 400                                  # 200 m x 200 m
    west, north = 2533000.0, 1153000.0
    ground = 400.0
    dtm = np.full((H, W), ground, np.float32)
    dsm = dtm.copy()

    def px(e, n):
        return int((e - west) / g), int((north - n) / g)

    def roof(e0, n0, e1, n1, h):
        c0, r1 = px(e0, n0)
        c1, r0 = px(e1, n1)
        dsm[r0:r1, c0:c1] = ground + h

    def box_ring(e0, n0, e1, n1):
        return [(e0, n0), (e1, n0), (e1, n1), (e0, n1)]

    fps = []
    # Five touching 8 x 12 m row houses, 9 m tall.
    for i in range(5):
        e0 = west + 20 + 8 * i
        roof(e0, north - 40, e0 + 8, north - 28, 9.0)
        fps.append({"id": "row%d" % i, "egid": 100 + i, "provider": "test",
                    "ring": box_ring(e0, north - 40, e0 + 8, north - 28)})
    # A 20 x 20 m, 15 m building with a 0.5 m eave all round, and a tree
    # canopy against its east wall.
    roof(west + 99.5, north - 40.5, west + 120.5, north - 19.5, 15.0)
    fps.append({"id": "eave", "egid": 200, "provider": "test",
                "ring": box_ring(west + 100, north - 40, west + 120, north - 20)})
    # Canopy FLUSH against the east eave (no gap), lower than the roof.
    c0, r0 = px(west + 120.5, north - 22)
    c1, r1 = px(west + 129, north - 38)
    dsm[r0:r1, c0:c1] = ground + 8.0 + rng.uniform(-3, 3, (r1 - r0, c1 - c0))
    # A building newer than the LiDAR (footprint only).
    fps.append({"id": "new", "egid": 300, "provider": "test",
                "ring": box_ring(west + 150, north - 40, west + 170, north - 25)})
    # A smooth structure in NO footprint source, and a rough tree clump.
    roof(west + 20, north - 120, west + 32, north - 108, 6.0)
    c0, r0 = px(west + 60, north - 110)
    c1, r1 = px(west + 75, north - 125)
    dsm[r0:r1, c0:c1] = ground + 10.0 + rng.uniform(-4, 4, (r1 - r0, c1 - c0))
    # Two U-shaped buildings around a 20 x 20 m courtyard, 12 m tall.
    roof(west + 100, north - 150, west + 140, north - 145, 12.0)
    roof(west + 100, north - 125, west + 140, north - 120, 12.0)
    roof(west + 100, north - 145, west + 105, north - 125, 12.0)
    roof(west + 135, north - 145, west + 140, north - 125, 12.0)
    fps.append({"id": "uS", "egid": 400, "provider": "test", "ring": [
        (west + 100, north - 150), (west + 140, north - 150),
        (west + 140, north - 135), (west + 135, north - 135),
        (west + 135, north - 145), (west + 105, north - 145),
        (west + 105, north - 135), (west + 100, north - 135)]})
    fps.append({"id": "uN", "egid": 401, "provider": "test", "ring": [
        (west + 100, north - 135), (west + 105, north - 135),
        (west + 105, north - 125), (west + 135, north - 125),
        (west + 135, north - 135), (west + 140, north - 135),
        (west + 140, north - 120), (west + 100, north - 120)]})

    recs = process_site(fps, dsm, dtm, west, north, {"t": 2025})
    by = {r["bid"]: r for r in recs}
    eave = by["test:eave"]
    check("height from LiDAR (15 m building)",
          eave["height_source"] == "lidar" and abs(eave["height_m"] - 15) < 0.3,
          eave.get("height_m"))
    # The 0.5 m eave outside the WALL line is taken (fillPoly already counts
    # the footprint's boundary pixels, so ~2 sides x 41 px remain = ~21 m2);
    # the 8 m canopy flush against the east eave (16 x 8.5 m = 136 m2) is not.
    out_es = [p[0] for r in eave["outline_lv95"] for p in r]
    check("eave overhang added, flush canopy NOT",
          15 < eave.get("overhang_m2", 0) < 45 and max(out_es) < west + 121.0,
          (eave.get("overhang_m2"), max(out_es) - west))
    check("building newer than the LiDAR -> height unknown",
          by["test:new"]["height_source"] == "unknown"
          and by["test:new"]["height_m"] is None, by["test:new"])
    structs = [r for r in recs if r["class"] == "structure"]
    check("smooth structure in no footprint -> kept, rough clump -> not",
          len(structs) == 1 and abs(structs[0]["height_m"] - 6) < 0.3,
          [(s["bid"], s["height_m"]) for s in structs])

    def to_obs(rs):
        return merge(rs, {"buffer_m": 0.5, "gap_m": 2.0}, "t")
    rows = [by["test:row%d" % i] for i in range(5)]
    obs, rep = to_obs(rows)
    check("five touching row houses -> ONE block", len(obs) == 1
          and obs[0].get("parts") == 5, (len(obs), rep))
    from olfati_saber import ObstacleAvoidance, polygon_to_ne
    av = ObstacleAvoidance()
    la, lo = sg.lv95_to_wgs84(west + 36, north - 34)      # inside house 2/3 junction
    poly = polygon_to_ne(obs[0]["vertices"], la, lo)
    fn, fe = av.GetObstacleForce((0.0, 0.0), (0.0, 0.0), [], polys_ne=[poly])
    check("drone inside the merged row is ejected (not trapped)",
          math.hypot(fn, fe) > 5.0, (fn, fe))
    obs2, rep2 = to_obs([by["test:uS"], by["test:uN"]])
    from olfati_saber import point_in_polygon
    la_c, lo_c = sg.lv95_to_wgs84(west + 120, north - 135)    # courtyard centre
    la_w, lo_w = sg.lv95_to_wgs84(west + 102, north - 135)    # in the west wall
    ring2 = obs2[0]["vertices"] if obs2 else []
    check("U-pair -> one block, 600 m2 courtyard KEPT OPEN (keyhole)",
          len(obs2) == 1 and "open space" in obs2[0].get("label", "")
          and not point_in_polygon(0.0, 0.0, polygon_to_ne(ring2, la_c, lo_c))
          and point_in_polygon(0.0, 0.0, polygon_to_ne(ring2, la_w, lo_w)),
          (len(obs2), obs2 and obs2[0].get("label"), rep2))
    fn, fe = av.GetObstacleForce((0.0, 0.0), (0.0, 0.0), [],
                                 polys_ne=[polygon_to_ne(ring2, la_c, lo_c)])
    check("drone in the open courtyard: not ejected (10 m from walls)",
          math.hypot(fn, fe) < 0.5, (fn, fe))
    # A 10 x 10 m light well (< 400 m2) is filled instead.
    well = [(west + 150, north - 190), (west + 180, north - 190),
            (west + 180, north - 160), (west + 150, north - 160)]
    wrec = {"bid": "w", "outline_lv95": [well], "footprint_lv95": well,
            "height_m": 10.0, "provider": "t", "class": "building"}
    # Punch the well into the owner raster by giving merge a ring with a
    # hole: two C-shapes around it.
    cw = [(west + 150, north - 190), (west + 165, north - 190),
          (west + 165, north - 180), (west + 160, north - 180),
          (west + 160, north - 170), (west + 165, north - 170),
          (west + 165, north - 160), (west + 150, north - 160)]
    ce_ = [(west + 165, north - 190), (west + 180, north - 190),
           (west + 180, north - 160), (west + 165, north - 160),
           (west + 165, north - 170), (west + 170, north - 170),
           (west + 170, north - 180), (west + 165, north - 180)]
    obs3, rep3 = merge([dict(wrec, bid="a", outline_lv95=[cw]),
                        dict(wrec, bid="b", outline_lv95=[ce_])],
                       {"buffer_m": 0.0, "gap_m": 0.5}, "t")
    la_m, lo_m = sg.lv95_to_wgs84(west + 165, north - 175)    # in the well
    check("100 m2 light well -> filled (not worth keeping open)",
          len(obs3) == 1 and point_in_polygon(
              0.0, 0.0, polygon_to_ne(obs3[0]["vertices"], la_m, lo_m)),
          (len(obs3), rep3))
    allobs, allrep = to_obs(recs)
    check("every block contains its cells (raster proof)",
          not any("outside its outline" in f for f in allrep["flags"]),
          allrep["flags"])
    check("vertex cap respected",
          all(len(o["vertices"]) <= MAX_POLY_VERTICES for o in allobs))
    unknown_blocks = [o for o in allobs if "height_m" not in o]
    check("unknown-height member -> block has no height (column)",
          any(o.get("egids") == [300] for o in unknown_blocks),
          [o.get("egids") for o in unknown_blocks])

    # Jagged large building: outward simplification under the cap.
    jag = [(west + 20 + 2 * i, north - 170 + (3 if i % 2 else 0))
           for i in range(60)] + [(west + 140, north - 190), (west + 20, north - 190)]
    jrec = {"bid": "j", "outline_lv95": [jag], "footprint_lv95": jag,
            "height_m": 5.0, "provider": "t", "class": "building"}
    jobs, jrep = merge([jrec], {"buffer_m": 0.0, "gap_m": 0.0}, "t")
    check("120-vertex jagged outline -> under the cap, still contains it",
          len(jobs) == 1 and len(jobs[0]["vertices"]) <= MAX_POLY_VERTICES
          and not jrep["flags"], (len(jobs[0]["vertices"]) if jobs else None,
                                  jrep["flags"]))

    # Snap: a rectangle traced on imagery leaning 0.3 m/m to the north.
    lean_n = 0.3 * 15.0
    drawn = box_ring(west + 99.5, north - 40.5 + lean_n,
                     west + 120.5, north - 19.5 + lean_n)
    s = snap_arrays(drawn, dsm, dtm, west, north)
    check("snap finds the building under a leaning trace",
          s.get("ok") and abs(s["height_m"] - 15) < 0.6, s.get("error"))
    check("snap recovers the lean (4.5 m north) within 0.5 m",
          s.get("ok") and abs(s["lean"]["shift_m"] - lean_n) < 0.5
          and (s["lean"]["bearing_deg"] < 10 or s["lean"]["bearing_deg"] > 350),
          s.get("lean"))

    # Row houses: the LiDAR sees ONE blob, the cadastre five buildings. A
    # trace over house 2, leaning 0.3 m/m north (2.7 m at 9 m), must snap to
    # house 2 - which only the cadastral candidates can deliver.
    trace = box_ring(west + 36.4, north - 38.8 + 2.7, west + 43.6, north - 29.2 + 2.7)
    s_row = snap_arrays(trace, dsm, dtm, west, north, buildings=rows)
    check("snap in a row of touching houses picks the ONE house",
          s_row.get("ok") and s_row.get("egid") == 102, s_row)
    blob = snap_arrays(trace, dsm, dtm, west, north)
    check("(the LiDAR alone could not: it sees the whole row)",
          not blob.get("ok") or blob.get("iou", 1) < s_row.get("iou", 0), blob)

    # OSM ring traced 4 m east of the real building -> aligned.
    osm_fp = [{"id": "osm1", "egid": None, "provider": "osm",
               "ring": box_ring(west + 104, north - 40, west + 124, north - 20)}]
    orec = process_site(osm_fp, dsm, dtm, west, north, {"t": 2025}, osm=True)[0]
    shifted = orec["footprint_lv95"][0][0] - (west + 100)
    check("OSM outline shifted onto the LiDAR (4 m)",
          orec["aligned_m"] >= 3.0 and abs(shifted) < 1.0,
          (orec["aligned_m"], shifted))
    print("\n%s" % ("ALL PASS" if ok[0] else "FAILURES ABOVE"))
    return 0 if ok[0] else 1


if __name__ == "__main__":
    sys.exit(_main(sys.argv[1:]))
