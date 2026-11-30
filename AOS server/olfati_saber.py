"""
Olfati-Saber flocking math + virtual obstacles / geofence geometry
==================================================================
Port of the Unity sim's `OlfatiSaber.cs` (vr_swarm_simulation) for the real
DJI swarm, extracted from swarm_flocking.py so the growing algorithm lives in
one importable place:

  - `OlfatiSaber`        — cohesion + velocity-consensus correction
                           (GetSwarmAcceleration, moved verbatim from
                           swarm_flocking.py).
  - `ObstacleAvoidance`  — the C# `GetObstacleForce` β-agent term, 2D, for
                           axis-aligned rectangular virtual obstacles, real
                           building-footprint polygons, and one geofence
                           polygon repelling inward from its edges.
  - `close_damping`      — the C# close-range damper (c_damp / d_damp).
  - `core_force`, `CoreRadiusFilter` — the C# hollow swarm core (a virtual
                           β-agent cylinder on the centroid).
  - Geometry helpers     — lat/lon → local-metres conversion for shapes,
                           closest-point-on-rect/polygon, point-in-polygon.

UNITS OF EVERY FORCE-LAW OUTPUT: the sim adds these terms to each drone's
ACCELERATION (m/s²). This controller sends velocity commands (the aircraft
closes the velocity loop) and ADDS THEM TO THE VELOCITY COMMAND, as if m/s.
The formulas and gains are the sim's, not rescaled. So a gain the sim states
in s⁻¹ (c2_beta, c2_core, c_damp: m/s² per m/s) is here m/s of command per m/s
of the velocity passed in, and a ceiling the sim states in m/s² (max_obs,
max_core, max_damp) is here m/s.

Frames & units (same conventions as swarm_flocking.py):
  - Shapes are stored/transported in lat/lon degrees (GUI-native, persistence-
    stable) and converted per control tick to local (north, east) metres with
    `gps_to_local` against the SAME per-tick reference point as the drone
    positions, so drones and shapes always share one frame.
  - All force math runs in world N/E; outputs are m/s velocity corrections
    added to the joystick's desired velocity (DJI VS GROUND/VELOCITY mode —
    never rotate world→body here).
  - Like the cohesion math, the β-agent kernel runs distances in *scaled*
    units (physical metres / scale, scale = 10). ObstacleAvoidance takes its
    d_obs/r0_obs parameters in PHYSICAL metres and divides by `scale`
    internally: Unity's raw d_obs = 5.0 is 5 *scaled* units = 50 m physical,
    which next to a real d_ref of 5-10 m physical would shove drones around
    from half a football pitch away.

Shape validation + shapes.json persistence also live here (bottom of the
file) so the controller (swarm_flocking.command_listener) and the GUI server
(swarm_gui.py, which must be able to save shapes with NO controller running)
share one implementation and can never drift apart. The file format is
versioned and READ BY PROCESSES AT DIFFERENT VERSIONS — see the compatibility
contract above `DEFAULT_SHAPES_FILE` before changing it.

Pure Python (stdlib only), no ds_wrapper import — runs and is testable on any
Python: `python olfati_saber.py` runs the self-check at the bottom. Must stay
Python 3.7-compatible (the controller runs cp37).
"""

import hashlib
import json
import math
import os
import threading
import time


# Equirectangular-projection constant for converting (lat, lon) deltas to
# local meters. Valid for swarm scales (tens of meters).
EARTH_M_PER_DEG = 111320.0


# ---------- frame conversion / small vector helpers ----------

def gps_to_local(lat, lon, lat_ref, lon_ref):
    """Convert (lat, lon) in degrees to local (north, east) meters about
    a reference point. Equirectangular approximation — fine for small swarms."""
    cos_lat = math.cos(math.radians(lat_ref))
    north = (lat - lat_ref) * EARTH_M_PER_DEG
    east  = (lon - lon_ref) * EARTH_M_PER_DEG * cos_lat
    return north, east


def clamp_mag2(vx, vy, max_mag):
    """Clamp the magnitude of a 2D vector to max_mag."""
    mag = math.hypot(vx, vy)
    if mag > max_mag and mag > 0:
        s = max_mag / mag
        return vx * s, vy * s
    return vx, vy


# ---------- shape geometry (local N/E metres) ----------

def rect_to_ne(rect, lat_ref, lon_ref):
    """Convert an obstacle dict {'lat_min','lat_max','lon_min','lon_max'} to
    (n_min, n_max, e_min, e_max) local metres. gps_to_local is monotonic in
    lat and lon, so a lat/lon-axis-aligned rect stays N/E-axis-aligned."""
    n_min, e_min = gps_to_local(rect["lat_min"], rect["lon_min"], lat_ref, lon_ref)
    n_max, e_max = gps_to_local(rect["lat_max"], rect["lon_max"], lat_ref, lon_ref)
    if n_min > n_max:
        n_min, n_max = n_max, n_min
    if e_min > e_max:
        e_min, e_max = e_max, e_min
    return n_min, n_max, e_min, e_max


def polygon_to_ne(vertices, lat_ref, lon_ref):
    """Convert [[lat, lon], ...] to [(n, e), ...] local metres."""
    return [gps_to_local(v[0], v[1], lat_ref, lon_ref) for v in vertices]


def closest_point_on_rect(n, e, rect_ne):
    """Closest point on the BOUNDARY of an axis-aligned rect to (n, e).

    Returns (cn, ce, inside). Outside the rect this is the standard
    coordinate clamp. Inside, it is the projection onto the nearest of the
    four edges — never the query point itself, so the direction vector
    (closest - pos) is always well-defined."""
    n_min, n_max, e_min, e_max = rect_ne
    inside = (n_min <= n <= n_max) and (e_min <= e <= e_max)
    if not inside:
        cn = min(max(n, n_min), n_max)
        ce = min(max(e, e_min), e_max)
        return cn, ce, False
    # Inside: distance to each of the four edges; project onto the nearest.
    d_n_min = n - n_min
    d_n_max = n_max - n
    d_e_min = e - e_min
    d_e_max = e_max - e
    m = min(d_n_min, d_n_max, d_e_min, d_e_max)
    if m == d_n_min:
        return n_min, e, True
    if m == d_n_max:
        return n_max, e, True
    if m == d_e_min:
        return n, e_min, True
    return n, e_max, True


def point_in_polygon(n, e, poly_ne):
    """Ray-casting (even-odd) point-in-polygon test in local N/E metres.

    A point exactly on an edge or vertex counts as INSIDE — a geofence breach
    must not fire from float jitter while a drone sits on the line."""
    num = len(poly_ne)
    if num < 3:
        return False
    inside = False
    j = num - 1
    for i in range(num):
        ni, ei = poly_ne[i]
        nj, ej = poly_ne[j]
        # On-edge check: collinear and within the segment's bounding box.
        cross = (nj - ni) * (e - ei) - (ej - ei) * (n - ni)
        if (abs(cross) < 1e-9
                and min(ni, nj) - 1e-9 <= n <= max(ni, nj) + 1e-9
                and min(ei, ej) - 1e-9 <= e <= max(ei, ej) + 1e-9):
            return True
        if (ei > e) != (ej > e):
            n_cross = (nj - ni) * (e - ei) / (ej - ei) + ni
            if n < n_cross:
                inside = not inside
        j = i
    return inside


def closest_point_on_segment(n, e, a, b):
    """Closest point to (n, e) on segment a→b (each an (n, e) tuple)."""
    an, ae = a
    bn, be = b
    dn = bn - an
    de = be - ae
    seg_len2 = dn * dn + de * de
    if seg_len2 <= 0.0:
        return an, ae
    t = ((n - an) * dn + (e - ae) * de) / seg_len2
    t = max(0.0, min(1.0, t))
    return an + t * dn, ae + t * de


def closest_point_on_polygon(n, e, poly_ne):
    """Closest point on the polygon BOUNDARY to (n, e).

    Returns (cn, ce, dist_m). Assumes len(poly_ne) >= 2."""
    best = None
    best_d = float("inf")
    num = len(poly_ne)
    for i in range(num):
        cn, ce = closest_point_on_segment(n, e, poly_ne[i], poly_ne[(i + 1) % num])
        d = math.hypot(cn - n, ce - e)
        if d < best_d:
            best_d = d
            best = (cn, ce)
    return best[0], best[1], best_d


# ---------- avoidance ellipses (the Unity sim's S10 Ellipse Avoidance) ----------
# Ported from vr_swarm_simulation: ObstacleFootprint.cs (MveeAxis, EllipseFit,
# ClosestOnEllipse) and its Python mirror Bench/swarm_replica.py (mvee_axis,
# ellipse_fit, ell_closest, ell_frame). See docs/studies/S10_ellipse_avoidance.md
# there.
#
# Why: a flat face has no sideways component. A drone flown square at one
# gets its stick shielded away and its repulsion straight back, and nothing
# turns it, so it stalls (and the formation behind it with it). Avoiding the
# footprint as the smallest ellipse round it, aspect capped, curves every
# face: off the axis the normal tilts, the shield leaves the tangential part
# of the stick, and the drone slides round. The ellipse always CONTAINS the
# footprint (conservative, like the bbox contract), at the price of standing
# off some walls farther than the footprint itself would.

ELLIPSE_MIN_ASPECT = 1.02       # below it the shape is the enclosing circle exactly
ELLIPSE_ITERATIONS = 5          # ClosestOnEllipse steps: ~1e-6 m to aspect 3.6


def convex_hull(points):
    """Counter-clockwise convex hull of [(x, y), ...] (Andrew's monotone
    chain); collinear points dropped."""
    pts = sorted(set((float(p[0]), float(p[1])) for p in points))
    if len(pts) <= 2:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def enclosing_circle(points):
    """(cx, cy, r): the smallest circle containing every point. Welzl's
    algorithm, iterative, on a fixed shuffle, so it is deterministic. The
    sim's brute force returns the same circle (it is unique); this one is
    linear rather than quartic in the vertex count, which matters for a
    256-vertex footprint."""
    import random
    pts = [(float(p[0]), float(p[1])) for p in points]
    if not pts:
        return 0.0, 0.0, 0.0
    random.Random(0x5EED).shuffle(pts)

    def inside(c, p):
        return math.hypot(p[0] - c[0], p[1] - c[1]) <= c[2] * (1 + 1e-12) + 1e-9

    def two(p, q):
        cx, cy = (p[0] + q[0]) / 2.0, (p[1] + q[1]) / 2.0
        return cx, cy, math.hypot(p[0] - cx, p[1] - cy)

    def three(p, q, r):
        bx, by = q[0] - p[0], q[1] - p[1]
        cx, cy = r[0] - p[0], r[1] - p[1]
        d = 2.0 * (bx * cy - by * cx)
        if abs(d) < 1e-12:       # collinear: the farthest pair's circle
            return max((two(p, q), two(p, r), two(q, r)), key=lambda c: c[2])
        b2, c2 = bx * bx + by * by, cx * cx + cy * cy
        ux = (cy * b2 - by * c2) / d
        uy = (bx * c2 - cx * b2) / d
        return p[0] + ux, p[1] + uy, math.hypot(ux, uy)

    c = (pts[0][0], pts[0][1], 0.0)
    for i in range(1, len(pts)):
        p = pts[i]
        if inside(c, p):
            continue
        c = (p[0], p[1], 0.0)
        for j in range(i):
            q = pts[j]
            if inside(c, q):
                continue
            c = two(p, q)
            for k in range(j):
                if not inside(c, pts[k]):
                    c = three(p, q, pts[k])
    return c


def mvee_axis(points, tol=1e-7, iters=4000):
    """((ax, ay), aspect >= 1): the major axis and aspect of the minimum-area
    ellipse containing the points (a footprint's hull). Khachiyan's algorithm
    with Todd and Yildirim's away steps, the 3x3 inverse by cofactors: the
    same arithmetic in the same order as the sim's MveeAxis / mvee_axis. Only
    the axis and aspect are used (ellipse_fit makes the ellipse), so the
    tolerance never decides whether the ellipse encloses the footprint."""
    xs = [float(q[0]) for q in points]
    zs = [float(q[1]) for q in points]
    k = len(xs)
    if k < 3:
        return (1.0, 0.0), 1.0
    u = [1.0 / k] * k
    for _ in range(iters):
        sxx = sxz = sx = szz = sz = s1 = 0.0
        for i in range(k):
            w, x, z = u[i], xs[i], zs[i]
            sxx += w * x * x
            sxz += w * x * z
            sx += w * x
            szz += w * z * z
            sz += w * z
            s1 += w
        c00 = szz * s1 - sz * sz
        c01 = sz * sx - sxz * s1
        c02 = sxz * sz - szz * sx
        c11 = sxx * s1 - sx * sx
        c12 = sxz * sx - sxx * sz
        c22 = sxx * szz - sxz * sxz
        det = sxx * c00 + sxz * c01 + sx * c02
        if abs(det) < 1e-300:
            break
        M = [(c00 * x * x + c11 * z * z + c22
              + 2.0 * (c01 * x * z + c02 * x + c12 * z)) / det
             for x, z in zip(xs, zs)]
        j = 0
        for i in range(1, k):
            if M[i] > M[j]:
                j = i
        a_ = -1
        for i in range(k):
            if u[i] > 1e-12 and (a_ < 0 or M[i] < M[a_]):
                a_ = i
        up = (M[j] - 3.0) / 3.0
        down = (3.0 - M[a_]) / 3.0
        if max(up, down) < tol:
            break
        if up >= down:
            s = (M[j] - 3.0) / (3.0 * (M[j] - 1.0))
            u = [(1.0 - s) * w for w in u]
            u[j] += s
        else:
            if M[a_] <= 1.0 or u[a_] >= 1.0:
                break
            s = min((3.0 - M[a_]) / (3.0 * (M[a_] - 1.0)),
                    u[a_] / (1.0 - u[a_]))
            u = [(1.0 + s) * w for w in u]
            u[a_] -= s
    cx = sum(w * x for w, x in zip(u, xs))
    cz = sum(w * z for w, z in zip(u, zs))
    A = sum(w * (x - cx) * (x - cx) for w, x in zip(u, xs))
    B = sum(w * (x - cx) * (z - cz) for w, x, z in zip(u, xs, zs))
    D = sum(w * (z - cz) * (z - cz) for w, z in zip(u, zs))
    half = 0.5 * (A - D)
    r = math.sqrt(half * half + B * B)
    lmax, lmin = 0.5 * (A + D) + r, 0.5 * (A + D) - r
    if lmin <= 0.0 or r <= 1e-12 * max(A + D, 1e-300):
        return (1.0, 0.0), 1.0
    vx, vz = (half + r, B) if half >= 0.0 else (B, r - half)
    n = math.hypot(vx, vz)
    vx, vz = vx / n, vz / n
    if vx < 0.0 or (vx == 0.0 and vz < 0.0):
        vx, vz = -vx, -vz
    return (vx, vz), math.sqrt(lmax / lmin)


def ellipse_fit(points, cap):
    """(cx, cy, ax, ay, a, b): the ellipse a footprint is avoided as under
    aspect cap `cap` (sim EllipseFit). Squash the hull along the MVEE axis by
    k = min(cap, aspect), take the smallest circle round the squashed hull and
    stretch it back: an ellipse of aspect k that contains the footprint
    exactly, the minimum-area one while the footprint's own aspect is within
    the cap. Below ELLIPSE_MIN_ASPECT it is the enclosing circle itself
    (a == b, axis (1, 0)). Worked relative to the circle's centre."""
    hull = convex_hull(points)
    ccx, ccy, cr = enclosing_circle(hull)
    if len(hull) < 3:
        return ccx, ccy, 1.0, 0.0, cr, cr
    rel = [(p[0] - ccx, p[1] - ccy) for p in hull]
    (ex, ey), aspect = mvee_axis(rel)
    k = min(float(cap), aspect)
    if k < ELLIPSE_MIN_ASPECT:
        return ccx, ccy, 1.0, 0.0, cr, cr
    sq = [((dx * ex + dy * ey) / k, -dx * ey + dy * ex) for dx, dy in rel]
    sx, sy, r = enclosing_circle(sq)
    sx *= k
    return (ccx + sx * ex - sy * ey, ccy + sx * ey + sy * ex, ex, ey, k * r, r)


def ellipse_closest(X, Y, a, b, iters=ELLIPSE_ITERATIONS):
    """(tx, ty), tx² + ty² = 1: the closest point (a·tx, b·ty) of the ellipse
    x²/a² + y²/b² = 1 to (X, Y) >= 0, inside or out. Fixed trig-free steps
    along the osculating circle (sim ClosestOnEllipse / ell_closest)."""
    tx = ty = 0.7071067811865476
    for _ in range(iters):
        ex = (a * a - b * b) * tx ** 3 / a
        ey = (b * b - a * a) * ty ** 3 / b
        rx, ry = a * tx - ex, b * ty - ey
        qx, qy = X - ex, Y - ey
        r = math.hypot(rx, ry)
        q = max(math.hypot(qx, qy), 1e-12)
        tx = min(max((qx * r / q + ex) / a, 0.0), 1.0)
        ty = min(max((qy * r / q + ey) / b, 0.0), 1.0)
        t = max(math.hypot(tx, ty), 1e-12)
        tx, ty = tx / t, ty / t
    return tx, ty


def ellipse_frame(pos, ell):
    """The β-agent frame of ellipse `ell` = (cn, ce, an, ae, a, b) in local
    N/E metres, seen from `pos`: (out_n, out_e, dist_m, inside), or None on
    the centre. Outside, `out` is the normal at the closest point and dist
    the distance to it; inside, `out` is the gradient at the drone itself
    (continuous with the outside at the surface, and no closest point to flip
    between the two sides of the major axis) and dist 0 (sim MakeEllipseFrame
    / ell_frame)."""
    cn, ce, an, ae, a, b = ell
    dn, de = pos[0] - cn, pos[1] - ce
    x = dn * an + de * ae
    y = -dn * ae + de * an
    if math.hypot(x, y) < 1e-4:
        return None
    X, Y = abs(x), abs(y)
    inside = (x / a) ** 2 + (y / b) ** 2 < 1.0
    if inside:
        gx, gy, dist = X / (a * a), Y / (b * b), 0.0
    else:
        tx, ty = ellipse_closest(X, Y, a, b)
        gx, gy = tx / a, ty / b
        dist = math.hypot(X - a * tx, Y - b * ty)
    g = max(math.hypot(gx, gy), 1e-300)
    nx = (-1.0 if x < 0 else 1.0) * gx / g
    ny = (-1.0 if y < 0 else 1.0) * gy / g
    return (nx * an - ny * ae, nx * ae + ny * an, dist, inside)


def ellipse_frame_mu(pos, ell):
    """ellipse_frame() plus the β-agent's curvature factor: (out_n, out_e,
    dist_m, inside, mu), or None on the centre. The first four values are
    ellipse_frame()'s, bit for bit (the self-check holds the two together).

    mu = rc / (rc + dist), rc the ellipse's radius of curvature at the closest
    point: R / rho on a circle, 1 at the surface, falling with distance.
    Inside, mu = 1. It scales the tangential velocity the β-agent keeps
    (beta_agent_terms). Sim MakeEllipseFrame / swarm_replica.ell_frame."""
    cn, ce, an, ae, a, b = ell
    dn, de = pos[0] - cn, pos[1] - ce
    x = dn * an + de * ae
    y = -dn * ae + de * an
    if math.hypot(x, y) < 1e-4:
        return None
    X, Y = abs(x), abs(y)
    inside = (x / a) ** 2 + (y / b) ** 2 < 1.0
    if inside:
        gx, gy, dist, mu = X / (a * a), Y / (b * b), 0.0, 1.0
    else:
        tx, ty = ellipse_closest(X, Y, a, b)
        gx, gy = tx / a, ty / b
        dist = math.hypot(X - a * tx, Y - b * ty)
        rc = (a * a * ty * ty + b * b * tx * tx) ** 1.5 / (a * b)
        mu = rc / (rc + dist)
    g = max(math.hypot(gx, gy), 1e-300)
    nx = (-1.0 if x < 0 else 1.0) * gx / g
    ny = (-1.0 if y < 0 else 1.0) * gy / g
    return (nx * an - ny * ae, nx * ae + ny * an, dist, inside, mu)


def point_in_ellipse(pos, ell):
    cn, ce, an, ae, a, b = ell
    dn, de = pos[0] - cn, pos[1] - ce
    x = dn * an + de * ae
    y = -dn * ae + de * an
    return (x / a) ** 2 + (y / b) ** 2 <= 1.0


# Which obstacles get one. The sim's buildings are convex prisms; ours are
# often merged, strongly concave blocks, whose ellipse would swallow their
# courtyards and the streets between their arms (on the EPFL auto map at cap
# 1.5: median 22 m, worst 76 m past the walls, 45 of 55 covering part of a
# neighbour). So an obstacle is avoided as its ellipse ONLY when that ellipse
# stays within `max_excess_m` of the footprint everywhere; otherwise as the
# footprint itself. The default equals d_obs: an ellipse never claims more
# air past a wall than the wall's own repulsion already reaches. That keeps
# compact buildings, pillars and small drawn rectangles (where a flat face
# stalls a formation that could have flowed round) and leaves long walls and
# blocks flat (where stopping square-on is the right answer anyway).
DEFAULT_ELLIPSE_CAP = 1.5           # the sim's ellipseMaxAspect
DEFAULT_ELLIPSE_MAX_EXCESS_M = 5.0  # 0 = no ellipses at all
_ELLIPSE_SAMPLES = 120
_ELLIPSE_CACHE = {}
_ELLIPSE_CACHE_MAX = 4096
_MISS = object()


def obstacle_ring_ne(ob, lat_ref, lon_ref):
    """An obstacle's footprint ring in local N/E metres: its polygon, or its
    rectangle's four corners."""
    if ob.get("kind") == "poly" and ob.get("vertices"):
        return polygon_to_ne(ob["vertices"], lat_ref, lon_ref)
    n0, n1, e0, e1 = rect_to_ne(ob, lat_ref, lon_ref)
    return [(n0, e0), (n0, e1), (n1, e1), (n1, e0)]


def ellipse_key(ob):
    """Identity of an obstacle's GEOMETRY (ids are never reused, but this
    also changes if a record's shape does)."""
    verts = ob.get("vertices") if ob.get("kind") == "poly" else None
    return (ob.get("id"), ob.get("kind"), ob.get("lat_min"), ob.get("lat_max"),
            ob.get("lon_min"), ob.get("lon_max"),
            tuple(tuple(v) for v in verts) if verts else None)


def avoidance_ellipse(ob, cap=DEFAULT_ELLIPSE_CAP,
                      max_excess_m=DEFAULT_ELLIPSE_MAX_EXCESS_M):
    """The ellipse obstacle `ob` is avoided as, or None to avoid its
    footprint: {"lat", "lon" (centre), "an", "ae" (major axis, unit N/E),
    "a", "b" (semi-axes, m), "excess_m" (the farthest it stands off the
    footprint)}. Cached by geometry and settings: a fit costs up to ~30 ms
    (EPFL's 55 auto-map obstacles: 0.24 s in all), a cached one ~10 µs, so
    callers warm the cache when shapes load, off the control loop."""
    if max_excess_m <= 0 or cap < 1.0:
        return None
    key = (ellipse_key(ob), float(cap), float(max_excess_m))
    # One .get, not "in" then [...]: another thread may clear() in between.
    hit = _ELLIPSE_CACHE.get(key, _MISS)
    if hit is not _MISS:
        return hit
    lat0 = (ob["lat_min"] + ob["lat_max"]) / 2.0
    lon0 = (ob["lon_min"] + ob["lon_max"]) / 2.0
    ring = obstacle_ring_ne(ob, lat0, lon0)
    result = None
    if len(ring) >= 3:
        cn, ce, an, ae, a, b = ellipse_fit(ring, cap)
        excess = 0.0
        for k in range(_ELLIPSE_SAMPLES):
            t = 2.0 * math.pi * k / _ELLIPSE_SAMPLES
            x, y = a * math.cos(t), b * math.sin(t)
            excess = max(excess, closest_point_on_polygon(
                cn + x * an - y * ae, ce + x * ae + y * an, ring)[2])
            if excess > max_excess_m:
                break
        if excess <= max_excess_m:
            cos0 = math.cos(math.radians(lat0))
            result = {"lat": lat0 + cn / EARTH_M_PER_DEG,
                      "lon": lon0 + ce / (EARTH_M_PER_DEG * cos0),
                      "an": an, "ae": ae, "a": a, "b": b,
                      "excess_m": round(excess, 2)}
    if len(_ELLIPSE_CACHE) >= _ELLIPSE_CACHE_MAX:
        _ELLIPSE_CACHE.clear()
    _ELLIPSE_CACHE[key] = result
    return result


def avoidance_ellipses(obstacles, cap=DEFAULT_ELLIPSE_CAP,
                       max_excess_m=DEFAULT_ELLIPSE_MAX_EXCESS_M):
    """{ellipse_key(ob): ellipse} for every obstacle that gets one."""
    out = {}
    for ob in obstacles or ():
        e = avoidance_ellipse(ob, cap, max_excess_m)
        if e is not None:
            out[ellipse_key(ob)] = e
    return out


def ellipse_to_ne(ell, lat_ref, lon_ref):
    """An avoidance_ellipse() in the per-tick local frame: (cn, ce, an, ae,
    a, b) for ellipse_frame()."""
    cn, ce = gps_to_local(ell["lat"], ell["lon"], lat_ref, lon_ref)
    return (cn, ce, ell["an"], ell["ae"], ell["a"], ell["b"])


def ellipse_ring_latlon(ell, n=64):
    """[[lat, lon], ...] round an avoidance_ellipse(), for drawing it."""
    cos0 = math.cos(math.radians(ell["lat"]))
    pts = []
    for k in range(n):
        t = 2.0 * math.pi * k / n
        x, y = ell["a"] * math.cos(t), ell["b"] * math.sin(t)
        dn = x * ell["an"] - y * ell["ae"]
        de = x * ell["ae"] + y * ell["an"]
        pts.append([ell["lat"] + dn / EARTH_M_PER_DEG,
                    ell["lon"] + de / (EARTH_M_PER_DEG * cos0)])
    return pts


# ---------- cohesion + velocity consensus (mirrors OlfatiSaber.cs) ----------

class OlfatiSaber:
    """2D port of the Unity OlfatiSaber component (vr_swarm_simulation
    Assets/Scripts/swarm/OlfatiSaber.cs). Method names and formulas mirror the
    C# one-to-one — when editing, diff against the C# file, NOT the paper.
    Stateless math — one instance can serve the whole swarm; per-drone state
    comes through args.

    Not ported from the C# on purpose:
      - Is3D=false altitude correction (c_altitude_2d / c_plane pull toward the
        mean neighbour altitude): in HORIZONTAL flight the real drones fly a
        shared ABSOLUTE altitude setpoint (DJI VS
        VerticalControlMode.POSITION), which already does this job; adding the
        Unity term would fight that channel. The C#'s generalisation of it —
        constraining the swarm to an arbitrary plane, i.e. vertical-plane
        ("wall") swarming — lives in swarm_plane.py instead, and deliberately
        calls THIS class unmodified: it projects the drones into the wall's own
        axes and hands the 2D coordinates to GetSwarmAcceleration below (the
        potential is isotropic, so it does not care which orthonormal basis it
        is given). Keep it that way — the flight-critical math stays in one
        place with one set of tests.
      - gamma, lambda_obs, MaxMigrationDistance: declared in the C# but not
        used by GetSwarmAcceleration.
      - GetObstacleForce lives in ObstacleAvoidance below (the Unity version
        queries the physics engine; here the shapes are explicit geometry).
    """

    def __init__(self, r0_coh=150.0, delta=0.1, a=0.9, b=1.5, c=0.0,
                 c_vm=0.0, scale=10.0):
        self.r0_coh = r0_coh
        self.delta  = delta
        self.a = a
        self.b = b
        self.c = c
        self.c_vm = c_vm
        self.scale = scale

    # C# GetCohesionIntensity(r, ref_d)
    def GetCohesionIntensity(self, r, ref_d):
        diff = r - ref_d
        return (((self.a + self.b) / 2.0)
                * (math.sqrt(1 + (diff + self.c) ** 2) - math.sqrt(1 + self.c ** 2))
                + ((self.a - self.b) * diff) / 2.0)

    # C# GetCohesionIntensityDerivative(r, ref_d)
    def GetCohesionIntensityDerivative(self, r, ref_d):
        diff = r - ref_d
        return (((self.a + self.b) / 2.0)
                * (diff + self.c) / math.sqrt(1 + (diff + self.c) ** 2)
                + (self.a - self.b) / 2.0)

    # C# GetNeighbourWeight(r, r0)
    def GetNeighbourWeight(self, r, r0):
        r_ratio = r / r0
        if r_ratio < self.delta:
            return 1.0
        if r_ratio < 1.0:
            arg = math.pi * (r_ratio - self.delta) / (1 - self.delta)
            return (0.5 * (1.0 + math.cos(arg))) ** 2
        return 0.0

    # C# GetNeighbourWeightDerivative(r, r0)
    def GetNeighbourWeightDerivative(self, r, r0):
        r_ratio = r / r0
        if r_ratio < self.delta:
            return 0.0
        if r_ratio < 1.0:
            arg = math.pi * (r_ratio - self.delta) / (1 - self.delta)
            return 0.5 * (-math.pi) / (1 - self.delta) * (1 + math.cos(arg)) * math.sin(arg)
        return 0.0

    # C# GetCohesionForce(r, ref_d, r0):
    #   1/r0 * GetNeighbourWeightDerivative * GetCohesionIntensity
    #   + GetNeighbourWeight * GetCohesionIntensityDerivative
    def GetCohesionForce(self, r, ref_d, r0=None):
        if r0 is None:
            r0 = self.r0_coh
        neighbour_weight_derivative = self.GetNeighbourWeightDerivative(r, r0)
        cohesion_intensity = self.GetCohesionIntensity(r, ref_d)
        neighbour_weight = self.GetNeighbourWeight(r, r0)
        cohesion_intensity_derivative = self.GetCohesionIntensityDerivative(r, ref_d)
        return (1.0 / r0 * neighbour_weight_derivative * cohesion_intensity
                + neighbour_weight * cohesion_intensity_derivative)

    def GetSwarmAcceleration(self, self_pos_ne, self_vel_ne, neighbours, d_ref):
        """Return the world-frame swarm correction for one drone, to be ADDED
        to the joystick's desired velocity before sending to DJI VS.

        Mirrors `OlfatiSaber.cs::GetSwarmAcceleration` (2D, minus the parts
        listed in the class docstring):
            return velocityConsensus + cohesion
        where velocityConsensus sums c_vm*(v_neighbour - v_self) over neighbours
        (pulling each drone toward its neighbours' velocities), and cohesion
        sums GetCohesionForce along each relative-position unit vector.

        The desired joystick velocity is NOT mixed in here — it goes straight
        to DJI VS via set_velocity, with this correction added on top.

        Args:
            self_pos_ne:  (n, e) meters
            self_vel_ne:  (vn, ve) m/s (world frame)
            neighbours:   iterable of ((n, e), (vn, ve)) tuples for other drones
            d_ref:        desired inter-drone spacing in scaled units
        """
        sn, se = self_pos_ne
        vn, ve = self_vel_ne

        consensus_n = 0.0
        consensus_e = 0.0
        coh_n = 0.0
        coh_e = 0.0

        for n_pos, n_vel in neighbours:
            # Velocity consensus: pull toward each neighbour's velocity
            consensus_n += self.c_vm * (n_vel[0] - vn)
            consensus_e += self.c_vm * (n_vel[1] - ve)

            # Cohesion: spacing potential along the relative-position unit
            # vector. distance = relativePosition.magnitude / ScaleFactor
            rel_n = n_pos[0] - sn
            rel_e = n_pos[1] - se
            rel_mag = math.hypot(rel_n, rel_e)
            if rel_mag < 1e-6:
                # Unity's Vector3.normalized is the zero vector here too
                continue
            distance = rel_mag / self.scale
            force = self.GetCohesionForce(distance, d_ref)
            ux = rel_n / rel_mag
            uy = rel_e / rel_mag
            coh_n += force * ux
            coh_e += force * uy

        return consensus_n + coh_n, consensus_e + coh_e

    # Back-compat alias (pre-C#-naming callers)
    compute = GetSwarmAcceleration


# ---------- β-agent obstacle / geofence repulsion ----------

def sigma1(z):
    """Olfati-Saber's σ_1(z) = z / sqrt(1 + z²) (C# Sigma1)."""
    return z / math.sqrt(1.0 + z * z)


def smooth_saturate(v_n, v_e, max_mag):
    """The sim's smooth vector ceiling, f / sqrt(1 + |f|² / max²): unit gain
    near zero, 0.707·max at |f| = max, never reaching max. No kink, unlike a
    clamp. max_mag <= 0 = no ceiling. Returns (v_n, v_e)."""
    if max_mag <= 0.0:
        return v_n, v_e
    s = math.sqrt(1.0 + (v_n * v_n + v_e * v_e) / (max_mag * max_mag))
    return v_n / s, v_e / s


def beta_agent_terms(out_n, out_e, r, mu, vel_n, vel_e, standoff, delta=0.1):
    """One β-agent's two contributions BEFORE their gains (sim
    GetObstacleContribution; swarm_replica `rep` / `vmatch`). Shared by the
    obstacle field and the hollow core, as in the C#.

    Args:
        out_n, out_e: the frame's unit OUTWARD direction (surface -> drone)
        r:            distance to the surface, scaled units (0 inside)
        mu:           curvature factor: 1 for a flat face, R / rho on a
                      circle, 1 inside
        vel_n, vel_e: the drone's velocity, m/s, relative to the agent
        standoff:     range of the field, scaled units (d_obs, or the core's)

    Returns (rep_n, rep_e, vm_n, vm_e, w):
        w   = rho_h(r / standoff), the UNSQUARED bump (beta_bump): the gate of
              both terms, 1 at the surface, exactly 0 at r >= standoff.
        rep = w·(σ_1(r − standoff) − 1)·(−out): along +out, away from the
              surface (the factor in brackets is <= 0).
        vm  = w·(mu·(v·t)·t − v), t the tangent: the β-agent's velocity minus
              the drone's. With mu = 1 it is −w·(v·out)·out: only the part of
              the velocity along the normal is opposed, INWARD AND OUTWARD
              alike (the outward half is what stops the rebound), and motion
              along the surface is untouched.
    """
    w = beta_bump(r, standoff, delta)
    if w <= 0.0:
        return 0.0, 0.0, 0.0, 0.0, 0.0
    phi = w * (sigma1(r - standoff) - 1.0)          # <= 0
    t_n, t_e = -out_e, out_n
    v_t = vel_n * t_n + vel_e * t_e
    return (-phi * out_n, -phi * out_e,
            w * (mu * v_t * t_n - vel_n), w * (mu * v_t * t_e - vel_e), w)


class ObstacleAvoidance:
    """2D port of Unity `OlfatiSaber.cs::GetObstacleForce` for axis-aligned
    rectangular virtual obstacles, footprint polygons, avoidance ellipses and
    one geofence polygon (whose edges repel inward with the same β-agent
    kernel). Stateless — one instance serves the whole swarm.

    The force on one drone, summed over the obstacles in range (the C#
    return line, and swarm_replica's `obs`):

        smooth_saturate(c_obs·Σ rep + c2_beta·Σ vm, max_obs)

    with rep / vm from beta_agent_terms on each obstacle's FRAME: its unit
    outward direction, the distance to its surface, and its curvature factor
    mu (1 for rectangles, footprint polygons and geofence edges, which are
    flat; rc / (rc + d) for an ellipse).

    UNITS: `d_obs_m` (repulsion cutoff) and `r0_obs_m` (detection radius) are
    PHYSICAL metres — what the operator thinks in — divided by `scale`
    internally so the kernel runs in the same scaled regime as the cohesion
    math. The output is ADDED TO THE VELOCITY COMMAND as m/s (the sim adds it
    as m/s²; see the module docstring). So:
      - `c_obs` is m/s of command at full repulsion strength. With the
        defaults (d_obs_m=5, c_obs=4.3) the push is ~6.2 m/s at contact,
        decaying smoothly to exactly 0 at 5 m.
      - `c2_beta` (sim: s⁻¹) is m/s of command per m/s of the velocity
        passed in. 0 (the default) = no velocity match.
      - `max_obs` (sim: MaxObstacleAccel, m/s²) is the ceiling of the summed
        force in m/s. 0 (the default) = no ceiling.

    THE GATE IS THE UNSQUARED BUMP (beta_bump; C# GetBetaBump), since the
    sim's 2026-09-08 fix. Until then this class used GetNeighbourWeight,
    which squares it: at 0.9·d_obs the squared form is ~30x smaller, so the
    outer part of the field was dead and the push appeared from nowhere near
    the surface. Cohesion (OlfatiSaber above) keeps the squared form.

    `c_vm` IS ACCEPTED AND IGNORED. It used to gain an ObsVel term here (the
    sim's pre-September formulation, which shared the cohesion's c_vm and
    was inert in every real flight because c_vm = 0). The velocity match now
    has its own gain, `c2_beta`, and the sim's current formulation. The
    argument stays so existing callers keep working.

    Semantics the sim does not have, kept from before:
      - A drone INSIDE a rectangle or polygon is ejected toward the nearest
        edge at full strength (frame: out = toward that edge, distance 0,
        mu 1). The sim pushes out from the footprint's circle centre.
      - The geofence repels INWARD only (frame: out = nearest edge -> drone)
        and is silent outside: a breach is the caller's hard failsafe.
      The velocity match uses the same frames with no special case. So
      inside an obstacle it opposes, at full weight, the velocity along the
      way-out line (both ways: it slows a drone going deeper, and it limits
      the ejection speed), and at the geofence it opposes the velocity
      across the nearest edge. Motion along the edge is never opposed.
    """

    def __init__(self, d_obs_m=5.0, r0_obs_m=6.0, c_obs=4.3,
                 c_vm=0.0, delta=0.1, scale=10.0, d_shield_m=0.0,
                 ellipse_cap=DEFAULT_ELLIPSE_CAP, ellipse_max_excess_m=0.0,
                 c2_beta=0.0, max_obs=0.0):
        self.scale    = scale
        # Command-shield range, PHYSICAL metres (0 = off): see shield_frames.
        # Not scaled: it is a braking distance, not a kernel width.
        self.d_shield_m = d_shield_m
        # Which obstacles are avoided as their ellipse (avoidance_ellipse);
        # the CALLER partitions by it. Kept here so the controller has one
        # source for the settings. max_excess 0 = footprints only.
        self.ellipse_cap = ellipse_cap
        self.ellipse_max_excess_m = ellipse_max_excess_m
        self.d_obs    = d_obs_m / scale     # kernel cutoff, scaled units
        self.r0_obs   = r0_obs_m / scale    # detection radius, scaled units
        self.c_obs    = c_obs
        self.c_vm     = c_vm                # stored, NOT used (class docstring)
        self.c2_beta  = c2_beta             # velocity-match gain, 0 = off
        self.max_obs  = max_obs             # ceiling of the sum, 0 = none
        self.delta    = delta

    # C# Sigma1(z) = z / sqrt(1 + z²)
    @staticmethod
    def Sigma1(z):
        return sigma1(z)

    def GetNeighbourWeight(self, r, r0):
        """C# GetNeighbourWeight(r, r0): the SQUARED bump. No longer the
        obstacle gate (class docstring); kept for callers that still read
        it."""
        r_ratio = r / r0
        if r_ratio < self.delta:
            return 1.0
        if r_ratio < 1.0:
            arg = math.pi * (r_ratio - self.delta) / (1 - self.delta)
            return (0.5 * (1.0 + math.cos(arg))) ** 2
        return 0.0

    def GetObstacleRepulsion(self, r, standoff=None):
        """C# GetObstacleRepulsion(r[, standoff]), φ_β:
        GetBetaBump(r, standoff)·(Sigma1(r − standoff) − 1). Always <= 0;
        exactly 0 for r >= standoff (the bump cuts). `r` and `standoff` in
        scaled units; standoff defaults to d_obs."""
        if standoff is None:
            standoff = self.d_obs
        return (beta_bump(r, standoff, self.delta)
                * (sigma1(r - standoff) - 1.0))

    # ---- frames: (out_n, out_e, r, mu), or None when the shape is out of
    # range or gives no direction. `out` is the unit outward direction, `r`
    # the distance to the surface in scaled units (0 inside), mu the
    # curvature factor (beta_agent_terms).

    def _flat_frame(self, pos_ne, closest_ne, inside):
        """The frame of a flat face from its closest boundary point."""
        dn = pos_ne[0] - closest_ne[0]
        de = pos_ne[1] - closest_ne[1]
        dist_m = math.hypot(dn, de)
        if dist_m <= 1e-9:
            return None         # on the boundary: no defined direction
        if inside:
            # Inside: full strength, and "out" is toward the nearest edge.
            return (-dn / dist_m, -de / dist_m, 0.0, 1.0)
        r = dist_m / self.scale
        if r >= self.r0_obs:
            return None
        return (dn / dist_m, de / dist_m, r, 1.0)

    def _rect_frame(self, pos_ne, rect_ne):
        cn, ce, inside = closest_point_on_rect(pos_ne[0], pos_ne[1], rect_ne)
        return self._flat_frame(pos_ne, (cn, ce), inside)

    def _poly_frame(self, pos_ne, poly_ne):
        if len(poly_ne) < 3:
            return None
        n, e = pos_ne[0], pos_ne[1]
        # Bounding-box reject before the O(V) edge scan. min/max over the
        # vertices costs no sqrt; the scan costs a hypot per edge. Buildings
        # are far apart relative to r0_obs, so this skips nearly all of them.
        n_min = n_max = poly_ne[0][0]
        e_min = e_max = poly_ne[0][1]
        for vn, ve in poly_ne:
            if vn < n_min:
                n_min = vn
            elif vn > n_max:
                n_max = vn
            if ve < e_min:
                e_min = ve
            elif ve > e_max:
                e_max = ve
        r0_m = self.r0_obs * self.scale
        if (n < n_min - r0_m or n > n_max + r0_m
                or e < e_min - r0_m or e > e_max + r0_m):
            return None
        inside = point_in_polygon(n, e, poly_ne)
        cn, ce, _ = closest_point_on_polygon(n, e, poly_ne)
        return self._flat_frame(pos_ne, (cn, ce), inside)

    def _ell_frame(self, pos_ne, ell_ne):
        cn, ce, _an, _ae, a, _b = ell_ne
        r0_m = self.r0_obs * self.scale
        if (abs(pos_ne[0] - cn) > a + r0_m or abs(pos_ne[1] - ce) > a + r0_m):
            return None
        fr = ellipse_frame_mu(pos_ne, ell_ne)
        if fr is None:
            return None
        on, oe, dist_m, inside, mu = fr
        if inside:
            return (on, oe, 0.0, 1.0)
        r = dist_m / self.scale
        if r >= self.r0_obs:
            return None
        return (on, oe, r, mu)

    def _fence_frame(self, pos_ne, poly_ne):
        if len(poly_ne) < 3:
            return None
        if not point_in_polygon(pos_ne[0], pos_ne[1], poly_ne):
            return None
        cn, ce, _ = closest_point_on_polygon(pos_ne[0], pos_ne[1], poly_ne)
        # Seen from inside the fence the boundary is an obstacle seen from
        # outside it: out = boundary -> drone, i.e. inward.
        return self._flat_frame(pos_ne, (cn, ce), False)

    def beta_frames(self, pos_ne, rects_ne, fence_ne=None, polys_ne=None,
                    ells_ne=None):
        """Every β-agent frame acting on one drone: [(out_n, out_e, r, mu)],
        rectangles, then polygons, then ellipses, then the geofence. Same
        arguments as GetObstacleForce, which sums over this list."""
        frames = []
        for rect in rects_ne:
            fr = self._rect_frame(pos_ne, rect)
            if fr is not None:
                frames.append(fr)
        for poly in (polys_ne or ()):
            fr = self._poly_frame(pos_ne, poly)
            if fr is not None:
                frames.append(fr)
        for ell in (ells_ne or ()):
            fr = self._ell_frame(pos_ne, ell)
            if fr is not None:
                frames.append(fr)
        if fence_ne:
            fr = self._fence_frame(pos_ne, fence_ne)
            if fr is not None:
                frames.append(fr)
        return frames

    def frame_force(self, frame, vel_ne):
        """One frame's c_obs·rep + c2_beta·vm, BEFORE the max_obs ceiling
        (which applies to the sum over frames, not to each). None -> (0, 0)."""
        if frame is None:
            return 0.0, 0.0
        rep_n, rep_e, vm_n, vm_e, _ = beta_agent_terms(
            frame[0], frame[1], frame[2], frame[3], vel_ne[0], vel_ne[1],
            self.d_obs, self.delta)
        return (self.c_obs * rep_n + self.c2_beta * vm_n,
                self.c_obs * rep_e + self.c2_beta * vm_e)

    def beta_force(self, pos_ne, vel_ne, closest_ne, inside=False):
        """One flat β-agent contribution from a closest obstacle point.

        Args:
            pos_ne:     drone (n, e) metres
            vel_ne:     drone (vn, ve) m/s world frame
            closest_ne: (n, e) of the closest point on the obstacle boundary
            inside:     True when the drone is INSIDE the obstacle — repulsion
                        is then maximal and pushes OUT toward that
                        nearest-edge point instead of away from it.

        Returns (fn, fe) world N/E m/s: c_obs·rep + c2_beta·vm for this one
        agent, before the max_obs ceiling.
        """
        return self.frame_force(
            self._flat_frame(pos_ne, closest_ne, inside), vel_ne)

    def rect_force(self, pos_ne, vel_ne, rect_ne):
        """One axis-aligned rect (n_min, n_max, e_min, e_max): repelled from
        outside, ejected toward the nearest edge from inside. Before the
        max_obs ceiling."""
        return self.frame_force(self._rect_frame(pos_ne, rect_ne), vel_ne)

    def poly_force(self, pos_ne, vel_ne, poly_ne):
        """One arbitrary footprint polygon [(n, e), ...]. Before the max_obs
        ceiling.

        This is the rect_force semantic, NOT the fence one: it repels from
        outside and ejects from inside. (fence_force is the inverse — silent
        outside, because leaving the geofence is handled as a hard breach by
        the caller, not as a force.) Concave footprints — courtyards, L-shaped
        blocks — are fine: point_in_polygon is an even-odd ray cast and
        closest_point_on_polygon scans every edge."""
        return self.frame_force(self._poly_frame(pos_ne, poly_ne), vel_ne)

    def ell_force(self, pos_ne, vel_ne, ell_ne):
        """One avoidance ellipse (cn, ce, an, ae, a, b): the rect_force
        semantic on the ellipse's frame (ellipse_frame_mu), so the push is
        along the CURVED normal and a drone approaching off the axis is turned
        round instead of stalled. Inside, it is the full ejection along the
        gradient. The velocity match keeps mu of the tangential velocity
        (mu = rc / (rc + d), 1 at the surface). Before the max_obs ceiling."""
        return self.frame_force(self._ell_frame(pos_ne, ell_ne), vel_ne)

    def fence_force(self, pos_ne, vel_ne, poly_ne):
        """Soft inward repulsion from the geofence edges, ONLY while inside
        the polygon: the nearest edge is a flat β-agent seen from its open
        side. Outside the polygon returns (0, 0): the hard breach handling is
        the caller's job, not a force. Before the max_obs ceiling."""
        return self.frame_force(self._fence_frame(pos_ne, poly_ne), vel_ne)

    def GetObstacleForceProx(self, pos_ne, vel_ne, rects_ne, fence_ne=None,
                             polys_ne=None, ells_ne=None):
        """GetObstacleForce plus the drone's obstacle proximity, in one pass.

        Returns (fn, fe, prox). prox is the largest bump w over every frame
        (sim lastObstacleProximity): 0 clear of every obstacle and of the
        geofence, 1 at a surface or inside an obstacle. core_force() fades
        the hollow core by (1 − prox), so an obstacle always wins."""
        rep_n = rep_e = vm_n = vm_e = prox = 0.0
        for out_n, out_e, r, mu in self.beta_frames(
                pos_ne, rects_ne, fence_ne, polys_ne, ells_ne):
            a_n, a_e, b_n, b_e, w = beta_agent_terms(
                out_n, out_e, r, mu, vel_ne[0], vel_ne[1], self.d_obs,
                self.delta)
            rep_n += a_n
            rep_e += a_e
            vm_n += b_n
            vm_e += b_e
            if w > prox:
                prox = w
        fn, fe = smooth_saturate(self.c_obs * rep_n + self.c2_beta * vm_n,
                                 self.c_obs * rep_e + self.c2_beta * vm_e,
                                 self.max_obs)
        return fn, fe, prox

    def GetObstacleForce(self, pos_ne, vel_ne, rects_ne, fence_ne=None,
                         polys_ne=None, ells_ne=None):
        """Total obstacle + geofence force for one drone (C# GetObstacleForce;
        the Unity version finds obstacles via Physics.OverlapSphere — here the
        rects/polys/fence come in as explicit geometry).

        Args:
            pos_ne:   (n, e) metres
            vel_ne:   (vn, ve) m/s world frame. Read only by the velocity
                      match (c2_beta); irrelevant at c2_beta = 0.
            rects_ne: iterable of (n_min, n_max, e_min, e_max) rects
            fence_ne: [(n, e), ...] geofence polygon or None
            polys_ne: iterable of [(n, e), ...] footprint polygons, or None.
                      A polygon obstacle must appear here XOR in rects_ne —
                      it carries a bbox for old readers, and feeding both to
                      one call would count its repulsion twice.
            ells_ne:  iterable of avoidance ellipses (ellipse_to_ne), or
                      None. An obstacle avoided as its ellipse must appear
                      ONLY here, not also as its rect or polygon.

        Returns (fn, fe) world N/E m/s to be added to the drone's command
        (before the caller's magnitude clamp): the class docstring's sum,
        under the max_obs ceiling. GetObstacleForceProx also returns the
        proximity."""
        return self.GetObstacleForceProx(pos_ne, vel_ne, rects_ne, fence_ne,
                                         polys_ne, ells_ne)[:2]

    # Back-compat alias (pre-C#-naming callers)
    compute = GetObstacleForce

    def shield_frames(self, pos_ne, rects_ne, fence_ne=None, polys_ne=None,
                      d_shield_m=None, ells_ne=None):
        """The command shield's frames for one drone: [(w, out_n, out_e)],
        one per obstacle / fence within `d_shield_m` PHYSICAL metres.

        `out` is the unit direction AWAY from the obstacle (closest boundary
        point -> drone; for the geofence, boundary -> drone, i.e. inward), and
        `w` = rho_h(dist / d_shield) — 1 at the surface, 0 at d_shield, the
        sim's GetBetaBump (unsquared). A drone INSIDE an obstacle gets w = 1
        with `out` pointing to the nearest edge: the way out. A drone OUTSIDE
        the geofence gets nothing: it is breached and the caller has already
        disabled it. `d_shield_m` defaults to the instance's; <= 0 means the
        shield is off.

        Pass the result to remove_inward(). Mirrors the frames the sim's
        GetObstacleForce keeps for ProjectCommandVelocity (vr_swarm_simulation
        OlfatiSaber.cs, swarm_replica.remove_inward)."""
        if d_shield_m is None:
            d_shield_m = self.d_shield_m
        if d_shield_m <= 0.0:
            return []
        n, e = pos_ne
        frames = []

        def add(closest, inside):
            dn = n - closest[0]
            de = e - closest[1]
            dist = math.hypot(dn, de)
            if dist < 1e-9:
                return          # on the boundary: no defined direction
            if inside:
                # Inside an obstacle: "away" is toward the nearest edge.
                frames.append((1.0, -dn / dist, -de / dist))
                return
            if dist >= d_shield_m:
                return
            frames.append((beta_bump(dist, d_shield_m, self.delta),
                           dn / dist, de / dist))

        for rect in rects_ne:
            cn, ce, inside = closest_point_on_rect(n, e, rect)
            add((cn, ce), inside)
        for poly in (polys_ne or ()):
            if len(poly) < 3:
                continue
            # Same bbox reject as poly_force, at the shield's range.
            if (n < min(v[0] for v in poly) - d_shield_m
                    or n > max(v[0] for v in poly) + d_shield_m
                    or e < min(v[1] for v in poly) - d_shield_m
                    or e > max(v[1] for v in poly) + d_shield_m):
                continue
            inside = point_in_polygon(n, e, poly)
            cn, ce, _ = closest_point_on_polygon(n, e, poly)
            add((cn, ce), inside)
        for ell in (ells_ne or ()):
            if (abs(n - ell[0]) > ell[4] + d_shield_m
                    or abs(e - ell[1]) > ell[4] + d_shield_m):
                continue
            fr = ellipse_frame(pos_ne, ell)
            if fr is None:
                continue
            on, oe, dist, inside = fr
            if inside:
                frames.append((1.0, on, oe))
            elif dist < d_shield_m:
                # The CURVED normal: off the axis it tilts, so the shield
                # leaves the drone the tangential part of the stick.
                frames.append((beta_bump(dist, d_shield_m, self.delta),
                               on, oe))
        if fence_ne and len(fence_ne) >= 3 and point_in_polygon(n, e, fence_ne):
            cn, ce, _ = closest_point_on_polygon(n, e, fence_ne)
            add((cn, ce), False)    # boundary -> drone points inward
        return frames


# ---------- command shields (the pilot's stick only) ----------
# Ported from the Unity sim (vr_swarm_simulation OlfatiSaber.cs
# ProjectCommandVelocity / ShieldFromNeighbours; Python mirror
# Assets/Scripts/swarm/Bench/swarm_replica.py remove_inward / neighbour_shield).
#
# Why: the stick is a shared feed-forward that every drone receives in full.
# Pushed at a wall, only the front drones feel the β repulsion, and even they
# only stop where repulsion == stick, i.e. deep in the repulsion zone. The
# drones behind feel nothing and close on the stopped front row at full stick
# until the min-separation failsafe stops the swarm (TODO_NOTES.md, "Tune obstacle
# avoidance"; reproduced by the bench's 6-drone obstacle push). The shields act
# on the STICK ONLY — never on cohesion or the obstacle force — and only ever
# REMOVE part of it: never reverse, never lengthen. So the operator can always
# fly along or away from an obstacle and away from a neighbour; only flying
# into one is held back.

def beta_bump(x, d, delta=0.1):
    """rho_h(x / d): 1 below delta·d, a cosine fade to 0 at d. Unsquared — the
    sim's GetBetaBump, not GetNeighbourWeight. d <= 0 -> 0 everywhere."""
    if d <= 0.0:
        return 0.0
    r = x / d
    if r < delta:
        return 1.0
    if r >= 1.0:
        return 0.0
    return 0.5 * (1.0 + math.cos(math.pi * (r - delta) / (1.0 - delta)))


def remove_inward(v_n, v_e, frames):
    """Fade out the part of (v_n, v_e) heading into each shield frame, frame
    by frame in order (sim RemoveInwardComponent). Tangential and outward
    parts are untouched. Returns (v_n, v_e)."""
    for w, on, oe in frames:
        inward = -(v_n * on + v_e * oe)
        if inward > 0.0:
            v_n += w * inward * on
            v_e += w * inward * oe
    return v_n, v_e


def neighbour_shield(v_n, v_e, self_pos, neighbours, decel, gap_m,
                     frames=()):
    """Hold back the part of a drone's stick command that closes on a
    neighbour faster than it could brake before `gap_m` (sim
    ShieldFromNeighbours).

    Per neighbour (pos_ne, vel_ne), the command's component toward it may not
    exceed the neighbour's own velocity along that line plus
    sqrt(2·decel·(d − gap)); the excess is removed, never below zero. A pair
    flying together at the same speed is untouched. The total change is then
    projected out of the obstacle frames (so cutting the part toward a
    neighbour that stands farther from a wall cannot hand back stick the
    command shield removed), and the result is held to the command's length.

    Units are physical: metres, m/s, m/s². decel <= 0 or gap_m <= 0 = off.
    `vel_ne` is whatever velocity the caller trusts for the neighbour; the
    controller passes the neighbour's last SENT command, which it knows
    exactly, rather than telemetry vx/vy (which shows a command ~0.8 s late)."""
    if decel <= 0.0 or gap_m <= 0.0:
        return v_n, v_e
    c_n, c_e = v_n, v_e
    sn, se = self_pos
    for (pn, pe), (vn, ve) in neighbours:
        dn = pn - sn
        de = pe - se
        d = math.hypot(dn, de)
        if d < 1e-4:
            continue
        un = dn / d
        ue = de / d
        toward = v_n * un + v_e * ue
        if toward <= 0.0:
            continue
        allowed = (vn * un + ve * ue) + math.sqrt(
            2.0 * decel * max(d - gap_m, 0.0))
        removed = min(toward - allowed, toward)
        if removed > 0.0:
            v_n -= removed * un
            v_e -= removed * ue
    dn_, de_ = remove_inward(v_n - c_n, v_e - c_e, frames)
    r_n, r_e = c_n + dn_, c_e + de_
    before = math.hypot(c_n, c_e)
    after = math.hypot(r_n, r_e)
    if after > before and after > 1e-12:
        r_n *= before / after
        r_e *= before / after
    return r_n, r_e


# ---------- close-range damper + hollow swarm core ----------
# Ported from the Unity sim (vr_swarm_simulation OlfatiSaber.cs
# GetSwarmAcceleration's closeDamping and GetCoreForce, SwarmPlaneController.cs
# UpdateCoreRadius; Python mirror Assets/Scripts/swarm/Bench/swarm_replica.py
# swarm_terms `damp` / `core` and Sim.step). Both are OFF unless the caller
# asks: a zero gain returns exactly (0, 0). Outputs are added to the velocity
# command as m/s (the sim: m/s²; see the module docstring).

def close_damping(self_pos, self_vel, neighbours, c_damp, d_damp_m,
                  max_damp=0.0, frames=(), delta=0.1):
    """The close-range damper on one drone (sim c_damp / d_damp /
    MaxDampAccel): for each neighbour closer than `d_damp_m` whose range is
    CLOSING,

        c_damp · beta_bump(dist, d_damp_m) · range_rate · unit(self -> neighbour)

    range_rate = (v_neighbour − v_self)·unit < 0, so each term points AWAY
    from the neighbour. A pair moving apart or in parallel gets exactly
    nothing; there is no position term, so it cannot move the lattice's
    spacing; and the two drones of a pair get equal and opposite terms. The
    sum is saturated at `max_damp` (smooth_saturate; 0 = no ceiling) and then
    projected out of the obstacle shield frames (remove_inward), so it never
    pushes a drone into an obstacle the stick shield is holding it off.

    Args:
        self_pos, self_vel: (n, e) metres, (vn, ve) m/s
        neighbours: iterable of ((n, e), (vn, ve)), as the cohesion takes.
                    The velocities are whatever the caller trusts (see
                    neighbour_shield); self and neighbours must use the same
                    source, or a pair's terms are not equal and opposite.
        c_damp:     gain, m/s of command per m/s of closing speed (sim: s⁻¹).
                    <= 0 = off.
        d_damp_m:   range, PHYSICAL metres (sim d_damp · scaleFactor).
                    <= 0 = off.
        max_damp:   ceiling of the sum, m/s. 0 = none.
        frames:     ObstacleAvoidance.shield_frames() for this drone.

    Returns (n, e) m/s."""
    if c_damp <= 0.0 or d_damp_m <= 0.0:
        return 0.0, 0.0
    sn, se = self_pos
    vn, ve = self_vel
    f_n = 0.0
    f_e = 0.0
    for (pn, pe), (wn, we) in neighbours:
        dn = pn - sn
        de = pe - se
        d = math.hypot(dn, de)
        if d < 1e-6 or d >= d_damp_m:
            continue            # coincident: no line of sight (as cohesion)
        un = dn / d
        ue = de / d
        rate = (wn - vn) * un + (we - ve) * ue
        if rate < 0.0:
            g = c_damp * beta_bump(d, d_damp_m, delta) * rate
            f_n += g * un
            f_e += g * ue
    f_n, f_e = smooth_saturate(f_n, f_e, max_damp)
    return remove_inward(f_n, f_e, frames)


def core_force(pos, vel, centre, core_vel, core_radius_m, standoff_m,
               c_core, c2_core=0.0, max_core=0.0, prox=0.0,
               fallback_dir=(1.0, 0.0), scale=10.0, delta=0.1):
    """The hollow swarm core's force on one drone (sim GetCoreForce): a
    virtual β-agent CYLINDER of radius `core_radius_m` standing on the swarm
    centroid and moving with the swarm. It makes the middle of the swarm cost
    energy, so the drones settle on a ring.

        smooth_saturate((c_core·rep + c2_core·vm)·(1 − prox), max_core)

    rep / vm are beta_agent_terms on the cylinder's frame: out = centre ->
    drone, distance = max(rho − R, 0), mu = min(R / rho, 1), standoff
    `standoff_m`, and the velocity RELATIVE TO `core_vel`. A drone within the
    radius gets the full flat push (distance 0); beyond R + standoff the
    force is exactly 0.

    Args:
        pos, vel:      the drone's (n, e) metres and (vn, ve) m/s
        centre:        the core's (n, e): the flock's centroid
        core_vel:      the core's (vn, ve): the flock's mean velocity (sim
                       coreRelativeVelocity on), so uniform swarm motion is
                       not opposed. (0.0, 0.0) gives the sim's static form.
        core_radius_m: PHYSICAL metres (CoreRadiusFilter). <= 0 = off.
        standoff_m:    range of the field beyond the radius, PHYSICAL metres:
                       the sim's coreStandoffRatio (0.5) × d_ref × scale.
                       Floored at 1e-3 scaled units, as in the sim.
        c_core:        repulsion gain, m/s of command at full strength.
                       <= 0 = off.
        c2_core:       velocity-match gain, m/s per m/s (sim: s⁻¹). 0 = none.
        max_core:      ceiling, m/s. 0 = none. Keep it BELOW max_obs: with
                       the prox fade, that is what lets an obstacle win.
        prox:          this drone's obstacle proximity, 0..1, from
                       ObstacleAvoidance.GetObstacleForceProx.
        fallback_dir:  the outward direction for a drone within 1e-4 m of the
                       centre, where the geometry gives none. Give each drone
                       its own (the sim: its heading), so two drones on the
                       centre do not leave along one ray. Normalised here; a
                       zero vector gives no force there.
        scale:         metres per scaled unit, as everywhere in this file.

    Returns (n, e) m/s. Exactly (0, 0) when off, before `centre` or
    `core_vel` are read (so CoreRadiusFilter's empty-flock result can be
    passed straight in).

    Not in plane (wall) mode: the sim never runs the core there."""
    if core_radius_m <= 0.0 or c_core <= 0.0:
        return 0.0, 0.0
    dn = pos[0] - centre[0]
    de = pos[1] - centre[1]
    rho = math.hypot(dn, de)
    if rho < 1e-4:
        fl = math.hypot(fallback_dir[0], fallback_dir[1])
        if fl < 1e-4:
            return 0.0, 0.0
        out_n = fallback_dir[0] / fl
        out_e = fallback_dir[1] / fl
        mu = 1.0                # on the axis: as deep inside as it can get
        r = 0.0
    else:
        out_n = dn / rho
        out_e = de / rho
        mu = min(core_radius_m / rho, 1.0)
        r = max(rho - core_radius_m, 0.0) / scale
    standoff = max(standoff_m / scale, 1e-3)
    rep_n, rep_e, vm_n, vm_e, _ = beta_agent_terms(
        out_n, out_e, r, mu, vel[0] - core_vel[0], vel[1] - core_vel[1],
        standoff, delta)
    fade = 1.0 - min(max(prox, 0.0), 1.0)
    return smooth_saturate((c_core * rep_n + c2_core * vm_n) * fade,
                           (c_core * rep_e + c2_core * vm_e) * fade,
                           max_core)


class CoreRadiusFilter:
    """The hollow core's radius and the swarm aggregates it stands on (sim
    SwarmPlaneController.UpdateCoreRadius / UpdateSwarmAggregates;
    swarm_replica Sim.step). The one stateful object in this file: one per
    controller, updated once per control tick.

        radius = fraction × (mean distance of the flock's drones from their
                             centroid), first-order low-passed

    Measured, not derived from d_ref: the sim found the swarm's settled
    spacing is about half of d_ref. `fraction` must stay well under 1 (sim
    default 0.5): a β-agent has a gradient only outside its cylinder, so a
    core as large as the ring puts every drone in its flat interior.

    The first update after construction or reset() SEEDS the radius (no ramp
    up from zero), as does every update when filter_time_s <= 0. Call reset()
    whenever the core is switched off or swarming stops, so the next use
    starts at the right size and not at a radius left over from before.
    """

    def __init__(self, fraction=0.5, filter_time_s=2.0):
        self.fraction = fraction            # sim coreRadiusFraction
        self.filter_time_s = filter_time_s  # sim coreRadiusFilterTime, s
        self.radius_m = 0.0
        self._seeded = False

    def reset(self):
        """Forget the radius (sim ClearCoreRadius)."""
        self.radius_m = 0.0
        self._seeded = False

    def update(self, positions, velocities, dt):
        """One control tick.

        Args:
            positions:  [(n, e), ...] metres of the drones IN THE FLOCK this
                        tick (not the removed or unplaced ones)
            velocities: [(vn, ve), ...] m/s of the same drones, or None
            dt:         seconds since the previous update

        Returns (radius_m, (cn, ce), (vn, ve)): the filtered radius, the
        centroid and the mean velocity ((0, 0) without velocities), for
        core_force(). With one drone the radius is 0, which is "core off".

        An empty flock resets the filter and returns (0.0, None, None), as
        the sim clears the radius with no drone alive. A non-finite input
        returns (0.0, None, None) for this tick and leaves the filter as it
        was: the state can never hold a NaN."""
        pts = list(positions)
        count = len(pts)
        if count == 0:
            self.reset()
            return 0.0, None, None
        cn = sum(p[0] for p in pts) / count
        ce = sum(p[1] for p in pts) / count
        mean_r = sum(math.hypot(p[0] - cn, p[1] - ce) for p in pts) / count
        vels = list(velocities) if velocities is not None else []
        if vels:
            vn = sum(v[0] for v in vels) / len(vels)
            ve = sum(v[1] for v in vels) / len(vels)
        else:
            vn = ve = 0.0
        target = self.fraction * mean_r
        if not all(math.isfinite(x) for x in (target, cn, ce, vn, ve, dt)):
            return 0.0, None, None
        if not self._seeded or self.filter_time_s <= 0.0:
            # Seeded, not ramped: the first tick must not spend the filter's
            # time constant with the core at the wrong size.
            self.radius_m = target
            self._seeded = True
        elif dt > 0.0:
            alpha = 1.0 - math.exp(-dt / self.filter_time_s)
            self.radius_m += alpha * (target - self.radius_m)
        return self.radius_m, (cn, ce), (vn, ve)


# ---------- shape validation + shapes.json persistence ----------
# Shared by swarm_gui.py (via shapes_sync.ShapesWriter — the ONLY writer since
# the auto-obstacle work), swarm_flocking.py (via shapes_sync.ShapesReader —
# reads, never writes) and clip_scene_plane.py. File format:
#   {"version": 2,
#    "obstacles": [
#      {"id":1,"lat_min":..,"lat_max":..,"lon_min":..,"lon_max":..},
#      {"id":2,"lat_min":..,"lat_max":..,"lon_min":..,"lon_max":..,
#       "kind":"poly","vertices":[[lat,lon],...],
#       "label":"ME D","source":"osm:way/407504253"},
#      {"id":3, <bbox>, "kind":"poly", "vertices":[...], "label":"Block of 3",
#       "source":"av+lidar", "origin":"auto", "class":"building",
#       "height_m":21.4, "top_amsl_m":431.2, "ground_amsl_m":409.8,
#       "height_source":"lidar", "egids":[1234, 5678], "survey":"s20261124-1",
#       "lidar_year":2023, "buffer_m":0.5, "parts":3}],
#    "facades": [{"id":1,"obstacle_id":2,"p1":[lat,lon],"p2":[lat,lon],
#                 "label":"ME D south","source":"osm:way/407504253#edge3"}],
#    "geofence": [[lat, lon], ...] | null,
#    "next_id": 4,                 # optional: ids are never reused
#    "surveys": [{"id":"s20261124-1", ...}]}   # optional: auto-map provenance
#
# OBSTACLE METADATA (everything past the bbox/ring) is a per-key whitelist —
# OBSTACLE_META below. Each key is validated on its own and a bad value drops
# ONLY that key, never the record or the file. A MISSING height_m means
# "unknown height = infinite vertical column", which is also what every
# pre-metadata reader assumes, so a reader that strips the metadata degrades
# conservatively — the same argument as the bbox contract below.
#
# COMPATIBILITY CONTRACT — read before touching this format. load_shapes below
# raises on a missing lat_min/lat_max/lon_min/lon_max and its except clause
# discards the WHOLE file (every obstacle AND the geofence, which is a hard
# flight failsafe). This file is read by three processes — swarm_gui.py,
# swarm_flocking.py and clip_scene_plane.py — that can be at different
# versions on one machine. So a polygon obstacle ALWAYS also carries the four
# bbox keys, recomputed from its own ring by normalize_polygon_obstacle and
# never trusted from the wire. An old reader then sees a plain rectangle: a
# degraded but strictly CONSERVATIVE shape, because the bbox contains the
# footprint, so avoidance is never weaker than the file describes. New readers
# branch on `kind`. Do not add a shape type that cannot state a bbox.

DEFAULT_SHAPES_FILE = "shapes.json"
# Raised from 32 when the auto-obstacle map arrived. Safe only because the 5 Hz
# telemetry feed no longer carries geometry (a full list in one UDP datagram
# blacked the GUI out past ~64 KB) and the controller prefilters obstacles by
# bbox per tick (obstacles_near). Do not raise further without re-measuring
# the controller's tick time.
MAX_OBSTACLES = 400
MAX_FENCE_VERTICES = 100
# Auto-map provenance records kept in the file (oldest dropped first).
MAX_SURVEYS = 50
# Cap on a footprint ring. Raised from 64 for the automatic map: touching
# buildings are merged into blocks (separate polygons trap a drone on the party
# wall), and a campus-scale block - EPFL's core is ~70 cadastral buildings that
# share walls - with its open plazas kept as keyhole holes needs a few hundred
# vertices, or the outward simplification inflates it by metres. The per-tick
# cost stays local: obstacles_near prefilters by bbox, so only blocks within
# r0_obs of the swarm are ever scanned. An older reader drops a longer ring and
# falls back to the bbox (conservative), per the contract above.
MAX_POLY_VERTICES = 256
MAX_FACADES = 32
# Reject rectangles thinner than this on either axis (a stray click-drag must
# not create an invisible sliver that still repels drones).
MIN_OBSTACLE_SPAN_M = 0.5
# Same intent for a ring: a degenerate/collapsed footprint must not become an
# invisible obstacle. No building is 1 m².
MIN_POLY_AREA_M2 = 1.0


def finite_latlon(lat, lon):
    return (math.isfinite(lat) and math.isfinite(lon)
            and -90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0)


# ---- obstacle metadata whitelist ----
# One validator per key; each returns the cleaned value or None (= drop the
# key). Never raise out of here: load paths call this inside the per-record
# loop, and an exception there would cost the record (or worse, see the
# compatibility contract above).

def _meta_float(lo, hi, ndigits=3):
    def clean(v):
        if isinstance(v, bool):
            return None
        x = float(v)
        if not math.isfinite(x) or not (lo <= x <= hi):
            return None
        return round(x, ndigits)
    return clean


def _meta_int(lo, hi):
    def clean(v):
        if isinstance(v, bool):
            return None
        x = float(v)
        if not math.isfinite(x) or x != int(x):
            return None
        x = int(x)
        return x if lo <= x <= hi else None
    return clean


def _meta_str(maxlen, allowed=None):
    def clean(v):
        if not isinstance(v, str):
            return None
        s = v.strip()[:maxlen]
        if not s:
            return None
        if allowed is not None and s not in allowed:
            return None
        return s
    return clean


def _meta_egids(v):
    if not isinstance(v, (list, tuple)):
        return None
    out = []
    for x in v[:200]:
        if isinstance(x, bool):
            continue
        try:
            i = int(x)
        except (TypeError, ValueError):
            continue
        if 0 < i < 2 ** 31:
            out.append(i)
    return out or None


OBSTACLE_ORIGINS = ("auto", "manual")

OBSTACLE_META = {
    "origin": _meta_str(16, OBSTACLE_ORIGINS),   # absent = manual
    "class": _meta_str(24),                      # "building"
    "height_m": _meta_float(0.0, 1000.0),        # absent = unknown = column
    "top_amsl_m": _meta_float(-500.0, 6000.0),   # LN02, raw measurement
    "ground_amsl_m": _meta_float(-500.0, 6000.0),
    "height_source": _meta_str(24),              # "lidar" | "unknown"
    "egids": _meta_egids,                        # federal building ids
    "survey": _meta_str(40),                     # -> top-level surveys[].id
    "lidar_year": _meta_int(1990, 2100),
    "aligned_m": _meta_float(0.0, 100.0),        # OSM ring shifted onto LiDAR
    "buffer_m": _meta_float(0.0, 20.0),
    "parts": _meta_int(1, 100000),               # buildings merged into it
    "simplify_m": _meta_float(0.0, 50.0),        # outward simplification eps
}


def clean_obstacle_meta(src):
    """The whitelisted, validated metadata subset of `src` (a dict). A bad
    value drops only its own key; never raises."""
    out = {}
    if not isinstance(src, dict):
        return out
    for key, clean in OBSTACLE_META.items():
        v = src.get(key)
        if v is None:
            continue
        try:
            v = clean(v)
        except (TypeError, ValueError, OverflowError):
            v = None
        if v is not None:
            out[key] = v
    return out


def _label_source(rec, label, source):
    if label:
        rec["label"] = str(label)[:80]
    if source:
        rec["source"] = str(source)[:120]
    return rec


def normalize_obstacle(lat1, lon1, lat2, lon2, label=None, source=None,
                       meta=None):
    """Validate two obstacle corners and return the normalized rect dict
    (WITHOUT an id — the caller assigns it), or None when rejected
    (non-finite, out of range, or thinner than MIN_OBSTACLE_SPAN_M).
    `label`/`source`/`meta` are optional; meta goes through the whitelist."""
    try:
        lat1 = float(lat1); lon1 = float(lon1)
        lat2 = float(lat2); lon2 = float(lon2)
    except (TypeError, ValueError):
        return None
    if not (finite_latlon(lat1, lon1) and finite_latlon(lat2, lon2)):
        return None
    lat_min, lat_max = min(lat1, lat2), max(lat1, lat2)
    lon_min, lon_max = min(lon1, lon2), max(lon1, lon2)
    span_n = (lat_max - lat_min) * EARTH_M_PER_DEG
    span_e = (lon_max - lon_min) * EARTH_M_PER_DEG * math.cos(math.radians(lat_min))
    if span_n < MIN_OBSTACLE_SPAN_M or span_e < MIN_OBSTACLE_SPAN_M:
        return None
    rec = {"lat_min": lat_min, "lat_max": lat_max,
           "lon_min": lon_min, "lon_max": lon_max}
    _label_source(rec, label, source)
    rec.update(clean_obstacle_meta(meta))
    return rec


def ring_area_m2(ring):
    """Absolute area of a [[lat, lon], ...] ring in square metres (shoelace in
    local metres about the ring's own first vertex)."""
    pts = [gps_to_local(v[0], v[1], ring[0][0], ring[0][1]) for v in ring]
    acc = 0.0
    num = len(pts)
    for i in range(num):
        n1, e1 = pts[i]
        n2, e2 = pts[(i + 1) % num]
        acc += n1 * e2 - n2 * e1
    return abs(acc) * 0.5


def normalize_polygon_obstacle(vertices, label=None, source=None, meta=None):
    """Validate a building-footprint ring and return the polygon-obstacle dict
    (WITHOUT an id — the caller assigns it), or None when rejected.

    The returned dict carries BOTH the ring and its bounding box, and the bbox
    is always recomputed here rather than taken from the caller — see the
    compatibility contract above. `meta` (any dict, e.g. the whole record
    being re-loaded) contributes only its OBSTACLE_META keys."""
    if not isinstance(vertices, list) or len(vertices) < 3:
        return None
    try:
        ring = [[float(v[0]), float(v[1])] for v in vertices]
    except (TypeError, ValueError, IndexError):
        return None
    if not all(finite_latlon(la, lo) for la, lo in ring):
        return None
    # OSM closes a way by repeating its first node; the ring is stored open,
    # the way point_in_polygon/closest_point_on_polygon expect it.
    if len(ring) > 3 and ring[0] == ring[-1]:
        ring.pop()
    if not (3 <= len(ring) <= MAX_POLY_VERTICES):
        return None
    if ring_area_m2(ring) < MIN_POLY_AREA_M2:
        return None
    ob = {"lat_min": min(v[0] for v in ring), "lat_max": max(v[0] for v in ring),
          "lon_min": min(v[1] for v in ring), "lon_max": max(v[1] for v in ring),
          "kind": "poly", "vertices": ring}
    _label_source(ob, label, source)
    ob.update(clean_obstacle_meta(meta))
    return ob


def validate_facade(p1, p2):
    """Validate an inspection wall's two endpoints and return
    [[lat, lon], [lat, lon]], or None when rejected.

    The pair is the wall's BASE line — the two points that go on to
    clip_scene_plane.facade_from_line, whose azimuth is the wall's true
    bearing, unlike facade_from_obstacle's, which can only be 0 or 90."""
    try:
        a = [float(p1[0]), float(p1[1])]
        b = [float(p2[0]), float(p2[1])]
    except (TypeError, ValueError, IndexError):
        return None
    if not (finite_latlon(a[0], a[1]) and finite_latlon(b[0], b[1])):
        return None
    n, e = gps_to_local(b[0], b[1], a[0], a[1])
    if math.hypot(n, e) < MIN_OBSTACLE_SPAN_M:
        return None
    return [a, b]


def validate_fence(vertices):
    """Validate a geofence vertex list and return it as [[lat, lon], ...]
    floats, or None when rejected (not a list, <3 or >MAX_FENCE_VERTICES
    vertices, non-finite or out-of-range values)."""
    if not isinstance(vertices, list) or not (3 <= len(vertices) <= MAX_FENCE_VERTICES):
        return None
    try:
        fence = [[float(v[0]), float(v[1])] for v in vertices]
    except (TypeError, ValueError, IndexError):
        return None
    if not all(finite_latlon(la, lo) for la, lo in fence):
        return None
    return fence


# ---- strict parse / serialize / atomic write ----

class ShapesError(ValueError):
    """shapes.json is unreadable or structurally invalid. Raised by
    parse_shapes; the legacy load_* wrappers turn it into a warning plus an
    empty result (their historical contract), while shapes_sync's reader
    KEEPS ITS PREVIOUS SNAPSHOT instead - a corrupt file must never silently
    become "no obstacles, no geofence" in a flying controller."""


_BBOX_KEYS = ("lat_min", "lat_max", "lon_min", "lon_max")


def shapes_sha(data):
    """Short content hash of the exact file bytes (None for no file). Both
    processes hash BYTES, never a re-serialisation - line endings and float
    formatting would otherwise make equal content compare unequal."""
    if data is None:
        return None
    return hashlib.sha1(data).hexdigest()[:16]


def _clean_json(value, depth=0):
    """A JSON-safe copy of `value`: non-finite floats and non-JSON types are
    dropped, nesting is bounded. Used for free-form provenance (surveys) so a
    NaN there can never make a save fail or the browser's JSON.parse choke."""
    if depth > 6:
        return None
    if value is None or isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value[:500]
    if isinstance(value, int):
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, (list, tuple)):
        out = [_clean_json(v, depth + 1) for v in value[:2000]]
        return [v for v in out if v is not None]
    if isinstance(value, dict):
        out = {}
        for k, v in list(value.items())[:200]:
            cv = _clean_json(v, depth + 1)
            if cv is not None:
                out[str(k)[:64]] = cv
        return out
    return None


def _parse_facades(items):
    """Facades are inert for flight, so they are parsed leniently: a bad
    entry is skipped on its own."""
    out = []
    for fa in items or []:
        try:
            pair = validate_facade(fa["p1"], fa["p2"])
            if pair is None:
                continue
            rec = {"id": int(fa["id"]), "p1": pair[0], "p2": pair[1]}
            if fa.get("obstacle_id") is not None:
                rec["obstacle_id"] = int(fa["obstacle_id"])
        except (KeyError, TypeError, ValueError, IndexError):
            continue
        for k in ("label", "source"):
            if fa.get(k):
                rec[k] = str(fa[k])[:120]
        out.append(rec)
        if len(out) >= MAX_FACADES:
            break
    return out


def _parse_obstacle(ob, index):
    try:
        rec = {"id": int(ob["id"])}
        for k in _BBOX_KEYS:
            rec[k] = float(ob[k])
    except (KeyError, TypeError, ValueError) as e:
        raise ShapesError("obstacle #%d: %r" % (index, e))
    if not (finite_latlon(rec["lat_min"], rec["lon_min"])
            and finite_latlon(rec["lat_max"], rec["lon_max"])
            and rec["lat_min"] <= rec["lat_max"]
            and rec["lon_min"] <= rec["lon_max"]):
        raise ShapesError("obstacle #%d (id %d): bad bbox" % (index, rec["id"]))
    if ob.get("kind") == "poly":
        # A ring that fails validation is DROPPED and the record stays a
        # usable rectangle - degrade, never lose.
        poly = normalize_polygon_obstacle(
            ob.get("vertices"), ob.get("label"), ob.get("source"), ob)
        if poly is not None:
            rec.update(poly)          # also re-asserts the bbox invariant
            return rec
    _label_source(rec, ob.get("label"), ob.get("source"))
    rec.update(clean_obstacle_meta(ob))
    return rec


def parse_shapes(data):
    """bytes (or str) of a shapes file -> doc dict:
        {"obstacles": [...], "geofence": [[lat, lon], ...] | None,
         "facades": [...], "next_id": int | None, "surveys": [...]}

    STRICT on what flight depends on - any obstacle without an int id and a
    finite bbox, or a malformed geofence, raises ShapesError - and lenient on
    what it does not (facades, metadata keys, surveys are cleaned per item)."""
    if isinstance(data, bytes):
        try:
            data = data.decode("utf-8-sig")
        except UnicodeDecodeError as e:
            raise ShapesError("not UTF-8: %s" % e)
    try:
        raw = json.loads(data)
    except ValueError as e:
        raise ShapesError("not JSON: %s" % e)
    if not isinstance(raw, dict):
        raise ShapesError("top level is not an object")
    items = raw.get("obstacles") or []
    if not isinstance(items, list):
        raise ShapesError("'obstacles' is not a list")
    obstacles = [_parse_obstacle(ob if isinstance(ob, dict) else {}, i)
                 for i, ob in enumerate(items)]
    fence = raw.get("geofence")
    if fence is not None:
        try:
            fence = [[float(v[0]), float(v[1])] for v in fence]
        except (TypeError, ValueError, IndexError, KeyError) as e:
            raise ShapesError("geofence: %r" % (e,))
        if not all(finite_latlon(la, lo) for la, lo in fence):
            raise ShapesError("geofence: non-finite or out-of-range vertex")
        if len(fence) < 3:
            fence = None
    next_id = raw.get("next_id")
    try:
        next_id = int(next_id) if next_id is not None else None
        if next_id is not None and next_id < 1:
            next_id = None
    except (TypeError, ValueError):
        next_id = None
    surveys = []
    for s in raw.get("surveys") or []:
        if isinstance(s, dict) and isinstance(s.get("id"), str):
            cs = _clean_json(s)
            if cs:
                surveys.append(cs)
    return {"obstacles": obstacles, "geofence": fence,
            "facades": _parse_facades(raw.get("facades")),
            "next_id": next_id, "surveys": surveys[-MAX_SURVEYS:]}


def empty_shapes_doc():
    return {"obstacles": [], "geofence": None, "facades": [],
            "next_id": None, "surveys": []}


def _dump(obj):
    return json.dumps(obj, separators=(", ", ": "), allow_nan=False)


def serialize_shapes(doc):
    """doc -> file bytes. One record per line: readable, diffable, and far
    smaller than indent=2 for 400 rings. allow_nan=False makes a NaN anywhere
    fail the SAVE (loudly, ValueError) instead of producing a file that the
    browser's JSON.parse rejects (Python's json.load would accept it)."""
    obstacles = doc.get("obstacles") or []
    facades = doc.get("facades") or []
    lines = ['{"version": 2,']
    if obstacles:
        lines.append(' "obstacles": [')
        lines.extend("  " + _dump(ob) + ("," if i < len(obstacles) - 1 else "")
                     for i, ob in enumerate(obstacles))
        lines.append(' ],')
    else:
        lines.append(' "obstacles": [],')
    lines.append(' "geofence": ' + _dump(doc.get("geofence")) + ',')
    if facades:
        lines.append(' "facades": [')
        lines.extend("  " + _dump(fa) + ("," if i < len(facades) - 1 else "")
                     for i, fa in enumerate(facades))
        lines.append(' ],')
    else:
        lines.append(' "facades": [],')
    if doc.get("next_id"):
        lines.append(' "next_id": %d,' % int(doc["next_id"]))
    surveys = doc.get("surveys") or []
    lines.append(' "surveys": ' + _dump(_clean_json(surveys[-MAX_SURVEYS:])))
    lines.append('}')
    return ("\n".join(lines) + "\n").encode("utf-8")


def read_file_bytes(path, retries=20, delay_s=0.025):
    """Whole-file read with a short retry on Windows sharing violations
    (a writer's os.replace in flight). Raises FileNotFoundError / OSError."""
    for attempt in range(retries):
        try:
            with open(path, "rb") as f:
                return f.read()
        except FileNotFoundError:
            raise
        except PermissionError:
            if attempt == retries - 1:
                raise
            time.sleep(delay_s)


def _replace_with_retry(src, dst, retries, delay_s):
    # On Windows, os.replace onto a file another process has open (CPython
    # opens without FILE_SHARE_DELETE) raises PermissionError. Readers hold
    # the file for milliseconds, so a short retry always gets through.
    for attempt in range(retries):
        try:
            os.replace(src, dst)
            return
        except PermissionError:
            if attempt == retries - 1:
                raise
            time.sleep(delay_s)


def write_bytes_atomic(path, data, backup=True, retries=40, delay_s=0.025):
    """Durably replace `path` with `data`; returns shapes_sha(data). RAISES
    OSError on failure (callers that must not raise wrap it, see save_shapes).

    Per-process/thread temp name (two writers can never interleave one temp
    file), fsync before the rename (a power cut cannot leave a zero-filled
    file - which would lose the geofence), the previous content kept as
    `<path>.bak`, and the Windows sharing-violation retry above."""
    tmp = "%s.tmp-%d-%d" % (path, os.getpid(), threading.get_ident())
    try:
        with open(tmp, "wb") as f:
            f.write(data)
            f.flush()
            os.fsync(f.fileno())
        if backup:
            try:
                prev = read_file_bytes(path)
            except OSError:
                prev = None
            if prev is not None and prev != data:
                btmp = tmp + ".bak"
                try:
                    with open(btmp, "wb") as f:
                        f.write(prev)
                        f.flush()
                        os.fsync(f.fileno())
                    _replace_with_retry(btmp, path + ".bak", retries, delay_s)
                except OSError:
                    try:
                        os.remove(btmp)
                    except OSError:
                        pass          # the backup is best-effort
        _replace_with_retry(tmp, path, retries, delay_s)
    except BaseException:
        try:
            os.remove(tmp)
        except OSError:
            pass
        raise
    return shapes_sha(data)


def load_shapes_doc(path):
    """(doc, sha) from `path`. A missing file is an empty doc with sha None.
    RAISES ShapesError (corrupt) / OSError (unreadable) - the strict entry
    point used by shapes_sync."""
    try:
        data = read_file_bytes(path)
    except FileNotFoundError:
        return empty_shapes_doc(), None
    return parse_shapes(data), shapes_sha(data)


# ---- legacy wrappers (contracts unchanged: clip_scene_plane, clip_replay) ----

def load_shapes(path):
    """Load (obstacles, geofence) from `path`. Missing or corrupt file is not
    fatal - returns ([], None) with a warning so startup never breaks on it.
    (The flight controller does NOT use this any more: shapes_sync.ShapesReader
    keeps its previous snapshot on a corrupt file instead.)"""
    try:
        doc, _ = load_shapes_doc(path)
    except (OSError, ShapesError) as e:
        print("WARNING: could not load shapes file %s: %s - starting with no "
              "obstacles/geofence" % (path, e))
        return [], None
    return doc["obstacles"], doc["geofence"]


def load_facades(path):
    """Load the inspection-wall list from `path` (a v2 key, absent in v1
    files). Corrupt entries are skipped individually rather than costing the
    list."""
    try:
        data = read_file_bytes(path)
    except FileNotFoundError:
        return []
    except OSError as e:
        print("WARNING: could not load facades from %s: %s" % (path, e))
        return []
    try:
        raw = json.loads(data.decode("utf-8-sig"))
    except (UnicodeDecodeError, ValueError) as e:
        print("WARNING: could not load facades from %s: %s" % (path, e))
        return []
    if not isinstance(raw, dict):
        return []
    return _parse_facades(raw.get("facades"))


def save_shapes(path, obstacles, geofence, facades=None, next_id=None,
                surveys=None):
    """Persist the shapes; returns the sha of the bytes written, or None on
    failure (warning printed - the historical non-raising contract).

    `facades=None` means "leave whatever is on disk alone" - a read-modify-
    write that lets a caller which knows nothing about facades save an
    obstacle edit without erasing them. Pass [] to clear them explicitly.
    `next_id`/`surveys` = None likewise preserve what is on disk."""
    disk = None
    if facades is None or next_id is None or surveys is None:
        try:
            disk, _ = load_shapes_doc(path)
        except (OSError, ShapesError):
            disk = empty_shapes_doc()
    doc = {"obstacles": obstacles, "geofence": geofence,
           "facades": facades if facades is not None else disk["facades"],
           "next_id": next_id if next_id is not None else disk["next_id"],
           "surveys": surveys if surveys is not None else disk["surveys"]}
    try:
        return write_bytes_atomic(path, serialize_shapes(doc))
    except (OSError, ValueError) as e:
        print("WARNING: could not save shapes file %s: %s" % (path, e))
        return None


def obstacles_near(obstacles, lat_min, lat_max, lon_min, lon_max, margin_m):
    """The obstacles whose stored bbox comes within `margin_m` of the given
    lat/lon box (normally the swarm's fixes). EXACT for avoidance when
    margin_m >= r0_obs: an obstacle exerts zero force beyond r0_obs of its
    ring, and the ring lies inside its bbox. Cheap - four comparisons per
    obstacle, no lat/lon->metres conversion - which is what lets the
    controller carry hundreds of auto obstacles at no per-tick cost.
    Never use this on the geofence."""
    dlat = margin_m / EARTH_M_PER_DEG
    cos_lat = max(0.01, math.cos(math.radians(0.5 * (lat_min + lat_max))))
    dlon = margin_m / (EARTH_M_PER_DEG * cos_lat)
    la0, la1 = lat_min - dlat, lat_max + dlat
    lo0, lo1 = lon_min - dlon, lon_max + dlon
    return [ob for ob in obstacles
            if ob["lat_max"] >= la0 and ob["lat_min"] <= la1
            and ob["lon_max"] >= lo0 and ob["lon_min"] <= lo1]


# ---------- self-check ----------

def _selftest():
    """Synthetic checks: no drones, no GUI, no network.

    Covers the polygon β-agent force (outside/inside/concave/range), the
    shapes.json v2 schema, and — most importantly — that a v2 file stays
    readable by a pre-v2 loader. Then the stick shields, the avoidance
    ellipses, and the force law ported from the sim: the unsquared obstacle
    gate, the velocity match (c2_beta), the ceilings, the proximity, the
    close-range damper, the hollow core and its radius filter, ending with
    numbers taken from the sim's own replica (swarm_replica.py) so the port
    cannot drift from it.
    """
    import shutil
    import tempfile

    ok = [True]

    def check(name, cond, detail=""):
        print("  {:<52} {}{}".format(name, "PASS" if cond else "FAIL",
                                     "" if cond else "  <- " + str(detail)))
        if not cond:
            ok[0] = False

    # ---- polygon force -------------------------------------------------
    av = ObstacleAvoidance()            # d_obs 5 m, r0_obs 6 m, c_obs 4.3
    square = [(0.0, 0.0), (0.0, 20.0), (20.0, 20.0), (20.0, 0.0)]   # (n, e)

    fn, fe = av.poly_force((10.0, 23.0), (0.0, 0.0), square)
    check("outside: pushed away from the near edge (+E)",
          fe > 0.1 and abs(fn) < 1e-6, (fn, fe))

    fn, fe = av.poly_force((10.0, 18.0), (0.0, 0.0), square)
    check("inside: ejected out through the near edge (+E)",
          fe > 0.1 and abs(fn) < 1e-6, (fn, fe))

    far = av.poly_force((10.0, 28.0), (0.0, 0.0), square)
    check("beyond r0_obs: exactly zero", far == (0.0, 0.0), far)

    # The bbox pre-reject must not change any answer, only skip work: every
    # point inside detection range still reports a force.
    ring_hits = [av.poly_force((10.0, 20.0 + d), (0.0, 0.0), square)
                 for d in (1.0, 2.0, 3.0, 4.0)]
    check("in-range ring: bbox guard skips nothing",
          all(f[1] > 0.0 for f in ring_hits), ring_hits)

    # Concave L: n in [0,10] over e in [0,30], plus n in [10,30] over e in [0,10].
    ell = [(0.0, 0.0), (0.0, 30.0), (10.0, 30.0),
           (10.0, 10.0), (30.0, 10.0), (30.0, 0.0)]
    check("concave: notch point reads as OUTSIDE",
          not point_in_polygon(12.0, 15.0, ell))
    fn, fe = av.poly_force((12.0, 15.0), (0.0, 0.0), ell)
    check("concave: reflex corner repels away (+N)",
          fn > 0.1 and abs(fe) < 1e-6, (fn, fe))
    fn, fe = av.poly_force((3.0, 25.0), (0.0, 0.0), ell)
    check("concave: interior point ejects to nearest edge (-N)",
          fn < -0.1 and abs(fe) < 1e-6, (fn, fe))

    # A polygon must never be fed to both paths — this is what that would cost.
    once = av.GetObstacleForce((10.0, 23.0), (0.0, 0.0), [], polys_ne=[square])
    twice = av.GetObstacleForce((10.0, 23.0), (0.0, 0.0),
                                [(0.0, 20.0, 0.0, 20.0)], polys_ne=[square])
    check("rect+poly double-count is real (partition by kind!)",
          abs(twice[1] - 2.0 * once[1]) < 1e-9, (once, twice))

    # ---- validation ----------------------------------------------------
    lat0, lon0 = 46.5197, 6.5665
    dlat = lambda m: m / EARTH_M_PER_DEG
    dlon = lambda m: m / (EARTH_M_PER_DEG * math.cos(math.radians(lat0)))
    ring = [[lat0, lon0], [lat0, lon0 + dlon(40)],
            [lat0 + dlat(20), lon0 + dlon(40)], [lat0 + dlat(20), lon0]]

    ob = normalize_polygon_obstacle(ring, "ME D", "osm:way/407504253")
    check("polygon normalizes", ob is not None)
    check("bbox invariant holds",
          ob is not None
          and abs(ob["lat_min"] - lat0) < 1e-12
          and abs(ob["lat_max"] - (lat0 + dlat(20))) < 1e-12
          and abs(ob["lon_min"] - lon0) < 1e-12
          and abs(ob["lon_max"] - (lon0 + dlon(40))) < 1e-12, ob)
    check("label/source kept", ob.get("label") == "ME D"
          and ob.get("source") == "osm:way/407504253")

    closed = normalize_polygon_obstacle(ring + [list(ring[0])])
    check("OSM closing vertex dropped",
          closed is not None and len(closed["vertices"]) == 4,
          closed and len(closed["vertices"]))

    check("degenerate ring rejected",
          normalize_polygon_obstacle([[lat0, lon0]] * 3) is None)
    check("too many vertices rejected",
          normalize_polygon_obstacle(
              [[lat0 + dlat(i), lon0 + dlon(i)]
               for i in range(MAX_POLY_VERTICES + 2)]) is None)
    check("non-finite vertex rejected",
          normalize_polygon_obstacle(
              [[lat0, lon0], [float("nan"), lon0], [lat0, lon0 + dlon(9)]])
          is None)

    check("facade validates", validate_facade(ring[0], ring[1]) is not None)
    check("zero-length facade rejected",
          validate_facade(ring[0], list(ring[0])) is None)

    # ---- persistence + version skew ------------------------------------
    tmpdir = tempfile.mkdtemp(prefix="olfati_selftest_")
    try:
        path = os.path.join(tmpdir, "shapes.json")
        rect = normalize_obstacle(lat0, lon0, lat0 + dlat(10), lon0 + dlon(10))
        rect["id"] = 1
        poly = dict(ob)
        poly["id"] = 2
        fence = [[lat0 - dlat(50), lon0 - dlon(50)],
                 [lat0 - dlat(50), lon0 + dlon(90)],
                 [lat0 + dlat(70), lon0 + dlon(90)]]
        facades = [{"id": 1, "obstacle_id": 2,
                    "p1": ring[0], "p2": ring[1], "label": "ME D south"}]
        save_shapes(path, [rect, poly], fence, facades)

        obs2, fence2 = load_shapes(path)
        check("v2 round-trip: both obstacles", len(obs2) == 2, obs2)
        check("v2 round-trip: ring survives",
              obs2[1].get("kind") == "poly" and len(obs2[1]["vertices"]) == 4)
        check("v2 round-trip: geofence survives",
              fence2 is not None and len(fence2) == 3)
        check("v2 round-trip: facade survives", len(load_facades(path)) == 1)

        # A three-argument save (any pre-v2 call site) must not erase facades.
        save_shapes(path, [rect, poly], fence)
        check("3-arg save preserves facades", len(load_facades(path)) == 1)
        save_shapes(path, [rect, poly], fence, [])
        check("facades=[] clears explicitly", load_facades(path) == [])

        # THE regression guard. The pre-v2 loader raised on a missing bbox key
        # and its caller swallowed that into ([], None) — losing every obstacle
        # AND the geofence, which is a hard flight failsafe. A polygon obstacle
        # carries a bbox precisely so this cannot happen.
        def load_shapes_pre_v2(p):
            with open(p, "r", encoding="utf-8") as fh:
                data = json.load(fh)
            out = []
            for o in data.get("obstacles") or []:
                out.append({
                    "id": int(o["id"]),
                    "lat_min": float(o["lat_min"]), "lat_max": float(o["lat_max"]),
                    "lon_min": float(o["lon_min"]), "lon_max": float(o["lon_max"]),
                })
            f = data.get("geofence")
            if f is not None:
                f = [[float(v[0]), float(v[1])] for v in f]
            return out, f

        try:
            old_obs, old_fence = load_shapes_pre_v2(path)
            skew = (len(old_obs) == 2 and old_fence is not None
                    and len(old_fence) == 3)
            detail = (len(old_obs), old_fence and len(old_fence))
        except Exception as e:          # noqa: BLE001 - that IS the failure
            skew, detail = False, "pre-v2 loader raised: %r" % (e,)
        check("VERSION SKEW: pre-v2 reader keeps obstacles + fence",
              skew, detail)

        # And the bbox it falls back to must CONTAIN the footprint, never clip it.
        contains = all(old_obs[1]["lat_min"] <= v[0] <= old_obs[1]["lat_max"]
                       and old_obs[1]["lon_min"] <= v[1] <= old_obs[1]["lon_max"]
                       for v in poly["vertices"])
        check("VERSION SKEW: fallback bbox contains the ring", contains)

        # A v1 file must still load unchanged.
        v1 = os.path.join(tmpdir, "v1.json")
        with open(v1, "w", encoding="utf-8") as fh:
            json.dump({"version": 1, "obstacles": [rect], "geofence": fence}, fh)
        obs1, f1 = load_shapes(v1)
        check("v1 file still loads", len(obs1) == 1 and f1 is not None
              and load_facades(v1) == [])

        # A corrupt ring degrades to its rectangle instead of losing the file.
        bad = os.path.join(tmpdir, "bad.json")
        broken = dict(poly)
        broken["vertices"] = [[lat0, lon0]]        # too few to be a ring
        with open(bad, "w", encoding="utf-8") as fh:
            json.dump({"version": 2, "obstacles": [broken],
                       "geofence": fence}, fh)
        obs3, f3 = load_shapes(bad)
        check("corrupt ring degrades to its bbox rect",
              len(obs3) == 1 and "vertices" not in obs3[0] and f3 is not None,
              obs3)

        # ---- metadata whitelist (auto-obstacle map) --------------------
        meta = {"origin": "auto", "class": "building", "height_m": 21.4,
                "top_amsl_m": 431.25, "ground_amsl_m": 409.8,
                "height_source": "lidar", "egids": [1234, "5678", "x"],
                "survey": "s1", "lidar_year": 2023, "buffer_m": 0.5,
                "parts": 3, "bogus_key": "dropped"}
        auto = normalize_polygon_obstacle(ring, "Block of 3", "av+lidar", meta)
        auto["id"] = 3
        survey = {"id": "s1", "area": [[lat0, lon0]], "params": {"gap": 2.0},
                  "bad": float("nan")}
        sha_w = save_shapes(path, [rect, poly, auto], fence, [], next_id=7,
                            surveys=[survey])
        doc, sha_r = load_shapes_doc(path)
        a3 = doc["obstacles"][2]
        check("metadata round-trips",
              a3.get("height_m") == 21.4 and a3.get("origin") == "auto"
              and a3.get("egids") == [1234, 5678]
              and a3.get("lidar_year") == 2023, a3)
        check("unknown metadata key dropped", "bogus_key" not in a3)
        check("next_id + surveys round-trip",
              doc["next_id"] == 7 and doc["surveys"][0]["id"] == "s1"
              and "bad" not in doc["surveys"][0], doc["surveys"])
        with open(path, "rb") as fh:
            disk_bytes = fh.read()
        check("save returns the sha of the exact file bytes",
              sha_w is not None and sha_w == sha_r == shapes_sha(disk_bytes),
              (sha_w, sha_r))

        bad_meta = dict(auto)
        bad_meta.update({"height_m": "tall", "top_amsl_m": float("inf"),
                         "origin": "alien"})
        cleaned = clean_obstacle_meta(bad_meta)
        check("bad metadata value drops only its own key",
              "height_m" not in cleaned and "top_amsl_m" not in cleaned
              and "origin" not in cleaned
              and cleaned.get("ground_amsl_m") == 409.8, cleaned)

        try:
            old_obs, old_fence = load_shapes_pre_v2(path)
            ok_skew = len(old_obs) == 3 and old_fence is not None
            detail = len(old_obs)
        except Exception as e:          # noqa: BLE001 - that IS the failure
            ok_skew, detail = False, "pre-v2 loader raised: %r" % (e,)
        check("VERSION SKEW: pre-v2 reader reads a metadata-rich file",
              ok_skew, detail)

        named = normalize_obstacle(lat0, lon0, lat0 + dlat(5), lon0 + dlon(5),
                                   label="crane", source="manual")
        named["id"] = 9
        save_shapes(path, [named], None, [])
        check("rect label/source survive a reload",
              load_shapes(path)[0][0].get("label") == "crane")

        # NaN must fail the SAVE, leaving the previous file intact.
        before = read_file_bytes(path)
        nan_fence = [[lat0, lon0], [float("nan"), lon0], [lat0, lon0 + 1e-3]]
        res = save_shapes(path, [named], nan_fence, [])
        check("NaN refused at save, file untouched",
              res is None and read_file_bytes(path) == before)

        # Strict parse vs. the lenient legacy wrapper.
        try:
            parse_shapes(b'{"obstacles": [{"id": 1, "lat_min": 1}]}')
            strict = False
        except ShapesError:
            strict = True
        check("parse_shapes raises on a record without a bbox", strict)
        junk = os.path.join(tmpdir, "junk.json")
        with open(junk, "wb") as fh:
            fh.write(b"{not json")
        check("load_shapes wrapper keeps its ([], None) contract",
              load_shapes(junk) == ([], None))

        # A save must get through while another process/thread has the file
        # open (Windows sharing violation on os.replace -> retried).
        import threading as _th
        opened = _th.Event()

        def hold_open():
            with open(path, "rb"):
                opened.set()
                time.sleep(0.2)
        holder = _th.Thread(target=hold_open)
        holder.start()
        opened.wait(2.0)
        res = save_shapes(path, [rect], None, [])
        holder.join()
        check("save succeeds while a reader holds the file",
              res is not None and len(load_shapes(path)[0]) == 1, res)
        check("previous content kept as .bak",
              os.path.isfile(path + ".bak"))
        check("no temp files left behind",
              not [f for f in os.listdir(tmpdir) if ".tmp-" in f],
              os.listdir(tmpdir))
    finally:
        shutil.rmtree(tmpdir, ignore_errors=True)

    # ---- bbox prefilter is exact for avoidance ------------------------
    import random
    rng = random.Random(7)
    avf = ObstacleAvoidance()
    r0_m = avf.r0_obs * avf.scale
    obstacles = []
    for k in range(120):
        cn, ce = rng.uniform(-300, 300), rng.uniform(-300, 300)
        w, h = rng.uniform(4, 40), rng.uniform(4, 40)
        ringk = [[lat0 + dlat(cn), lon0 + dlon(ce)],
                 [lat0 + dlat(cn), lon0 + dlon(ce + w)],
                 [lat0 + dlat(cn + h), lon0 + dlon(ce + w)],
                 [lat0 + dlat(cn + h), lon0 + dlon(ce)]]
        o = normalize_polygon_obstacle(ringk)
        o["id"] = k + 1
        obstacles.append(o)
    worst = 0.0
    for _ in range(300):
        dn, de = rng.uniform(-320, 320), rng.uniform(-320, 320)
        dlat_d, dlon_d = lat0 + dlat(dn), lon0 + dlon(de)
        near = obstacles_near(obstacles, dlat_d, dlat_d, dlon_d, dlon_d,
                              r0_m + 1.0)
        f_all = avf.GetObstacleForce(
            (0.0, 0.0), (0.0, 0.0), [],
            polys_ne=[polygon_to_ne(o["vertices"], dlat_d, dlon_d)
                      for o in obstacles])
        f_near = avf.GetObstacleForce(
            (0.0, 0.0), (0.0, 0.0), [],
            polys_ne=[polygon_to_ne(o["vertices"], dlat_d, dlon_d)
                      for o in near])
        worst = max(worst, abs(f_all[0] - f_near[0]), abs(f_all[1] - f_near[1]))
    check("obstacles_near: forces identical with/without the filter",
          worst == 0.0, worst)

    # ---- stick shields ------------------------------------------------
    avs = ObstacleAvoidance(d_shield_m=10.0)
    wall = (20.0, 30.0, -50.0, 50.0)            # rect north of the origin
    near_ = lambda a, b: abs(a - b) < 1e-9      # noqa: E731
    fr = avs.shield_frames((15.0, 0.0), [wall])
    check("shield: one frame for a wall 5 m ahead, pointing away",
          len(fr) == 1 and near_(fr[0][1], -1.0) and 0 < fr[0][0] < 1, fr)
    vn, ve = remove_inward(3.0, 2.0, fr)
    check("shield: inward stick reduced, tangential untouched",
          0.0 <= vn < 3.0 and near_(ve, 2.0), (vn, ve))
    vn, ve = remove_inward(-3.0, 0.0, fr)
    check("shield: stick AWAY from the wall untouched",
          near_(vn, -3.0) and near_(ve, 0.0), (vn, ve))
    vn, ve = remove_inward(3.0, 0.0, avs.shield_frames((19.5, 0.0), [wall]))
    check("shield: inward stick fully removed at the surface",
          abs(vn) < 1e-9, vn)
    check("shield: nothing beyond d_shield",
          avs.shield_frames((9.0, 0.0), [wall]) == [])
    check("shield: off at d_shield 0",
          ObstacleAvoidance().shield_frames((19.5, 0.0), [wall]) == [])
    # Inside the rect, 2 m from its south edge: the way out is south.
    fr = avs.shield_frames((22.0, 0.0), [wall])
    check("shield: inside an obstacle, stick deeper in is removed",
          len(fr) == 1 and fr[0][0] == 1.0
          and abs(remove_inward(3.0, 0.0, fr)[0]) < 1e-9
          and near_(remove_inward(-3.0, 0.0, fr)[0], -3.0), fr)
    fr = avs.shield_frames((-5.0, 10.0), [], polys_ne=[square])
    check("shield: polygon footprint gets a frame",
          len(fr) == 1 and near_(fr[0][1], -1.0)
          and remove_inward(3.0, 0.0, fr)[0] < 3.0, fr)
    fence_sq = [(-50.0, -50.0), (-50.0, 50.0), (50.0, 50.0), (50.0, -50.0)]
    fr = avs.shield_frames((47.0, 0.0), [], fence_ne=fence_sq)
    check("shield: geofence frame points inward",
          len(fr) == 1 and near_(fr[0][1], -1.0)
          and remove_inward(3.0, 0.0, fr)[0] < 3.0
          and near_(remove_inward(-3.0, 0.0, fr)[0], -3.0), fr)
    check("shield: nothing outside the geofence (breach is the caller's)",
          avs.shield_frames((60.0, 0.0), [], fence_ne=fence_sq) == [])
    # Neighbour shield: a stationary neighbour 5 m ahead, gap 4, decel 1.5
    # allows sqrt(2*1.5*1) = 1.73 m/s toward it.
    vn, ve = neighbour_shield(3.0, 0.0, (0.0, 0.0),
                              [((5.0, 0.0), (0.0, 0.0))], 1.5, 4.0)
    check("neighbour shield: closing speed capped",
          near_(vn, math.sqrt(3.0)) and near_(ve, 0.0), (vn, ve))
    vn, ve = neighbour_shield(3.0, 0.0, (0.0, 0.0),
                              [((5.0, 0.0), (3.0, 0.0))], 1.5, 4.0)
    check("neighbour shield: a pair flying together is untouched",
          near_(vn, 3.0), vn)
    vn, ve = neighbour_shield(3.0, 0.0, (0.0, 0.0),
                              [((3.0, 0.0), (-2.0, 0.0))], 1.5, 4.0)
    check("neighbour shield: never reversed (inside the gap, closing)",
          near_(vn, 0.0), vn)
    vn, ve = neighbour_shield(-3.0, 1.0, (0.0, 0.0),
                              [((3.0, 0.0), (0.0, 0.0))], 1.5, 4.0)
    check("neighbour shield: away and sideways untouched",
          near_(vn, -3.0) and near_(ve, 1.0), (vn, ve))
    vn, ve = neighbour_shield(3.0, 0.0, (0.0, 0.0),
                              [((3.0, 0.0), (0.0, 0.0))], 1.5, 0.0)
    check("neighbour shield: off at gap 0", near_(vn, 3.0), vn)
    # A neighbour ahead-left: cutting the part toward it must not lengthen
    # the command, nor hand back stick the wall shield removed.
    fr = avs.shield_frames((15.0, 0.0), [wall])
    sn, se = remove_inward(3.0, 0.0, fr)
    vn, ve = neighbour_shield(sn, se, (15.0, 0.0),
                              [((14.0, -4.0), (0.0, 0.0))], 1.5, 4.0, fr)
    check("neighbour shield: never lengthens, never undoes the wall shield",
          math.hypot(vn, ve) <= math.hypot(sn, se) + 1e-9 and vn <= sn + 1e-9,
          (sn, se, vn, ve))

    # ---- avoidance ellipses (sim S10) ----------------------------------
    def ring_rect(n0, n1, e0, e1):
        return [(n0, e0), (n0, e1), (n1, e1), (n1, e0)]

    def contains(ell, ring):
        return all(point_in_ellipse(v, ell) or abs(
            ((v[0] - ell[0]) * ell[2] + (v[1] - ell[1]) * ell[3]) ** 2
            / ell[4] ** 2 + ((v[1] - ell[1]) * ell[2]
                             - (v[0] - ell[0]) * ell[3]) ** 2 / ell[5] ** 2
            - 1.0) < 1e-6 for v in ring)

    sq8 = ring_rect(22.0, 30.0, -4.0, 4.0)
    e_sq = ellipse_fit(sq8, 1.5)
    check("ellipse: a square is its enclosing circle",
          abs(e_sq[4] - e_sq[5]) < 1e-9 and abs(e_sq[4] - math.sqrt(32)) < 1e-6
          and abs(e_sq[0] - 26.0) < 1e-6 and abs(e_sq[1]) < 1e-6, e_sq)
    bar = ring_rect(22.0, 28.0, -7.5, 7.5)            # 6 x 15, across north
    e_bar = ellipse_fit(bar, 1.5)
    check("ellipse: a bar's major axis runs along it, aspect at the cap",
          abs(abs(e_bar[3]) - 1.0) < 1e-6
          and abs(e_bar[4] / e_bar[5] - 1.5) < 1e-6, e_bar)
    lshape = [(0.0, 0.0), (0.0, 30.0), (8.0, 30.0), (8.0, 8.0), (30.0, 8.0),
              (30.0, 0.0)]
    rng2 = random.Random(11)
    blobs = [[(rng2.uniform(-20, 20), rng2.uniform(-9, 9)) for _ in range(9)]
             for _ in range(20)]
    check("ellipse: always contains its footprint",
          all(contains(ellipse_fit(r, c), r)
              for r in [sq8, bar, lshape] + blobs for c in (1.0, 1.5, 2.0)))
    fr = ellipse_frame((15.0, 0.0), e_bar)
    check("ellipse frame: on the axis, the normal is the axis",
          fr and abs(fr[0] + 1.0) < 1e-6 and abs(fr[1]) < 1e-6
          and not fr[3], fr)
    fr = ellipse_frame((17.0, 3.0), e_bar)
    check("ellipse frame: off the axis, the normal tilts away from it",
          fr and fr[0] < 0 and fr[1] > 0.1, fr)
    fr_flat = avs.shield_frames((17.0, 3.0), [(22.0, 28.0, -7.5, 7.5)])
    fr_ell = avs.shield_frames((17.0, 3.0), [], ells_ne=[e_bar])
    vf = remove_inward(3.0, 0.0, fr_flat)
    ve_ = remove_inward(3.0, 0.0, fr_ell)
    check("ellipse shield: the flat face leaves no sideways stick, the "
          "ellipse does (toward the drone's own side)",
          abs(vf[1]) < 1e-9 and ve_[1] > 0.2, (vf, ve_))
    inside_pt = (e_bar[0], e_bar[1] + 7.0)            # inside the bar's ellipse
    f = avs.GetObstacleForce(inside_pt, (0.0, 0.0), [], ells_ne=[e_bar])
    fr = avs.shield_frames(inside_pt, [], ells_ne=[e_bar])
    check("ellipse: inside, ejected outward at full strength, w = 1",
          f[1] > 5.0 and len(fr) == 1 and fr[0][0] == 1.0, (f, fr))
    check("ellipse: no force beyond r0_obs",
          avs.GetObstacleForce((0.0, 0.0), (0.0, 0.0), [],
                               ells_ne=[e_bar]) == (0.0, 0.0))
    # The gate: compact shapes get one, long walls and concave blocks don't.
    def ob_of(ring, oid):
        verts = [[lat0 + dlat(n_), lon0 + dlon(e_)] for n_, e_ in ring]
        o_ = normalize_polygon_obstacle(verts)
        o_["id"] = oid
        return o_
    wall60 = ring_rect(22.0, 37.0, -30.0, 30.0)
    big_l = [(0.0, 0.0), (0.0, 60.0), (12.0, 60.0), (12.0, 12.0),
             (60.0, 12.0), (60.0, 0.0)]
    got = {name: avoidance_ellipse(ob_of(r, i + 900))
           for i, (name, r) in enumerate((("square", sq8), ("bar", bar),
                                          ("wall", wall60), ("L", big_l)))}
    check("ellipse gate: square and bar get one, a 60 m wall and a big L "
          "block do not",
          got["square"] and got["bar"] and got["wall"] is None
          and got["L"] is None,
          {k: (v and v["excess_m"]) for k, v in got.items()})
    check("ellipse gate: max_excess 0 = footprints only",
          avoidance_ellipse(ob_of(sq8, 950), max_excess_m=0.0) is None)
    sq_ob = ob_of(sq8, 960)
    ell_ne = ellipse_to_ne(avoidance_ellipse(sq_ob), lat0, lon0)
    check("ellipse: lat/lon round trip lands where it was fitted",
          abs(ell_ne[0] - 26.0) < 0.05 and abs(ell_ne[1]) < 0.05, ell_ne)
    ring_ne = polygon_to_ne(ellipse_ring_latlon(avoidance_ellipse(sq_ob),
                                                n=16), lat0, lon0)
    check("ellipse: the drawn ring traces the ellipse",
          all(abs(math.hypot(p[0] - ell_ne[0], p[1] - ell_ne[1]) - ell_ne[4])
              < 0.05 for p in ring_ne), ring_ne[:2])

    # ---- obstacle gate: the UNSQUARED bump (sim fix, 2026-09-08) -------
    avg = ObstacleAvoidance()                   # d_obs 5 m, c_obs 4.3
    wall_n = (20.0, 30.0, -50.0, 50.0)          # rect, south face at n = 20
    close_ = lambda a, b, tol=1e-12: abs(a - b) <= tol      # noqa: E731

    def gate(r):                                # the bump the force law used
        return avg.GetObstacleRepulsion(r) / (sigma1(r - avg.d_obs) - 1.0)

    check("gate: 1 at contact, rho_h in between (not its square)",
          gate(0.0) == 1.0
          and close_(gate(0.25), 0.5 * (1.0 + math.cos(math.pi * 0.4 / 0.9)))
          and close_(gate(0.45), 0.03015368960704584)
          and gate(0.45) > 20.0 * avg.GetNeighbourWeight(0.45, avg.d_obs),
          (gate(0.0), gate(0.25), gate(0.45)))
    check("gate: repulsion values at 0, 2.5 and 4.5 m",
          close_(avg.GetObstacleRepulsion(0.0), -1.4472135954999579)
          and close_(avg.GetObstacleRepulsion(0.25), -0.7291498360050664)
          and close_(avg.GetObstacleRepulsion(0.45), -0.03165949300808752),
          [avg.GetObstacleRepulsion(r_) for r_ in (0.0, 0.25, 0.45)])
    check("gate: exactly 0 at d_obs and beyond (still inside r0_obs)",
          avg.GetObstacleRepulsion(avg.d_obs) == 0.0
          and avg.GetObstacleRepulsion(0.55) == 0.0
          and avg.rect_force((15.0, 0.0), (1.0, 1.0), wall_n) == (0.0, 0.0)
          and avg.rect_force((14.5, 0.0), (1.0, 1.0), wall_n) == (0.0, 0.0))
    pushes = [-avg.rect_force((20.0 - 0.05 * k, 0.0), (0.0, 0.0), wall_n)[0]
              for k in range(1, 100)]           # 0.05 .. 4.95 m off the face
    check("gate: push falls monotonically with distance, > 0 inside d_obs",
          all(p_ > 0.0 for p_ in pushes)
          and all(pushes[k] >= pushes[k + 1] for k in range(len(pushes) - 1))
          and close_(pushes[0], 4.3 * 1.4472135954999579, 0.05), pushes[:3])
    check("cohesion keeps the squared bump",
          close_(OlfatiSaber().GetNeighbourWeight(0.55, 1.0), 0.25))

    # ---- c2_beta = 0, max_obs = 0: the force is c_obs * rep exactly ----
    f = avg.GetObstacleForce((17.0, 0.0), (3.0, -2.0), [wall_n])
    check("defaults: one wall gives c_obs * phi_beta(r) exactly",
          f == (4.3 * avg.GetObstacleRepulsion(0.3), 0.0), f)
    e_sq0 = ellipse_fit([(22.0, -4.0), (22.0, 4.0), (30.0, 4.0), (30.0, -4.0)],
                        1.5)                     # circle, r = sqrt(32)
    e_bar0 = ellipse_fit([(22.0, -7.5), (22.0, 7.5), (28.0, 7.5),
                          (28.0, -7.5)], 1.5)
    fence50 = [(-50.0, -50.0), (-50.0, 50.0), (50.0, 50.0), (50.0, -50.0)]
    tri = [(-20.0, -5.0), (-20.0, 5.0), (-10.0, 0.0)]
    rngf = random.Random(3)
    exact = True
    same_as_sum = True
    vel_free = True
    hits = 0
    for _ in range(400):
        p_ = (rngf.uniform(-55, 55), rngf.uniform(-55, 55))
        v_ = (rngf.uniform(-6, 6), rngf.uniform(-6, 6))
        args = (p_, v_, [(-30.0, -22.0, 20.0, 31.0)], fence50, [tri],
                [e_bar0])
        rn = re_ = 0.0
        for o_n, o_e, r_, mu_ in avg.beta_frames(p_, *args[2:]):
            t_ = beta_agent_terms(o_n, o_e, r_, mu_, v_[0], v_[1], avg.d_obs)
            rn += t_[0]
            re_ += t_[1]
        f = avg.GetObstacleForce(*args)
        hits += 1 if f != (0.0, 0.0) else 0
        exact = exact and f == (4.3 * rn, 4.3 * re_)
        vel_free = vel_free and f == avg.GetObstacleForce(
            p_, (0.0, 0.0), *args[2:])
        parts = (avg.rect_force(p_, v_, args[2][0]),
                 avg.poly_force(p_, v_, tri), avg.ell_force(p_, v_, e_bar0),
                 avg.fence_force(p_, v_, fence50))
        same_as_sum = same_as_sum and (
            close_(f[0], sum(q[0] for q in parts), 1e-9)
            and close_(f[1], sum(q[1] for q in parts), 1e-9))
        same_as_sum = same_as_sum and f == avg.GetObstacleForceProx(*args)[:2]
    check("defaults: force == c_obs * sum(rep) exactly, on %d of 400 "
          "random points" % hits, exact and hits > 40)
    check("defaults: the velocity passed in changes nothing", vel_free)
    check("defaults: total == sum of the per-shape forces", same_as_sum)

    # ---- velocity match (c2_beta): only the normal velocity ------------
    avb = ObstacleAvoidance(c2_beta=1.6)
    p_w = (17.0, 0.0)                           # 3 m south of the wall
    w3 = beta_bump(0.3, 0.5)
    f0 = avb.GetObstacleForce(p_w, (0.0, 0.0), [wall_n])
    check("c2_beta: at rest it adds nothing",
          f0 == avg.GetObstacleForce(p_w, (0.0, 0.0), [wall_n]), f0)
    f = avb.GetObstacleForce(p_w, (0.0, 3.0), [wall_n])
    check("c2_beta: motion ALONG a flat wall is not opposed", f == f0, f)
    f = avb.GetObstacleForce(p_w, (2.0, 3.0), [wall_n])
    check("c2_beta: only the velocity INTO the wall is opposed",
          close_(f[0] - f0[0], -1.6 * w3 * 2.0) and f[1] == 0.0, (f, f0))
    f = avb.GetObstacleForce(p_w, (-2.0, 3.0), [wall_n])
    check("c2_beta: velocity AWAY from the wall is opposed as hard",
          close_(f[0] - f0[0], 1.6 * w3 * 2.0) and f[1] == 0.0, (f, f0))
    f0 = avb.GetObstacleForce(p_w, (0.0, 0.0), [], polys_ne=[
        [(20.0, -50.0), (20.0, 50.0), (30.0, 50.0), (30.0, -50.0)]])
    f = avb.GetObstacleForce(p_w, (2.0, 3.0), [], polys_ne=[
        [(20.0, -50.0), (20.0, 50.0), (30.0, 50.0), (30.0, -50.0)]])
    check("c2_beta: a footprint polygon's face behaves as the rectangle's",
          close_(f[0] - f0[0], -1.6 * w3 * 2.0) and close_(f[1], 0.0), f)
    f0 = avb.GetObstacleForce((47.0, 0.0), (0.0, 0.0), [], fence50)
    f = avb.GetObstacleForce((47.0, 0.0), (2.0, 3.0), [], fence50)
    check("c2_beta: at the geofence, only the velocity across the edge",
          f0[0] < -0.1 and close_(f[0] - f0[0], -1.6 * w3 * 2.0)
          and close_(f[1], 0.0), (f, f0))
    check("c2_beta: outside the geofence, still nothing",
          avb.GetObstacleForce((60.0, 0.0), (2.0, 3.0), [], fence50)
          == (0.0, 0.0))
    # Inside the wall rect, 2 m in from its south face: the way out is south.
    f0 = avb.GetObstacleForce((22.0, 0.0), (0.0, 0.0), [wall_n])
    f_in = avb.GetObstacleForce((22.0, 0.0), (2.0, 3.0), [wall_n])
    f_out = avb.GetObstacleForce((22.0, 0.0), (-2.0, 3.0), [wall_n])
    check("c2_beta: inside an obstacle, full weight along the way out, "
          "both ways; along the wall untouched",
          close_(f0[0], -4.3 * 1.4472135954999579)
          and close_(f_in[0] - f0[0], -3.2) and close_(f_out[0] - f0[0], 3.2)
          and f_in[1] == 0.0 and f_out[1] == 0.0, (f0, f_in, f_out))
    # On a circle the beta-agent keeps only mu = R / rho of the tangential
    # velocity, so (1 - mu) of it is opposed; a flat face has mu = 1.
    r_c = math.sqrt(32.0)
    p_c = (26.0 - r_c - 2.0, 0.0)               # 2 m south of the circle
    w2 = beta_bump(0.2, 0.5)
    f0 = avb.GetObstacleForce(p_c, (0.0, 0.0), [], ells_ne=[e_sq0])
    f = avb.GetObstacleForce(p_c, (0.0, 3.0), [], ells_ne=[e_sq0])
    check("c2_beta: on a circle, (1 - R/rho) of the tangential velocity",
          close_(f[0], f0[0], 1e-9)
          and close_(f[1], 1.6 * w2 * (r_c / (r_c + 2.0) - 1.0) * 3.0, 1e-9),
          (f, f0))
    rngm = random.Random(5)
    same4 = True
    mu_ok = True
    for _ in range(500):
        p_ = (rngm.uniform(10, 40), rngm.uniform(-15, 15))
        for ell_ in (e_sq0, e_bar0):
            fr4 = ellipse_frame(p_, ell_)
            fr5 = ellipse_frame_mu(p_, ell_)
            same4 = same4 and ((fr4 is None and fr5 is None)
                               or fr5[:4] == fr4)
            if fr5 is not None:
                mu_ok = mu_ok and (fr5[4] == 1.0 if fr5[3]
                                   else 0.0 < fr5[4] <= 1.0)
        fr5 = ellipse_frame_mu(p_, e_sq0)
        if fr5 is not None and not fr5[3]:
            rho_ = math.hypot(p_[0] - e_sq0[0], p_[1] - e_sq0[1])
            mu_ok = mu_ok and close_(fr5[4], r_c / rho_, 1e-9)
    check("ellipse_frame_mu: first four values are ellipse_frame's, bit "
          "for bit", same4)
    check("ellipse_frame_mu: mu is 1 inside, R/rho on a circle, in (0, 1]",
          mu_ok)

    # ---- the ceiling (max_obs) ----------------------------------------
    check("saturate: off at 0, 0.707 max at max, direction kept",
          smooth_saturate(3.0, 4.0, 0.0) == (3.0, 4.0)
          and close_(smooth_saturate(4.0, 0.0, 4.0)[0], 4.0 / math.sqrt(2.0))
          and close_(smooth_saturate(3.0, 4.0, 5.0)[0] * 4.0,
                     smooth_saturate(3.0, 4.0, 5.0)[1] * 3.0)
          and math.hypot(*smooth_saturate(3e6, -4e6, 4.0)) < 4.0)
    avm = ObstacleAvoidance(c2_beta=1.6, max_obs=4.0)
    avu = ObstacleAvoidance(c2_beta=1.6)
    rngs = random.Random(9)
    under = True
    formula = True
    peak = 0.0
    for _ in range(600):
        p_ = (rngs.uniform(-55, 55), rngs.uniform(-55, 55))
        v_ = (rngs.uniform(-9, 9), rngs.uniform(-9, 9))
        args = (p_, v_, [(-30.0, -22.0, 20.0, 31.0), wall_n], fence50,
                [tri], [e_bar0])
        fs = avm.GetObstacleForce(*args)
        fu = avu.GetObstacleForce(*args)
        mag = math.hypot(fu[0], fu[1])
        peak = max(peak, mag)
        under = under and math.hypot(fs[0], fs[1]) < 4.0
        k_ = math.sqrt(1.0 + mag * mag / 16.0)
        formula = formula and (close_(fs[0], fu[0] / k_)
                               and close_(fs[1], fu[1] / k_))
    check("max_obs: the summed force never reaches it (raw peak %.1f)"
          % peak, under and peak > 8.0)
    check("max_obs: it is f / sqrt(1 + |f|^2 / max^2) of the sum", formula)
    fs = avm.GetObstacleForce((15.05, 0.0), (0.0, 0.0), [wall_n])
    fu = avu.GetObstacleForce((15.05, 0.0), (0.0, 0.0), [wall_n])
    check("max_obs: ~identity for a small force",
          fu[0] < 0.0 and abs(fs[0] - fu[0]) < 1e-6 * abs(fu[0]), (fs, fu))

    # ---- proximity ----------------------------------------------------
    check("prox: 0 clear of everything",
          avg.GetObstacleForceProx((0.0, 0.0), (0.0, 0.0), [wall_n],
                                   fence50)[2] == 0.0)
    check("prox: the bump at 3 m from a wall",
          avg.GetObstacleForceProx(p_w, (0.0, 0.0), [wall_n])[2] == w3
          and close_(w3, 0.41317591116653485), w3)
    check("prox: 1 inside an obstacle",
          avg.GetObstacleForceProx((22.0, 0.0), (0.0, 0.0), [wall_n])[2]
          == 1.0)
    check("prox: the LARGEST over the frames, the geofence included",
          avg.GetObstacleForceProx((47.0, 48.0), (0.0, 0.0), [], fence50,
                                   [], [])[2] == beta_bump(0.2, 0.5)
          and avg.GetObstacleForceProx(
              (17.0, 0.0), (0.0, 0.0), [wall_n, (10.0, 15.0, -3.0, 3.0)])[2]
          == beta_bump(0.2, 0.5)
          and avg.GetObstacleForceProx(     # ... in either order
              (17.0, 0.0), (0.0, 0.0), [(10.0, 15.0, -3.0, 3.0), wall_n])[2]
          == beta_bump(0.2, 0.5))
    check("prox: not changed by the ceiling or the velocity match",
          avm.GetObstacleForceProx(p_w, (2.0, 3.0), [wall_n])[2] == w3)

    # ---- close-range damper -------------------------------------------
    a_pos, b_pos = (0.0, 0.0), (2.0, 0.0)
    a_vel, b_vel = (1.0, 0.5), (-1.0, 0.5)      # closing at 2 m/s
    f_a = close_damping(a_pos, a_vel, [(b_pos, b_vel)], 2.0, 3.0)
    f_b = close_damping(b_pos, b_vel, [(a_pos, a_vel)], 2.0, 3.0)
    check("damper: c_damp * bump * range rate, away from the neighbour",
          close_(f_a[0], 2.0 * beta_bump(2.0, 3.0) * -2.0) and f_a[1] == 0.0
          and f_a[0] < 0.0, f_a)
    check("damper: equal and opposite on the two drones of a pair",
          f_a[0] == -f_b[0] and f_a[1] == -f_b[1], (f_a, f_b))
    check("damper: zero when separating",
          close_damping(a_pos, b_vel, [(b_pos, a_vel)], 2.0, 3.0)
          == (0.0, 0.0))
    check("damper: zero for a pair moving together or sideways",
          close_damping(a_pos, a_vel, [(b_pos, a_vel)], 2.0, 3.0)
          == (0.0, 0.0)
          and close_damping(a_pos, (0.0, 4.0), [(b_pos, (0.0, -4.0))], 2.0,
                            3.0) == (0.0, 0.0))
    check("damper: zero at and beyond d_damp",
          close_damping(a_pos, a_vel, [((3.0, 0.0), b_vel)], 2.0, 3.0)
          == (0.0, 0.0)
          and close_damping(a_pos, a_vel, [((0.0, 7.0), (0.0, -9.0))], 2.0,
                            3.0) == (0.0, 0.0))
    check("damper: off at c_damp 0 or d_damp 0",
          close_damping(a_pos, a_vel, [(b_pos, b_vel)], 0.0, 3.0)
          == (0.0, 0.0)
          and close_damping(a_pos, a_vel, [(b_pos, b_vel)], 2.0, 0.0)
          == (0.0, 0.0))
    check("damper: a coincident neighbour is skipped, not a crash",
          close_damping(a_pos, a_vel, [(a_pos, b_vel)], 2.0, 3.0)
          == (0.0, 0.0))
    rngd = random.Random(13)
    never = True
    capped = True
    for _ in range(500):
        q_ = (rngd.uniform(-3, 3), rngd.uniform(-3, 3))
        v1 = (rngd.uniform(-6, 6), rngd.uniform(-6, 6))
        v2 = (rngd.uniform(-6, 6), rngd.uniform(-6, 6))
        f = close_damping(a_pos, v1, [(q_, v2)], 2.0, 3.0)
        d_ = math.hypot(q_[0], q_[1])
        along = (f[0] * q_[0] + f[1] * q_[1]) / d_
        cross_ = (f[0] * q_[1] - f[1] * q_[0]) / d_
        never = never and along <= 0.0 and abs(cross_) < 1e-9
        nbs = [((rngd.uniform(-3, 3), rngd.uniform(-3, 3)),
                (rngd.uniform(-9, 9), rngd.uniform(-9, 9)))
               for _k in range(5)]
        f = close_damping(a_pos, v1, nbs, 2.0, 3.0, 4.57)
        capped = capped and math.hypot(f[0], f[1]) < 4.57
    check("damper: never pulls toward a neighbour, never sideways", never)
    check("damper: the sum stays under max_damp", capped)
    # A neighbour coming at the drone from the south pushes it north, at a
    # wall the stick shield is holding it off.
    avd = ObstacleAvoidance(d_shield_m=10.0)
    nb_s = [((18.0, 0.0), (3.0, 0.0))]
    raw = close_damping((19.5, 0.0), (0.0, 0.0), nb_s, 2.0, 3.0)
    fr = avd.shield_frames((19.5, 0.0), [wall_n])
    at_wall = close_damping((19.5, 0.0), (0.0, 0.0), nb_s, 2.0, 3.0, 0.0, fr)
    fr5 = avd.shield_frames((15.0, 0.0), [wall_n])
    nb_5 = [((13.5, 0.0), (3.0, 0.0))]
    part = close_damping((15.0, 0.0), (0.0, 0.0), nb_5, 2.0, 3.0, 0.0, fr5)
    away = close_damping((19.5, 0.0), (0.0, 0.0), [((19.5, 1.5), (0.0, -3.0))],
                         2.0, 3.0, 0.0, fr)
    check("damper: its push INTO a wall is removed by the shield frames",
          raw[0] > 1.0 and abs(at_wall[0]) < 1e-9
          and close_(part[0], raw[0] * (1.0 - fr5[0][0])) and 0 < part[0],
          (raw, at_wall, part))
    check("damper: its push ALONG a wall is not",
          away[1] < -1.0 and away[0] == 0.0, away)

    # ---- hollow core ---------------------------------------------------
    cen0, rest = (0.0, 0.0), (0.0, 0.0)
    full = 1.5 * (1.0 - sigma1(-0.4))           # c_core at distance 0, so 4 m
    core = lambda pos, vel=rest, cv=rest, **kw: core_force(  # noqa: E731
        pos, vel, cen0, cv, 2.0, 4.0, 1.5, **kw)
    check("core: off at c_core 0 or radius 0 (centre not even read)",
          core_force((1.0, 0.0), rest, cen0, rest, 2.0, 4.0, 0.0)
          == (0.0, 0.0)
          and core_force((1.0, 0.0), rest, None, None, 0.0, 4.0, 1.5)
          == (0.0, 0.0))
    f = core((0.0, 3.0))                        # 1 m outside the radius
    check("core: pushes outward inside the standoff",
          f[0] == 0.0 and close_(f[1], 1.5 * beta_bump(0.1, 0.4)
                                 * (1.0 - sigma1(0.1 - 0.4))) and f[1] > 0.5,
          f)
    f = core((-0.6, -0.8))                      # inside the radius
    check("core: the full flat push anywhere inside the radius",
          close_(f[0], -0.6 * full) and close_(f[1], -0.8 * full)
          and close_(core((0.0, 2.0))[1], full), f)
    check("core: exactly zero at radius + standoff and beyond",
          core((0.0, 6.0)) == (0.0, 0.0) and core((30.0, -40.0)) == (0.0, 0.0)
          and core((0.0, 5.99))[1] > 0.0)
    f = core((0.0, 3.0))
    check("core: fades with obstacle proximity, gone at prox 1",
          close_(core((0.0, 3.0), prox=0.25)[1], 0.75 * f[1])
          and core((0.0, 3.0), prox=1.0) == (0.0, 0.0)
          and close_(core((0.0, 3.0), prox=7.0)[1], 0.0))
    f = core(cen0, fallback_dir=(3.0, -4.0))
    check("core: a drone on the centre leaves along its fallback",
          close_(f[0], 0.6 * full) and close_(f[1], -0.8 * full)
          and close_(core((5e-5, 0.0), fallback_dir=(0.0, 1.0))[1], full)
          and core(cen0, fallback_dir=(0.0, 0.0)) == (0.0, 0.0), f)
    # Velocity match, relative to the core's own velocity.
    f0 = core((0.0, 3.0), c2_core=1.6)
    cruise = (5.0, 2.0)
    check("core: uniform swarm motion is not opposed (relative form)",
          core((0.0, 3.0), cruise, cruise, c2_core=1.6) == f0
          and f0 == core((0.0, 3.0)), f0)
    f = core((0.0, 3.0), cruise, rest, c2_core=1.6)
    check("core: the static form (core_vel 0) does oppose it",
          abs(f[1] - f0[1]) > 0.5, (f, f0))
    wc = beta_bump(0.1, 0.4)
    f = core((0.0, 3.0), (5.0, 3.0), cruise, c2_core=1.6)   # 1 m/s outward
    check("core: radial motion relative to the swarm is opposed",
          close_(f[1] - f0[1], -1.6 * wc * 1.0), (f, f0))
    f = core((0.0, 3.0), (6.0, 2.0), cruise, c2_core=1.6)   # 1 m/s round it
    check("core: motion round the ring only by (1 - R/rho)",
          close_(f[1], f0[1]) and close_(f[0], 1.6 * wc * (2.0 / 3.0 - 1.0)),
          (f, f0))
    rngc = random.Random(17)
    capped = True
    for _ in range(300):
        f = core((rngc.uniform(-7, 7), rngc.uniform(-7, 7)),
                 (rngc.uniform(-9, 9), rngc.uniform(-9, 9)), c2_core=1.6,
                 max_core=2.0)
        capped = capped and math.hypot(f[0], f[1]) < 2.0
    check("core: stays under max_core", capped)

    # ---- core radius filter --------------------------------------------
    sq10 = [(10.0, 10.0), (10.0, -10.0), (-10.0, -10.0), (-10.0, 10.0)]
    vels = [(1.0, 0.0), (3.0, 0.0), (1.0, 2.0), (3.0, 2.0)]
    crf = CoreRadiusFilter(0.5, 2.0)
    rad, cen_, vm_ = crf.update(sq10, vels, 0.05)
    check("radius: seeded on the first update, no ramp",
          close_(rad, 0.5 * math.sqrt(200.0)), rad)
    check("radius: returns the centroid and the mean velocity",
          cen_ == (0.0, 0.0) and vm_ == (2.0, 1.0), (cen_, vm_))
    big = [(2.0 * n_ + 7.0, 2.0 * e_ - 3.0) for n_, e_ in sq10]
    rad2, cen_, _ = crf.update(big, vels, 0.05)
    check("radius: then first-order, time constant filter_time_s",
          close_(rad2, rad + (1.0 - math.exp(-0.025)) * rad)
          and cen_ == (7.0, -3.0), (rad, rad2))
    trace = [crf.update(big, vels, 0.05)[0] for _ in range(1200)]
    check("radius: converges on the new size without overshoot",
          close_(trace[-1], 2.0 * rad, 1e-6)
          and all(trace[k] <= trace[k + 1] <= 2.0 * rad + 1e-12
                  for k in range(len(trace) - 1)), trace[-1])
    check("radius: dt 0 changes nothing",
          crf.update(sq10, vels, 0.0)[0] == trace[-1])
    crf.reset()
    check("radius: reset() clears it, and the next update seeds again",
          crf.radius_m == 0.0
          and close_(crf.update(sq10, None, 0.05)[0], rad)
          and crf.update(sq10, None, 0.05)[2] == (0.0, 0.0))
    check("radius: filter time 0 follows at once",
          close_(CoreRadiusFilter(0.4, 0.0).update(big, vels, 0.05)[0],
                 0.4 * 2.0 * math.sqrt(200.0))
          and close_(CoreRadiusFilter(0.5, 0.0).update(sq10, vels, 0.05)[0],
                     rad))
    check("radius: the MEAN distance from the centroid, not the largest",
          CoreRadiusFilter(0.5, 0.0).update(
              [(3.0, 1.0), (-3.0, 1.0), (0.0, 1.0)], None, 0.05)
          == (1.0, (0.0, 1.0), (0.0, 0.0)))
    check("radius: one drone gives 0 (core off)",
          CoreRadiusFilter().update([(3.0, 4.0)], [(1.0, 1.0)], 0.05)
          == (0.0, (3.0, 4.0), (1.0, 1.0)))
    held = crf.radius_m
    nan_out = crf.update(sq10[:3] + [(float("nan"), 0.0)], vels, 0.05)
    check("radius: a non-finite input gives no core and cannot poison it",
          nan_out == (0.0, None, None) and crf.radius_m == held
          and close_(crf.update(sq10, vels, 0.05)[0], held))
    check("radius: an empty flock gives no core and resets",
          crf.update([], [], 0.05) == (0.0, None, None)
          and crf.radius_m == 0.0)

    # ---- golden numbers from the sim's replica -------------------------
    # swarm_replica.swarm_terms (vr_swarm_simulation, FORCE_LAW_COMMIT
    # 3a080e04) on this scene: d_obs 0.5, r0_obs 0.6, c_obs 4.3, c2_beta
    # 1.6, maxObstacleAccel 4, c_damp 2, d_damp 0.3, maxDampAccel 4.57,
    # d_shield 1, c_core 1.5, c2_core 1.6, coreStandoffRatio 0.5 at d_ref
    # 0.8, maxCoreAccel 2, core radius 2 m, scaleFactor 10. The replica is
    # (east, north); these are (north, east). They pin the port: a change
    # here is a change of the force law.
    g_pos = [(17.0, 1.0), (15.5, 2.5), (18.0, 9.0), (10.0, 0.0)]
    g_vel = [(2.0, 1.0), (3.0, -0.5), (-1.0, -2.0), (0.5, 0.5)]
    g_square = [(20.0, -5.0), (20.0, 5.0), (30.0, 5.0), (30.0, -5.0)]
    g_bar_ell = (25.0, 0.0, 0.0, 1.0, 1.5 * math.sqrt(34.0), math.sqrt(34.0))
    G_OBS_SQUARE = (
        (-2.611312803851357, 0.0),
        (-0.28018363969706905, 0.0),
        (-0.10002611599147859, 0.2000522319829572),
        (0.0, 0.0),
    )
    G_PROX_SQUARE = (0.41317591116653485, 0.03015368960704584,
                     0.0335689944906547, 0.0)
    G_DAMP_RAW = (
        (0.5983403183609318, -0.5983403183609318),
        (-0.5983403183609318, 0.5983403183609318),
        (0.0, 0.0),
        (0.0, 0.0),
    )
    G_DAMP = (
        (0.06882269745118241, -0.5883399254857808),
        (-0.5883399254857808, 0.5883399254857808),
        (0.0, 0.0),
        (0.0, 0.0),
    )
    G_CORE = (
        (0.5217883437246001, -1.0711883405086802),
        (0.08483726480698274, -0.14139544134497128),
        (0.0, 0.0),
        (0.0, 0.0),
    )
    g_ell_pos = [(17.0, 1.0), (19.0, 6.0), (25.0, 8.0), (30.0, -9.0)]
    G_OBS_BAR_ELLIPSE = (
        (-3.3039226358808187, 0.11536115492068194),
        (-3.2944497812774, 1.5939720593742461),
        (0.0, 3.6819960880051057),
        (1.6685445166868331, -1.865062128697283),
    )
    G_PROX_BAR_ELLIPSE = (0.6867353263433416, 0.8759993713183194, 1.0,
                          0.5983108523802377)
    G_CORE_ON_AXIS_STATIC = (
        (0.0, 0.0),
        (0.0, 0.0),
        (0.0, 0.0),
        (0.5091362372412739, 0.6788483163216982),
    )

    def worst_of(got, want):
        return max(abs(g_ - w_) for gr, wr in zip(got, want)
                   for g_, w_ in zip(gr, wr))

    avr = ObstacleAvoidance(d_obs_m=5.0, r0_obs_m=6.0, c_obs=4.3,
                            d_shield_m=10.0, c2_beta=1.6, max_obs=4.0)
    obs_p = [avr.GetObstacleForceProx(p_, v_, [], None, [g_square])
             for p_, v_ in zip(g_pos, g_vel)]
    obs_r = [avr.GetObstacleForceProx(p_, v_, [(20.0, 30.0, -5.0, 5.0)])
             for p_, v_ in zip(g_pos, g_vel)]
    gap = worst_of([o_[:2] for o_ in obs_p], G_OBS_SQUARE)
    check("golden: obstacle force at a footprint polygon",
          gap < 1e-9, gap)
    gap = worst_of([o_[:2] for o_ in obs_r], G_OBS_SQUARE)
    check("golden: the same footprint as a rectangle", gap < 1e-9, gap)
    gap = max(abs(o_[2] - w_) for o_, w_ in zip(obs_p, G_PROX_SQUARE))
    check("golden: obstacle proximity", gap < 1e-12, gap)
    obs_e = [avr.GetObstacleForceProx(p_, v_, [], None, [], [g_bar_ell])
             for p_, v_ in zip(g_ell_pos, g_vel)]
    gap = max(worst_of([o_[:2] for o_ in obs_e], G_OBS_BAR_ELLIPSE),
              max(abs(o_[2] - w_)
                  for o_, w_ in zip(obs_e, G_PROX_BAR_ELLIPSE)))
    check("golden: obstacle force and proximity at an ellipse "
          "(curved normal, mu, inside)", gap < 1e-9, gap)
    g_nb = [[(g_pos[j], g_vel[j]) for j in range(4) if j != i]
            for i in range(4)]
    gap = worst_of([close_damping(g_pos[i], g_vel[i], g_nb[i], 2.0, 3.0)
                    for i in range(4)], G_DAMP_RAW)
    check("golden: damper, raw", gap < 1e-9, gap)
    gap = worst_of([close_damping(
        g_pos[i], g_vel[i], g_nb[i], 2.0, 3.0, 4.57,
        avr.shield_frames(g_pos[i], [], None, [g_square]))
        for i in range(4)], G_DAMP)
    check("golden: damper, under its ceiling and the shield frames",
          gap < 1e-9, gap)
    g_rad, g_cen, g_vm = CoreRadiusFilter().update(g_pos, g_vel, 0.05)
    check("golden: the scene's centroid and mean velocity",
          g_cen == (15.125, 3.125) and g_vm == (1.125, -0.25), (g_cen, g_vm))
    gap = worst_of([core_force(g_pos[i], g_vel[i], g_cen, g_vm, 2.0,
                               0.5 * 0.8 * 10.0, 1.5, 1.6, 2.0, obs_p[i][2],
                               (0.6, 0.8)) for i in range(4)], G_CORE)
    check("golden: hollow core (relative velocity, prox fade, ceiling)",
          gap < 1e-9, gap)
    gap = worst_of([core_force(g_pos[i], g_vel[i], g_pos[3], (0.0, 0.0), 2.0,
                               4.0, 1.5, 1.6, 2.0, obs_p[i][2], (0.6, 0.8))
                    for i in range(4)], G_CORE_ON_AXIS_STATIC)
    check("golden: hollow core, a drone on the axis, static form",
          gap < 1e-9, gap)

    print("\n%s" % ("ALL PASS" if ok[0] else "FAILURES ABOVE"))
    return 0 if ok[0] else 1


if __name__ == "__main__":
    import sys
    print("olfati_saber self-check")
    sys.exit(_selftest())
