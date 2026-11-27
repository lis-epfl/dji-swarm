"""
Convex-hull heading control (GLOBAL_CONVEXHULL) for the flocking swarm
======================================================================
Port of the Unity VR sim's GLOBAL_CONVEXHULL attitude algorithm
(`AttitudeAlgorithm.cs::getYawRateFromGlobalConvexHull` + `ConvexHull.cs`
in vr_swarm_simulation) to the DJI swarm.

Each control tick the swarm's 2D positions (local north/east metres) are
reduced to their convex hull. A drone that is a hull vertex is a *boundary*
drone: its target heading is the interior-angle bisector at its vertex,
flipped to face outward, away from the swarm (or inward with
``point_inwards=True``). Interior drones get no target — the caller should
hold their current heading (yaw rate 0).

Kept from the Unity source (same defaults):
  - Boundary-flag debounce (BoundaryHysteresisTime, 0.5 s): a hull-membership
    reading must persist before the published flag flips, so the
    boundary-vs-interior decision doesn't chatter as a drone jitters across
    the hull edge.
  - Target-heading low-pass (TargetHeadingFilterTime, 0.3 s): circular,
    frame-rate-independent smoothing so drones don't chase every hull
    deformation during manoeuvres.
  - Momentary-dropout hold: while the debounced flag still says "boundary",
    a drone that briefly drops off the hull keeps servoing to its last
    hull-derived heading instead of free-drifting.
  - Unit-edge bisector with hull-centroid fallback for nearly-collinear
    vertices (ConvexHull.ComputeBisector).
  - Look-direction gap fill (AttitudeAlgorithm.UpdateLookGapShift, sim commit
    ff00af63), off unless update() is given `look_deg`. The outward rule
    leaves a blind spot straight ahead when the swarm splits round a
    building: the two front drones become sharp hull corners that face 40-50
    deg either side of the flight direction. The fill takes the two hull
    drones whose target headings are the circular neighbours of the look
    direction and turns each toward it by
    `s = clamp(d_near - coverage, 0, max_shift)`, d_near being the look
    direction's distance from the nearer of the two. Every other drone gets
    exactly 0. See ConvexHullHeading._look_gap_shift for the guards.

Deliberate differences from the Unity source:
  - Compass degrees ([-180, 180], 0 = north, + = clockwise/east) instead of
    radians, matching the PC-side telemetry and heading_hold_rate.
  - Emits target HEADINGS, not yaw rates. The caller converts each target
    through joystick_controller.heading_hold_rate so the DJI VS
    angular-velocity yaw channel keeps its single tuning knob (KP_YAW);
    Unity's YawCorrectionFactor plays that role there.
  - Hull membership is tracked by index instead of Unity's exact-float
    Vector2 `Contains` (which only works there because the very same values
    were inserted into the hull).
  - A drone missing from `positions` (lost GPS fix / dropped from the swarm
    snapshot) has its state reset, like AttitudeAlgorithm.Reset().
  - The gap fill's look direction is an argument (the sim reads the VR
    pilot's body yaw), and so are its two angles. The sim's other gates
    (vertical-plane mode, a camera pointing down, the algorithm selector) are
    the caller's: it passes `look_deg=None`.

Pure Python, no ds_wrapper import — testable on any Python.
"""

import math


def _wrap180(deg):
    """Wrap any heading/angle into [-180, 180]."""
    return ((deg + 180.0) % 360.0) - 180.0


def _normalize(vx, vy, eps=1e-9):
    """Unit vector, or None when the input is (near) zero length."""
    mag = math.hypot(vx, vy)
    if mag < eps:
        return None
    return vx / mag, vy / mag


def convex_hull_indices(points):
    """Andrew's monotone chain over a list of (x, y) tuples.

    Returns the indices of the hull vertices, ordered as a walk around the
    polygon. Collinear interior points and duplicates are excluded (strict
    turns only). 1 or 2 points are trivially their own hull.
    """
    n = len(points)
    if n <= 2:
        return list(range(n))

    order = sorted(range(n), key=lambda i: points[i])

    def cross(o, a, b):
        return ((points[a][0] - points[o][0]) * (points[b][1] - points[o][1])
                - (points[a][1] - points[o][1]) * (points[b][0] - points[o][0]))

    lower = []
    for i in order:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], i) <= 0:
            lower.pop()
        lower.append(i)
    upper = []
    for i in reversed(order):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], i) <= 0:
            upper.pop()
        upper.append(i)
    hull = lower[:-1] + upper[:-1]
    # All-coincident degenerate set collapses to a single vertex repeated;
    # dedupe defensively so bisector index arithmetic stays sane.
    return hull if len(hull) >= 1 else [order[0]]


def inward_bisector(hull_pts, k):
    """Interior-angle bisector (unit vector, pointing into the hull) at hull
    vertex ``k``. Port of ConvexHull.ComputeBisector with pointInwards=false
    semantics — i.e. this returns the INWARD direction; callers negate it to
    face outward.

    Nearly-collinear vertex (unit edges cancel): falls back to aiming at the
    hull centroid, which is always inward for a convex polygon. Returns None
    only when even that is degenerate (all points coincident).
    """
    count = len(hull_pts)
    px, py = hull_pts[k]
    nx, ny = hull_pts[(k + 1) % count]
    vx, vy = hull_pts[(k - 1) % count]

    e1 = _normalize(nx - px, ny - py)
    e2 = _normalize(vx - px, vy - py)
    if e1 is None or e2 is None:
        bis = None
    else:
        bis = _normalize(e1[0] + e2[0], e1[1] + e2[1])

    if bis is None:
        cx = sum(p[0] for p in hull_pts) / count
        cy = sum(p[1] for p in hull_pts) / count
        bis = _normalize(cx - px, cy - py)
    return bis


class ConvexHullHeading:
    """Per-swarm stateful GLOBAL_CONVEXHULL heading controller.

    Call update(positions, dt) once per control tick; it returns a target
    heading (deg) for every boundary drone and None for interior drones.

    After each update(), `look_gap` describes the look-direction gap fill and
    the heading coverage of the hull (plain JSON-able values, angles in deg):

        fill_active  True when the fill was on and could act this tick. The
                     shift can still be 0: a drone may already cover the look
                     direction. (sim: SharedLookGapFillActive)
        look_deg     the look direction used, wrapped to [-180, 180], or None.
        pair         [id_ccw, id_cw]: the two hull drones whose target
                     headings are next to the look direction, on its
                     counter-clockwise and clockwise side. None when there is
                     no such pair. Reported when measured, also with shift 0.
        shift_deg    s, the size of the turn given to each of the pair (>= 0).
        shifts       {drone_id: signed turn added to that drone's raw hull
                     target}, + = clockwise, for every id in `positions`.
                     +s for id_ccw, -s for id_cw, exactly 0.0 for all others.
        gap_raw_deg  distance from the look direction to the nearest hull
                     target heading before the shift (d_near), or None when
                     not measurable. (sim: SharedLookGapRawDeg)
        gap_deg      the same after the shift = gap_raw_deg - shift_deg.
                     (sim: SharedLookGapDeg)
        sector_deg   angle between the pair's (shifted) target headings, i.e.
                     the gap in heading coverage the look direction sits in.
        max_gap_deg  largest gap between adjacent hull target headings all
                     round the circle, after the shift; 360.0 with fewer than
                     three hull drones. Always measured. With the fill
                     acting it shows the price: the gaps beside the pair
                     widen by s. (sim: SharedMaxGapDeg)

    Like the sim's read-outs these are measured on this tick's RAW hull
    targets (before the low-pass), so they describe what the formation's
    shape affords, not how far the drones have turned yet.
    """

    def __init__(self, point_inwards=False,
                 boundary_hysteresis_s=0.5, target_filter_s=0.3):
        self.point_inwards = point_inwards
        self.boundary_hysteresis_s = boundary_hysteresis_s
        self.target_filter_s = target_filter_s
        # drone_id -> {boundary, timer, target, has_target}
        self._state = {}
        self.look_gap = _look_gap_readout()

    def boundary_ids(self):
        """Drone ids currently flagged as boundary (debounced)."""
        return sorted(did for did, st in self._state.items() if st["boundary"])

    def reset(self):
        """Drop all per-drone state (AttitudeAlgorithm.Reset for the swarm).
        Call when hull heading control is (re-)activated so debounce timers
        and held targets don't carry over from a previous activation."""
        self._state.clear()
        self.look_gap = _look_gap_readout()

    def set_point_inwards(self, value):
        """Flip the facing direction at runtime. Mirrors Unity's
        OnSwarmParamsChanged: a parameter change invalidates the held hull
        headings (the goal rotates 180°), so drop them and let the next
        update() rebuild from scratch."""
        value = bool(value)
        if value == self.point_inwards:
            return
        self.point_inwards = value
        for st in self._state.values():
            st["has_target"] = False

    def update(self, positions, dt, look_deg=None, look_coverage_deg=20.0,
               look_max_shift_deg=15.0, look_fill=True):
        """Advance one tick.

        Args:
            positions: {drone_id: (north_m, east_m)} — only drones with a
                       usable fix; missing drones have their state reset.
            dt:        seconds since the previous call.
            look_deg:  the direction the operator is looking / flying, compass
                       deg (0 = north, + = clockwise, any wrap), the same
                       convention as the headings returned. None (default) or
                       a non-finite value: no gap fill, and the targets are
                       exactly those of the plain hull rule.
            look_coverage_deg:  the look direction counts as covered while a
                       hull drone's target is within this angle of it; the
                       pair turns only by the excess. Sim default 20
                       (lookGapCoverageDeg, range 0-90). Below 0 is read as 0.
            look_max_shift_deg: the most either drone of the pair is turned
                       off its hull heading. Sim default 15
                       (lookGapMaxShiftDeg, range 0-45). <= 0: no turn.
            look_fill: False measures the look gap (`look_gap`) but turns
                       nobody: the baseline to compare the fill against.

        Returns:
            {drone_id: target_heading_deg or None} for every id in positions.
            None means interior drone → hold current heading (yaw rate 0).
        """
        # Reset state of drones that dropped out of the snapshot (Unity Reset()).
        for did in list(self._state):
            if did not in positions:
                del self._state[did]

        ids = sorted(positions)
        pts = [positions[did] for did in ids]
        hull = convex_hull_indices(pts) if pts else []
        hull_set = set(hull)
        hull_pts = [pts[k] for k in hull]

        # Raw hull-derived heading of every hull vertex, when computable. A
        # hull needs >= 2 vertices for edges to exist (a lone drone has no
        # facing). Done for the whole hull before the per-drone pass because
        # the gap fill needs all of them to find its pair.
        raw_by_idx = {}
        if len(hull) >= 2:
            for idx in hull_set:
                bis = inward_bisector(hull_pts, hull.index(idx))
                if bis is not None:
                    dx, dy = bis if self.point_inwards else (-bis[0], -bis[1])
                    # (north, east) direction -> compass heading, matching
                    # telemetry: 0 = north, + = clockwise (east).
                    raw_by_idx[idx] = math.degrees(math.atan2(dy, dx))

        # Look-direction gap fill: a signed turn for at most two hull
        # vertices, exact zeros (an empty dict) otherwise.
        shift_by_idx = self._look_gap_shift(
            ids, hull, raw_by_idx, look_deg, look_coverage_deg,
            look_max_shift_deg, look_fill)

        out = {}
        for idx, did in enumerate(ids):
            st = self._state.setdefault(did, {
                "boundary": False, "timer": 0.0,
                "target": 0.0, "has_target": False,
            })
            on_hull = idx in hull_set

            # Raw hull-derived heading (None: interior, or no usable bisector).
            raw = raw_by_idx.get(idx)

            # Gap fill, added to the RAW target so the low-pass below smooths
            # a change of pair like any other hull deformation.
            shift = shift_by_idx.get(idx, 0.0)
            if raw is not None and shift != 0.0:
                raw = _wrap180(raw + shift)

            self._update_boundary(st, on_hull, dt)

            # Mirrors AttitudeAlgorithm.getYawRateFromHull: recompute while on
            # the hull, hold while the debounced flag still says boundary,
            # release once debounced interior.
            if raw is not None:
                if not st["has_target"] or self.target_filter_s <= 0.0:
                    st["target"] = raw
                    st["has_target"] = True
                else:
                    alpha = 1.0 - math.exp(-dt / self.target_filter_s)
                    st["target"] = _wrap180(
                        st["target"] + alpha * _wrap180(raw - st["target"]))
            elif not on_hull and not st["boundary"]:
                st["has_target"] = False
            # else: on hull with degenerate geometry, or momentarily off the
            # hull but still boundary per the debounced flag — hold the target.

            out[did] = st["target"] if st["has_target"] else None
        return out

    def _look_gap_shift(self, ids, hull, raw_by_idx, look_deg, coverage_deg,
                        max_shift_deg, fill):
        """Look-direction gap fill (port of AttitudeAlgorithm
        .UpdateLookGapShift) plus the `look_gap` read-out. Returns
        {points index: signed turn in deg} holding only the nonzero turns.

        The two hull vertices whose raw target headings are the circular
        neighbours of the look direction psi (the nearest one counter-clockwise
        of it and the nearest one clockwise of it) each turn toward psi by

            s = clamp(d_near - coverage, 0, max_shift)

        where d_near is psi's distance from the nearer of the two. That one
        expression gives three properties, none of them special-cased:
          - it is its own gate: s = 0 while a drone already faces within
            `coverage` of psi;
          - it cannot overshoot: s <= d_near, so neither drone crosses psi and
            the headings keep their order round the circle;
          - it adds no edge to dither across: the pair changes only where psi
            crosses a heading, and there d_near, and so s, is 0.

        Guards, as in the sim:
          - fewer than three hull vertices (a point or a line): nothing is
            measured and nobody turns;
          - a hull vertex with no usable bisector leaves a hole in the circle
            the pair is taken from: the same;
          - the pair is found on the RAW headings of this tick's hull, never
            on the low-passed targets, so the fill cannot feed back on itself;
          - a drone held on its target while momentarily off the hull is not a
            vertex and gets no turn.

        Point-inwards: the fill stays on, as in the sim. The sim keeps its
        headings outward and brackets psi + 180; here `raw_by_idx` already
        holds the inward targets, and bracketing psi on those is the same
        thing. The pair is then the two drones at the BACK of the swarm (seen
        along psi), which look through it toward psi.
        """
        readout = _look_gap_readout()
        readout["shifts"] = {did: 0.0 for did in ids}
        shifts = {}

        count = len(hull)
        measurable = (count >= 3
                      and all(idx in raw_by_idx for idx in hull))
        look = None
        if measurable and look_deg is not None:
            try:
                look = _wrap180(float(look_deg))
            except (TypeError, ValueError):
                look = None
            if look is not None and not math.isfinite(look):
                look = None     # NaN / inf: no look direction, fill off

        if look is not None:
            readout["look_deg"] = look
            # A scan, not a sort, so it does not care where the +-180 seam is.
            below = above = None
            to_below = to_above = float("inf")
            for idx in hull:
                heading = raw_by_idx[idx]
                from_below = (look - heading) % 360.0
                if from_below < to_below:
                    to_below, below = from_below, idx
                from_above = (heading - look) % 360.0
                if from_above < to_above:
                    to_above, above = from_above, idx
            near = min(to_below, to_above)
            readout["gap_raw_deg"] = near
            readout["gap_deg"] = near
            # below == above only when psi sits on a heading: nothing to fill.
            if below != above:
                readout["pair"] = [ids[below], ids[above]]
                readout["sector_deg"] = to_below + to_above
            else:
                readout["sector_deg"] = 0.0

            if fill:
                readout["fill_active"] = True
                s = 0.0
                # A NaN angle turns nobody (max() would read it as 0, and a
                # coverage of 0 is the LARGEST turn).
                if not (math.isnan(coverage_deg) or math.isnan(max_shift_deg)):
                    s = min(max(near - max(0.0, coverage_deg), 0.0),
                            max(0.0, max_shift_deg))
                if s > 0.0 and below != above:
                    # Headings increase (clockwise) from `below` through psi
                    # to `above`: the one below turns up, the one above down.
                    shifts[below] = s
                    shifts[above] = -s
                    readout["shift_deg"] = s
                    readout["shifts"][ids[below]] = s
                    readout["shifts"][ids[above]] = -s
                    readout["gap_deg"] = near - s
                    readout["sector_deg"] = to_below + to_above - 2.0 * s

        # Largest gap between adjacent hull headings, after the shift (the
        # sim's ComputeMaxHeadingGapDeg). Fewer than three vertices: there is
        # no enclosed set of directions, so everything is a gap.
        if count >= 3:
            shown = sorted(_wrap180(raw_by_idx[idx] + shifts.get(idx, 0.0))
                           for idx in hull if idx in raw_by_idx)
            if len(shown) >= 2:
                gaps = [shown[k + 1] - shown[k] for k in range(len(shown) - 1)]
                gaps.append(shown[0] + 360.0 - shown[-1])   # closes the circle
                readout["max_gap_deg"] = max(gaps)
        # Published complete, in one assignment: another thread that reads
        # `look_gap` never sees a half-filled dict.
        self.look_gap = readout
        return shifts

    def _update_boundary(self, st, on_hull, dt):
        """Symmetric debounce of the boundary flag (UpdateBoundaryEstimate):
        a reading disagreeing with the published flag must persist for
        boundary_hysteresis_s before the flip commits."""
        if on_hull == st["boundary"]:
            st["timer"] = 0.0
            return
        st["timer"] += dt
        if st["timer"] >= self.boundary_hysteresis_s:
            st["boundary"] = on_hull
            st["timer"] = 0.0


def _look_gap_readout():
    """`ConvexHullHeading.look_gap` with nothing measured (see the class)."""
    return {"fill_active": False, "look_deg": None, "pair": None,
            "shift_deg": 0.0, "shifts": {}, "gap_raw_deg": None,
            "gap_deg": None, "sector_deg": None, "max_gap_deg": 360.0}


def _selftest():
    """Offline check (no hardware, any Python): hull membership, outward and
    inward bisectors, the boundary debounce, the target low-pass, dropout
    reset, and the degenerate swarms (coincident, collinear, single, empty)
    that must never raise or emit a non-finite heading."""
    def settle(ctrl, positions, ticks=100, dt=0.05):
        out = None
        for _ in range(ticks):
            out = ctrl.update(positions, dt)
        return out

    def near(a, b, tol=0.5):
        return abs(_wrap180(a - b)) < tol

    assert _wrap180(190.0) == -170.0 and _wrap180(-190.0) == 170.0
    assert _wrap180(180.0) == -180.0 and _wrap180(0.0) == 0.0

    # A 20 m square (north, east) with one drone in the middle.
    sq = {1: (10.0, 10.0), 2: (10.0, -10.0), 3: (-10.0, -10.0),
          4: (-10.0, 10.0), 5: (0.0, 0.0)}
    hull = convex_hull_indices([sq[i] for i in sorted(sq)])
    assert sorted(hull) == [0, 1, 2, 3], hull

    # Corners face outward along the diagonal; the interior drone is None.
    ctrl = ConvexHullHeading()
    out = settle(ctrl, sq)
    outward = {1: 45.0, 2: -45.0, 3: -135.0, 4: 135.0}
    assert out[5] is None, out[5]
    assert ctrl.boundary_ids() == [1, 2, 3, 4], ctrl.boundary_ids()
    for did, want in outward.items():
        assert near(out[did], want), (did, out[did], want)

    # point_inwards turns every boundary drone 180 degrees.
    ctrl.set_point_inwards(True)
    out = settle(ctrl, sq)
    for did, want in outward.items():
        assert near(out[did], want + 180.0), (did, out[did])
    ctrl.set_point_inwards(False)

    # Debounce: drone 5 steps outside the square. It gets a target at once,
    # but its boundary FLAG flips only after the 0.5 s hysteresis.
    moved = dict(sq)
    moved[5] = (20.0, 0.0)
    ctrl.update(moved, 0.3)
    assert 5 not in ctrl.boundary_ids(), "boundary flag flipped too early"
    ctrl.update(moved, 0.3)
    assert 5 in ctrl.boundary_ids(), "boundary flag never flipped"

    # Low-pass: one 50 ms tick moves the target only part of the way.
    ctrl = ConvexHullHeading()
    settle(ctrl, sq)
    # (n, e) -> (-e, n) turns the square 90 deg clockwise (compass sense).
    turned = {did: (-e, n) for did, (n, e) in sq.items()}
    first = ctrl.update(turned, 0.05)[1]
    assert not near(first, outward[1] + 90.0, 5.0), first
    out = settle(ctrl, turned)
    assert near(out[1], outward[1] + 90.0), out[1]

    # A drone missing from the snapshot loses its state (Unity Reset()).
    ctrl = ConvexHullHeading()
    settle(ctrl, sq)
    settle(ctrl, {d: p for d, p in sq.items() if d != 1})
    assert 1 not in ctrl.boundary_ids()

    # Degenerate swarms: no exception, every target None or finite.
    cases = {
        "coincident": {1: (0.0, 0.0), 2: (0.0, 0.0), 3: (0.0, 0.0)},
        "collinear": {1: (0.0, 0.0), 2: (0.0, 10.0), 3: (0.0, 20.0)},
        "pair": {1: (0.0, 0.0), 2: (0.0, 10.0)},
        "single": {1: (5.0, 5.0)},
        "empty": {},
    }
    for name, pos in cases.items():
        out = settle(ConvexHullHeading(), pos, ticks=20)
        assert set(out) == set(pos), (name, out)
        for did, tgt in out.items():
            assert tgt is None or math.isfinite(tgt), (name, did, tgt)

    # Collinear: the two ends face away from each other, the middle holds.
    out = settle(ConvexHullHeading(), cases["collinear"])
    assert near(out[1], -90.0) and near(out[3], 90.0), out
    assert out[2] is None, out[2]
    # A lone drone has no hull edges, so no facing.
    assert settle(ConvexHullHeading(), cases["single"])[1] is None

    _selftest_look_gap(sq, cases)

    print("heading_convexhull self-check OK")


def _selftest_look_gap(sq, cases):
    """Look-direction gap fill (see ConvexHullHeading._look_gap_shift)."""
    DT = 0.05

    def raw_ctrl(**kw):
        # No target low-pass: update() returns the raw hull target plus the
        # shift, so the rule itself is what is measured.
        return ConvexHullHeading(target_filter_s=0.0, **kw)

    def ccw_of(look, heading):      # degrees `heading` is counter-clockwise
        return (look - heading) % 360.0

    def cw_of(look, heading):       # degrees `heading` is clockwise
        return (heading - look) % 360.0

    # A swarm split round a building, flying north: the front pair (1 left,
    # 2 right) passed either side, the old front drone (5) is swallowed. The
    # front corners are 80 deg sharp, so their outward bisectors point exactly
    # 50 deg either side of north, and the back pair's 140 deg either side.
    back_n = 12.0 - 14.0 * math.cos(math.radians(10.0))
    back_e = 7.0 - 14.0 * math.sin(math.radians(10.0))
    split = {1: (12.0, -7.0), 2: (12.0, 7.0), 3: (back_n, back_e),
             4: (back_n, -back_e), 5: (8.0, 0.0), 6: (3.0, 1.0)}
    plain = raw_ctrl().update(split, DT)
    for did, want in ((1, -50.0), (2, 50.0), (3, 140.0), (4, -140.0)):
        assert abs(_wrap180(plain[did] - want)) < 1e-9, (did, plain[did])
    assert plain[5] is None and plain[6] is None

    # --- fill off: identical, to the bit, on every geometry in this file
    moved = dict(sq)
    moved[5] = (20.0, 0.0)
    geometries = [sq, moved, split] + [cases[k] for k in sorted(cases)]
    variants = (
        {},                                               # as before
        {"look_deg": None},
        {"look_deg": float("nan")},
        {"look_deg": 10.0, "look_fill": False},           # measure only
        {"look_deg": 10.0, "look_max_shift_deg": 0.0},
        {"look_deg": 10.0, "look_coverage_deg": 180.0},
        {"look_deg": 10.0, "look_coverage_deg": float("nan")},
        {"look_deg": 10.0, "look_max_shift_deg": float("nan")},
        {"look_deg": float("inf")},
        {"look_deg": "north"},                            # not a number
    )
    ctrls = [ConvexHullHeading() for _ in variants]
    ticks = 0
    for inwards in (False, True):
        for geo in geometries:
            for _ in range(15):
                outs = []
                for ctrl, kw in zip(ctrls, variants):
                    ctrl.set_point_inwards(inwards)
                    outs.append(ctrl.update(geo, DT, **kw))
                    assert all(v == 0.0 for v in
                               ctrl.look_gap["shifts"].values())
                    assert ctrl.look_gap["shift_deg"] == 0.0
                assert all(o == outs[0] for o in outs[1:]), (geo, outs)
                ticks += 1
    assert ticks == 2 * len(geometries) * 15

    # --- the split front: exactly the pair turns, by min(d_near - 20, 15)
    def check_pair(look, pair, d_near, **kw):
        ctrl = raw_ctrl()
        out = ctrl.update(split, DT, look_deg=look, **kw)
        info = ctrl.look_gap
        s = min(max(d_near - kw.get("look_coverage_deg", 20.0), 0.0),
                kw.get("look_max_shift_deg", 15.0))
        assert info["fill_active"] and info["pair"] == list(pair), info
        assert abs(info["gap_raw_deg"] - d_near) < 1e-9, info
        assert abs(info["shift_deg"] - s) < 1e-9, info
        assert abs(info["gap_deg"] - (d_near - s)) < 1e-9, info
        for did in split:
            turn = info["shifts"][did]
            if did == pair[0]:
                assert abs(turn - s) < 1e-9, (did, turn)       # clockwise
            elif did == pair[1]:
                assert abs(turn + s) < 1e-9, (did, turn)       # counter-cw
            else:
                assert turn == 0.0, (did, turn)                # exactly
                assert out[did] == plain[did], (did, out[did])
        for did in pair:
            assert abs(_wrap180(out[did] - plain[did]
                                - info["shifts"][did])) < 1e-9, (did, out)
        return out, info

    out, info = check_pair(0.0, (1, 2), 50.0)       # capped: 50 - 20 > 15
    assert abs(out[1] + 35.0) < 1e-9 and abs(out[2] - 35.0) < 1e-9, out
    assert abs(info["sector_deg"] - 70.0) < 1e-9, info
    # The price: the gaps beside the pair widen by s (90 -> 105). Without the
    # fill the widest gap is the 100 deg straight ahead.
    assert abs(info["max_gap_deg"] - 105.0) < 1e-9, info
    out, info = check_pair(20.0, (1, 2), 30.0)      # uncapped: 30 - 20 = 10
    assert abs(out[1] + 40.0) < 1e-9 and abs(out[2] - 40.0) < 1e-9, out
    check_pair(90.0, (2, 3), 40.0)                  # the right-hand pair
    check_pair(0.0, (1, 2), 50.0, look_coverage_deg=45.0)          # s = 5
    check_pair(0.0, (1, 2), 50.0, look_max_shift_deg=4.0)          # s = 4

    # Measure-only run: the baseline numbers, and nobody turns.
    ctrl = raw_ctrl()
    assert ctrl.update(split, DT, look_deg=0.0, look_fill=False) == plain
    info = ctrl.look_gap
    assert not info["fill_active"] and info["pair"] == [1, 2], info
    assert abs(info["gap_raw_deg"] - 50.0) < 1e-9, info
    assert info["gap_deg"] == info["gap_raw_deg"], info
    assert abs(info["sector_deg"] - 100.0) < 1e-9, info
    assert abs(info["max_gap_deg"] - 100.0) < 1e-9, info
    # No look direction: only the coverage of the hull is measured.
    ctrl.update(split, DT)
    info = ctrl.look_gap
    assert info["look_deg"] is None and info["gap_raw_deg"] is None, info
    assert info["pair"] is None and not info["fill_active"], info
    assert abs(info["max_gap_deg"] - 100.0) < 1e-9, info
    ctrl.reset()
    assert ctrl.look_gap["shifts"] == {} and not ctrl.look_gap["fill_active"]

    # --- a drone already within the coverage angle: zero for the pair too
    for look in (35.0, 50.0, 69.9, -31.0, 125.0):
        ctrl = raw_ctrl()
        assert ctrl.update(split, DT, look_deg=look) == plain, look
        info = ctrl.look_gap
        assert info["fill_active"] and info["shift_deg"] == 0.0, info
        assert all(v == 0.0 for v in info["shifts"].values()), info
        assert info["gap_raw_deg"] < 20.0 + 1e-9, info
    # On a heading exactly there is no pair at all.
    ctrl = raw_ctrl()
    ctrl.update(split, DT, look_deg=plain[2], look_coverage_deg=0.0)
    assert ctrl.look_gap["pair"] is None, ctrl.look_gap
    assert ctrl.look_gap["gap_raw_deg"] == 0.0, ctrl.look_gap

    # --- wrap-around: looking south, the back pair sits either side of the
    # +-180 seam (140 and -140). Any wrap of the same direction is the same.
    for look in (180.0, -180.0, 540.0, -900.0):
        out, info = check_pair(look, (3, 4), 40.0)
        assert abs(out[3] - 155.0) < 1e-9 and abs(out[4] + 155.0) < 1e-9, out
    # Turned all the way (coverage 0), both arrive on the seam itself.
    out, info = check_pair(180.0, (3, 4), 40.0, look_coverage_deg=0.0,
                           look_max_shift_deg=45.0)
    assert abs(_wrap180(out[3] - 180.0)) < 1e-9, out
    assert abs(_wrap180(out[4] - 180.0)) < 1e-9, out
    assert all(-180.0 <= v <= 180.0 for v in (out[3], out[4])), out

    # --- point-inwards: the fill stays on (as in the sim) and acts on the
    # targets the drones are really given. Looking north, those are the back
    # pair's, which face north through the swarm at -40 / +40.
    ctrl = raw_ctrl(point_inwards=True)
    inward = ctrl.update(split, DT)
    for did in (1, 2, 3, 4):
        assert abs(_wrap180(inward[did] - plain[did] - 180.0)) < 1e-9
    out = ctrl.update(split, DT, look_deg=0.0)
    assert ctrl.look_gap["pair"] == [3, 4], ctrl.look_gap
    assert abs(out[3] + 25.0) < 1e-9 and abs(out[4] - 25.0) < 1e-9, out
    assert out[1] == inward[1] and out[2] == inward[2], out

    # --- never across the look direction, never reordered: every look
    # direction, on three hulls, also with the coverage angle at 0 and the
    # cap far above anything the rule can reach.
    tri = {1: (10.0, 0.0), 2: (-6.0, 9.0), 3: (-6.0, -9.0)}
    ring = {i + 1: (15.0 * math.cos(1.7 * i * i), 11.0 * math.sin(1.7 * i * i))
            for i in range(9)}
    turned_pairs = 0
    for geo in (split, tri, ring):
        base = raw_ctrl().update(geo, DT)
        hull_ids = [d for d in sorted(geo) if base[d] is not None]
        assert len(hull_ids) >= 3
        for coverage, cap in ((20.0, 15.0), (0.0, 15.0), (0.0, 400.0)):
            for step in range(720):
                look = -180.0 + 0.5 * step
                ctrl = raw_ctrl()
                out = ctrl.update(geo, DT, look_deg=look,
                                  look_coverage_deg=coverage,
                                  look_max_shift_deg=cap)
                info = ctrl.look_gap
                moved_ids = [d for d in geo if out[d] != base[d]]
                if info["shift_deg"] == 0.0:
                    assert not moved_ids, (look, moved_ids)
                    continue
                turned_pairs += 1
                lo_id, hi_id = info["pair"]
                assert sorted(moved_ids) == sorted(info["pair"]), look
                s = info["shift_deg"]
                assert 0.0 < s <= min(cap, info["gap_raw_deg"] - coverage
                                      + 1e-9), info
                # Each of the pair stays on its own side of the look
                # direction (1e-6 deg: on it exactly is allowed, past it not).
                assert ccw_of(look + 1e-6, out[lo_id]) < 180.0, (look, out)
                assert cw_of(look - 1e-6, out[hi_id]) < 180.0, (look, out)
                # ... and turned toward it, each by s.
                assert abs(ccw_of(look, base[lo_id]) - s
                           - ccw_of(look + 1e-6, out[lo_id]) + 1e-6) < 1e-6
                assert abs(cw_of(look, base[hi_id]) - s
                           - cw_of(look - 1e-6, out[hi_id]) + 1e-6) < 1e-6
                # Order round the circle, read from the far side (a gap
                # between adjacent outward bisectors is always < 180 deg, so
                # the far side is never inside the pair's gap).
                # With coverage 0 the two can meet ON the look direction;
                # that is the limit, hence <= and not <.
                far = look + 180.0
                order = sorted(hull_ids, key=lambda d: cw_of(far, base[d]))
                angles = [cw_of(far, out[d]) for d in order]
                in_order = all(a <= b + 1e-9
                               for a, b in zip(angles, angles[1:]))
                assert in_order, (look, coverage, cap, order, angles)
    assert turned_pairs > 1000, turned_pairs

    # --- fewer hull drones than the rule needs (three): no shift, no numbers
    for name in ("collinear", "pair", "single", "empty", "coincident"):
        ctrl = raw_ctrl()
        want = raw_ctrl().update(cases[name], DT)
        for look in (0.0, 45.0, 90.0, 180.0):
            assert ctrl.update(cases[name], DT, look_deg=look) == want, name
            info = ctrl.look_gap
            assert not info["fill_active"] and info["pair"] is None, info
            assert info["gap_raw_deg"] is None, (name, info)
            assert info["max_gap_deg"] == 360.0, (name, info)
            assert all(v == 0.0 for v in info["shifts"].values()), info
    # Three hull drones is enough.
    ctrl = raw_ctrl()
    ctrl.update(tri, DT, look_deg=60.0)
    assert ctrl.look_gap["shift_deg"] > 0.0, ctrl.look_gap

    # --- sweeping the look direction through every heading: no jump. The raw
    # shift moves at most one degree per degree of look, so with no filter a
    # target moves at most `rate` per tick, and a first-order low-pass that
    # starts settled never moves faster than its input.
    for filter_s in (0.0, 0.3):
        for rate in (0.25, 2.0):                # deg per tick (5 and 40 deg/s)
            for coverage, cap in ((20.0, 15.0), (0.0, 45.0)):
                ctrl = ConvexHullHeading(target_filter_s=filter_s)
                look = -200.0
                kw = {"look_coverage_deg": coverage,
                      "look_max_shift_deg": cap}
                for _ in range(200):
                    prev = ctrl.update(split, DT, look_deg=look, **kw)
                biggest = 0.0
                turned = set()
                for _ in range(int(800.0 / rate)):   # more than twice round
                    look += rate
                    out = ctrl.update(split, DT, look_deg=look, **kw)
                    for did in (1, 2, 3, 4):
                        biggest = max(biggest,
                                      abs(_wrap180(out[did] - prev[did])))
                        if ctrl.look_gap["shifts"][did] != 0.0:
                            turned.add(did)
                    prev = out
                assert biggest <= rate + 1e-9, (filter_s, rate, biggest)
                assert turned == {1, 2, 3, 4}, turned    # every pair took part


if __name__ == "__main__":
    _selftest()
