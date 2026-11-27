"""
Slide round buildings: the stick turned round avoidance ellipses
================================================================
Port of the Unity sim's "slide round buildings" (vr_swarm_simulation, study S7
Building Flow, with study S10's ellipse rules) to the real drones:

  - C#:      OlfatiSaber.cs `SlideRoundObstacles` (from `ProjectCommandVelocity`)
             and the aim test in `SwarmPlaneController.UpdateFlowState`.
  - Mirror:  Assets/Scripts/swarm/Bench/swarm_replica.py `slide_round`,
             `_slide_ellipse`, `aim_miss`, `ell_unit`, `seg_origin_dist`,
             `_sign_or`, `TIE`, `clamp_norm` (force law commit 3a080e04). Every
             number in the sim's studies was measured on that mirror, and this
             file is checked against it (see "How it is checked").

What it does
------------
The stick shield (olfati_saber.remove_inward) deletes the part of a drone's
stick command that points into an obstacle. A drone flown square at a building
then has no sideways command at all, and it stalls. The slide keeps the shield
and adds the removed amount back ALONG THE SURFACE:

    for each ellipse frame (w, out) within d_shield of the drone:
        inward = max(-(v . out), 0)                  v = the running command
        v += w * inward * out                        the shield, as today
        v += gate * w * inward * side * tan          the slide

  tan   the surface tangent: `out` turned a quarter turn clockwise, seen from
        above.
  gate  1 - F * |tan . u| / head_on_fraction, held to 0..1, and 0 unless the
        stick points into the ellipse (out . u < 0). u is the stick's
        direction and F the drone's radius in the ellipse's unit space (1 on
        the surface). Head-on approaches only: a drone that passes beside the
        ellipse keeps the plain shield.
  side  +1 or -1: which way round. Three rules, and THE ORDER IS LOAD-BEARING:
          1. the SWARM flies squarely at the ellipse (aimed_at): the formation
             splits in halves. A drone left of the centroid's track goes left.
          2. else the ellipse hides the centroid from the drone: the drone
             goes round on the centroid's side (tie: downstream of the flock's
             mean velocity).
          3. else the drone slides the way its stick already leans along the
             surface (tie: its own side of the ellipse's centreline).
        A side test below TIE (0.1) of its scale is a tie and falls through to
        the next test. The last fallback is +1, which is LEFT of the stick.

After the last ellipse the command is held to the stick's length: turned,
never amplified.

Frames, units and handedness
----------------------------
Positions are local (north, east) metres, velocities world N/E m/s (never
rotate world->body: see CLAUDE.md), ellipses are olfati_saber.ellipse_to_ne
tuples (cn, ce, an, ae, a, b).

The sim works in (x, z) = (east, north). Seen from above both frames show
north up and east right, so the mapping is a relabelling, sim (x, z) ->
here (e, n), with no mirror. The two handed vectors become:

    sim  left = (-u_z, u_x)      ->  here  left = (u_e, -u_n)    north stick: west
    sim  tan  = (out_z, -out_x)  ->  here  tan  = (-out_e, out_n) out north: east

All else is dot products and lengths, which the relabelling leaves alone. The
ellipse's minor axis here, (-ae, an), is the opposite of the sim's. The slide
only uses unit-space lengths and distances, which do not see that sign.
`python swarm_slide.py` pins the physical sides (a drone west of the centroid's
track goes round the WEST side), and the pinned replica outputs hold the port
to the sim's handedness.

Deliberate deviations from the sim
----------------------------------
1. ONLY ELLIPSES SLIDE. Rectangles, footprint polygons and the geofence keep
   the plain shield. The sim's S8 study found that a slide along a flat face
   puts drones in single file along the wall and loses many more of them. The
   geofence is a boundary, not a thing to go round.
2. FRAME ORDER: ellipse frames first, in `ells_ne` order, with the slide.
   Then the turned command goes through
   `remove_inward(v, avoid.shield_frames(pos, rects_ne, fence_ne, polys_ne))`,
   that is rectangles, polygons, geofence, the order shield_frames gives them.
   The sim has one frame list in query order and every frame slides.
   Why ellipses first: the slide adds a new sideways command, and every flat
   wall and the geofence must shield that too. In shield_frames' own order
   (rectangles, polygons, ellipses, geofence) a slide could point into a wall
   that was shielded before it.
   Consequence A: with no ellipse within d_shield the result is IDENTICAL to
   today's remove_inward(v, avoid.shield_frames(..., ells_ne=ells_ne)): no
   ellipse frame exists, and the remaining frames are the same list.
   Consequence B: with an ellipse AND another shape in range, the plain parts
   are removed in a different order than today (ellipses first, not third).
   Sequential removals do not commute, so that result can differ slightly from
   today's even where every gate is closed.
3. THE LENGTH LIMIT is applied after the ellipse frames, before the other
   shapes. The sim applies it after its last frame. remove_inward never
   lengthens, so the final command is still no longer than the stick, and this
   position is the shorter (more careful) of the two.
4. EVERY ELLIPSE USES THE ELLIPSE RULES, also one with a == b. The sim sends
   an ellipse of aspect < 1.02 down its circle code path. On a circle the two
   paths are the same rules, and they give the same command (checked on the
   replica's circle path: see below). So this changes no behaviour.
5. THE SHIELD FRAMES are olfati_saber's: range d_shield in physical metres,
   and no r0_obs reach test (the sim only frames an obstacle its OverlapSphere
   found). Each ellipse's frame comes from `avoid.shield_frames` itself, one
   ellipse per call, so this file cannot drift from the plain shield.
6. THE SPEED THRESHOLD of the aim test is a parameter in m/s. The sim uses
   0.1 x the drone's maximum speed. Give it in the units of the stick command.
7. STICK BELOW 1e-6 m/s: no direction, so no slide (C# 1e-6, replica 1e-9).
8. THE AIM TEST runs once per tick for the swarm (as in the replica). In the
   C# each drone repeats it from the same centroid and stick.
9. Double precision (the C# is single).

Not ported: route stragglers, the adaptive spread, the replica's other side
rules ("auto", "own", "formation", "group") and S6's look-ahead shield.

What the caller must do
-----------------------
- Call aimed_at() once per tick, then slide_command() per drone, with the SAME
  `ells_ne` list (the flags are per index).
- Still run neighbour_shield(..., frames) with the ORDINARY
  avoid.shield_frames(...) frames. The sim does the same: ShieldFromNeighbours
  and the damper project against the plain shield frames, not slid ones.
- Use the plain shield, not this, on a vertical-plane wall. The sim holds the
  slide off there (OlfatiSaber.FlowActive).

Safety properties (all in the self-check)
-----------------------------------------
- The result is never longer than the stick.
- The slide is tangential: next to one ellipse it leaves no more command into
  that ellipse than the plain shield leaves, and none at all for a drone inside
  it (w = 1, `out` = the way out).
- The centroid and the mean velocity only choose a SIDE (+1 / -1). A bad value
  there cannot change the command's size, and cannot make it non-finite.
- d_shield_m <= 0 switches the shield off, and the slide with it.

How it is checked
-----------------
`python swarm_slide.py` runs the self-check (no numpy, no hardware) and prints
a final OK line. It holds 18 outputs of swarm_replica (`slide_round` and
`aim_miss`, through the coordinate mapping) as golden fixtures.

A scratch cross-check against the live replica (2026-11-26, numpy, the
`stitching` env) flew this file and `slide_round` side by side, with the
replica's own `ell_frame` and `bump` for its frames:
  - 6000 random scenes x 4 drones, one and two ellipses, exact axis cases for
    the ties included: largest command difference 4.7e-15 m/s, largest
    aim_miss difference 5.3e-15, no aimed flag different.
  - 3000 scenes of circles (a == b) against the replica's CIRCLE path
    (deviation 4): 4.2e-15 m/s, inside the circle too.
  - 2000 scenes with a rectangle, a polygon and a geofence added, against
    [replica slide, then remove_inward on the other frames]: 4.9e-15 m/s.

Pure Python (stdlib math only), no ds_wrapper import. Must stay Python 3.7
compatible (the controller runs cp37).
"""

import math

from olfati_saber import remove_inward

# A side test reads as a tie below this share of its scale, and falls through
# to the next test (sim FlowTie / swarm_replica.TIE).
TIE = 0.1

# The sim's values (SwarmManager.slideHeadOnFraction, slideSplitAimFraction,
# surroundLookAhead 4.0 swarm units x scaleFactor 10).
DEFAULT_HEAD_ON_FRACTION = 0.8
DEFAULT_SPLIT_FRACTION = 0.6
DEFAULT_LOOK_AHEAD_M = 40.0
# The sim's 0.1 x max speed, for a stick of 3.0 m/s at full deflection
# (joystick_controller.MAX_PITCH_MPS), before --slow.
DEFAULT_MIN_SPEED_MPS = 0.3

# Below this stick speed there is no direction to slide along (C# 1e-6).
_MIN_STICK_MPS = 1e-6


def _sign_or(x, scale, fallback):
    """sign(x) where |x| >= TIE * scale, else `fallback` (swarm_replica
    _sign_or). A non-finite x or scale gives the fallback."""
    if abs(x) >= TIE * max(scale, 1e-9):
        return 1.0 if x > 0.0 else -1.0
    return fallback


def _unit(p, ell):
    """Point `p` (n, e) in the ellipse's unit space, where the ellipse is the
    unit circle (swarm_replica.ell_unit)."""
    cn, ce, an, ae, a, b = ell
    dn, de = p[0] - cn, p[1] - ce
    return ((dn * an + de * ae) / a, (-dn * ae + de * an) / b)


def _seg_origin_dist(p, q):
    """Distance from the origin to the segment p -> q (swarm_replica
    seg_origin_dist)."""
    dx, dy = q[0] - p[0], q[1] - p[1]
    dd = dx * dx + dy * dy
    t = 0.0
    if dd > 1e-18:
        t = min(max(-(p[0] * dx + p[1] * dy) / dd, 0.0), 1.0)
    return math.hypot(p[0] + t * dx, p[1] + t * dy)


def aim_miss(ells_ne, centroid_ne, v_n, v_e,
             look_ahead_m=DEFAULT_LOOK_AHEAD_M,
             min_speed_mps=DEFAULT_MIN_SPEED_MPS):
    """How squarely the SWARM flies at each ellipse: [miss], one per ellipse
    of `ells_ne`. `miss` is the distance from the ellipse's centre to the
    stick's line from the flock centroid, `look_ahead_m` long, measured in the
    ellipse's unit space: 0 = straight at the centre, 1 = the line touches the
    surface. With the stick at or below `min_speed_mps` the line collapses to
    the centroid itself (swarm_replica.aim_miss, the ellipse branch).

    centroid_ne: (n, e) metres. v_n, v_e: the world stick command, m/s."""
    speed = math.hypot(v_n, v_e)
    seg = look_ahead_m if speed > min_speed_mps else 0.0
    un = v_n / speed if speed > 1e-9 else 0.0
    ue = v_e / speed if speed > 1e-9 else 0.0
    end = (centroid_ne[0] + seg * un, centroid_ne[1] + seg * ue)
    return [_seg_origin_dist(_unit(centroid_ne, ell), _unit(end, ell))
            for ell in (ells_ne or ())]


def aimed_at(ells_ne, centroid_ne, v_n, v_e,
             look_ahead_m=DEFAULT_LOOK_AHEAD_M,
             split_fraction=DEFAULT_SPLIT_FRACTION,
             min_speed_mps=DEFAULT_MIN_SPEED_MPS):
    """Once per control tick: [bool], one per ellipse of `ells_ne`, True where
    the swarm flies squarely at that ellipse (aim_miss < split_fraction). The
    formation splits in halves round those (slide_command's rule 1)."""
    return [m < split_fraction
            for m in aim_miss(ells_ne, centroid_ne, v_n, v_e,
                              look_ahead_m, min_speed_mps)]


def slide_command(v_n, v_e, pos_ne, avoid, rects_ne, fence_ne, polys_ne,
                  ells_ne, aimed, centroid_ne, vbar_ne,
                  head_on_fraction=DEFAULT_HEAD_ON_FRACTION):
    """One drone's stick command, shielded from every shape and slid round the
    ellipses: (v_n, v_e) m/s. Replaces
    remove_inward(v_n, v_e, avoid.shield_frames(pos_ne, rects_ne, fence_ne,
    polys_ne, ells_ne=ells_ne)), and is identical to it while no ellipse is
    within avoid.d_shield_m of the drone.

    Args:
        v_n, v_e:     the drone's world stick command, m/s
        pos_ne:       the drone's position (n, e), metres
        avoid:        the ObstacleAvoidance instance (d_shield_m, delta)
        rects_ne, fence_ne, polys_ne, ells_ne:
                      the tick's shapes, as for avoid.GetObstacleForce (the
                      same positional order). Only `ells_ne` slides.
        aimed:        aimed_at(ells_ne, ...) of this tick, or None = the swarm
                      aims at none. Must be as long as ells_ne.
        centroid_ne:  the flock centroid (n, e), metres. None = this drone's
                      own position (a single drone: no centroid rules).
        vbar_ne:      the flock's mean velocity (n, e) m/s, the last
                      tie-break of the hidden-centroid rule. None = (0, 0).
        head_on_fraction:
                      how head-on an approach must be to slide (sim
                      slideHeadOnFraction). Larger = more approaches slide.

    Order: ellipse frames in ells_ne order (with the slide), the length limit,
    then rectangles, polygons and the geofence exactly as remove_inward does
    them. See the module docstring."""
    ells_ne = ells_ne or ()
    if aimed is not None and len(aimed) != len(ells_ne):
        raise ValueError("slide_command: %d aimed flags for %d ellipses"
                         % (len(aimed), len(ells_ne)))
    stick = math.hypot(v_n, v_e)
    slides = stick >= _MIN_STICK_MPS
    if slides:
        un, ue = v_n / stick, v_e / stick
        ln, le = ue, -un                    # left of the stick
    cen = pos_ne if centroid_ne is None else centroid_ne
    vbar = (0.0, 0.0) if vbar_ne is None else vbar_ne
    slid = False
    for k, ell in enumerate(ells_ne):
        # This ellipse's own frame, from the plain shield itself: none when
        # the ellipse is out of range (or the shield is off).
        for frame in avoid.shield_frames(pos_ne, (), ells_ne=(ell,)):
            w, on, oe = frame[0], frame[1], frame[2]
            inward = -(v_n * on + v_e * oe)
            if inward <= 0.0:
                continue
            # The shield: remove_inward's own step.
            v_n += w * inward * on
            v_e += w * inward * oe
            if not slides or (on * un + oe * ue) >= 0.0:
                continue                    # the stick does not point in
            tn, te = -oe, on                # tangent: `out` turned clockwise
            lean = tn * un + te * ue
            pu = _unit(pos_ne, ell)
            # Never above 1: the term taken off is >= 0.
            gate = 1.0 - (math.hypot(pu[0], pu[1]) * abs(lean)
                          / max(head_on_fraction, 1e-6))
            if gate <= 0.0:
                continue                    # glancing: the plain shield only
            cn, ce, an, ae, a, b = ell
            # The ellipse's half-width across the stick: the ties' scale.
            half = math.hypot(a * (ln * an + le * ae),
                              b * (-ln * ae + le * an))
            # +1 = the drone is left of the ellipse's centreline (along the
            # stick). tan . left > 0 here, so side = +1 slides LEFT.
            own = _sign_or((pos_ne[0] - cn) * ln + (pos_ne[1] - ce) * le,
                           half, 1.0)
            turn = tn * ln + te * le
            if aimed is not None and aimed[k]:
                # 1. halves: left of the centroid's track goes left
                lat = _sign_or((pos_ne[0] - cen[0]) * ln
                               + (pos_ne[1] - cen[1]) * le, half, own)
                side = -1.0 if turn * lat < 0.0 else 1.0
            elif _seg_origin_dist(pu, _unit(cen, ell)) < 1.0:
                # 2. the ellipse hides the centroid: the centroid's side
                dn, de = cen[0] - pos_ne[0], cen[1] - pos_ne[1]
                side = _sign_or(
                    dn * tn + de * te, math.hypot(dn, de),
                    _sign_or(vbar[0] * tn + vbar[1] * te,
                             math.hypot(vbar[0], vbar[1]), 1.0))
            else:
                # 3. the way the stick leans along the surface, else own side
                side = _sign_or(lean, 1.0, -1.0 if turn * own < 0.0 else 1.0)
            v_n += gate * w * inward * side * tn
            v_e += gate * w * inward * side * te
            slid = True
    if slid:
        # Turned, never amplified (swarm_replica.clamp_norm).
        length = math.hypot(v_n, v_e)
        if length > stick:
            v_n = v_n * stick / length
            v_e = v_e * stick / length
    return remove_inward(
        v_n, v_e,
        avoid.shield_frames(pos_ne, rects_ne or (), fence_ne, polys_ne))


# ---------------------------------------------------------------------------
# Self-check
# ---------------------------------------------------------------------------

# Outputs of the sim's replica (swarm_replica.py, force law commit 3a080e04,
# run 2026-11-26 in the `stitching` env), mapped sim (x, z) -> here (e, n).
# Shield: d_shield 10 m, delta 0.1. Each row: ellipses, drone, stick, centroid,
# vbar, head_on_fraction, then the replica's aim_miss per ellipse (look-ahead
# 40 m, threshold 0.3 m/s; aimed = miss < 0.6) and its slide_round command.
_E0 = (0.0, 0.0, 1.0, 0.0, 12.0, 8.0)
_GOLDEN = [
    # 0 dead square on the major axis, the centroid in view: the tie goes left
    ([_E0], (-17.0, 0.0), (3.0, 0.0), (-40.0, 0.0), (3.0, 0.0), 0.8,
     [0.0], (1.2395277334996042, -1.7604722665003958)),
    # 1 aimed: west of the centroid's track goes west, though east of the axis
    ([_E0], (-15.0, 2.0), (3.0, 0.0), (-25.0, 3.0), (2.0, 0.0), 0.8,
     [0.375], (0.20661390608352814, -0.9567393250261711)),
    # 2 the mirror image of 1
    ([_E0], (-15.0, -2.0), (3.0, 0.0), (-25.0, -3.0), (2.0, 0.0), 0.8,
     [0.375], (0.20661390608352814, 0.9567393250261711)),
    # 3 the ellipse hides a centroid to the west
    ([_E0], (-15.0, 2.0), (3.0, 0.0), (20.0, -15.0), (0.0, 0.0), 0.8,
     [2.5086655372483952], (0.20661390608352814, -0.9567393250261711)),
    # 4 hidden, a tie: downstream of an east mean velocity
    ([_E0], (-17.0, 0.0), (3.0, 0.0), (20.0, 0.0), (0.0, 2.0), 0.8,
     [1.6666666666666667], (1.2395277334996042, 1.7604722665003958)),
    # 5 the lean rule: a stick leaning east
    ([_E0], (-17.0, 0.0), (3.0, 1.0), (-30.0, -20.0), (3.0, 1.0), 0.8,
     [1.118033988749895], (1.2395277334996042, 1.7746312661368195)),
    # 6 a turned ellipse (axis north-east), aimed
    ([(5.0, -4.0, 0.6, 0.8, 15.0, 9.0)],
     (-6.0, 6.0), (2.0, -1.5), (-14.0, 12.0), (1.5, -1.0), 0.8,
     [0.09333333333333332], (0.5111423158510888, -1.5705244567132253)),
    # 7 the drone INSIDE the ellipse, the stick further in
    ([_E0], (-10.0, 2.0), (3.0, -0.5), (-30.0, 0.0), (3.0, 0.0), 0.8,
     [0.6063390625908324], (-0.5542667969417256, -1.2317039932038363)),
    # 8 a circle (a == b) through the ellipse rules, head_on_fraction 0.5
    ([(10.0, 10.0, 1.0, 0.0, 7.0, 7.0)],
     (0.0, 8.0), (2.0, 0.5), (-10.0, 20.0), (0.0, 0.0), 0.5,
     [2.078876786025711], (0.5627897279344025, -1.3429780797110644)),
    # 9 two ellipses, the drone within reach of both
    ([_E0, (2.0, 22.0, 0.0, 1.0, 9.0, 6.0)],
     (-10.0, 12.0), (2.5, 1.0), (-22.0, 6.0), (2.0, 1.0), 0.8,
     [1.5863619125682067, 0.6871004014942197],
     (2.3642935293391565, 0.8936537371412959)),
    # 10 two ellipses, the first one aimed, head_on_fraction 1.2
    ([(0.0, 0.0, 0.8, -0.6, 10.0, 7.0), (-4.0, -16.0, 1.0, 0.0, 6.0, 5.0)],
     (-12.0, -6.0), (3.0, 1.5), (-30.0, -20.0), (2.0, 2.0), 1.2,
     [0.4719291781830087, 1.5434872662825796],
     (1.2192708108984527, 1.5735243400659131)),
    # 11 glancing: the gate is closed, the plain shield only
    ([_E0], (-17.0, 0.0), (0.5, 3.0), (-40.0, 0.0), (0.0, 3.0), 0.8,
     [3.312945782245397], (0.20658795558326737, 3.0)),
    # 12 a long side: the lean against the own side (the lean wins)
    ([(0.0, 0.0, 1.0, 0.0, 16.0, 8.0)],
     (15.0, 6.0), (-3.0, -2.0), (25.0, 30.0), (-2.0, -1.0), 0.8,
     [1.1052089106907677], (-2.3484510449255254, 1.6719871138549252)),
    # 13 two ellipses: the slide off the first points at the second, which
    #    the stick points away from (shield there, no slide)
    ([_E0, (-25.0, 1.0, 1.0, 0.0, 6.0, 6.0)],
     (-12.5, 1.0), (3.0, 0.0), (-30.0, 3.0), (3.0, 0.0), 0.8,
     [0.375, 0.3333333333333333],
     (-0.20302880035542384, -1.7778621235074963)),
    # 14 the same two in the other order: the order of ells_ne matters
    ([(-25.0, 1.0, 1.0, 0.0, 6.0, 6.0), _E0],
     (-12.5, 1.0), (3.0, 0.0), (-30.0, 3.0), (3.0, 0.0), 0.8,
     [0.3333333333333333, 0.375],
     (-0.3025719120017034, -1.7778621235074963)),
    # 15 the length limit acts (the result is 3.0 m/s long)
    ([_E0], (-12.2, 0.5), (3.0, 0.0), (-30.0, -3.0), (3.0, 0.0), 1.2,
     [0.375], (0.2694042534121549, 2.9878790718908688)),
    # 16 two ellipses, the command longer than the stick after the first:
    #    the length limit comes after the LAST ellipse, not after each
    ([_E0, (-6.0, -14.0, 1.0, 0.0, 5.0, 5.0)],
     (-11.5, -1.0), (3.0, 0.0), (-30.0, 3.0), (3.0, 0.0), 1.2,
     [0.375, 3.4], (0.5608745676885896, -2.9425933163716467)),
    # 17 beside the ellipse's long side: the centroid is in view past it
    #    (inside the circle of radius a, outside the ellipse) -> the lean rule
    ([_E0], (-3.0, 11.0), (1.0, -3.0), (-14.0, 10.0), (0.0, 0.0), 0.8,
     [0.8677218312746249], (2.442071109188446, -0.0940667578808867)),
]


def _selftest():
    import random
    from olfati_saber import (ObstacleAvoidance, ellipse_frame,
                              point_in_ellipse)

    failures = []

    def check(name, cond, detail=""):
        if not cond:
            failures.append(name)
            print("  FAIL  %s  %s" % (name, detail))

    def close(p, q, tol=1e-12):
        return abs(p[0] - q[0]) <= tol and abs(p[1] - q[1]) <= tol

    avoid = ObstacleAvoidance(d_shield_m=10.0)

    def plain(v, pos, rects=(), fence=None, polys=None, ells=()):
        return remove_inward(v[0], v[1], avoid.shield_frames(
            pos, rects, fence, polys, ells_ne=ells))

    def slide(v, pos, ells, aimed=None, cen=None, vbar=None, rects=(),
              fence=None, polys=None, head_on=DEFAULT_HEAD_ON_FRACTION):
        return slide_command(v[0], v[1], pos, avoid, rects, fence, polys,
                             ells, aimed, cen, vbar, head_on)

    # One ellipse for the hand-built cases: centre (0, 0), major axis north,
    # 12 m x 8 m (aspect 1.5). Its south tip is (-12, 0).
    E = (0.0, 0.0, 1.0, 0.0, 12.0, 8.0)
    north = (3.0, 0.0)
    behind = (-40.0, 0.0)       # a centroid the ellipse does not hide

    # ---- handedness helpers, on the simplest case
    # Outward north -> tangent east; stick north -> left west.
    fr = ellipse_frame((20.0, 0.0), E)
    check("frame north of the ellipse points north",
          close((fr[0], fr[1]), (1.0, 0.0)), fr)

    # ---- 1. the stall the feature exists for: dead square, on the axis
    pos = (-17.0, 0.0)
    p = plain(north, pos, ells=[E])
    s = slide(north, pos, [E], [False], behind, (3.0, 0.0))
    check("dead square: the plain shield leaves no sideways command",
          p[1] == 0.0 and 0.0 < p[0] < 3.0, p)
    check("dead square: the slide gives a sideways command",
          abs(s[1]) > 1.0, s)
    check("dead square: the tie goes LEFT of the stick (west)", s[1] < 0.0, s)
    check("dead square: no longer than the stick",
          math.hypot(s[0], s[1]) <= 3.0 + 1e-12, s)
    # out = south here, so the command into the ellipse is the north part.
    check("dead square: no more command into the ellipse than the shield",
          s[0] <= p[0] + 1e-12, (s, p))
    # by hand: w = rho_h(5 / 10), gate 1, the removed part turned west
    w = 0.5 * (1.0 + math.cos(math.pi * (0.5 - 0.1) / 0.9))
    check("dead square: the hand-computed command",
          close(s, (3.0 - 3.0 * w, -3.0 * w)), (s, w))
    # mirrored stick (south, from the north tip): left of a south stick = east
    s = slide((-3.0, 0.0), (17.0, 0.0), [E], [False], (40.0, 0.0), None)
    check("dead square from the north: the tie goes left (east)",
          close(s, (-(3.0 - 3.0 * w), 3.0 * w)), s)

    # ---- 2. away / tangential / out of range: unchanged
    for name, v, pos in (
            ("away", (-3.0, 0.0), (-17.0, 0.0)),
            ("tangential", (0.0, 3.0), (-17.0, 0.0)),
            ("tangential, west", (0.0, -3.0), (-17.0, 0.0)),
            ("away, oblique", (-2.0, 2.0), (-15.0, 5.0)),
            ("out of range", (3.0, 0.0), (-23.0, 0.0)),
            ("beside, east side", (3.0, 0.0), (0.0, 12.0))):
        s = slide(v, pos, [E], [True], behind, (1.0, 1.0))
        check("%s: the stick is unchanged" % name, s == v, s)

    # ---- 3. the gate: glancing approaches get the plain shield only
    for name, v, pos in (
            ("glancing stick", (0.5, 3.0), (-17.0, 0.0)),
            ("line passes beside the ellipse", (3.0, 0.0), (-17.0, 9.0)),
            ("line passes beside, west", (3.0, 0.0), (-17.0, -9.0)),
            ("zero stick", (0.0, 0.0), (-13.0, 0.0)),
            ("tiny stick", (1e-7, 0.0), (-13.0, 0.0))):
        p = plain(v, pos, ells=[E])
        for flag in (True, False):
            s = slide(v, pos, [E], [flag], behind, (1.0, 1.0))
            check("%s: identical to the plain shield" % name, s == p, (s, p))
    check("glancing stick: the shield did act there",
          plain((0.5, 3.0), (-17.0, 0.0), ells=[E]) != (0.5, 3.0))
    # the gate opens with head_on_fraction
    lo = slide((3.0, 1.5), (-17.0, 0.0), [E], [False], behind, None,
               head_on=0.3)
    hi = slide((3.0, 1.5), (-17.0, 0.0), [E], [False], behind, None,
               head_on=1.5)
    check("head_on_fraction 0.3 closes the gate on a 27 deg lean",
          lo == plain((3.0, 1.5), (-17.0, 0.0), ells=[E]), lo)
    check("head_on_fraction 1.5 opens it", hi[1] > lo[1] + 0.2, (lo, hi))

    # ---- 4. rule 3: the way the stick leans, else the own side
    s = slide((3.0, 1.0), (-17.0, 0.0), [E], [False], behind, None)
    check("lean: a stick leaning east slides east",
          s[1] > plain((3.0, 1.0), (-17.0, 0.0), ells=[E])[1] + 0.2, s)
    s = slide((3.0, -1.0), (-17.0, 0.0), [E], [False], behind, None)
    check("lean: a stick leaning west slides west",
          s[1] < plain((3.0, -1.0), (-17.0, 0.0), ells=[E])[1] - 0.2, s)
    s = slide(north, (-15.0, 2.0), [E], [False], behind, None)
    check("own side: a drone east of the axis goes round the east",
          s[1] > 0.5, s)
    s = slide(north, (-15.0, -2.0), [E], [False], behind, None)
    check("own side: a drone west of the axis goes round the west",
          s[1] < -0.5, s)

    # On a long side the two can disagree, and the lean wins (the sim's S8
    # lean rule). A 16 m x 8 m ellipse, the drone off its east side near the
    # north tip, the stick south-west: the drone is on the right (north-west)
    # of the centreline along the stick, but the stick leans SOUTH along the
    # surface. It slides south, down the long side, not back round the tip.
    long_e = (0.0, 0.0, 1.0, 0.0, 16.0, 8.0)
    s = slide((-3.0, -2.0), (15.0, 6.0), [long_e], [False], (25.0, 30.0),
              None)
    p = plain((-3.0, -2.0), (15.0, 6.0), ells=[long_e])
    check("lean against own side: the lean wins (south)",
          s[0] < p[0] - 0.3 and s[1] > p[1], (s, p))
    s = slide((-3.0, 2.0), (15.0, -6.0), [long_e], [False], (25.0, -30.0),
              None)
    p = plain((-3.0, 2.0), (15.0, -6.0), ells=[long_e])
    check("lean against own side, mirrored: the lean wins (south)",
          s[0] < p[0] - 0.3 and s[1] < p[1], (s, p))

    # ---- 5. rule 2: the ellipse hides the centroid -> the centroid's side
    # The drone is east of the axis (rule 3 says east); the centroid is past
    # the ellipse, to the west.
    s = slide(north, (-15.0, 2.0), [E], [False], (20.0, -15.0), None)
    check("hidden centroid to the west: the drone goes west", s[1] < -0.5, s)
    s = slide(north, (-15.0, -2.0), [E], [False], (20.0, 15.0), None)
    check("hidden centroid to the east: the drone goes east", s[1] > 0.5, s)
    # "hidden" means hidden by the ELLIPSE, not by its circle of radius a.
    # The drone is off the east side, the stick leans north along it, and the
    # centroid is south of it: in view past the side (11 m from the centre,
    # the side is at 8 m). Rule 3 (north), not the centroid's side (south).
    s = slide((1.0, -3.0), (-3.0, 11.0), [E], [False], (-14.0, 10.0), None)
    p = plain((1.0, -3.0), (-3.0, 11.0), ells=[E])
    check("centroid in view past the long side: rule 3 (north)",
          s[0] > p[0] + 0.5, (s, p))
    s = slide((1.0, 3.0), (-3.0, -11.0), [E], [False], (-14.0, -10.0), None)
    check("centroid in view past the long side, mirrored: north",
          s[0] > p[0] + 0.5, (s, p))
    # a centroid in view (same side as the drone) leaves rule 3 in charge
    s = slide(north, (-15.0, 2.0), [E], [False], (-30.0, -15.0), None)
    check("centroid in view: rule 3 (east)", s[1] > 0.5, s)
    # the centroid straight behind the ellipse is a tie: downstream of vbar
    s = slide(north, (-17.0, 0.0), [E], [False], (20.0, 0.0), (0.0, 2.0))
    check("hidden, tie: downstream of an east mean velocity", s[1] > 1.0, s)
    s = slide(north, (-17.0, 0.0), [E], [False], (20.0, 0.0), (0.0, -2.0))
    check("hidden, tie: downstream of a west mean velocity", s[1] < -1.0, s)
    s = slide(north, (-17.0, 0.0), [E], [False], (20.0, 0.0), (0.0, 0.0))
    check("hidden, tie, no mean velocity: left (west)", s[1] < -1.0, s)

    # ---- 6. rule 1: the swarm aims at the ellipse -> halves
    # The centroid's track is the line east = 3 (miss 3 / 8 = 0.375 < 0.6).
    cen = (-25.0, 3.0)
    miss = aim_miss([E], cen, 3.0, 0.0)
    check("aim: miss is 3 / 8 in unit space", abs(miss[0] - 0.375) < 1e-12,
          miss)
    check("aim: aimed", aimed_at([E], cen, 3.0, 0.0) == [True])
    # East of the ellipse's axis (rules 2/3 say east) but WEST of the track.
    s = slide(north, (-15.0, 2.0), [E], [True], cen, None)
    check("aimed: a drone west of the centroid's track goes west",
          s[1] < -0.5, s)
    s = slide(north, (-15.0, 2.0), [E], [False], cen, None)
    check("same drone, not aimed: rule 3 (east)", s[1] > 0.5, s)
    s = slide(north, (-15.0, 5.0), [E], [True], cen, None)
    check("aimed: a drone east of the track goes east", s[1] > 0.3, s)
    # mirror image
    cen = (-25.0, -3.0)
    check("aim: mirrored track is aimed too",
          aimed_at([E], cen, 3.0, 0.0) == [True])
    s = slide(north, (-15.0, -2.0), [E], [True], cen, None)
    check("aimed, mirrored: east of the track goes east", s[1] > 0.5, s)
    s = slide(north, (-15.0, -5.0), [E], [True], cen, None)
    check("aimed, mirrored: west of the track goes west", s[1] < -0.3, s)
    # on the track itself (a tie) the drone keeps its own side
    s = slide(north, (-15.0, 3.0), [E], [True], (-25.0, 3.0), None)
    check("aimed, on the track: own side (east)", s[1] > 0.5, s)
    # rule 1 comes before rule 2: aimed, and the centroid hidden to the east
    s = slide(north, (-15.0, -2.0), [E], [True], (20.0, 15.0), None)
    check("order: the halves rule wins over the hidden-centroid rule",
          s[1] < -0.5, s)
    s = slide(north, (-15.0, -2.0), [E], [False], (20.0, 15.0), None)
    check("order: without it the hidden-centroid rule sends it east",
          s[1] > 0.5, s)
    # a hidden centroid nearly straight ahead is a tie (under TIE of its
    # distance across the tangent), which falls through to vbar, then left
    s = slide(north, (-15.0, -2.0), [E], [False], (20.0, 3.0), (0.0, 2.0))
    check("hidden, centroid nearly straight ahead: vbar decides (east)",
          s[1] > 0.5, s)

    # the flags are per ellipse index
    far_e = (200.0, 0.0, 1.0, 0.0, 12.0, 8.0)
    cen = (-25.0, 3.0)
    west = slide(north, (-15.0, 2.0), [E], [True], cen, None)
    east = slide(north, (-15.0, 2.0), [E], [False], cen, None)
    check("flags by index: [far, E] with [False, True]",
          slide(north, (-15.0, 2.0), [far_e, E], [False, True], cen, None)
          == west and west != east)
    check("flags by index: [far, E] with [True, False]",
          slide(north, (-15.0, 2.0), [far_e, E], [True, False], cen, None)
          == east)

    # ---- 6b. two ellipses: each frame acts on the RUNNING command, and the
    # gate asks whether the STICK points in. The drone is at the south tip of
    # E, a circle stands 6.5 m behind it (south). The halves rule turns the
    # stick west and a little south, toward the circle. The stick itself
    # points away from the circle, so the circle only shields: no slide.
    back = (-25.0, 1.0, 1.0, 0.0, 6.0, 6.0)
    pos = (-12.5, 1.0)
    cen = (-30.0, 3.0)
    one = slide(north, pos, [E], [True], cen, None)
    two = slide(north, pos, [E, back], [True, True], cen, None)
    fr = avoid.shield_frames(pos, (), ells_ne=[back])
    check("two ellipses: the first slide points a little backward",
          one[0] < -0.2 and one[1] < -1.5
          and math.hypot(one[0], one[1]) < 3.0, one)
    check("two ellipses: the second one shields the slid command",
          len(fr) == 1 and close(fr[0][1:], (1.0, 0.0))
          and close(two, remove_inward(one[0], one[1], fr))
          and two[0] > one[0] + 0.05, (one, two, fr))

    # ---- 7. the aim test
    check("aim: straight at the centre", aim_miss([E], (-30.0, 0.0), 3.0, 0.0)
          == [0.0])
    check("aim: flying away is not aimed",
          aimed_at([E], (-30.0, 0.0), -3.0, 0.0) == [False])
    check("aim: the look-ahead ends short of the ellipse",
          aimed_at([E], (-60.0, 0.0), 3.0, 0.0) == [False])
    check("aim: a longer look-ahead reaches it",
          aimed_at([E], (-60.0, 0.0), 3.0, 0.0, look_ahead_m=60.0) == [True])
    check("aim: a slow stick collapses the line to the centroid",
          aimed_at([E], (-17.0, 0.0), 0.3, 0.0) == [False]
          and aimed_at([E], (-17.0, 0.0), 0.31, 0.0) == [True])
    check("aim: a centroid inside the ellipse is aimed with no stick",
          aimed_at([E], (2.0, 1.0), 0.0, 0.0) == [True])
    check("aim: the track past the side (east 6 of 8) is not aimed",
          aimed_at([E], (-30.0, 6.0), 3.0, 0.0) == [False])
    check("aim: no ellipses", aimed_at([], (0.0, 0.0), 3.0, 0.0) == []
          and aimed_at(None, (0.0, 0.0), 3.0, 0.0) == [])

    # ---- 8. a drone INSIDE an ellipse is not slid further in
    rnd = random.Random(20261126)
    inside_cases = 0
    for _ in range(2000):
        ell = _random_ellipse(rnd)
        t = rnd.uniform(0.0, 2.0 * math.pi)
        r = rnd.uniform(0.05, 0.98)
        x, y = r * ell[4] * math.cos(t), r * ell[5] * math.sin(t)
        pos = (ell[0] + x * ell[2] - y * ell[3],
               ell[1] + x * ell[3] + y * ell[2])
        fr = ellipse_frame(pos, ell)
        if fr is None or not fr[3]:
            continue
        inside_cases += 1
        v = _random_stick(rnd)
        cen = (pos[0] + rnd.uniform(-40, 40), pos[1] + rnd.uniform(-40, 40))
        s = slide(v, pos, [ell], [rnd.random() < 0.5], cen,
                  _random_stick(rnd))
        check("inside: no command into the ellipse",
              s[0] * fr[0] + s[1] * fr[1] >= -1e-9, (ell, pos, v, s))
        check("inside: no longer than the stick",
              math.hypot(s[0], s[1]) <= math.hypot(v[0], v[1]) + 1e-9)
    check("inside: cases were drawn", inside_cases > 1500, inside_cases)

    # ---- 9. random scenes: identity with the plain shield, and the limits
    rect = (30.0, 40.0, -10.0, 10.0)            # n_min, n_max, e_min, e_max
    poly = [(-40.0, -30.0), (-40.0, -20.0), (-28.0, -20.0), (-28.0, -30.0)]
    fence = [(-70.0, -70.0), (-70.0, 70.0), (70.0, 70.0), (70.0, -70.0)]
    same = differ = far = 0
    for i in range(6000):
        ells = [_random_ellipse(rnd, spread=45.0)
                for _ in range(rnd.randint(0, 3))]
        pos = (rnd.uniform(-68.0, 68.0), rnd.uniform(-68.0, 68.0))
        v = _random_stick(rnd)
        if ells and rnd.random() < 0.6:
            # near one ellipse, the stick within 50 deg of its centre
            cn, ce, an, ae, a, b = rnd.choice(ells)
            t = rnd.uniform(0.0, 2.0 * math.pi)
            f = rnd.uniform(0.7, 1.8)
            x, y = f * a * math.cos(t), f * b * math.sin(t)
            pos = (cn + x * an - y * ae, ce + x * ae + y * an)
            t = (math.atan2(ce - pos[1], cn - pos[0])
                 + rnd.uniform(-0.9, 0.9))
            r = rnd.uniform(0.05, 4.3)
            v = (r * math.cos(t), r * math.sin(t))
        cen = (pos[0] + rnd.uniform(-40, 40), pos[1] + rnd.uniform(-40, 40))
        vbar = _random_stick(rnd)
        aimed = aimed_at(ells, cen, v[0], v[1])
        mixed = i % 2 == 0
        kw = dict(rects=[rect], polys=[poly], fence=fence) if mixed else {}
        s = slide(v, pos, ells, aimed, cen, vbar, **kw)
        p = plain(v, pos, ells=ells, **kw)
        vlen = math.hypot(v[0], v[1])
        check("random: finite", math.isfinite(s[0]) and math.isfinite(s[1]))
        check("random: never longer than the stick",
              math.hypot(s[0], s[1]) <= vlen + 1e-9, (v, s))
        in_range = [e for e in ells if avoid.shield_frames(pos, (),
                                                           ells_ne=[e])]
        if not in_range:
            # (i) no ellipse within d_shield: IDENTICAL to today's shield
            far += 1
            check("random: no ellipse in range = the plain shield", s == p,
                  (s, p))
        elif s == p:
            same += 1
        else:
            differ += 1
        if not mixed and len(in_range) == 1:
            # next to ONE ellipse: no more command into it than the shield
            fr = ellipse_frame(pos, in_range[0])
            check("random: no more inward command than the plain shield",
                  -(s[0] * fr[0] + s[1] * fr[1])
                  <= -(p[0] * fr[0] + p[1] * fr[1]) + 1e-9, (s, p))
        if mixed:
            # the geofence is the last frame: what is left of the command
            # toward it is at most (1 - w) of the stick, slide or no slide
            for wf, fn, fe in avoid.shield_frames(pos, (), fence):
                check("random: the geofence shields the slid command",
                      -(s[0] * fn + s[1] * fe) <= (1.0 - wf) * vlen + 1e-9)
        # the centroid and vbar only choose a side: garbage there is harmless
        if i % 10 == 0 and ells:
            nan = float("nan")
            g = slide(v, pos, ells, aimed, (nan, nan), (nan, float("inf")),
                      **kw)
            check("random: a non-finite centroid cannot reach the command",
                  math.isfinite(g[0]) and math.isfinite(g[1])
                  and math.hypot(g[0], g[1]) <= vlen + 1e-9, g)
    check("random: scenes with no ellipse in range were drawn", far > 1000,
          far)
    check("random: scenes where the slide acts were drawn", differ > 1000,
          differ)

    # ---- 10. scale: the command is linear in the stick (--slow commutes)
    for _ in range(300):
        ell = _random_ellipse(rnd)
        pos = (rnd.uniform(-40.0, 40.0), rnd.uniform(-40.0, 40.0))
        v = _random_stick(rnd)
        cen = (rnd.uniform(-40.0, 40.0), rnd.uniform(-40.0, 40.0))
        a1 = slide(v, pos, [ell], [True], cen, v)
        a2 = slide((0.3 * v[0], 0.3 * v[1]), pos, [ell], [True], cen, v)
        check("scale: 0.3 x the stick gives 0.3 x the command",
              close(a2, (0.3 * a1[0], 0.3 * a1[1]), 1e-12), (a1, a2))

    # ---- 11. other shapes: order, the shield off, bad arguments
    # A wall 4 m east of a drone that the slide would send east: the wall's
    # frame comes after the slide and takes the eastward part away again.
    wall = (-40.0, 10.0, 6.0, 9.0)
    pos = (-15.0, 2.0)
    free = slide(north, pos, [E], [False], behind, None)
    held = slide(north, pos, [E], [False], behind, None, rects=[wall])
    wf, wn, we = avoid.shield_frames(pos, [wall])[0]
    check("order: the slide goes east without the wall", free[1] > 0.5, free)
    check("order: the wall's shield acts on the slid command",
          close(held, remove_inward(free[0], free[1], [(wf, wn, we)]))
          and held[1] < free[1] * (1.0 - wf) + 1e-12, (free, held))
    off = ObstacleAvoidance(d_shield_m=0.0)
    check("d_shield 0: no shield and no slide",
          slide_command(3.0, 0.0, (-13.0, 0.0), off, [rect], fence, [poly],
                        [E], [True], behind, None) == (3.0, 0.0))
    check("aimed None = not aimed",
          slide(north, (-15.0, 2.0), [E], None, (-25.0, 3.0), None)
          == slide(north, (-15.0, 2.0), [E], [False], (-25.0, 3.0), None))
    check("centroid None = the drone's own position",
          slide(north, (-15.0, 2.0), [E], [False], None, None)
          == slide(north, (-15.0, 2.0), [E], [False], (-15.0, 2.0), None))
    check("no shapes at all", slide_command(1.0, 2.0, (0.0, 0.0), avoid,
                                            [], None, None, None, None,
                                            None, None) == (1.0, 2.0))
    try:
        slide(north, (-15.0, 2.0), [E], [], behind, None)
        check("a wrong number of aimed flags is refused", False)
    except ValueError:
        pass
    check("point_in_ellipse agrees with the test ellipse",
          point_in_ellipse((-11.0, 0.0), E)
          and not point_in_ellipse((-13.0, 0.0), E))

    # ---- 12. the replica's own outputs (see _GOLDEN)
    check("golden fixtures are present", len(_GOLDEN) == 18, len(_GOLDEN))
    worst = 0.0
    for n, (ells, pos, v, cen, vbar, head_on, g_miss, g_cmd) in enumerate(
            _GOLDEN):
        miss = aim_miss(ells, cen, v[0], v[1])
        aimed = aimed_at(ells, cen, v[0], v[1])
        s = slide(v, pos, ells, aimed, cen, vbar, head_on=head_on)
        err = max([abs(s[0] - g_cmd[0]), abs(s[1] - g_cmd[1])]
                  + [abs(m - g) for m, g in zip(miss, g_miss)])
        worst = max(worst, err)
        check("golden %d matches the replica" % n,
              err <= 1e-12 and len(miss) == len(g_miss), (s, g_cmd, miss))

    if failures:
        print("swarm_slide self-check FAILED: %d check(s)" % len(failures))
        return 1
    print("swarm_slide self-check OK (%d golden replica outputs, worst "
          "difference %.1e m/s; %d random scenes: %d plain, %d slid)"
          % (len(_GOLDEN), worst, far + same + differ, far + same, differ))
    return 0


def _random_ellipse(rnd, spread=0.0):
    """A random avoidance ellipse (cn, ce, an, ae, a, b) for the self-check."""
    t = rnd.uniform(0.0, math.pi)
    b = rnd.uniform(2.0, 15.0)
    a = b * (1.0 if rnd.random() < 0.15 else rnd.uniform(1.0, 2.0))
    return (rnd.uniform(-spread, spread), rnd.uniform(-spread, spread),
            math.cos(t), math.sin(t), a, b)


def _random_stick(rnd):
    t = rnd.uniform(0.0, 2.0 * math.pi)
    r = rnd.uniform(0.05, 4.3)
    return (r * math.cos(t), r * math.sin(t))


if __name__ == "__main__":
    import sys
    sys.exit(_selftest())
