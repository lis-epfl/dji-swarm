"""
The horizontal swarm law, composed
==================================
One place that turns a tick's swarm state into each drone's world-frame
velocity command. swarm_flocking.run() calls it for every drone; the
closed-loop replica (bench/law_replica.py) calls the SAME code against a
simulated fleet, which is how the gains below were chosen. The pieces live in
olfati_saber.py (cohesion, the beta-agent obstacle force, the stick shields,
the close-range damper, the hollow core) and swarm_slide.py (slide round
buildings); this module only decides what is summed, in which order, and when
a term is off.

    command = shielded stick            (obstacle shield or slide, then the
                                         neighbour shield; only ever removes)
            + swarm correction          (cohesion + consensus, or the wall's)
            + obstacle / geofence force (with its own damping and ceiling)
            + close-range damper        (horizontal swarming only)
            + hollow-core force         (horizontal swarming only)
    then clamped to max_cmd and scaled by --slow.

UNITS. Every term is added to the velocity command as m/s. The Unity sim adds
the same numbers as accelerations behind a 0.75 s velocity loop, so a term of
x here acts like one of about x/0.75 there. The gains that feed a measured
velocity back (c2_beta, c_damp, c2_core) are therefore NOT the sim's: the sim
reads velocity with no delay, while here a command shows up in telemetry about
0.56 s after the tick, then lags 0.25 s more (15 flights, 2026-07/08). With
that delay a drone damping its own velocity goes unstable at a gain of about
1.4, and a pair damping each other at about 0.7.

VELOCITY SOURCE. The damping terms read telemetry vx/vy. It refreshes at 5 Hz
with the position (the "1-2 Hz" once measured was a hover artefact: the field
is truncated toward zero to 0.1 m/s, so a hovering drone repeats 0.0). That
truncation is useful here: a hovering drone feeds the dampers exactly zero.
Never feed them the last SENT command instead: cmd_k = u - g*cmd_(k-1)
diverges for g >= 1.

ON A VERTICAL WALL (and during its exit ramp) the damper, the core, the slide
and the neighbour shield are all off: stacked drones are horizontally ~0 m
apart by design, so a horizontal line of sight between them means nothing.
The obstacle force and the plain obstacle shield stay on.

Pure Python, no ds_wrapper import. `python swarm_law.py` runs a self-check.
"""

import math

from olfati_saber import (
    clamp_mag2, remove_inward, neighbour_shield, close_damping, core_force,
    CoreRadiusFilter,
)
from swarm_slide import aimed_at, slide_command

# ---- defaults (the launcher and flocking.config.psd1 repeat these) ----------
# Chosen on bench/law_replica.py with the measured loop delay (2026-11-26; the
# numbers are in TODO_NOTES.md, "Update the flocking algorithm"). 0 turns a term off.
#   c2_beta 0.5   by itself it first oscillates at 1.5-2.0; 0.7 is the most
#                 that keeps a factor of two.
#   max_obs 0     the smooth form lowers the push everywhere (6.2 -> 4.3 m/s
#                 at a setting of 6), and the push is already too weak against
#                 nine neighbours pulling one drone at a wall.
#   damper 0.4 within 8 m: within 3 m (the sim's range) it does nothing here,
#                 the min-separation stop comes first; the lattice first
#                 oscillates at 1.2 and pairs get worse from 0.8.
#   core off      it puts every drone on the hull (10 drones: 8.5 -> 10) and
#                 its ring is stable, but drones on one ring stand 14 % closer
#                 than in the lattice. Turn it on (1.5) for convexhull flights
#                 at 8 m spacing or more.
#   slide 0.8     only with the damper above: alone it brought pairs to 1.0 m
#                 at a building; with the damper 1.8 m (2.4 m with no slide).
DEFAULT_C2_BETA = 0.5          # obstacle velocity-match gain (sim: 1.6)
DEFAULT_MAX_OBS = 0.0          # ceiling of the obstacle force, m/s (0 = none)
DEFAULT_C_DAMP = 0.4           # close-range damper gain (sim: 2.0)
DEFAULT_D_DAMP_M = 8.0         # its range, metres (sim: 3 m)
DEFAULT_C_CORE = 0.0           # hollow core: a virtual obstacle on the swarm
                               # centroid, as its repulsion gain (sim: 1.5)
DEFAULT_SLIDE_HEAD_ON = 0.8    # slide round ellipse obstacles (sim: 0.8)

# Fixed parts, the sim's flown values unless noted.
MAX_DAMP_MPS = 3.0             # ceiling of the damper (sim: 4.57 m/s^2)
C2_CORE = 0.4                  # core velocity-match gain (sim: 0.6)
MAX_CORE_MPS = 0.75            # core ceiling (sim: 2.0 m/s^2). Low on
                               # purpose: at 1.5 the middle drone was thrown
                               # out between its neighbours (closest pair, 10
                               # drones at 8 m spacing: 2.8 m; 3.2 m at 0.75)
CORE_RADIUS_FRACTION = 0.5     # core radius / mean distance from the centroid
CORE_RADIUS_FILTER_S = 0.5
CORE_STANDOFF_RATIO = 0.5      # core standoff / d_ref
SLIDE_SPLIT_FRACTION = 0.6     # the swarm splits in halves when aimed this
                               # squarely at an ellipse
SLIDE_LOOK_AHEAD_M = 40.0      # how far along the stick that aim is tested


class LawSettings(object):
    """What the composed law needs beyond the OlfatiSaber and ObstacleAvoidance
    objects (which carry their own gains, c2_beta and max_obs included)."""

    def __init__(self, nbr_gap=0.0, nbr_decel=1.5, c_damp=0.0,
                 d_damp_m=DEFAULT_D_DAMP_M, hollow_core=None,
                 c_core=DEFAULT_C_CORE, slide_head_on=0.0, max_cmd=6.0,
                 min_stick_mps=0.3):
        self.nbr_gap = nbr_gap              # neighbour shield gap, m (0 = off)
        self.nbr_decel = nbr_decel          # its braking budget, m/s^2
        self.c_damp = c_damp                # damper gain (0 = off)
        self.d_damp_m = d_damp_m            # damper range, m
        # The core is on when its gain is above 0; hollow_core=False can
        # hold it off whatever the gain.
        self.hollow_core = (c_core > 0 if hollow_core is None
                            else bool(hollow_core))
        self.c_core = c_core
        self.slide_head_on = slide_head_on  # 0 = plain shield everywhere
        self.max_cmd = max_cmd              # clamp on the summed command, m/s
        # Below this stick speed the slide's aim test uses the centroid
        # itself (sim: 0.1 x max speed).
        self.min_stick_mps = min_stick_mps

    def describe(self):
        return ("damper " + ("%.2f within %.1f m" % (self.c_damp,
                                                     self.d_damp_m)
                             if self.c_damp > 0 and self.d_damp_m > 0
                             else "OFF")
                + ", hollow core " + ("ON (gain %.2f)" % self.c_core
                                      if self.hollow_core and self.c_core > 0
                                      else "OFF")
                + ", slide round ellipses "
                + ("ON (head-on %.2f)" % self.slide_head_on
                   if self.slide_head_on > 0 else "OFF"))


class FlockLaw(object):
    """Per-tick state of the composed law. Call begin_tick() once, then
    command() for each drone that is commanded this tick. Not thread-safe:
    one control loop owns it."""

    def __init__(self, olfati, avoid, settings):
        self.olfati = olfati
        self.avoid = avoid              # ObstacleAvoidance or None
        self.s = settings
        self.core = CoreRadiusFilter(CORE_RADIUS_FRACTION,
                                     CORE_RADIUS_FILTER_S)
        self.reset()

    def reset(self):
        """Forget the core radius (Start, Stop, entering a wall): the next
        tick seeds it from the swarm as it then is."""
        self.core.reset()
        self._tick = None

    def begin_tick(self, flock, stick_ne, d_ref, shapes, dt, horizontal=True):
        """Once per tick, before any command().

        flock      {id: (pos_ne, vel_ne)} of the flock's members: every placed
                   drone that is not fenced out. Velocities are measured.
        stick_ne   the shared world stick (north, east) m/s, before --slow.
        d_ref      spacing in scaled units (as OlfatiSaber takes it).
        shapes     (rects_ne, fence_ne, polys_ne, ells_ne) for this tick.
        horizontal False on a vertical wall and during its exit ramp.

        Returns the tick's aggregates (also kept for command()): centroid,
        mean velocity, core radius (0 = core off this tick), aimed flags."""
        rects_ne, fence_ne, polys_ne, ells_ne = shapes
        ids = sorted(flock)
        cen = None
        vbar = (0.0, 0.0)
        core_r = 0.0
        if ids:
            n = float(len(ids))
            cen = (sum(flock[i][0][0] for i in ids) / n,
                   sum(flock[i][0][1] for i in ids) / n)
            vbar = (sum(flock[i][1][0] for i in ids) / n,
                    sum(flock[i][1][1] for i in ids) / n)
        core_on = (horizontal and self.s.hollow_core and self.s.c_core > 0
                   and len(ids) >= 3)
        if core_on:
            core_r, c2, v2 = self.core.update(
                [flock[i][0] for i in ids], [flock[i][1] for i in ids], dt)
            if c2 is None:
                core_r = 0.0
        else:
            # Off, on a wall, or too few drones to have a middle: start over
            # when it comes back, so a stale radius never pushes anyone.
            self.core.reset()
        slide_on = (horizontal and self.s.slide_head_on > 0
                    and self.avoid is not None and bool(ells_ne)
                    and cen is not None)
        aimed = None
        if slide_on:
            aimed = aimed_at(ells_ne, cen, stick_ne[0], stick_ne[1],
                             look_ahead_m=SLIDE_LOOK_AHEAD_M,
                             split_fraction=SLIDE_SPLIT_FRACTION,
                             min_speed_mps=self.s.min_stick_mps)
        self._tick = {
            "stick": stick_ne, "d_ref": d_ref, "shapes": shapes,
            "horizontal": horizontal, "cen": cen, "vbar": vbar,
            "core_r": core_r, "slide_on": slide_on, "aimed": aimed,
        }
        return self._tick

    def command(self, pos, vel, heading_deg, neighbours, others,
                others_sent, speed_scale=1.0, corr=None):
        """One drone's command for this tick.

        pos, vel     its position (n, e) m and measured velocity m/s.
        heading_deg  its compass heading (the core's tie-break on the axis).
        neighbours   [(pos, vel)] of the other FLOCK members: cohesion and
                     consensus act on these only.
        others       [(pos, vel)] of every other placed aircraft, fenced-out
                     ones included: the damper acts on these.
        others_sent  [(pos, sent_ne)] of the same aircraft with the velocity
                     each is being SENT: the neighbour shield acts on these.
        corr         the wall's horizontal correction for this drone, or None
                     for the horizontal law.

        Returns a dict: v_n, v_e (the command, clamped and --slow scaled) and
        every term before that scaling: stick_n/e, corr_n/e, obs_n/e,
        damp_n/e, core_n/e, prox."""
        t = self._tick
        s = self.s
        avoid = self.avoid
        rects_ne, fence_ne, polys_ne, ells_ne = t["shapes"]
        horizontal = t["horizontal"]
        v_n_des, v_e_des = t["stick"]

        if corr is not None:
            c_n, c_e = corr
        else:
            c_n, c_e = self.olfati.GetSwarmAcceleration(
                pos, vel, neighbours, d_ref=t["d_ref"])

        o_n = o_e = prox = 0.0
        frames = []
        if avoid is not None and (rects_ne or polys_ne or ells_ne
                                  or fence_ne):
            o_n, o_e, prox = avoid.GetObstacleForceProx(
                pos, vel, rects_ne, fence_ne, polys_ne, ells_ne)
            frames = avoid.shield_frames(
                pos, rects_ne, fence_ne, polys_ne, ells_ne=ells_ne)

        d_n = d_e = k_n = k_e = 0.0
        if horizontal:
            if s.c_damp > 0 and s.d_damp_m > 0:
                d_n, d_e = close_damping(pos, vel, others, s.c_damp,
                                         s.d_damp_m, MAX_DAMP_MPS, frames)
            if t["core_r"] > 0:
                h = math.radians(heading_deg)
                # The core fades with the drone's proximity to an obstacle.
                # The sim fades it on the obstacle force's own bump (inside
                # d_obs); here it also fades on the stick shield's weight
                # (inside d_shield), because with d_obs alone it still pushed
                # a drone at a wall until 5 m and the front row stood 0.3 m
                # closer. A building always wins.
                fade = prox
                for w, _on, _oe in frames:
                    if w > fade:
                        fade = w
                k_n, k_e = core_force(
                    pos, vel, t["cen"], t["vbar"], t["core_r"],
                    CORE_STANDOFF_RATIO * t["d_ref"] * self.olfati.scale,
                    s.c_core, C2_CORE, MAX_CORE_MPS, fade,
                    (math.cos(h), math.sin(h)), self.olfati.scale)

        # Stick shields: this drone's share of the stick, minus the part
        # flying it into an obstacle or the fence (turned along an ellipse
        # instead when the slide is on), then minus the part closing on a
        # neighbour too fast. The neighbour shield works in what is actually
        # flown (post --slow), hence the scale round trip.
        if t["slide_on"]:
            st_n, st_e = slide_command(
                v_n_des, v_e_des, pos, avoid, rects_ne, fence_ne, polys_ne,
                ells_ne, t["aimed"], t["cen"], t["vbar"],
                head_on_fraction=s.slide_head_on)
        else:
            st_n, st_e = remove_inward(v_n_des, v_e_des, frames)
        if (horizontal and s.nbr_gap > 0 and s.nbr_decel > 0
                and speed_scale > 0):
            st_n, st_e = neighbour_shield(
                st_n * speed_scale, st_e * speed_scale, pos, others_sent,
                s.nbr_decel, s.nbr_gap, frames)
            st_n /= speed_scale
            st_e /= speed_scale

        v_n = st_n + c_n + o_n + d_n + k_n
        v_e = st_e + c_e + o_e + d_e + k_e
        v_n, v_e = clamp_mag2(v_n, v_e, s.max_cmd)
        return {
            "v_n": v_n * speed_scale, "v_e": v_e * speed_scale,
            "stick_n": st_n, "stick_e": st_e, "corr_n": c_n, "corr_e": c_e,
            "obs_n": o_n, "obs_e": o_e, "damp_n": d_n, "damp_e": d_e,
            "core_n": k_n, "core_e": k_e, "prox": prox,
        }


# ---------- self-check ----------

def _selftest():
    import random
    from olfati_saber import OlfatiSaber, ObstacleAvoidance

    rng = random.Random(7)
    olfati = OlfatiSaber()
    ell = (0.0, 30.0, 1.0, 0.0, 9.0, 7.0)   # centre n/e, axis n/e, a, b

    def scene(n=6, spread=8.0):
        ids = list(range(1, n + 1))
        flock = {}
        for i in ids:
            flock[i] = ((rng.uniform(-spread, spread),
                         rng.uniform(-spread, spread)),
                        (rng.uniform(-1, 1), rng.uniform(-1, 1)))
        return ids, flock

    def run(law, flock, stick, shapes, horizontal=True, scale=1.0,
            corr=None):
        law.begin_tick(flock, stick, 0.8, shapes, 0.05, horizontal)
        out = {}
        for i in sorted(flock):
            pos, vel = flock[i]
            nb = [flock[j] for j in sorted(flock) if j != i]
            sent = [(flock[j][0], (0.0, 0.0)) for j in sorted(flock)
                    if j != i]
            out[i] = law.command(pos, vel, 30.0 * i, nb, nb, sent, scale,
                                 corr=corr)
        return out

    rect = (-30.0, -20.0, -15.0, 15.0)
    fence = [(-60.0, -60.0), (-60.0, 60.0), (60.0, 60.0), (60.0, -60.0)]
    shapes = ([rect], fence, [], [ell])

    # 1. Every new term off: exactly the composition the loop had before
    #    (stick shields + cohesion + obstacle force, clamp, --slow).
    #    Three scenes in four stand beside a shape (north of the rectangle,
    #    west of the ellipse, inside the east edge of the fence), so both
    #    components of the obstacle force and the fence are in the sum, and
    #    not only their zeros.
    avoid = ObstacleAvoidance(d_shield_m=10.0)
    base = FlockLaw(olfati, avoid, LawSettings(nbr_gap=4.0))
    pushed = east = fenced = 0
    beside = (None, (-11.0, 0.0), (0.0, 14.0), (0.0, 50.0))
    for k in range(400):
        ids, flock = scene()
        if beside[k % 4]:
            dn, de = beside[k % 4]
            flock = dict((i, ((p[0] + dn, p[1] + de), v))
                         for i, (p, v) in flock.items())
        stick = (rng.uniform(-3, 3), rng.uniform(-3, 3))
        sc = rng.choice([1.0, 0.3])
        got = run(base, flock, stick, shapes, scale=sc)
        for i in ids:
            pos, vel = flock[i]
            nb = [flock[j] for j in sorted(flock) if j != i]
            c = olfati.GetSwarmAcceleration(pos, vel, nb, d_ref=0.8)
            o = avoid.GetObstacleForce(pos, vel, [rect], fence, [], [ell])
            fr = avoid.shield_frames(pos, [rect], fence, [], ells_ne=[ell])
            st = remove_inward(stick[0], stick[1], fr)
            st = neighbour_shield(
                st[0] * sc, st[1] * sc, pos,
                [(flock[j][0], (0.0, 0.0)) for j in sorted(flock) if j != i],
                1.5, 4.0, fr)
            st = (st[0] / sc, st[1] / sc)
            want = clamp_mag2(st[0] + c[0] + o[0], st[1] + c[1] + o[1], 6.0)
            assert got[i]["v_n"] == want[0] * sc, (got[i], want)
            assert got[i]["v_e"] == want[1] * sc, (got[i], want)
            assert got[i]["damp_n"] == 0.0 and got[i]["core_n"] == 0.0
            assert (got[i]["obs_n"], got[i]["obs_e"]) == (o[0], o[1])
            if pos[0] < -15.0:          # within d_obs of the face
                assert o[0] > 0, "the rectangle must push north: %r" % (o,)
                pushed += 1
            if o[1] != 0.0:
                east += 1
            if o != avoid.GetObstacleForce(pos, vel, [rect], None, [],
                                           [ell]):
                fenced += 1
    assert pushed > 50 and east > 50 and fenced > 50, (pushed, east, fenced)

    # 2. Each term shows up in the sum and nowhere else.
    full = FlockLaw(olfati, ObstacleAvoidance(d_shield_m=10.0, c2_beta=0.5),
                    LawSettings(nbr_gap=4.0, c_damp=0.3, hollow_core=True, c_core=1.5,
                                slide_head_on=0.8))
    seen = {"damp": 0, "core": 0, "slide": 0}
    for _ in range(300):
        ids, flock = scene(spread=6.0)
        stick = (rng.uniform(-3, 3), rng.uniform(-3, 3))
        got = run(full, flock, stick, shapes)
        for i in ids:
            g = got[i]
            tot = clamp_mag2(
                g["stick_n"] + g["corr_n"] + g["obs_n"] + g["damp_n"]
                + g["core_n"],
                g["stick_e"] + g["corr_e"] + g["obs_e"] + g["damp_e"]
                + g["core_e"], 6.0)
            assert abs(g["v_n"] - tot[0]) < 1e-12, g
            assert abs(g["v_e"] - tot[1]) < 1e-12, g
            assert math.hypot(g["v_n"], g["v_e"]) <= 6.0 + 1e-9
            assert math.hypot(g["stick_n"], g["stick_e"]) <= (
                math.hypot(stick[0], stick[1]) + 1e-9), "stick amplified"
            if math.hypot(g["damp_n"], g["damp_e"]) > 0:
                seen["damp"] += 1
            if math.hypot(g["core_n"], g["core_e"]) > 0:
                seen["core"] += 1
    assert seen["damp"] > 50 and seen["core"] > 50, seen

    # 3. The slide: a drone flown dead square at the ellipse on its axis gets
    #    a sideways command; the plain shield leaves it none.
    flock = {1: ((0.0, 16.0), (0.0, 0.0)), 2: ((6.0, 4.0), (0.0, 0.0)),
             3: ((-6.0, 4.0), (0.0, 0.0))}
    east = (0.0, 3.0)
    plain = run(base, flock, east, ([], None, [], [ell]))[1]
    slid = run(full, flock, east, ([], None, [], [ell]))[1]
    assert abs(plain["stick_n"]) < 1e-9, plain
    assert abs(slid["stick_n"]) > 0.3, slid

    # 4. On a wall: no damper, no core, no slide, no neighbour shield; the
    #    wall's correction replaces cohesion; the obstacle force stays.
    for _ in range(100):
        ids, flock = scene(spread=3.0)
        stick = (rng.uniform(-3, 3), rng.uniform(-3, 3))
        got = run(full, flock, stick, shapes, horizontal=False,
                  corr=(0.25, -0.5))
        for i in ids:
            g = got[i]
            pos, vel = flock[i]
            assert g["damp_n"] == g["damp_e"] == 0.0
            assert g["core_n"] == g["core_e"] == 0.0
            assert (g["corr_n"], g["corr_e"]) == (0.25, -0.5)
            fr = full.avoid.shield_frames(pos, [rect], fence, [],
                                          ells_ne=[ell])
            assert (g["stick_n"], g["stick_e"]) == remove_inward(
                stick[0], stick[1], fr)
    assert full.core.update([], [], 0.05)[0] == 0.0

    # 5. The core needs three drones, and a reset re-seeds it.
    two = {1: ((0.0, 0.0), (0.0, 0.0)), 2: ((5.0, 0.0), (0.0, 0.0))}
    assert run(full, two, (0.0, 0.0), ([], None, [], []))[1]["core_n"] == 0.0
    ring = {i: ((6.0 * math.cos(i), 6.0 * math.sin(i)), (0.0, 0.0))
            for i in range(1, 7)}
    ring[7] = ((0.3, 0.2), (0.0, 0.0))            # one drone in the middle
    g = run(full, ring, (0.0, 0.0), ([], None, [], []))[7]
    out = g["core_n"] * 0.3 + g["core_e"] * 0.2
    assert out > 0, "the core must push the middle drone outward: %r" % (g,)
    full.reset()
    assert full._tick is None

    # 6. No stick, nobody near, no shapes: only cohesion.
    lone = FlockLaw(olfati, None, LawSettings(c_damp=0.3, hollow_core=True, c_core=1.5,
                                              slide_head_on=0.8))
    g = run(lone, {1: ((0.0, 0.0), (0.4, 0.0))}, (1.0, 0.0),
            ([], None, [], []))[1]
    assert (g["v_n"], g["v_e"]) == (1.0, 0.0), g

    print("swarm_law self-check OK")


if __name__ == "__main__":
    _selftest()
