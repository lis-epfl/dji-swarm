"""
Closed-loop replica of the horizontal swarm law
===============================================
    python bench/law_replica.py                 the pre-flight check (~15 s)
    python bench/law_replica.py --list          the tuning studies
    python bench/law_replica.py --study NAME    one study (slow, prints tables)
    python bench/law_replica.py --study wall --drones 6 --dref 8 --models
        nom,worst --seeds 4 --set "c2_beta=0;c2_beta=0.5"      (an example)

It drives the REAL swarm_law.FlockLaw (never a copy of the law) against a
simulated fleet with the loop delay measured on the aircraft, the way
swarm_flocking.run() drives it: one snapshot per tick from the newest
telemetry, begin_tick(), one command() per drone, the neighbour shield fed
with the commands being SENT, the min-separation test on the snapshot and the
geofence cut-off. The settings are built as swarm_flocking.main() builds
them, from that script's own argparse defaults (read from its source, because
importing it would load ds_wrapper) and swarm_law's DEFAULT_* constants.

THE FLEET MODEL (15 flights, 2026-07/08)
  command -> velocity   20 Hz send thread, uplink delay, the app's own 20 Hz
                        re-send, low-speed attenuation (40 % below 0.15 m/s, full by 0.25 m/s),
                        first-order lag (0.25 s), vector acceleration limit
                        (4.75 m/s^2), unit gain.
  disturbance           hover wander: an Ornstein-Uhlenbeck velocity on each
                        axis, sigma 0.045 m/s, correlation time 1.4 s.
  telemetry             position (3 mm noise) and velocity (TRUNCATED toward
                        zero to 0.1 m/s) in one bundle every 0.200 s, downlink
                        delay, arrival jitter sigma 0.05 s, 1 % lost. The
                        controller ticks every 0.03 s on the newest bundle.
  dead time             uplink + downlink = 0.40 s. Only the sum is known, so
                        the studies fly all-uplink, all-downlink and an even
                        split. With the sampling hold that puts a command's
                        effect in front of the law about 0.54 s after the
                        tick (`--study calib` measures the three instability
                        gains this gives: self-damping, pair damping,
                        position feedback).

NOT MODELLED: altitude and the vertical plane, yaw and heading modes, wind
(only the measured hover wander), GPS bias between aircraft, RC outages and
frozen feeds, the stale-telemetry and joystick failsafes, --slow, aircraft
that fly commands rotated, rotor downwash, the braking overshoot of a real
DISABLE_VS. Every aircraft is the same. A min-separation trip is RECORDED
(for 2.0 m and 3.0 m, on the telemetry the controller sees) but the flight
goes on, so one run answers for both thresholds.

WHAT THE STUDIES FOUND (2026-11-26; every number is in a study's table)
  open sky   No lattice oscillation at 3, 6 or 10 drones, d_ref 4-12 m, and
             none at three times the loop gain. Ten drones settle only 3.1 m
             apart at d_ref 4 m (5.0 m at 8 m).
  a wall     With the obstacle field as it is (d_obs 5 m, c_obs 4.3, shield
             10 m) a row held at a wall rings at 3.1-3.8 s and its gain
             margin is about 1.5 (6 drones) and under 1.25 (10 drones, where
             the slow corner of the model limit-cycles 2-3 m). `--study
             margin` is the test; d_shield 20 m with d_obs 8 m gives 2 for 6
             drones.
  c2_beta    Goes unstable by itself at 1.5 (slow corner) to 2.0 (nominal)
             for a drone at a surface; 0.5 takes the cohesion-pull limit
             cycle from 3.1 m to 0.9 m.
  damper     3 m is too short to do anything. Within 8 m the lattice first
             oscillates at a gain of 1.2 and the closest pair is best at
             0.4-0.5.
  core       Stable ring, every drone on the hull from a gain of 1.5, but
             the middle drone is thrown out past its neighbours (pairs to
             2.8 m at d_ref 8 m) and ten drones on one ring stand 14 %
             closer than in the lattice.
  slide      Everyone passes an ellipse building with or without it; it
             saves 10-25 % of the time lost and brings pairs closer unless
             the damper reaches 8 m.

THE CHECK runs its parts as short child processes and runs a part again when
it dies without finishing (this PC's Python crashes at random); a failed
assertion is never retried. `--inline` runs it in one process.

Pure stdlib, Python 3.7. Deterministic: every random number comes from the
seed of the run.
"""

import argparse
import ast
import heapq
import math
import os
import random
import sys
import time
from collections import deque

HERE = os.path.dirname(os.path.abspath(__file__))
AOS = os.path.dirname(HERE)
if AOS not in sys.path:
    sys.path.insert(0, AOS)

from bench.common import Report, source_constant        # noqa: E402

import olfati_saber as osb                               # noqa: E402
import swarm_law                                         # noqa: E402
from olfati_saber import OlfatiSaber, ObstacleAvoidance  # noqa: E402
from swarm_law import (                                  # noqa: E402
    FlockLaw, LawSettings,
    DEFAULT_C2_BETA, DEFAULT_MAX_OBS, DEFAULT_C_DAMP, DEFAULT_D_DAMP_M,
    DEFAULT_C_CORE, DEFAULT_SLIDE_HEAD_ON,
)

LAT0, LON0 = 46.5191, 6.5668
_COS0 = math.cos(math.radians(LAT0))


# ------------------------------------------------- the controller's settings

def _flocking_defaults():
    """swarm_flocking.py's argparse defaults and limits, read from its
    SOURCE: {"--d-obs": 5.0, ..., "MAX_CMD_MPS": 6.0, "MAX_PITCH_MPS": 3.0}."""
    path = os.path.join(AOS, "swarm_flocking.py")
    with open(path, encoding="utf-8") as f:
        tree = ast.parse(f.read(), path)
    consts = {}
    for node in tree.body:
        if (isinstance(node, ast.Assign) and len(node.targets) == 1
                and isinstance(node.targets[0], ast.Name)):
            try:
                consts[node.targets[0].id] = ast.literal_eval(node.value)
            except (ValueError, SyntaxError, TypeError):
                pass

    def resolve(node):
        try:
            return ast.literal_eval(node)
        except (ValueError, SyntaxError, TypeError):
            pass
        if isinstance(node, ast.Name):
            if node.id in consts:
                return consts[node.id]
            for mod in (swarm_law, osb):
                if hasattr(mod, node.id):
                    return getattr(mod, node.id)
            return source_constant("joystick_controller.py", node.id)
        raise KeyError("default not resolvable")

    out = {}
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                and node.func.attr == "add_argument" and node.args):
            try:
                flag = ast.literal_eval(node.args[0])
            except (ValueError, SyntaxError, TypeError):
                continue
            for kw in node.keywords:
                if kw.arg == "default":
                    try:
                        out[flag] = resolve(kw.value)
                    except KeyError:
                        pass
    out["MAX_CMD_MPS"] = consts["MAX_CMD_MPS"]
    out["MAX_PITCH_MPS"] = source_constant("joystick_controller.py",
                                           "MAX_PITCH_MPS")
    return out


_FD = _flocking_defaults()
STICK = float(_FD["MAX_PITCH_MPS"])          # full stick on one axis, m/s
MINSEP_SCRIPT = float(_FD["--min-separation"])   # the script's default
MINSEP_CONFIG = 2.0                          # the operator's config
# swarm_law's fixed parts a study may vary (in this process only).
_LAW_CONSTANTS = ("MAX_DAMP_MPS", "C2_CORE", "MAX_CORE_MPS",
                  "CORE_RADIUS_FRACTION", "CORE_RADIUS_FILTER_S",
                  "CORE_STANDOFF_RATIO", "SLIDE_SPLIT_FRACTION",
                  "SLIDE_LOOK_AHEAD_M")
_LAW_CONSTANTS_0 = dict((k, getattr(swarm_law, k)) for k in _LAW_CONSTANTS)


def config(**over):
    """The settings of one run: swarm_flocking's defaults, then `over`.
    Keys are the script's flags with underscores (c2_beta, d_obs, ...); a key
    in capitals overrides one of swarm_law's fixed constants."""
    cfg = {
        "r0": _FD["--r0"], "c_vm": _FD["--c-vm"], "scale": _FD["--scale"],
        "d_obs": _FD["--d-obs"], "r0_obs": _FD["--r0-obs"],
        "c_obs": _FD["--c-obs"], "d_shield": _FD["--d-shield"],
        "neighbour_gap": _FD["--neighbour-gap"],
        "neighbour_decel": _FD["--neighbour-decel"],
        "ellipse_max_excess": _FD["--ellipse-max-excess"],
        "ellipse_cap": _FD["--ellipse-cap"],
        "c2_beta": DEFAULT_C2_BETA, "max_obs": DEFAULT_MAX_OBS,
        "c_damp": DEFAULT_C_DAMP, "d_damp": DEFAULT_D_DAMP_M,
        "c_core": DEFAULT_C_CORE, "slide_head_on": DEFAULT_SLIDE_HEAD_ON,
    }
    for k in over:
        if k not in cfg and k not in _LAW_CONSTANTS:
            raise KeyError("unknown setting %r" % k)
    cfg.update(over)
    return cfg


# Every newly ported term off (the obstacle gate is the new unsquared one).
OFF = {"c2_beta": 0.0, "max_obs": 0.0, "c_damp": 0.0, "c_core": 0.0,
       "slide_head_on": 0.0}


def baseline(**over):
    d = dict(OFF)
    d.update(over)
    return config(**d)


def build(cfg):
    """(olfati, avoid, law) exactly as swarm_flocking.main() builds them."""
    for k in _LAW_CONSTANTS:
        setattr(swarm_law, k, cfg.get(k, _LAW_CONSTANTS_0[k]))
    olfati = OlfatiSaber(r0_coh=cfg["r0"], c_vm=cfg["c_vm"],
                         scale=cfg["scale"])
    avoid = ObstacleAvoidance(
        d_obs_m=cfg["d_obs"], r0_obs_m=cfg["r0_obs"], c_obs=cfg["c_obs"],
        scale=cfg["scale"], d_shield_m=cfg["d_shield"],
        ellipse_cap=cfg["ellipse_cap"],
        ellipse_max_excess_m=cfg["ellipse_max_excess"],
        c2_beta=cfg["c2_beta"], max_obs=cfg["max_obs"])
    settings = LawSettings(
        nbr_gap=cfg["neighbour_gap"], nbr_decel=cfg["neighbour_decel"],
        c_damp=cfg["c_damp"], d_damp_m=cfg["d_damp"],
        hollow_core=cfg["c_core"] > 0, c_core=cfg["c_core"],
        slide_head_on=cfg["slide_head_on"], max_cmd=_FD["MAX_CMD_MPS"],
        min_stick_mps=0.1 * _FD["MAX_PITCH_MPS"])
    return olfati, avoid, FlockLaw(olfati, avoid, settings)


# ------------------------------------------------------------ the fleet model

class Model(object):
    """The measured aircraft and telemetry model (module docstring)."""

    def __init__(self, dead=0.40, up_frac=0.5, tau=0.25, acc=4.75,
                 wander=0.045, wander_tc=1.4, pos_noise=0.003, period=0.2,
                 jitter=0.05, loss=0.01, tick=0.03, send=0.05, app=0.05,
                 low_lo=0.15, low_hi=0.25, low_gain=0.4, vel_step=0.1,
                 dt=0.01):
        self.dead = dead            # uplink + downlink delay, s
        self.up_frac = up_frac      # share of it on the uplink
        self.tau = tau              # velocity time constant, s
        self.acc = acc              # acceleration limit, m/s^2
        self.wander = wander        # hover wander sigma, m/s per axis
        self.wander_tc = wander_tc
        self.pos_noise = pos_noise  # m
        self.period = period        # telemetry sample period, s
        self.jitter = jitter        # arrival jitter sigma, s
        self.loss = loss            # share of samples lost
        self.tick = tick            # control tick, s
        self.send = send            # send-thread period, s
        self.app = app              # the app's own VS re-send period, s
        self.low_lo = low_lo
        self.low_hi = low_hi
        self.low_gain = low_gain
        self.vel_step = vel_step    # telemetry velocity truncation, m/s
        self.dt = dt                # physics step, s

    def but(self, **kw):
        m = Model()
        m.__dict__.update(self.__dict__)
        for k in kw:
            if k not in m.__dict__:
                raise KeyError(k)
        m.__dict__.update(kw)
        return m


NOMINAL = Model()
# The corners of what the flights leave open. "worst" is the longest sum
# (0.70 s) with the most of it as dead time; "best" the shortest, mostly lag.
MODELS = {
    "nom": NOMINAL,
    "up": NOMINAL.but(up_frac=1.0),
    "down": NOMINAL.but(up_frac=0.0),
    "worst": NOMINAL.but(dead=0.50, tau=0.20),
    "worst-up": NOMINAL.but(dead=0.50, tau=0.20, up_frac=1.0),
    "worst-down": NOMINAL.but(dead=0.50, tau=0.20, up_frac=0.0),
    "lag": NOMINAL.but(dead=0.40, tau=0.30),
    "best": NOMINAL.but(dead=0.30, tau=0.30),
    "quiet": NOMINAL.but(wander=0.0, pos_noise=0.0),
    "windy": NOMINAL.but(wander=0.07),
}


# ------------------------------------------------------------------ the world

def _latlon(n, e):
    return (LAT0 + n / osb.EARTH_M_PER_DEG,
            LON0 + e / (osb.EARTH_M_PER_DEG * _COS0))


class World(object):
    """Obstacles and a geofence given in local metres, stored as the lat/lon
    records shapes.json holds and turned back into the tick's shapes the way
    swarm_flocking.run() does it (ellipse when the obstacle gets one, else
    rectangle or polygon)."""

    def __init__(self):
        self.obstacles = []
        self.fence = None

    def rect(self, n0, n1, e0, e1):
        a, b = _latlon(n0, e0), _latlon(n1, e1)
        ob = osb.normalize_obstacle(a[0], a[1], b[0], b[1])
        assert ob is not None
        ob["id"] = len(self.obstacles) + 1
        self.obstacles.append(ob)
        return self

    def poly(self, ring_ne):
        ob = osb.normalize_polygon_obstacle(
            [list(_latlon(n, e)) for n, e in ring_ne])
        assert ob is not None
        ob["id"] = len(self.obstacles) + 1
        self.obstacles.append(ob)
        return self

    def set_fence(self, ring_ne):
        self.fence = osb.validate_fence(
            [list(_latlon(n, e)) for n, e in ring_ne])
        assert self.fence is not None
        return self

    def shapes(self, avoid):
        """((rects, fence, polys, ells), solids, kinds): the law's shapes,
        every obstacle's true footprint ring, and how each is avoided."""
        rects, polys, ells, solids, kinds = [], [], [], [], []
        for ob in self.obstacles:
            ell = osb.avoidance_ellipse(ob, avoid.ellipse_cap,
                                        avoid.ellipse_max_excess_m)
            solids.append(osb.obstacle_ring_ne(ob, LAT0, LON0))
            if ell is not None:
                ells.append(osb.ellipse_to_ne(ell, LAT0, LON0))
                kinds.append("ellipse")
            elif ob.get("kind") != "poly":
                rects.append(osb.rect_to_ne(ob, LAT0, LON0))
                kinds.append("rect")
            else:
                polys.append(osb.polygon_to_ne(ob["vertices"], LAT0, LON0))
                kinds.append("poly")
        fence = (osb.polygon_to_ne(self.fence, LAT0, LON0)
                 if self.fence else None)
        return (rects, fence, polys, ells), solids, kinds


# ------------------------------------------------------------- the simulation

class Sim(object):
    """One flight. `stick` is [(t_from, v_north, v_east), ...]; `starts` the
    drones' positions [(n, e), ...] (ids 1..N in that order)."""

    def __init__(self, model, cfg, world, starts, d_ref_m, stick, seed=1):
        self.m = model
        self.cfg = cfg
        self.olfati, self.avoid, self.law = build(cfg)
        world = world or World()
        self.shapes, self.solids, self.kinds = world.shapes(self.avoid)
        self.fence = self.shapes[1]
        self.d_ref = d_ref_m / self.olfati.scale
        self.stick = sorted(stick)
        self.rng = random.Random(seed)
        n = len(starts)
        self.n = n
        rng = self.rng
        self.pn = [float(p[0]) for p in starts]
        self.pe = [float(p[1]) for p in starts]
        self.vn = [0.0] * n
        self.ve = [0.0] * n
        self.wn = [rng.gauss(0.0, model.wander) for _ in range(n)]
        self.we = [rng.gauss(0.0, model.wander) for _ in range(n)]
        self.un = [0.0] * n             # the command acting at the aircraft
        self.ue = [0.0] * n
        self.rn = [0.0] * n             # the newest command at the RC's app
        self.re = [0.0] * n
        self.next_app = [rng.uniform(0.0, model.app) for _ in range(n)]
        self.upq = [deque() for _ in range(n)]
        self.downq = [[] for _ in range(n)]
        self.sent = [(0.0, 0.0)] * n    # what the controller is sending
        self.vs = [True] * n            # False = GPS hover (VS disabled)
        self.meas = [((self.pn[i], self.pe[i]), (0.0, 0.0))
                     for i in range(n)]
        self.next_sample = [rng.uniform(0.0, model.period) for _ in range(n)]
        self.next_send = [rng.uniform(0.0, model.send) for _ in range(n)]
        self.next_tick = rng.uniform(0.0, model.tick)
        self.last_tick_t = 0.0
        self.t = 0.0
        self.seq = 0
        self.removed = set()            # fenced out
        # Loop-gain test: from t_from on, every command is multiplied by g.
        # Where the swarm is held at rest (the law's terms sum to zero) that
        # leaves the resting point alone and multiplies every loop gain by g.
        self.gain = None                # (t_from, g)
        self.pending_disable = {}
        # ---- the record
        self.T = []
        self.P = []                     # true positions per tick
        self.V = []                     # true velocities per tick
        self.CLR = []                   # true clearance to the footprints
        self.FCLR = []                  # true clearance to the fence
        self.CORE = []                  # the hollow core's radius
        self.TERMS = None               # set to [] to log command() dicts
        self.trip = {}                  # threshold -> (t, a, b, d) measured
        self.thresholds = (MINSEP_CONFIG, MINSEP_SCRIPT)
        self.min_pair = (1e9, 0.0, 0, 0)
        self.max_closing = 0.0          # m/s, pairs within 8 m (true)
        self._last_d = {}
        self.breached = []

    # -- physics, one step
    def _physics(self):
        m = self.m
        dt = m.dt
        t = self.t
        rng = self.rng
        tau = m.tau
        acc = m.acc
        k_w = dt / m.wander_tc
        s_w = m.wander * math.sqrt(2.0 * k_w)
        up = m.dead * m.up_frac
        down = m.dead - up
        for i in range(self.n):
            q = self.upq[i]
            while q and q[0][0] <= t:
                _, self.rn[i], self.re[i] = q.popleft()
            if t >= self.next_app[i]:
                # the app hands its newest command to the aircraft at 20 Hz
                self.next_app[i] += m.app
                self.un[i] = self.rn[i]
                self.ue[i] = self.re[i]
            if self.vs[i]:
                un = self.un[i]
                ue = self.ue[i]
                mag = math.hypot(un, ue)
                if mag < m.low_hi:
                    g = m.low_gain
                    if mag > m.low_lo:
                        g += (1.0 - m.low_gain) * (mag - m.low_lo) / (
                            m.low_hi - m.low_lo)
                    un *= g
                    ue *= g
            else:
                un = ue = 0.0           # GPS hover
            an = (un - self.vn[i]) / tau
            ae = (ue - self.ve[i]) / tau
            a = math.hypot(an, ae)
            if a > acc:
                an *= acc / a
                ae *= acc / a
            self.vn[i] += an * dt
            self.ve[i] += ae * dt
            if s_w > 0.0:
                self.wn[i] += -self.wn[i] * k_w + s_w * rng.gauss(0.0, 1.0)
                self.we[i] += -self.we[i] * k_w + s_w * rng.gauss(0.0, 1.0)
            tvn = self.vn[i] + self.wn[i]
            tve = self.ve[i] + self.we[i]
            self.pn[i] += tvn * dt
            self.pe[i] += tve * dt
            if t >= self.next_sample[i]:
                self.next_sample[i] += m.period
                if rng.random() >= m.loss:
                    late = max(0.0, down + (rng.gauss(0.0, m.jitter)
                                            if m.jitter > 0 else 0.0))
                    pn = self.pn[i]
                    pe = self.pe[i]
                    if m.pos_noise > 0:
                        pn += rng.gauss(0.0, m.pos_noise)
                        pe += rng.gauss(0.0, m.pos_noise)
                    q_v = m.vel_step
                    if q_v > 0:
                        tvn = math.trunc(tvn / q_v) * q_v
                        tve = math.trunc(tve / q_v) * q_v
                    self.seq += 1
                    heapq.heappush(self.downq[i], (t + late, self.seq,
                                                   ((pn, pe), (tvn, tve))))
            if t >= self.next_send[i]:
                self.next_send[i] += m.send
                sn, se = self.sent[i]
                q.append((t + up, sn, se))
        self.t = t + dt

    def stick_at(self, t):
        v = (0.0, 0.0)
        for t0, vn, ve in self.stick:
            if t0 <= t:
                v = (vn, ve)
            else:
                break
        return v

    # -- one control tick, as swarm_flocking.run() does it
    def _tick(self):
        t = self.t
        n = self.n
        dt = t - self.last_tick_t
        self.last_tick_t = t
        for i in range(n):
            q = self.downq[i]
            while q and q[0][0] <= t:
                self.meas[i] = heapq.heappop(q)[2]
        snap = dict((i, self.meas[i]) for i in range(n))
        # min-separation on the snapshot: recorded, the flight goes on
        for thr in self.thresholds:
            if thr in self.trip:
                continue
            for a in range(n):
                pa = snap[a][0]
                for b in range(a + 1, n):
                    pb = snap[b][0]
                    d = math.hypot(pa[0] - pb[0], pa[1] - pb[1])
                    if d < thr:
                        self.trip[thr] = (t, a + 1, b + 1, d)
                        break
                if thr in self.trip:
                    break
        # geofence cut-off
        if self.fence is not None:
            for i in range(n):
                if i in self.removed:
                    continue
                p = snap[i][0]
                if osb.point_in_polygon(p[0], p[1], self.fence):
                    continue
                self.removed.add(i)
                self.sent[i] = (0.0, 0.0)
                self.pending_disable[i] = t + 0.4
                self.breached.append((t, i + 1))
        for i in list(self.pending_disable):
            if t >= self.pending_disable[i]:
                self.vs[i] = False
                del self.pending_disable[i]
        stick = self.stick_at(t)
        nbr_state = dict((j, (snap[j][0], self.sent[j])) for j in range(n))
        removed = self.removed
        tick = self.law.begin_tick(
            dict((j, snap[j]) for j in range(n) if j not in removed),
            stick, self.d_ref, self.shapes, dt, True)
        terms = [] if self.TERMS is not None else None
        new_sent = list(self.sent)
        g = (self.gain[1] if self.gain is not None and t >= self.gain[0]
             else 1.0)
        for i in range(n):
            if i in removed:
                if terms is not None:
                    terms.append(None)
                continue
            pos, vel = snap[i]
            cmd = self.law.command(
                pos, vel, 0.0,
                [snap[j] for j in range(n) if j != i and j not in removed],
                [snap[j] for j in range(n) if j != i],
                [nbr_state[j] for j in range(n) if j != i], 1.0)
            # run() updates each drone as it goes; nbr_state was snapshotted
            # before the loop, so the order cannot matter there either.
            new_sent[i] = (cmd["v_n"] * g, cmd["v_e"] * g)
            if terms is not None:
                terms.append(cmd)
        self.sent = new_sent
        if terms is not None:
            self.TERMS.append(terms)
        self._record(t, tick, dt)

    def _record(self, t, tick, dt):
        n = self.n
        P = tuple((self.pn[i], self.pe[i]) for i in range(n))
        self.T.append(t)
        self.P.append(P)
        self.V.append(tuple((self.vn[i] + self.wn[i], self.ve[i] + self.we[i])
                            for i in range(n)))
        self.CORE.append(tick["core_r"])
        best = self.min_pair
        last = self._last_d
        for a in range(n):
            pa = P[a]
            for b in range(a + 1, n):
                d = math.hypot(pa[0] - P[b][0], pa[1] - P[b][1])
                if d < best[0]:
                    best = (d, t, a + 1, b + 1)
                if d < 8.0 and dt > 0:
                    prev = last.get((a, b))
                    if prev is not None and (prev - d) / dt > self.max_closing:
                        self.max_closing = (prev - d) / dt
                last[(a, b)] = d
        self.min_pair = best
        if self.solids:
            row = []
            for p in P:
                c = 1e9
                for ring in self.solids:
                    d = osb.closest_point_on_polygon(p[0], p[1], ring)[2]
                    if osb.point_in_polygon(p[0], p[1], ring):
                        d = -d
                    if d < c:
                        c = d
                row.append(c)
            self.CLR.append(row)
        if self.fence is not None:
            row = []
            for p in P:
                d = osb.closest_point_on_polygon(p[0], p[1], self.fence)[2]
                if not osb.point_in_polygon(p[0], p[1], self.fence):
                    d = -d
                row.append(d)
            self.FCLR.append(row)

    def run(self, duration):
        end = self.t + duration - 1e-9
        while self.t < end:
            self._physics()
            if self.t >= self.next_tick:
                self.next_tick += self.m.tick
                self._tick()
        return self

    # -- reading the record
    def idx(self, t0, t1):
        T = self.T
        return [k for k in range(len(T)) if t0 <= T[k] < t1]

    def tripped(self, thr):
        return thr in self.trip

    def min_pair_in(self, t0, t1):
        best = 1e9
        for k in self.idx(t0, t1):
            P = self.P[k]
            for a in range(self.n):
                for b in range(a + 1, self.n):
                    d = math.hypot(P[a][0] - P[b][0], P[a][1] - P[b][1])
                    if d < best:
                        best = d
        return best

    def min_clear(self, t0=0.0, t1=1e9, fence=False):
        rows = self.FCLR if fence else self.CLR
        best = 1e9
        for k in self.idx(t0, t1):
            c = min(rows[k])
            if c < best:
                best = c
        return best

    def centroid(self, k):
        P = self.P[k]
        return (sum(p[0] for p in P) / self.n, sum(p[1] for p in P) / self.n)


# ------------------------------------------------------------------- analysis

def osc(ts, xs, t0, t1, hp=6.0):
    """Oscillation of a series inside [t0, t1), about its own moving average
    over `hp` seconds (taken from the WHOLE series, so a slow drift or a
    formation rearranging itself is not counted; periods up to ~hp pass):
    {"p2p", "rms", "period" (0 = none found), "growth" (rms of the second
    half / first half)}."""
    none = {"p2p": 0.0, "rms": 0.0, "period": 0.0, "growth": 1.0}
    n = len(xs)
    if n < 8:
        return none
    dt = (ts[-1] - ts[0]) / (n - 1)
    h = max(1, int(round(0.5 * hp / dt)))
    cs = [0.0]
    for x in xs:
        cs.append(cs[-1] + x)
    r = []
    tt = []
    for k in range(n):
        if ts[k] < t0 or ts[k] >= t1:
            continue
        lo = max(0, k - h)
        hi = min(n, k + h + 1)
        r.append(xs[k] - (cs[hi] - cs[lo]) / (hi - lo))
        tt.append(ts[k])
    m = len(r)
    if m < 8:
        return none
    rms = math.sqrt(sum(v * v for v in r) / m)
    thr = 0.5 * rms
    flips = []
    state = 0
    for k in range(m):
        sgn = 1 if r[k] > thr else (-1 if r[k] < -thr else 0)
        if sgn and sgn != state:
            if state:
                flips.append(tt[k])
            state = sgn
    period = (2.0 * (flips[-1] - flips[0]) / (len(flips) - 1)
              if len(flips) >= 3 else 0.0)
    half = m // 2
    r1 = math.sqrt(sum(v * v for v in r[:half]) / half)
    r2 = math.sqrt(sum(v * v for v in r[half:]) / (m - half))
    return {"p2p": max(r) - min(r), "rms": rms, "period": period,
            "growth": r2 / r1 if r1 > 1e-9 else 1.0}


def worst_osc(series_list, ts, t0, t1):
    """The series with the largest rms: its osc() dict."""
    best = {"p2p": 0.0, "rms": 0.0, "period": 0.0, "growth": 1.0}
    for xs in series_list:
        o = osc(ts, xs, t0, t1)
        if o["rms"] > best["rms"]:
            best = o
    return best


def _mean_in(ts, xs, t0, t1):
    v = [xs[k] for k in range(len(ts)) if t0 <= ts[k] < t1]
    return sum(v) / len(v) if v else 0.0


def lattice_osc(sim, t0, t1, near_m=None):
    """Worst oscillation of a pair distance in the window (pairs whose mean
    distance there is under near_m, when given)."""
    out = []
    for a in range(sim.n):
        for b in range(a + 1, sim.n):
            xs = [math.hypot(P[a][0] - P[b][0], P[a][1] - P[b][1])
                  for P in sim.P]
            if near_m is None or _mean_in(sim.T, xs, t0, t1) < near_m:
                out.append(xs)
    return worst_osc(out, sim.T, t0, t1)


def clear_osc(sim, t0, t1, fence=False, within_m=None):
    """Worst oscillation of a drone's clearance to the obstacle. With
    within_m, only the drones that stay nearer than that for the whole
    window: the row held against the obstacle, not one still joining it."""
    rows = sim.FCLR if fence else sim.CLR
    ks = sim.idx(t0, t1)
    out = []
    for i in range(sim.n):
        xs = [row[i] for row in rows]
        if within_m is None or max(xs[k] for k in ks) < within_m:
            out.append(xs)
    if not out:
        # nobody stayed that near: an oscillation that throws the row out of
        # the field must not read as "no oscillation"
        out = [[row[i] for row in rows] for i in range(sim.n)]
    return worst_osc(out, sim.T, t0, t1)


def speed_rms(sim, t0, t1):
    """rms speed of the drones relative to the swarm's mean velocity, m/s
    (the hover wander alone gives about wander * sqrt(2))."""
    acc = 0.0
    cnt = 0
    for k in sim.idx(t0, t1):
        V = sim.V[k]
        mn = sum(v[0] for v in V) / sim.n
        me = sum(v[1] for v in V) / sim.n
        for v in V:
            acc += (v[0] - mn) ** 2 + (v[1] - me) ** 2
            cnt += 1
    return math.sqrt(acc / cnt) if cnt else 0.0


def hull_count(points):
    return len(osb.convex_hull(points))


def nn_dist(points):
    """Smallest and mean nearest-neighbour distance."""
    best = []
    for a, p in enumerate(points):
        best.append(min(math.hypot(p[0] - q[0], p[1] - q[1])
                        for b, q in enumerate(points) if b != a))
    return min(best), sum(best) / len(best)


# ---------------------------------------------------------------- formations

_START_CACHE = {}


def settled(n, d_ref_m, seed=1):
    """A formation at rest under the cohesion law alone (found with the real
    OlfatiSaber on an ideal, delay-free fleet), centred on (0, 0)."""
    key = (n, d_ref_m, seed)
    if key in _START_CACHE:
        return list(_START_CACHE[key])
    olfati = OlfatiSaber(r0_coh=_FD["--r0"], c_vm=0.0, scale=_FD["--scale"])
    rng = random.Random(7919 * n + 31 * seed + int(d_ref_m * 10))
    r0 = 0.6 * (d_ref_m + 2.6) * math.sqrt(n)
    pts = []
    while len(pts) < n:
        p = (rng.uniform(-r0, r0), rng.uniform(-r0, r0))
        if math.hypot(p[0], p[1]) <= r0:
            pts.append(p)
    d_ref = d_ref_m / olfati.scale
    zero = (0.0, 0.0)
    for _ in range(4000):
        worst = 0.0
        new = []
        for i in range(n):
            f = olfati.GetSwarmAcceleration(
                pts[i], zero, [(pts[j], zero) for j in range(n) if j != i],
                d_ref)
            mag = math.hypot(f[0], f[1])
            worst = max(worst, mag)
            step = 0.5
            if mag * step > 0.5:
                step = 0.5 / mag
            new.append((pts[i][0] + f[0] * step, pts[i][1] + f[1] * step))
        pts = new
        if worst < 1e-3:
            break
    cn = sum(p[0] for p in pts) / n
    ce = sum(p[1] for p in pts) / n
    pts = [(p[0] - cn, p[1] - ce) for p in pts]
    _START_CACHE[key] = tuple(pts)
    return pts


def compact(n, seed=1, min_d=3.3):
    """A compact random start: n points in a disc, no pair under min_d."""
    rng = random.Random(104729 * n + seed)
    r0 = 0.62 * min_d * math.sqrt(n) + 0.5
    while True:
        pts = []
        tries = 0
        while len(pts) < n and tries < 4000:
            tries += 1
            p = (rng.uniform(-r0, r0), rng.uniform(-r0, r0))
            if math.hypot(p[0], p[1]) > r0:
                continue
            if all(math.hypot(p[0] - q[0], p[1] - q[1]) >= min_d
                   for q in pts):
                pts.append(p)
        if len(pts) == n:
            cn = sum(p[0] for p in pts) / n
            ce = sum(p[1] for p in pts) / n
            return [(p[0] - cn, p[1] - ce) for p in pts]
        r0 *= 1.05


def radius(points):
    return max(math.hypot(p[0], p[1]) for p in points)


# ------------------------------------------------------------------ scenarios
# Each returns a dict: world, starts, stick, dur, and its own marks.

def sc_open(n, d_ref_m, seed=1):
    """Open sky: hover, cruise, stop, cruise, full reversal, stop."""
    return {"world": None, "starts": settled(n, d_ref_m, seed),
            "stick": [(0.0, 0.0, 0.0), (15.0, STICK, 0.0), (27.0, 0.0, 0.0),
                      (35.0, STICK, 0.0), (43.0, -STICK, 0.0),
                      (53.0, 0.0, 0.0)],
            "dur": 63.0, "hover": (3.0, 15.0), "cruise": (19.0, 27.0),
            "stop": (27.0, 35.0), "reverse": (43.0, 53.0),
            "rest": (56.0, 63.0)}


def _face_ring(wall_n, rot_deg=8.0):
    """An L-shaped block whose long face crosses the swarm's path at wall_n,
    turned rot_deg so the face is not on an axis."""
    base = [(0.0, -70.0), (0.0, 70.0), (30.0, 70.0), (30.0, 55.0),
            (12.0, 55.0), (12.0, -70.0)]
    c = math.cos(math.radians(rot_deg))
    s = math.sin(math.radians(rot_deg))
    return [(wall_n + n * c - e * s, n * s + e * c) for n, e in base]


def sc_wall(n, d_ref_m, seed=1, kind="rect", hold=30.0, run_up=25.0,
            diag=False):
    """Full stick into a long wall (rectangle), a footprint polygon or the
    geofence, held `hold` seconds, then released."""
    starts = settled(n, d_ref_m, seed)
    wall_n = max(p[0] for p in starts) + run_up
    w = World()
    if kind == "rect":
        w.rect(wall_n, wall_n + 12.0, -90.0, 90.0)
    elif kind == "poly":
        w.poly(_face_ring(wall_n))
    elif kind == "fence":
        w.set_fence([(-90.0, -90.0), (-90.0, 90.0), (wall_n, 90.0),
                     (wall_n, -90.0)])
    else:
        raise ValueError(kind)
    t1 = 3.0 + hold
    arr = 3.0 + run_up / STICK
    return {"world": w, "starts": starts, "kind": kind, "wall_n": wall_n,
            "stick": [(0.0, 0.0, 0.0),
                      (3.0, STICK, STICK if diag else 0.0), (t1, 0.0, 0.0)],
            "dur": t1 + 8.0,
            # the ring-down after the front row arrives, then the steady hold
            "ring": (arr + 3.0, min(arr + 12.0, t1)),
            "hold": (t1 - min(10.0, hold / 2.0), t1), "after": (t1, t1 + 8.0)}


def sc_pull(n, d_ref_m, seed=1, south=1, gap=6.0, dur=40.0):
    """No stick: `south` drones on one side of a thin long wall, the rest on
    the other. Cohesion alone pulls them at it."""
    w = World().rect(-1.5, 1.5, -90.0, 90.0)
    a = settled(south, d_ref_m, seed) if south > 1 else [(0.0, 0.0)]
    b = settled(n - south, d_ref_m, seed) if n - south > 1 else [(0.0, 0.0)]
    top = max(p[0] for p in a)
    bot = min(p[0] for p in b)
    starts = ([(p[0] - top - 1.5 - gap, p[1]) for p in a]
              + [(p[0] - bot + 1.5 + gap, p[1]) for p in b])
    return {"world": w, "starts": starts, "stick": [(0.0, 0.0, 0.0)],
            "dur": dur, "ring": (4.0, 16.0), "hold": (dur - 10.0, dur),
            "south": south}


BUILDINGS = {"8x8": (8.0, 8.0), "6x15": (6.0, 15.0), "10x6": (10.0, 6.0)}


def sc_building(n, d_ref_m, seed=1, bld="8x8", off=0.0, run_up=30.0):
    """Full stick north at a compact building (along x across, metres) whose
    centre is `off` metres east of the swarm's track; released beyond it."""
    along, across = BUILDINGS[bld] if isinstance(bld, str) else bld
    starts = settled(n, d_ref_m, seed)
    rad = radius(starts)
    face = max(p[0] for p in starts) + run_up
    w = World().rect(face, face + along, off - across / 2.0,
                     off + across / 2.0)
    gate = face + along + rad + 25.0          # everyone must get past this
    # 20 s more than a free flight needs: time to find the way round
    t1 = 2.0 + (gate + rad + 10.0) / STICK + 20.0
    return {"world": w, "starts": starts, "face": face, "gate": gate,
            "stick": [(0.0, 0.0, 0.0), (2.0, STICK, 0.0), (t1, 0.0, 0.0)],
            "dur": t1 + 12.0, "release": t1, "rad": rad}


def sc_core(n, d_ref_m, seed=1, settle=60.0):
    """Compact random start, hover `settle` s, cruise 15 s, stop 15 s."""
    return {"world": None, "starts": compact(n, seed),
            "stick": [(0.0, 0.0, 0.0), (settle, STICK, 0.0),
                      (settle + 15.0, 0.0, 0.0)],
            "dur": settle + 30.0, "settle": settle,
            "hover": (settle - 15.0, settle),
            "cruise": (settle + 5.0, settle + 15.0),
            "rest": (settle + 20.0, settle + 30.0)}


def sc_contract(n, d_ref_m, seed=1, factor=1.6, dur=30.0):
    """No stick: the settled formation stretched by `factor`, let go."""
    return {"world": None,
            "starts": [(p[0] * factor, p[1] * factor)
                       for p in settled(n, d_ref_m, seed)],
            "stick": [(0.0, 0.0, 0.0)], "dur": dur, "hold": (dur - 12.0, dur)}


def fly(sc, cfg, model=NOMINAL, d_ref_m=8.0, seed=1, terms=False):
    sim = Sim(model, cfg, sc["world"], sc["starts"], d_ref_m, sc["stick"],
              seed)
    sim.gain = sc.get("gain")
    if terms:
        sim.TERMS = []
    return sim.run(sc["dur"])


# ---------------------------------------------------------------- the studies

def _p(*cols):
    print("  ".join(str(c) for c in cols), flush=True)


def _f(x, nd=2):
    return ("%." + str(nd) + "f") % x


def _trip(sim):
    return "".join("T" if sim.tripped(th) else "-" for th in sim.thresholds)


def _args_list(text, cast):
    return [cast(x) for x in text.split(",") if x != ""]


def _bare_loop_unstable(kind, k, model, dur=40.0):
    """A bare feedback loop on the fleet model (no law, no noise, no
    saturation): True when a small kick grows. kind: "self" (a drone damping
    its own measured velocity), "pair" (two damping their closing speed),
    "pos" (position feedback)."""
    sim = Sim(model.but(wander=0.0, pos_noise=0.0, loss=0.0, low_gain=1.0,
                        acc=1e9, vel_step=0.0),
              baseline(), None, [(0.0, 0.0), (0.0, 200.0)], 8.0,
              [(0.0, 0.0, 0.0)], 1)
    sim.vn[0] = 0.3
    peak_early = peak_late = 0.0
    while sim.t < dur:
        sim._physics()
        if sim.t >= sim.next_tick:
            sim.next_tick += model.tick
            for i in range(2):
                q = sim.downq[i]
                while q and q[0][0] <= sim.t:
                    sim.meas[i] = heapq.heappop(q)[2]
            (p0, v0), (p1, v1) = sim.meas
            if kind == "self":
                sim.sent = [(-k * v0[0], 0.0), (0.0, 0.0)]
            elif kind == "pair":
                sim.sent = [(-k * (v0[0] - v1[0]), 0.0),
                            (-k * (v1[0] - v0[0]), 0.0)]
            else:
                sim.sent = [(-k * p0[0], 0.0), (0.0, 0.0)]
        v = abs(sim.vn[0])
        if sim.t < dur / 2:
            peak_early = max(peak_early, v)
        else:
            peak_late = max(peak_late, v)
    return peak_late > peak_early


def critical_gain(kind, model):
    """The gain at which that bare loop goes unstable (bisection)."""
    lo, hi = {"self": (0.5, 3.0), "pair": (0.25, 2.0), "pos": (0.5, 5.0)}[kind]
    for _ in range(12):
        mid = 0.5 * (lo + hi)
        if _bare_loop_unstable(kind, mid, model):
            hi = mid
        else:
            lo = mid
    return 0.5 * (lo + hi)


def study_calib(a):
    """The three instability gains of the model, against the measured ones
    (self-damping 1.44, pair damping ~0.72, position feedback ~2.3 1/s)."""
    _p("model       self-damp  pair-damp  position (1/s)")
    for name in _args_list(a.models, str):
        model = MODELS[name]
        _p("%-10s  %8.2f  %9.2f  %8.2f"
           % (name, critical_gain("self", model),
              critical_gain("pair", model), critical_gain("pos", model)))


STUDIES = {}


def study(fn):
    STUDIES[fn.__name__[len("study_"):]] = fn
    return fn


study(study_calib)


def _settings(a):
    """[(label, cfg)] from --base and --set ("k=v,k=v;k=v" = alternatives)."""
    base = baseline if a.base == "off" else config
    out = []
    for alt in (a.set.split(";") if a.set else [""]):
        kv = {}
        for item in alt.split(","):
            if item:
                k, v = item.split("=")
                kv[k] = float(v)
        out.append((alt or a.base, base(**kv)))
    return out


def _grid(a):
    for n in _args_list(a.drones, int):
        for d_ref in _args_list(a.dref, float):
            for mname in _args_list(a.models, str):
                yield n, d_ref, mname, MODELS[mname]


@study
def study_open(a):
    """A(i) open sky: hover, cruise, stop, reversal (lattice oscillation,
    closest pair)."""
    _p("n  dref model  setting | nn0  | minpair trip | hover: rms  p2p  per "
       "vrms | cruise m/s | reverse: minpair close | rest: rms  p2p  per")
    for n, d_ref, mname, model in _grid(a):
        for label, cfg in _settings(a):
            agg = None
            for seed in range(1, a.seeds + 1):
                sc = sc_open(n, d_ref, seed)
                sim = fly(sc, cfg, model, d_ref, seed)
                ho = lattice_osc(sim, *sc["hover"])
                re = lattice_osc(sim, *sc["rest"])
                ks = sim.idx(*sc["cruise"])
                c0, c1 = sim.centroid(ks[0]), sim.centroid(ks[-1])
                speed = math.hypot(c1[0] - c0[0], c1[1] - c0[1]) / (
                    sim.T[ks[-1]] - sim.T[ks[0]])
                row = [nn_dist(sc["starts"])[0], sim.min_pair[0],
                       _trip(sim), ho["rms"], ho["p2p"], ho["period"],
                       speed_rms(sim, *sc["hover"]), speed,
                       sim.min_pair_in(*sc["reverse"]), sim.max_closing,
                       re["rms"], re["p2p"], re["period"]]
                if agg is None:
                    agg = row
                else:
                    for k, how in enumerate("mm^MMMMmmMMMM"):
                        if how == "m":
                            agg[k] = min(agg[k], row[k])
                        elif how == "M":
                            agg[k] = max(agg[k], row[k])
                        else:
                            agg[k] = "".join(
                                "T" if "T" in (x, y) else "-"
                                for x, y in zip(agg[k], row[k]))
            _p("%-2d %-4g %-6s %-14s | %4.2f | %5.2f   %s   | %4.2f %5.2f "
               "%4.1f %5.3f | %5.2f | %5.2f %5.2f | %4.2f %5.2f %4.1f"
               % ((n, d_ref, mname, label) + tuple(agg)))


def _wall_row(sim, sc, cfg):
    fence = sc["kind"] == "fence"
    h0, h1 = sc["hold"]
    near = cfg["d_obs"] + 1.0
    co = clear_osc(sim, h0, h1, fence, within_m=near)
    ro = clear_osc(sim, sc["ring"][0], sc["ring"][1], fence, within_m=near)
    rows = sim.FCLR if fence else sim.CLR
    ks = sim.idx(h0, h1)
    sits = min(sum(rows[k][i] for k in ks) / len(ks) for i in range(sim.n))
    return {"clear": sim.min_clear(fence=fence), "sits": sits,
            "pair": sim.min_pair[0], "close": sim.max_closing,
            "t2": sim.tripped(MINSEP_CONFIG), "t3": sim.tripped(MINSEP_SCRIPT),
            "rms": co["rms"], "p2p": co["p2p"], "per": co["period"],
            "grow": co["growth"], "vrms": speed_rms(sim, h0, h1),
            "rp2p": ro["p2p"], "rper": ro["period"], "rgrow": ro["growth"],
            "lat": lattice_osc(sim, h0, h1)["p2p"],
            "breach": len(sim.breached)}


def _agg_print(head, rows):
    """One line from several seeds' row dicts: worst case of each."""
    def lo(k):
        return min(r[k] for r in rows)

    def hi(k):
        return max(r[k] for r in rows)
    worst = max(rows, key=lambda r: r["rms"])
    ring = max(rows, key=lambda r: r["rp2p"])
    _p("%s | %5.2f %5.2f | %5.2f %5.2f  %d/%d %d/%d | %5.2f %4.1f %4.2f | "
       "%4.2f %5.2f %4.1f %4.2f | %5.3f %5.2f | %d"
       % (head, lo("clear"), lo("sits"), lo("pair"), hi("close"),
          sum(r["t2"] for r in rows), len(rows),
          sum(r["t3"] for r in rows), len(rows),
          ring["rp2p"], ring["rper"], ring["rgrow"],
          worst["rms"], worst["p2p"], worst["per"], worst["grow"],
          hi("vrms"), hi("lat"), sum(r["breach"] for r in rows)))


_WALL_HEAD = ("n  dref model  kind  setting | clear  sits | minpair close "
              "trip2 trip3 | ring: p2p per grow | hold: rms  p2p  per grow "
              "| vrms  lattice-p2p | "
              "breach")


@study
def study_wall(a):
    """A(ii) full stick into a wall / footprint / geofence, held 30 s
    (--only rect,poly,fence[,diag])."""
    only = _args_list(a.only or "rect,poly,fence", str)
    _p(_WALL_HEAD)
    for n, d_ref, mname, model in _grid(a):
        for kind in [k for k in only if k != "diag"]:
            for label, cfg in _settings(a):
                rows = []
                for seed in range(1, a.seeds + 1):
                    sc = sc_wall(n, d_ref, seed, kind, diag="diag" in only)
                    rows.append(_wall_row(fly(sc, cfg, model, d_ref, seed),
                                          sc, cfg))
                _agg_print("%-2d %-4g %-6s %-5s %-14s"
                           % (n, d_ref, mname, kind, label), rows)


@study
def study_pull(a):
    """A(iii) no stick: cohesion pulls drones at a thin wall from both sides
    (--only 1,half: how many drones stand alone south of it)."""
    only = _args_list(a.only or "1,half", str)
    _p(_WALL_HEAD.replace("kind ", "south"))
    for n, d_ref, mname, model in _grid(a):
        for which in only:
            south = n // 2 if which == "half" else int(which)
            for label, cfg in _settings(a):
                rows = []
                for seed in range(1, a.seeds + 1):
                    sc = sc_pull(n, d_ref, seed, south)
                    sc["kind"] = "rect"
                    rows.append(_wall_row(fly(sc, cfg, model, d_ref, seed),
                                          sc, cfg))
                _agg_print("%-2d %-4g %-6s %-5s %-14s"
                           % (n, d_ref, mname, which, label), rows)


@study
def study_contract(a):
    """D: a stretched formation let go (pairs close on each other): does the
    close-range damper make a pair oscillate?"""
    _p("n  dref model  setting | minpair close trip | rms   p2p   per  grow "
       "| vrms")
    for n, d_ref, mname, model in _grid(a):
        for label, cfg in _settings(a):
            worst = None
            pair = 1e9
            close = vr = 0.0
            trip = "--"
            for seed in range(1, a.seeds + 1):
                sc = sc_contract(n, d_ref, seed)
                sim = fly(sc, cfg, model, d_ref, seed)
                o = lattice_osc(sim, *sc["hold"])
                if worst is None or o["rms"] > worst["rms"]:
                    worst = o
                pair = min(pair, sim.min_pair[0])
                close = max(close, sim.max_closing)
                vr = max(vr, speed_rms(sim, *sc["hold"]))
                trip = "".join("T" if "T" in (x, y) else "-"
                               for x, y in zip(trip, _trip(sim)))
            _p("%-2d %-4g %-6s %-22s | %5.2f %5.2f  %s  | %4.2f %5.2f %4.1f "
               "%4.2f | %5.3f" % (n, d_ref, mname, label, pair, close, trip,
                                  worst["rms"], worst["p2p"], worst["period"],
                                  worst["growth"], vr))


_REF_GATE = {}


def _gate_time(sim, gate):
    """When the LAST drone crossed north of `gate` (None = one never did)."""
    last = 0.0
    for i in range(sim.n):
        t_i = None
        for k in range(len(sim.T)):
            if sim.P[k][i][0] >= gate:
                t_i = sim.T[k]
                break
        if t_i is None:
            return None
        last = max(last, t_i)
    return last


def building_run(n, d_ref, seed, bld, off, cfg, model):
    """One pass at a building: the measures of study F."""
    sc = sc_building(n, d_ref, seed, bld, off)
    sim = fly(sc, cfg, model, d_ref, seed)
    key = (n, d_ref, seed, bld, id(model))
    if key not in _REF_GATE:
        ref = dict(sc)
        ref["world"] = None
        _REF_GATE[key] = _gate_time(fly(ref, cfg, model, d_ref, seed),
                                    sc["gate"])
    t_gate = _gate_time(sim, sc["gate"])
    P0, P1 = sim.P[0], sim.P[-1]
    span0 = max(math.hypot(p[0] - q[0], p[1] - q[1]) for p in P0 for q in P0)
    span1 = max(math.hypot(p[0] - q[0], p[1] - q[1]) for p in P1 for q in P1)
    inside = sim.min_clear() <= 0.0
    reformed = (t_gate is not None and span1 <= 1.3 * span0
                and nn_dist(P1)[0] >= 0.75 * nn_dist(P0)[0])
    return {"sim": sim, "sc": sc, "t2": sim.tripped(MINSEP_CONFIG),
            "t3": sim.tripped(MINSEP_SCRIPT), "inside": inside,
            "passed": t_gate is not None, "reformed": reformed,
            "pair": sim.min_pair[0], "clear": sim.min_clear(),
            "lost": (t_gate - _REF_GATE[key]) if t_gate is not None else None,
            "ok": (not sim.tripped(MINSEP_CONFIG) and not inside
                   and reformed)}


@study
def study_building(a):
    """F: full stick at a compact building avoided as its ellipse, on axis
    and 2 m off (--only 8x8,6x15,10x6 ; --offs 0,2)."""
    only = _args_list(a.only or "8x8,6x15,10x6", str)
    _p("n  dref model  bld   off  setting | intact trip2 trip3 inside passed "
       "reformed | minpair clear | lost s (mean max)")
    for n, d_ref, mname, model in _grid(a):
        for bld in only:
            for off in _args_list(a.offs, float):
                for label, cfg in _settings(a):
                    rs = [building_run(n, d_ref, seed, bld, off, cfg, model)
                          for seed in range(1, a.seeds + 1)]
                    lost = [r["lost"] for r in rs if r["lost"] is not None]
                    k = len(rs)
                    _p("%-2d %-4g %-6s %-5s %-4g %-18s | %2d/%d  %2d    %2d  "
                       "  %2d     %2d     %2d    | %5.2f  %5.2f | %s"
                       % (n, d_ref, mname, bld, off, label,
                          sum(r["ok"] for r in rs), k,
                          sum(r["t2"] for r in rs), sum(r["t3"] for r in rs),
                          sum(r["inside"] for r in rs),
                          sum(r["passed"] for r in rs),
                          sum(r["reformed"] for r in rs),
                          min(r["pair"] for r in rs),
                          min(r["clear"] for r in rs),
                          ("%4.1f %4.1f" % (sum(lost) / len(lost), max(lost))
                           if lost else "  -    -")))


def same_flight(s1, s2):
    """True when two runs flew bit-for-bit the same trajectories."""
    return s1.P == s2.P


@study
def study_identity(a):
    """F: the slide must change nothing beside a building or at a long wall
    (the trajectories are compared bit for bit with slide 0)."""
    _p("n  dref model  case                      | same as slide 0 | "
       "minpair clear")
    for n, d_ref, mname, model in _grid(a):
        for label, cfg in _settings(a):
            off_cfg = dict(cfg, slide_head_on=0.0)
            cases = []
            starts = settled(n, d_ref, 1)
            rad = radius(starts)
            for extra in (12.0, 6.0, 2.0):
                # the building's near side `extra` m beyond the formation edge
                off = rad + extra + 4.0
                cases.append(("8x8 %4.1f m beside (off %.1f)" % (extra, off),
                              sc_building(n, d_ref, 1, "8x8", off)))
            for kind in ("rect", "poly", "fence"):
                cases.append(("long wall: " + kind,
                              sc_wall(n, d_ref, 1, kind, hold=15.0)))
            for name, sc in cases:
                s1 = fly(sc, cfg, model, d_ref, 1)
                s0 = fly(sc, off_cfg, model, d_ref, 1)
                fence = sc.get("kind") == "fence"
                _p("%-2d %-4g %-6s %-26s %-12s | %-5s | %5.2f %5.2f"
                   % (n, d_ref, mname, name, label, same_flight(s1, s0),
                      s1.min_pair[0], s1.min_clear(fence=fence)))


def _settle_time(sim, t_end, tol=0.75):
    """After when every drone stayed within `tol` m of where it stands at
    t_end, relative to the centroid."""
    ks = sim.idx(0.0, t_end)
    kf = ks[-1]
    cf = sim.centroid(kf)
    final = [(p[0] - cf[0], p[1] - cf[1]) for p in sim.P[kf]]
    t_set = 0.0
    for k in ks:
        c = sim.centroid(k)
        for i, p in enumerate(sim.P[k]):
            if math.hypot(p[0] - c[0] - final[i][0],
                          p[1] - c[1] - final[i][1]) > tol:
                t_set = sim.T[k]
                break
    return t_set


def _mean_radius(sim, k):
    c = sim.centroid(k)
    return sum(math.hypot(p[0] - c[0], p[1] - c[1])
               for p in sim.P[k]) / sim.n


def core_run(n, d_ref, seed, cfg, model, settle=60.0):
    sc = sc_core(n, d_ref, seed, settle)
    sim = fly(sc, cfg, model, d_ref, seed)
    out = {"sim": sim, "sc": sc}
    rad_all = [_mean_radius(sim, k) for k in range(len(sim.T))]
    for name in ("hover", "cruise", "rest"):
        ks = sim.idx(*sc[name])
        hulls = [hull_count(sim.P[k]) for k in ks[::10]]
        out[name + "_hull"] = sum(hulls) / float(len(hulls))
        out[name + "_rad"] = osc(sim.T, rad_all, *sc[name])
        out[name + "_pair"] = sim.min_pair_in(*sc[name])
        out[name + "_core"] = osc(sim.T, sim.CORE, *sc[name])
        out[name + "_meanrad"] = sum(_mean_radius(sim, k)
                                     for k in ks) / len(ks)
    ks = sim.idx(*sc["cruise"])
    c0, c1 = sim.centroid(ks[0]), sim.centroid(ks[-1])
    out["speed"] = math.hypot(c1[0] - c0[0], c1[1] - c0[1]) / (
        sim.T[ks[-1]] - sim.T[ks[0]])
    out["settle"] = _settle_time(sim, settle)
    out["pair"] = sim.min_pair[0]
    out["t2"] = sim.tripped(MINSEP_CONFIG)
    out["t3"] = sim.tripped(MINSEP_SCRIPT)
    out["vrms"] = speed_rms(sim, *sc["hover"])
    return out


@study
def study_core(a):
    """E: compact random start, hover, cruise, stop: drones on the convex
    hull, settling, ring stability, with the hollow core off / on."""
    _p("n  dref model  setting | hull: hover cruise rest | settle s | "
       "radius m  rad-osc: p2p per grow | core-r p2p | minpair trip2 trip3 | "
       "cruise m/s | vrms")
    for n, d_ref, mname, model in _grid(a):
        for label, cfg in _settings(a):
            rs = [core_run(n, d_ref, seed, cfg, model)
                  for seed in range(1, a.seeds + 1)]
            k = float(len(rs))
            w = max(rs, key=lambda r: r["hover_rad"]["p2p"])
            _p("%-2d %-4g %-6s %-26s | %4.1f %4.1f %4.1f /%d | %5.1f | "
               "%5.2f  %5.2f %4.1f %4.2f | %5.2f | %5.2f %d/%d %d/%d | "
               "%5.2f | %5.3f"
               % (n, d_ref, mname, label,
                  sum(r["hover_hull"] for r in rs) / k,
                  sum(r["cruise_hull"] for r in rs) / k,
                  sum(r["rest_hull"] for r in rs) / k, n,
                  sum(r["settle"] for r in rs) / k,
                  sum(r["hover_meanrad"] for r in rs) / k,
                  w["hover_rad"]["p2p"], w["hover_rad"]["period"],
                  w["hover_rad"]["growth"],
                  max(r["hover_core"]["p2p"] for r in rs),
                  min(r["pair"] for r in rs),
                  sum(r["t2"] for r in rs), len(rs),
                  sum(r["t3"] for r in rs), len(rs),
                  sum(r["speed"] for r in rs) / k,
                  max(r["vrms"] for r in rs)))


@study
def study_spacing(a):
    """A: the spacing the cohesion law settles at (nearest neighbour), for
    each swarm size and d_ref, before any delay or noise."""
    _p("n  dref | nearest-neighbour min mean | radius | on hull")
    for n in _args_list(a.drones, int):
        for d_ref in _args_list(a.dref, float):
            lo, mean, rad, hull = 1e9, 0.0, 0.0, 0.0
            for seed in range(1, a.seeds + 1):
                pts = settled(n, d_ref, seed)
                d0, d1 = nn_dist(pts)
                lo = min(lo, d0)
                mean += d1 / a.seeds
                rad += radius(pts) / a.seeds
                hull += hull_count(pts) / float(a.seeds)
            _p("%-2d %-4g | %5.2f %5.2f | %5.1f | %4.1f" % (n, d_ref, lo,
                                                           mean, rad, hull))


def hold_margin(n, d_ref, seed, cfg, model, scen, g, hold=40.0):
    """One held scenario flown with every loop gain multiplied by g once the
    swarm has come to rest: the osc() of the hold window, plus the run."""
    if scen == "hover":
        # open sky: the cohesion lattice alone
        sc = {"world": None, "starts": settled(n, d_ref, seed),
              "stick": [(0.0, 0.0, 0.0)], "dur": hold, "kind": "none",
              "gain": (5.0, g), "hold": (hold - 15.0, hold)}
        sim = fly(sc, cfg, model, d_ref, seed)
        return lattice_osc(sim, *sc["hold"]), sim, sc
    if scen == "pull":
        sc = sc_pull(n, d_ref, seed, 1, dur=hold + 10.0)
        sc["kind"] = "rect"
        sc["gain"] = (20.0, g)
    else:
        sc = sc_wall(n, d_ref, seed, scen, hold=hold)
        sc["gain"] = (sc["ring"][0] + 6.0, g)
    sim = fly(sc, cfg, model, d_ref, seed)
    fence = sc["kind"] == "fence"
    o = clear_osc(sim, sc["hold"][0], sc["hold"][1], fence,
                  within_m=cfg["d_obs"] + 1.0)
    return o, sim, sc


@study
def study_margin(a):
    """A-C: gain margin of a swarm held at an obstacle. Every loop gain is
    multiplied by g after it has come to rest; the table gives the hold
    oscillation (p2p m) per g (--only rect,poly,fence,pull,hover ; --gains).
    "hover" is open sky: the pair-distance swing of the lattice alone."""
    gains = _args_list(a.gains, float)
    only = _args_list(a.only or "rect,pull", str)
    _p("n  dref model  scen  setting | p2p at g = "
       + " ".join("%5.2f" % g for g in gains) + " | period at the last | "
       "clear minpair (g = 1)")
    for n, d_ref, mname, model in _grid(a):
        for scen in only:
            for label, cfg in _settings(a):
                cells = []
                per = 0.0
                clear = pair = 1e9
                for g in gains:
                    worst = None
                    for seed in range(1, a.seeds + 1):
                        o, sim, sc = hold_margin(n, d_ref, seed, cfg, model,
                                                 scen, g)
                        if worst is None or o["p2p"] > worst["p2p"]:
                            worst = o
                        if g == gains[0]:
                            if sc["kind"] != "none":
                                clear = min(clear, sim.min_clear(
                                    fence=sc["kind"] == "fence"))
                            pair = min(pair, sim.min_pair[0])
                    cells.append(worst["p2p"])
                    per = worst["period"]
                _p("%-2d %-4g %-6s %-5s %-24s | " % (n, d_ref, mname, scen,
                                                    label)
                   + " ".join("%5.2f" % c for c in cells)
                   + " | %4.1f | %5.2f %5.2f" % (per, clear, pair))


# ----------------------------------------------------------- the default run
# The pre-flight check: a fixed set of flights with the repo's DEFAULT
# settings, each asserted against a limit that has margin over what the
# studies measured (the measured range is in each part's comment).
#
# It runs as short child processes, one per part, and a part that dies
# without finishing is run again (up to PART_TRIES): this PC's Python crashes
# at random, and a crash is not a finding. A failed assertion is never
# retried.

PART_TRIES = 4


class _Part(object):
    """One part's checks, printed for the parent to collect."""

    def check(self, what, value, op, limit, unit=""):
        ok = (value < limit if op == "<" else value > limit if op == ">"
              else value == limit)
        shown = ("%.2f" % value) if isinstance(value, float) else str(value)
        lim = ("%.2f" % limit) if isinstance(limit, float) else str(limit)
        print("CHECK %s %s: %s%s (limit %s %s%s)"
              % ("ok" if ok else "FAIL", what, shown, unit, op, lim, unit),
              flush=True)
        return ok

    def note(self, msg):
        print("NOTE " + msg, flush=True)


def part_model(c, seed=1):
    """The fleet model itself: its three instability gains stay where the
    flights put them (measured 1.44 / ~0.72 / ~2.3 1/s; model 1.52 / 0.78 /
    2.35)."""
    g = critical_gain("self", NOMINAL)
    c.check("model: self-damping goes unstable at gain", g, ">", 1.2)
    c.check("model: self-damping goes unstable at gain", g, "<", 1.8)
    g = critical_gain("pair", NOMINAL)
    c.check("model: pair damping goes unstable at gain", g, ">", 0.6)
    c.check("model: pair damping goes unstable at gain", g, "<", 0.95)
    g = critical_gain("pos", NOMINAL)
    c.check("model: position feedback goes unstable at", g, ">", 1.9, " 1/s")
    c.check("model: position feedback goes unstable at", g, "<", 2.8, " 1/s")


def part_open(c, seed=1):
    """Open sky, 6 drones (nominal) and 10 (the slow corner), d_ref 8 m:
    no lattice oscillation, cruise at stick speed, no pair closing."""
    cfg = config()
    for n, mname in ((6, "nom"), (10, "worst")):
        sc = sc_open(n, 8.0, seed)
        sim = fly(sc, cfg, MODELS[mname], 8.0, seed)
        tag = "open sky %d drones %s: " % (n, mname)
        ho = lattice_osc(sim, *sc["hover"])
        c.check(tag + "hover pair-distance swing", ho["p2p"], "<", 0.6, " m")
        c.check(tag + "hover speed about the swarm, rms",
                speed_rms(sim, *sc["hover"]), "<", 0.12, " m/s")
        re = lattice_osc(sim, *sc["rest"])
        c.check(tag + "pair-distance swing after the reversal", re["p2p"],
                "<", 0.6, " m")
        ks = sim.idx(*sc["cruise"])
        c0, c1 = sim.centroid(ks[0]), sim.centroid(ks[-1])
        speed = math.hypot(c1[0] - c0[0], c1[1] - c0[1]) / (
            sim.T[ks[-1]] - sim.T[ks[0]])
        c.check(tag + "cruise speed at full stick", speed, ">", 2.8, " m/s")
        c.check(tag + "cruise speed at full stick", speed, "<", 3.1, " m/s")
        nn0 = nn_dist(sc["starts"])[0]
        c.check(tag + "closest pair, share of the settled spacing",
                sim.min_pair[0] / nn0, ">", 0.8)
        c.check(tag + "min-separation %.1f m trips" % MINSEP_SCRIPT,
                int(sim.tripped(MINSEP_SCRIPT)), "==", 0)


def part_wall(c, seed=1):
    """Full stick into a wall, a footprint and the geofence, held 30 s,
    6 drones at d_ref 8 m (nominal, and the wall in the slow corner)."""
    cfg = config()
    for kind, mname in (("rect", "nom"), ("rect", "worst"), ("poly", "nom"),
                        ("fence", "nom")):
        sc = sc_wall(6, 8.0, seed, kind)
        sim = fly(sc, cfg, MODELS[mname], 8.0, seed)
        r = _wall_row(sim, sc, cfg)
        tag = "push into %s, %s: " % (kind, mname)
        c.check(tag + "closest approach", r["clear"], ">", 1.5, " m")
        c.check(tag + "closest pair", r["pair"], ">", 2.2, " m")
        c.check(tag + "min-separation %.1f m trips" % MINSEP_CONFIG,
                int(r["t2"]), "==", 0)
        c.check(tag + "held row's swing in the last 10 s", r["p2p"], "<",
                1.6, " m")
        c.check(tag + "geofence breaches", r["breach"], "==", 0)


def part_pull(c, seed=1):
    """No stick: one drone pulled at a wall by five on the far side (the
    case the obstacle damping is for)."""
    cfg = config()
    for mname in ("nom", "worst"):
        sc = sc_pull(6, 8.0, seed, 1)
        sc["kind"] = "rect"
        sim = fly(sc, cfg, MODELS[mname], 8.0, seed)
        r = _wall_row(sim, sc, cfg)
        tag = "cohesion pull at a wall, %s: " % mname
        c.check(tag + "closest approach", r["clear"], ">", 0.8, " m")
        c.check(tag + "swing in the last 10 s", r["p2p"], "<", 0.9, " m")


def part_building(c, seed=1):
    """6 drones flown at full stick at an 8 x 8 m building that is avoided
    as its ellipse, dead on axis and 2 m off, three seeds each: everyone gets
    past and nobody enters the footprint. Pairs do close on the way round
    (about 1 pass in 12 goes under 2 m in the studies), so that is counted,
    not required to be zero."""
    cfg = config()
    kinds = sc_building(6, 8.0, seed)["world"].shapes(build(cfg)[1])[2]
    c.check("building: avoided as an ellipse", int(kinds == ["ellipse"]),
            "==", 1)
    runs = [building_run(6, 8.0, sd, "8x8", off, cfg, NOMINAL)
            for off in (0.0, 2.0) for sd in (seed, seed + 1, seed + 2)]
    tag = "8x8 building, 6 passes: "
    c.check(tag + "passes with everyone past it and re-formed",
            sum(int(r["reformed"]) for r in runs), "==", len(runs))
    c.check(tag + "closest approach to the footprint",
            min(r["clear"] for r in runs), ">", 1.2, " m")
    c.check(tag + "passes that trip min-separation %.1f m" % MINSEP_CONFIG,
            sum(int(r["t2"]) for r in runs), "<", 3)
    c.check(tag + "longest time lost",
            max(r["lost"] for r in runs if r["lost"] is not None), "<", 12.0,
            " s")


def part_identity(c, seed=1):
    """The slide changes nothing where there is no ellipse to slide round:
    at a long wall, a footprint, the geofence, and beside a building."""
    cfg = config()
    if cfg["slide_head_on"] <= 0:
        c.note("slide is off by default: nothing to compare")
        return
    plain = dict(cfg, slide_head_on=0.0)
    cases = [("long wall", sc_wall(6, 8.0, seed, "rect", hold=12.0)),
             ("footprint", sc_wall(6, 8.0, seed, "poly", hold=12.0)),
             ("geofence", sc_wall(6, 8.0, seed, "fence", hold=12.0)),
             ("building 12 m beside the formation",
              sc_building(6, 8.0, seed, "8x8",
                          radius(settled(6, 8.0, seed)) + 16.0))]
    for name, sc in cases:
        same = same_flight(fly(sc, cfg, NOMINAL, 8.0, seed),
                           fly(sc, plain, NOMINAL, 8.0, seed))
        c.check("slide on = slide off, %s" % name, int(same), "==", 1)


def part_margin(c, seed=1):
    """Gain margin: the same flights with every loop gain raised once the
    swarm is at rest. The open-sky lattice must stay quiet at twice the gain;
    the row held at a wall at 1.25 times (the studies put the wall's margin
    at about 1.5 with the present obstacle field: see --study margin)."""
    cfg = config()
    o, _, _ = hold_margin(10, 8.0, seed, cfg, MODELS["worst"], "hover", 2.0)
    c.check("open sky, 10 drones, slow corner, loop gain x2: pair-distance "
            "swing", o["p2p"], "<", 0.6, " m")
    o, _, _ = hold_margin(6, 8.0, seed, cfg, NOMINAL, "rect", 1.25)
    c.check("push into a wall, 6 drones, loop gain x1.25: held row's swing",
            o["p2p"], "<", 1.6, " m")


def part_terms(c, seed=1):
    """The damper and the hollow core, when they are on by default: 10
    drones at the tightest spacing in the slow corner, stretched and let go
    (where a damper gain 3 to 4 times too high first shows), and a compact
    start with the core."""
    cfg = config()
    if cfg["c_damp"] > 0 and cfg["d_damp"] > 0:
        sc = sc_contract(10, 4.0, seed)
        sim = fly(sc, cfg, MODELS["worst"], 4.0, seed)
        o = lattice_osc(sim, *sc["hold"])
        c.check("damper, 10 drones stretched and let go: pair-distance "
                "swing", o["p2p"], "<", 0.6, " m")
        c.check("damper, 10 drones stretched and let go: speed about the "
                "swarm, rms", speed_rms(sim, *sc["hold"]), "<", 0.12, " m/s")
    else:
        c.note("close-range damper is off by default")
    if cfg["c_core"] > 0:
        r = core_run(6, 8.0, seed, cfg, NOMINAL, settle=40.0)
        c.check("hollow core: ring radius swing", r["hover_rad"]["p2p"], "<",
                0.5, " m")
        c.check("hollow core: speed about the swarm, rms", r["vrms"], "<",
                0.12, " m/s")
        c.check("hollow core: drones on the hull, of 6", r["hover_hull"],
                ">", 5.5)
    else:
        c.note("hollow core is off by default")


PARTS = [("model", part_model), ("open", part_open), ("wall", part_wall),
         ("pull", part_pull), ("building", part_building),
         ("identity", part_identity), ("margin", part_margin),
         ("terms", part_terms)]


def run_part(name, seed=1):
    dict(PARTS)[name](_Part(), seed)
    print("PART-DONE", flush=True)
    return 0


def default_check(inline=False):
    import subprocess
    rep = Report("law_replica")
    t0 = time.time()
    retries = 0
    for name, fn in PARTS:
        rep.phase(name)
        lines = []
        done = False
        for _ in range(1 if inline else PART_TRIES):
            if inline:
                import contextlib
                import io
                buf = io.StringIO()
                with contextlib.redirect_stdout(buf):
                    run_part(name)
                lines = buf.getvalue().splitlines()
            else:
                r = subprocess.run(
                    [sys.executable, os.path.abspath(__file__), "--part",
                     name], cwd=AOS, stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT)
                lines = r.stdout.decode("utf-8", "replace").splitlines()
            if "PART-DONE" in lines:
                done = True
                break
            retries += 1
            print("  (part %s died without finishing: %s; again)"
                  % (name, (lines[-1:] or ["no output"])[0][:120]),
                  flush=True)
        if not done:
            rep.fail("part %s crashed %d times in a row: %s"
                     % (name, PART_TRIES, (lines[-1:] or [""])[0][:160]))
            continue
        for line in lines:
            if line.startswith("CHECK ok "):
                rep.check(True, line[9:])
                print("  ok    " + line[9:], flush=True)
            elif line.startswith("CHECK FAIL "):
                rep.check(False, line[11:])
            elif line.startswith("NOTE "):
                rep.note(line[5:])
    return rep.finish(
        "%d closed-loop checks of swarm_law on the delayed fleet model "
        "(c2_beta %g, max_obs %g, damper %g within %g m, core %g, slide %g) "
        "in %.0f s%s"
        % (rep.n_checks, DEFAULT_C2_BETA, DEFAULT_MAX_OBS, DEFAULT_C_DAMP,
           DEFAULT_D_DAMP_M, DEFAULT_C_CORE, DEFAULT_SLIDE_HEAD_ON,
           time.time() - t0,
           ", %d crashed part(s) re-run" % retries if retries else ""))


def main():
    ap = argparse.ArgumentParser(
        description="Closed-loop replica of the horizontal swarm law. With "
                    "no argument: the pre-flight check.")
    ap.add_argument("--list", action="store_true",
                    help="list the tuning studies")
    ap.add_argument("--study", default="", metavar="NAME")
    ap.add_argument("--part", default="", help="one part of the check "
                    "(what the check runs in a child process)")
    ap.add_argument("--inline", action="store_true",
                    help="run the check in this process, with no re-run of "
                         "a part that crashes")
    ap.add_argument("--seed", type=int, default=1,
                    help="--part: the seed (the check itself uses 1)")
    ap.add_argument("--drones", default="3,6,10")
    ap.add_argument("--models", default="nom,up,down,worst")
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--dref", default="4,8,12")
    ap.add_argument("--set", default="", metavar="K=V,..;K=V,..",
                    help="settings applied on top of a study's own; ';' "
                         "separates alternatives")
    ap.add_argument("--only", default="", help="a study's own sub-selection")
    ap.add_argument("--offs", default="0,2", help="study building: offsets")
    ap.add_argument("--gains", default="1,1.5,2,2.5,3",
                    help="study margin: the loop-gain factors")
    ap.add_argument("--base", default="off", choices=("off", "default"),
                    help="a study's starting settings: every new term off, "
                         "or the repo's defaults")
    a = ap.parse_args()
    if a.list:
        for name in sorted(STUDIES):
            print("%-10s %s" % (name, " ".join(
                (STUDIES[name].__doc__ or "").split())))
        return 0
    if a.part:
        if a.part not in dict(PARTS):
            print("unknown part %r" % a.part)
            return 2
        return run_part(a.part, a.seed)
    if a.study:
        if a.study not in STUDIES:
            print("unknown study %r (see --list)" % a.study)
            return 2
        t0 = time.time()
        STUDIES[a.study](a)
        print("[%s: %.0f s]" % (a.study, time.time() - t0), flush=True)
        return 0
    return default_check(a.inline)


if __name__ == "__main__":
    sys.exit(main())
