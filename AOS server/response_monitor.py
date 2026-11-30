"""
Per-drone command->response rotation monitor
============================================
Continuously estimates, per drone, the ROTATION and GAIN between the velocity
commands actually sent (world N/E m/s, post --slow scaling) and the velocity
the aircraft actually flew (derived from fresh GPS fixes). A healthy drone
sits near rot 0 deg / gain 1. The 2026-07-05 six-drone flight failed because
several aircraft executed their commands rotated 90-180 deg (suspected FC
yaw/compass-estimate error) — this monitor makes that visible live and in the
flight log instead of requiring offline analysis.

Method (same fit used in the post-flight analysis of that flight): treat 2D
vectors as complex numbers z = north + 1j*east. Over a sliding window, build
GPS velocity segments from consecutive FRESH fixes, pair each segment with the
command that was in effect `lag_s` earlier, and least-squares fit a single
complex factor a with  response ~= a * command:

    a = sum(resp * conj(cmd)) / sum(|cmd|^2)

angle(a) is the rotation (deg, positive = response rotated clockwise/toward-
east from the command, compass sense), |a| is the gain. Segments with a
near-zero command carry no rotation information and are excluded, so the
estimate simply goes stale (None) while the swarm hovers.

Threading: NOT thread-safe by design — all calls must come from the one
control-loop thread (the same rule as the rest of swarm_flocking.run()).

Pure Python (stdlib only), no ds_wrapper import; Python 3.7-compatible.
"""

import math
from collections import deque

from olfati_saber import gps_to_local


# Sliding window the fit runs over. Long enough for ~15-20 fresh GPS samples
# at the app's ~5 Hz fresh-telemetry rate, short enough to catch a drone going
# bad within a few seconds.
DEFAULT_WINDOW_S = 4.0
# Actuation lag: commanded velocity takes roughly this long to show up in the
# GPS track (app relay + FC ramp + GPS filtering; matches the lag that gave
# the cleanest fits in the 2026-07-05 offline analysis).
DEFAULT_LAG_S = 0.6
# Commands smaller than this (m/s) carry no usable direction signal — with
# --slow 0.2 a typical cohesion correction is still >= 0.1 m/s.
DEFAULT_MIN_CMD_MPS = 0.05
# Minimum velocity segments for a fit to be reported at all.
DEFAULT_MIN_SEGMENTS = 6
# Recompute at most this often per drone (the fit is cheap, but there is no
# point re-fitting on every 20 Hz tick when fresh fixes arrive at ~5 Hz).
DEFAULT_REFIT_S = 0.25
# The aircraft samples GPS every 0.200 s, but the samples reach the PC with
# jitter (p5 0.08 s, p95 0.31 s between arrivals). Dividing a displacement by
# the ARRIVAL interval gave the velocity a +19 % bias and 65 % scatter, because
# 1/dt is convex: an early sample reads fast more than a late one reads slow.
# The displacement is always a whole number of sample periods, so divide by
# that. On the 88 flight logs on file (8,000 one-second fits of healthy drones)
# the median gain went from 1.11 to 0.95 and the IQR from 0.30 to 0.21.
TELEM_SAMPLE_PERIOD_S = 0.2


def sample_span(dt, period=TELEM_SAMPLE_PERIOD_S):
    """The time a GPS displacement really spans: the arrival interval `dt` as a
    whole number (>= 1) of aircraft sample periods. The step from one period to
    two is at 1.75 periods (0.35 s), not 1.5: a late sample (interval up to
    ~0.34 s) is far more common than a lost one (~1 %), and counting a late
    sample as two periods halves that segment's velocity."""
    return period * max(1, int(math.floor(dt / period + 0.25)))


class ResponseMonitor:
    """Sliding-window rotation/gain estimator for every drone in the swarm."""

    def __init__(self, window_s=DEFAULT_WINDOW_S, lag_s=DEFAULT_LAG_S,
                 min_cmd_mps=DEFAULT_MIN_CMD_MPS,
                 min_segments=DEFAULT_MIN_SEGMENTS, refit_s=DEFAULT_REFIT_S):
        self.window_s = window_s
        self.lag_s = lag_s
        self.min_cmd_mps = min_cmd_mps
        self.min_segments = min_segments
        self.refit_s = refit_s
        # Local-metres reference shared by all drones, fixed at the first fix
        # (the fit differentiates positions, so any fixed ref works; the
        # per-tick drifting centroid ref used by the flocking loop would NOT —
        # its motion would alias into every velocity segment).
        self._ref = None
        self._fixes = {}      # did -> deque[(t, n, e)]
        self._last_latlon = {}  # did -> (lat, lon) for freshness dedupe
        self._cmds = {}       # did -> deque[(t, vn, ve)]
        self._cache = {}      # did -> (t_fitted, result-or-None)

    # ---- feeding (control-loop thread only) ----

    def note_command(self, did, t, v_n, v_e):
        """Record the velocity command SENT to drone `did` (world N/E m/s,
        after every scale/clamp — i.e. exactly what set_velocity got)."""
        dq = self._cmds.get(did)
        if dq is None:
            dq = self._cmds[did] = deque()
        dq.append((t, v_n, v_e))
        self._trim(dq, t)

    def note_fix(self, did, t, lat, lon):
        """Record a GPS fix for drone `did`. Call with every telemetry sample;
        stale repeats (identical lat/lon — ~75% of fetches at the app's ~5 Hz
        fresh rate) are dropped here so callers don't need to dedupe."""
        if self._last_latlon.get(did) == (lat, lon):
            return
        self._last_latlon[did] = (lat, lon)
        if self._ref is None:
            self._ref = (lat, lon)
        n, e = gps_to_local(lat, lon, self._ref[0], self._ref[1])
        dq = self._fixes.get(did)
        if dq is None:
            dq = self._fixes[did] = deque()
        if dq and t - dq[-1][0] < 0.05:
            return  # duplicate-timestamp guard
        dq.append((t, n, e))
        self._trim(dq, t)

    def _trim(self, dq, now):
        # Keep one extra lag's worth so segments at the window edge can still
        # find their matching command.
        horizon = now - (self.window_s + self.lag_s + 1.0)
        while dq and dq[0][0] < horizon:
            dq.popleft()

    # ---- fitting ----

    def fit(self, did, now):
        """Return (rot_deg, gain, n_segments) for drone `did`, or None when
        there is not enough recent commanded motion to estimate. Cached and
        recomputed at most every `refit_s` seconds."""
        cached = self._cache.get(did)
        if cached is not None and now - cached[0] < self.refit_s:
            return cached[1]
        result = self._fit_now(did, now)
        self._cache[did] = (now, result)
        return result

    def _fit_now(self, did, now):
        fixes = self._fixes.get(did)
        cmds = self._cmds.get(did)
        if not fixes or not cmds or len(fixes) < 2:
            return None
        num_re = num_im = den = 0.0
        n_seg = 0
        prev = None
        for cur in fixes:
            if prev is not None and cur[0] >= now - self.window_s:
                dt = cur[0] - prev[0]
                if 0.05 <= dt <= 1.0:
                    t_mid = 0.5 * (cur[0] + prev[0])
                    cmd = self._cmd_at(cmds, t_mid - self.lag_s)
                    if cmd is not None:
                        cn, ce = cmd
                        if math.hypot(cn, ce) >= self.min_cmd_mps:
                            span = sample_span(dt)
                            vn = (cur[1] - prev[1]) / span
                            ve = (cur[2] - prev[2]) / span
                            # resp * conj(cmd), complex n + 1j*e
                            num_re += vn * cn + ve * ce
                            num_im += ve * cn - vn * ce
                            den += cn * cn + ce * ce
                            n_seg += 1
            prev = cur
        if n_seg < self.min_segments or den <= 0.0:
            return None
        rot_deg = math.degrees(math.atan2(num_im, num_re))
        gain = math.hypot(num_re, num_im) / den
        return rot_deg, gain, n_seg

    @staticmethod
    def _cmd_at(dq, t):
        """Latest command at or before time t (None if t predates them all)."""
        best = None
        for c in reversed(dq):
            if c[0] <= t:
                best = c
                break
        if best is None:
            return None
        if t - best[0] > 1.0:
            return None  # command stream had a gap; don't pair across it
        return best[1], best[2]


def _simulate(rot_deg, gain, cmd=(1.0, 0.0), seconds=6.0, stop_cmds_at=None,
              jitter=0.0, seed=1):
    """Fly one synthetic drone that executes its commands rotated by rot_deg
    (compass sense) and scaled by gain, DEFAULT_LAG_S late, with fresh GPS at
    5 Hz and byte-identical repeats in between (as the real feed does).
    With `jitter` > 0 each fresh fix ARRIVES 0.15 s + N(0, jitter) after it
    was sampled, in arrival order, as the real feed does.
    Returns (monitor, now) after `seconds`."""
    import random
    from olfati_saber import EARTH_M_PER_DEG
    if jitter > 0.0:
        rng = random.Random(seed)
        arrivals = []
    mon = ResponseMonitor()
    lat0, lon0 = 46.5191, 6.5668
    m_per_deg_lon = EARTH_M_PER_DEG * math.cos(math.radians(lat0))
    c, s = math.cos(math.radians(rot_deg)), math.sin(math.radians(rot_deg))
    n = e = 0.0
    hist = []
    lat, lon = lat0, lon0
    dt, t, k = 0.05, 0.0, 0
    while t < seconds:
        if stop_cmds_at is None or t < stop_cmds_at:
            mon.note_command(1, t, cmd[0], cmd[1])
            hist.append((t, cmd[0], cmd[1]))
        past = [h for h in hist if h[0] <= t - DEFAULT_LAG_S]
        if past:
            _, pn, pe = past[-1]
            n += gain * (pn * c - pe * s) * dt
            e += gain * (pn * s + pe * c) * dt
        if k % 4 == 0:                       # fresh fix at 5 Hz
            lat = lat0 + n / EARTH_M_PER_DEG
            lon = lon0 + e / m_per_deg_lon
            if jitter > 0.0:
                delay = max(0.0, 0.15 + rng.gauss(0.0, jitter))
                arrivals.append((t + delay, lat, lon))
        if jitter <= 0.0:
            mon.note_fix(1, t, lat, lon)     # repeats in between are dropped
        t += dt
        k += 1
    if jitter > 0.0:
        for t_arr, a, b in sorted(arrivals):
            if t_arr <= t:
                mon.note_fix(1, t_arr, a, b)
    return mon, t


def _selftest():
    """Offline check (no hardware, any Python): the fit recovers a known
    rotation and gain, stays silent while hovering or across a command gap,
    and never raises on an unknown drone."""
    for rot, gain in ((0.0, 1.0), (90.0, 1.0), (-135.0, 1.0), (180.0, 0.5),
                      (30.0, 1.3)):
        mon, now = _simulate(rot, gain)
        fit = mon.fit(1, now)
        assert fit is not None, (rot, gain)
        got_rot, got_gain, n_seg = fit
        err = ((got_rot - rot + 180.0) % 360.0) - 180.0
        assert abs(err) < 3.0, (rot, got_rot)
        assert abs(got_gain - gain) < 0.05, (gain, got_gain)
        assert n_seg >= DEFAULT_MIN_SEGMENTS, n_seg

    # Arrival jitter (the real feed's sigma ~0.05 s): the gain must stay
    # unbiased. Dividing by the arrival interval read it ~10-20 % high here.
    assert sample_span(0.08) == sample_span(0.34) == 0.2
    assert abs(sample_span(0.36) - 0.4) < 1e-9 and sample_span(0.0) == 0.2
    assert abs(sample_span(0.56) - 0.6) < 1e-9
    gains = []
    for seed in range(1, 9):
        mon, now = _simulate(0.0, 1.0, jitter=0.05, seed=seed)
        fit = mon.fit(1, now)
        assert fit is not None, seed
        assert abs(fit[0]) < 5.0, (seed, fit)
        gains.append(fit[1])
    mean_gain = sum(gains) / len(gains)
    assert abs(mean_gain - 1.0) < 0.04, gains

    # The command direction must not matter: east commands, rotated +90,
    # fly south.
    mon, now = _simulate(90.0, 1.0, cmd=(0.0, 1.0))
    assert abs(mon.fit(1, now)[0] - 90.0) < 3.0

    # Hovering: no commanded motion, so no estimate (not a bogus 0 deg).
    mon, now = _simulate(0.0, 1.0, cmd=(0.0, 0.0))
    assert mon.fit(1, now) is None

    # Commands stop while GPS keeps arriving: nothing is paired across the
    # gap, so the estimate goes stale instead of fitting noise.
    mon, now = _simulate(0.0, 1.0, seconds=9.0, stop_cmds_at=2.0)
    assert mon.fit(1, now) is None

    # Unknown drone, or one with commands but no fixes: None, no exception.
    assert ResponseMonitor().fit(42, 10.0) is None
    mon = ResponseMonitor()
    mon.note_command(3, 0.0, 1.0, 0.0)
    assert mon.fit(3, 1.0) is None

    print("response_monitor self-check OK")


if __name__ == "__main__":
    _selftest()
