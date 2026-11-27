"""
Unit checks for flight-path code that has no self-check of its own
==================================================================
    python bench/unit_checks.py

swarm_flocking.py and joystick_controller.py import ds_wrapper at module
level, so they are imported here through the inert bench stub (no fleet, no
threads: any wrapper call would raise). Covered:

- joystick_controller: telemetry parsing (every one of the 17 fields read
  from its own index, both parsers), malformed and non-finite input (the
  last good sample is kept), the telemetry change clock the frozen-feed
  failsafe reads, the identity remap dropping the old slot's
  sample and any fetch in flight across it, the yaw heading-hold clamp and
  deadband, the yaw stick's rate curve (yaw_stick_rate: 40 deg/s at full
  stick, expo, clamp, --slow), the target-heading anti-windup across the
  +-180 wrap, and
  DroneController.set_velocity/set_gimbal's clamps and non-finite refusal;
- swarm_flocking: spacing map, swarm mean heading across the wrap, the
  geometry-free GUI feed (and that a full 400-obstacle map still fits one
  datagram), the inside-obstacle arm gate, the shapes reload rule (a corrupt
  file keeps the previous obstacles and refuses Start), and the rotation
  check's verdict maths;
- degenerate swarms through every control law (coincident, single, collinear,
  ten drones, on an edge/vertex, inside a shape): finite output, no raise;
- ObstacleAvoidance.GetObstacleForce: the geofence's inward push on all four
  edges and a footprint polygon's push, through the call the loop makes;
- mqtt_command_sender.parse_scan, swarm_telemetry_feed.fit_datagram and the
  scene-plane trailer round trip with its page-rounding bound.
"""

import json
import math
import mmap
import os
import random
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
AOS = os.path.dirname(HERE)
sys.path.insert(0, AOS)

from bench import fake_ds_wrapper as _stub          # noqa: E402
if "ds_wrapper" in sys.modules and sys.modules["ds_wrapper"] is not _stub:
    raise SystemExit("the real ds_wrapper is already loaded")
sys.modules["ds_wrapper"] = _stub

from bench.common import Report                      # noqa: E402

import joystick_controller as jc                     # noqa: E402
import swarm_flocking as sf                          # noqa: E402
import olfati_saber as osb                           # noqa: E402
import swarm_plane as sp                             # noqa: E402
from heading_convexhull import ConvexHullHeading     # noqa: E402
from heading_demostitch import DemoStitchHeading     # noqa: E402
from mqtt_command_sender import MqttCommandSender    # noqa: E402
from shapes_sync import ShapesReader, ShapesWriter   # noqa: E402
from swarm_telemetry_feed import (                   # noqa: E402
    MAX_DATAGRAM_BYTES, fit_datagram)
from utils import imageSharingUtil as isu            # noqa: E402

LAT0, LON0 = 46.5191, 6.5668


def finite(*vals):
    for v in vals:
        if isinstance(v, (tuple, list)):
            if not finite(*v):
                return False
        elif v is not None and not math.isfinite(v):
            return False
    return True


def wrapd(a):
    return ((a + 180.0) % 360.0) - 180.0


def telem_bytes(fields):
    return bytes(jc.TELEMETRY_OFFSET) + ":".join(fields).encode("utf-8")


# Every field distinct, so a parser reading the wrong index cannot pass by
# coincidence (heading, gimbal_yaw and drone_yaw all read 45.0 once, and
# heading parsed from the gimbal_yaw slot went unnoticed).
GOOD = ["46.5191", "6.5668", "10.0", "45.0", "-10.0", "1.5", "61.0", "14",
        "2.5", "-3.5", "44.0", "0.5", "-0.5", "0.25", "0", "7.0", "1"]
GOOD_PARSED = {
    "lat": 46.5191, "lon": 6.5668, "alt": 10.0, "heading": 45.0,
    "gimbal_pitch": -10.0, "gimbal_roll": 1.5, "gimbal_yaw": 61.0,
    "sat_count": 14, "drone_pitch": 2.5, "drone_roll": -3.5,
    "drone_yaw": 44.0, "vx": 0.5, "vy": -0.5, "vz": 0.25,
    "waypoint_done": 0, "value_check": 7.0, "vs_enabled": True}


# ------------------------------------------------------- joystick_controller

def check_parse_telemetry(rep):
    for name, parse in (("parse_telemetry", jc.parse_telemetry),
                        ("parse_telemetry_unchecked",
                         jc.parse_telemetry_unchecked)):
        got = parse(telem_bytes(GOOD)) or {}
        for key, want in sorted(GOOD_PARSED.items()):
            rep.check(got.get(key) == want, "%s: %s = %r, the string carries "
                      "%r in that field (wrong index?)"
                      % (name, key, got.get(key), want))
    t = jc.parse_telemetry(telem_bytes(GOOD))
    rep.check(t and t["lat"] == 46.5191 and t["sat_count"] == 14
              and t["vs_enabled"] is True, "valid telemetry misparsed: %s" % t)
    bad = [
        b"",
        bytes(jc.TELEMETRY_OFFSET),
        telem_bytes(GOOD[:16]),
        telem_bytes(GOOD[:7] + ["14.5"] + GOOD[8:]),
        telem_bytes(["x"] * 17),
        bytes(jc.TELEMETRY_OFFSET) + b"\xff\xfe\x00garbage",
        bytes(jc.TELEMETRY_OFFSET) + bytes(random.Random(1).getrandbits(8)
                                           for _ in range(200)),
    ]
    for raw in bad:
        try:
            out = jc.parse_telemetry(raw)
        except Exception as e:
            rep.fail("parse_telemetry raised %r on %r" % (e, raw[-40:]))
            continue
        rep.check(out is None, "parse_telemetry accepted malformed input %r"
                  % raw[-40:])
    # Extra trailing fields are tolerated (the app may grow the string).
    rep.check(jc.parse_telemetry(telem_bytes(GOOD + ["9"])) is not None,
              "parse_telemetry rejected a string with an extra field")
    # Non-finite values parse as floats in Python; the flight parser must
    # reject the sample (one NaN lat poisons the swarm's reference point).
    for idx in (0, 1, 2, 3, 6, 11, 15):
        for val in ("NaN", "nan", "Infinity", "-inf"):
            f = list(GOOD)
            f[idx] = val
            out = jc.parse_telemetry(telem_bytes(f), drone_id=99)
            if out is not None:
                rep.fail("parse_telemetry accepted %s in field %d" % (val, idx))
            un = jc.parse_telemetry_unchecked(telem_bytes(f))
            if un is None or not jc.nonfinite_fields(un):
                rep.fail("parse_telemetry_unchecked hid %s in field %d "
                         "(the hardware check relies on seeing it)" % (val, idx))


def check_telemetry_keeps_last_good(rep):
    d = jc.DroneController(1)
    feed = [telem_bytes(GOOD)]
    d.get_image_and_telemetry = lambda: feed[0]
    d.update_telemetry()
    good = d.telemetry
    f = list(GOOD)
    f[0] = "NaN"
    feed[0] = telem_bytes(f)
    rep.check(d.update_telemetry() is None and d.telemetry is good,
              "a NaN sample replaced the last good telemetry")


def check_telemetry_freshness(rep):
    """telemetry_changed_at moves only when the sample changes: the swarm's
    frozen-feed failsafe reads it."""
    d = jc.DroneController(5)
    feed = [telem_bytes(GOOD)]
    d.get_image_and_telemetry = lambda: feed[0]
    rep.check(d.telemetry_changed_at is None, "a fresh controller claims a "
              "telemetry change time")
    d.update_telemetry()
    t0 = d.telemetry_changed_at
    rep.check(t0 is not None, "the first sample set no change time")
    time.sleep(0.02)
    d.update_telemetry()
    rep.check(d.telemetry_changed_at == t0, "a byte-identical repeat counted "
              "as fresh telemetry (a frozen feed would never be detected)")
    f = list(GOOD)
    f[8] = "2.6"
    feed[0] = telem_bytes(f)
    time.sleep(0.02)
    d.update_telemetry()
    rep.check(d.telemetry_changed_at is not None and
              d.telemetry_changed_at > t0, "a changed sample did not move "
              "the telemetry change time")


def check_remap_clears_telemetry(rep):
    d = jc.DroneController(2)
    d.get_image_and_telemetry = lambda: telem_bytes(GOOD)
    d.update_telemetry()
    rep.check(bool(d.telemetry), "setup: no telemetry after a good fetch")
    d.set_telemetry_slot(3)
    rep.check(d.telemetry_slot == 3 and d.telemetry == {},
              "a remap kept the old slot's sample (%s, slot %s)"
              % (bool(d.telemetry), d.telemetry_slot))
    # A fetch in flight across a remap came from the old slot: discard it.
    def remapped_mid_fetch():
        d.set_telemetry_slot(4)
        return telem_bytes(GOOD)
    d.get_image_and_telemetry = remapped_mid_fetch
    rep.check(d.update_telemetry() is None and d.telemetry == {},
              "a fetch that straddled a remap was kept")
    d.get_image_and_telemetry = lambda: telem_bytes(GOOD)
    rep.check(d.update_telemetry() is not None and d.telemetry,
              "the first fetch after a remap was discarded")
    # Re-setting the same slot is not a remap: keep the sample.
    d.set_telemetry_slot(4)
    rep.check(bool(d.telemetry), "setting the same slot cleared telemetry")


def check_heading_hold(rep):
    lim = jc.MAX_YAW_RATE_DEG_S
    rng = random.Random(2)
    for _ in range(5000):
        tgt = rng.uniform(-540, 540)
        cur = rng.choice([None, rng.uniform(-180, 180)])
        ff = rng.uniform(-120, 120)
        ps = rng.choice([0.2, 0.3, 1.0])
        r = jc.heading_hold_rate(tgt, cur, ff, p_scale=ps)
        if not (finite(r) and -lim <= r <= lim):
            rep.fail("heading_hold_rate(%.1f, %s, %.1f) = %r outside +-%.0f"
                     % (tgt, cur, ff, r, lim))
            break
    rep.check(jc.heading_hold_rate(10.0, 10.0 + jc.YAW_ERR_DEADBAND_DEG * 0.9)
              == 0.0, "error inside the deadband still commands a rate")
    rep.check(jc.heading_hold_rate(30.0, 0.0) > 0, "heading-hold turns the "
              "wrong way (target east of the nose must give a + rate)")
    rep.check(jc.heading_hold_rate(-170.0, 170.0) > 0, "heading-hold takes "
              "the long way round across the +-180 wrap")
    rep.check(jc.heading_hold_rate(0.0, 90.0, p_scale=0.3)
              > jc.heading_hold_rate(0.0, 90.0), "--slow does not scale the "
              "heading-hold P term")


def check_yaw_stick(rep):
    """yaw_stick_rate: the yaw stick's feed-forward, used by both controllers.
    The numbers are the flown response (40 deg/s at full stick, expo 0.5), not
    read from the module: a changed constant must show up here."""
    f = jc.yaw_stick_rate
    full = 40.0
    rep.check(f(0.0) == 0.0, "centre stick gives %r deg/s, not 0" % f(0.0))
    rep.check(abs(f(1.0) - full) < 1e-9 and abs(f(-1.0) + full) < 1e-9,
              "full stick gives %r / %r deg/s, expected +-%.0f"
              % (f(1.0), f(-1.0), full))
    rep.check(f(1.0) <= jc.MAX_YAW_RATE_DEG_S + 1e-9, "full stick asks for "
              "%.1f deg/s, above the %.0f deg/s clamp (the target would run "
              "ahead and sit on its lead clamp)"
              % (f(1.0), jc.MAX_YAW_RATE_DEG_S))
    # Expo 0.5: (1 - e)*x + e*x^3, so half stick is 31.25 % of the full rate.
    rep.check(abs(f(0.5) - 0.3125 * full) < 1e-9, "half stick gives %.3f "
              "deg/s, expected %.3f (31.25 %% of full at expo 0.5)"
              % (f(0.5), 0.3125 * full))
    rep.check(abs(f(0.5, expo=0.5) - 0.3125 * full) < 1e-9
              and abs(f(0.5, expo=0.0) - 0.5 * full) < 1e-9
              and abs(f(0.5, expo=1.0) - 0.125 * full) < 1e-9,
              "the expo argument does not shape the curve: half stick gives "
              "%r / %r / %r deg/s at expo 0.5 / 0 / 1"
              % (f(0.5, expo=0.5), f(0.5, expo=0.0), f(0.5, expo=1.0)))
    prev = None
    for i in range(-100, 101):
        x = i / 100.0
        r = f(x)
        if not (finite(r) and abs(r + f(-x)) < 1e-9):
            rep.fail("yaw_stick_rate is not odd at %.2f: %r vs %r"
                     % (x, r, f(-x)))
            break
        if prev is not None and r <= prev:
            rep.fail("yaw_stick_rate is not increasing at %.2f (%r after %r)"
                     % (x, r, prev))
            break
        if abs(r) > abs(x) * full + 1e-9:
            rep.fail("yaw_stick_rate(%.2f) = %r is above the linear response"
                     % (x, r))
            break
        prev = r
    # Out of range: clamped to full stick (the cubic would amplify it).
    for x in (1.0001, 1.5, 7.0, 1e9):
        rep.check(f(x) == f(1.0) and f(-x) == f(-1.0), "a stick of %r is not "
                  "clamped to full stick (%r deg/s)" % (x, f(x)))
    for bad in (float("nan"), float("inf"), float("-inf")):
        rep.check(f(bad) == 0.0, "a %r stick gives %r deg/s, not 0"
                  % (bad, f(bad)))
    # --slow scales the rate.
    for x in (-1.0, -0.4, 0.25, 0.8, 1.0):
        for scale in (0.2, 0.3, 1.0):
            rep.check(abs(f(x, scale) - scale * f(x)) < 1e-9, "--slow %.1f "
                      "does not scale the yaw stick at %.2f: %r vs %r"
                      % (scale, x, f(x, scale), scale * f(x)))
    rep.check(f(0.7, 0.0) == 0.0, "a speed scale of 0 still turns")


def check_target_heading(rep):
    lead = jc.MAX_TARGET_LEAD_DEG
    rng = random.Random(3)
    for _ in range(5000):
        tgt = rng.uniform(-180, 180)
        cur = rng.uniform(-180, 180)
        ff = rng.choice([-60.0, -10.0, 10.0, 60.0])
        out = jc.integrate_target_heading(tgt, ff, rng.uniform(0, 0.5), cur)
        if not (-180.0 <= out <= 180.0):
            rep.fail("integrate_target_heading left [-180, 180]: %r" % out)
            break
        err = abs(wrapd(out - cur))
        if err > lead + 1e-6 and abs(wrapd(tgt - cur)) <= lead:
            rep.fail("target heading ran %.1f deg ahead (lead cap %.0f)"
                     % (err, lead))
            break
    rep.check(jc.integrate_target_heading(90.0, 0.0, 1.0, 0.0) == 90.0,
              "centre stick moved the hold target (anti-windup must only act "
              "while the stick is deflected)")
    rep.check(abs(jc.integrate_target_heading(170.0, 40.0, 1.0, None)
                  - (-150.0)) < 1e-9, "unclamped integration does not wrap")


def check_set_velocity(rep):
    d = jc.DroneController(1)
    d.set_velocity(99.0, -99.0, 500.0, -5.0)
    rep.check((d.pitch, d.roll, d.yaw, d.throttle) ==
              (15, -15, jc.MAX_YAW_RATE_DEG_S, 0),
              "set_velocity clamps wrong: %s" % ((d.pitch, d.roll, d.yaw,
                                                  d.throttle),))
    d.set_velocity(1.5, -2.0, -12.5, 12.0)
    rep.check((d.pitch, d.roll, d.yaw, d.throttle) == (1.5, -2.0, -12.5, 12.0),
              "set_velocity altered an in-range command")
    nan, inf = float("nan"), float("inf")
    for bad in (nan, inf, -inf):
        d.set_velocity(1.5, -2.0, -12.5, 12.0)
        d.set_velocity(bad, bad, bad, bad)
        rep.check((d.pitch, d.roll, d.yaw, d.throttle) == (0.0, 0.0, 0.0, 12.0),
                  "set_velocity(%r x4) gave %s, expected hover at the held "
                  "altitude (0, 0, 0, 12)" % (bad, (d.pitch, d.roll, d.yaw,
                                                    d.throttle)))
    d.set_gimbal(-45.0, 0.0)
    d.set_gimbal(nan, inf)
    rep.check((d.gimbal_pitch, d.gimbal_yaw) == (-45.0, 0.0),
              "set_gimbal accepted a non-finite angle")
    rep.check(all(math.isfinite(v) for v in (d.pitch, d.roll, d.yaw,
                                             d.throttle, d.gimbal_pitch,
                                             d.gimbal_yaw)),
              "a non-finite value reached the VS: fields")


# ------------------------------------------------------------ swarm_flocking

def check_spacing_and_heading(rep):
    rep.check(abs(sf.d_ref_from_ax(1.0) * 10.0 - 8.0) < 1e-9,
              "neutral spacing knob is not 8 m")
    rep.check(abs(sf.d_ref_from_ax(0.0) * 10.0 - 4.0) < 1e-9 and
              abs(sf.d_ref_from_ax(9.0) * 10.0 - 12.0) < 1e-9,
              "spacing knob not clamped to 4..12 m")
    vals = [sf.d_ref_from_ax(0.6 + 0.01 * i) for i in range(81)]
    rep.check(all(b >= a for a, b in zip(vals, vals[1:])),
              "spacing map is not monotonic")

    class _S(object):
        pass
    sw = _S()
    sw.drones = {}
    for did, h in ((1, 170.0), (2, -170.0)):
        c = jc.DroneController(did)
        c.telemetry = {"heading": h}
        sw.drones[did] = c
    mh = sf.swarm_mean_heading(sw)
    rep.check(mh is not None and abs(abs(mh) - 180.0) < 1e-6,
              "mean of 170 and -170 is %r, not 180" % mh)
    sw.drones = {1: jc.DroneController(1)}
    rep.check(sf.swarm_mean_heading(sw) is None,
              "mean heading with no telemetry is not None")
    n, e = sf.body_to_world(1.0, 0.0, 90.0)
    rep.check(abs(n) < 1e-9 and abs(e - 1.0) < 1e-9,
              "body_to_world: forward at heading 90 is not east")


def _big_map():
    obs = []
    for i in range(osb.MAX_OBSTACLES):
        ring = []
        for k in range(osb.MAX_POLY_VERTICES):
            a = 2 * math.pi * k / osb.MAX_POLY_VERTICES
            ring.append([LAT0 + 0.001 * i + 0.0001 * math.cos(a),
                         LON0 + 0.0001 * math.sin(a)])
        ob = osb.normalize_polygon_obstacle(ring, label="b%d" % i)
        ob["id"] = i + 1
        obs.append(ob)
    return obs


def check_feed(rep):
    obs = _big_map()
    fence = [[LAT0 - 0.01, LON0 - 0.01], [LAT0 - 0.01, LON0 + 0.01],
             [LAT0 + 0.01, LON0 + 0.01], [LAT0 + 0.01, LON0 - 0.01]]
    meta = {"obstacles": obs, "geofence": fence, "facades": [],
            "start_shapes": {"given": True, "sha": "x"}, "shapes_sha": "abc",
            "swarming": True, "link": {str(d): {"sq": 80, "down": 70, "up": 70}
                                       for d in range(1, 11)}}
    view = sf.feed_meta(meta)
    rep.check(not ({"obstacles", "geofence", "facades", "start_shapes"}
                   & set(view)), "feed_meta still carries shape geometry")
    rep.check(view.get("shapes_counts") == {"obstacles": len(obs),
                                            "facades": 0, "fence_vertices": 4},
              "feed_meta counts wrong: %s" % view.get("shapes_counts"))
    rep.check("obstacles" in meta, "feed_meta mutated the live meta")
    telem = jc.parse_telemetry(telem_bytes(GOOD))
    payload = {"t": 0.0, "meta": view,
               "drones": {str(d): {"telem": telem, "send_hz": 20.0,
                                   "recv_hz": 20.0} for d in range(1, 11)}}
    data, dropped = fit_datagram(payload)
    rep.check(not dropped and len(data) <= MAX_DATAGRAM_BYTES,
              "10-drone feed with a full map is %d B (dropped %s)"
              % (len(data), dropped))
    # A meta that cannot fit loses meta keys, never drones.
    payload["meta"] = dict(view, junk="x" * (MAX_DATAGRAM_BYTES + 10))
    data, dropped = fit_datagram(payload)
    out = json.loads(data.decode("utf-8"))
    rep.check("junk" in dropped and len(out["drones"]) == 10,
              "fit_datagram dropped drones instead of meta keys")


def _swarm_with(fixes):
    class _S(object):
        pass
    sw = _S()
    sw.drones = {}
    for did, (n, e, sats) in fixes.items():
        c = jc.DroneController(did)
        lat = LAT0 + n / osb.EARTH_M_PER_DEG
        lon = LON0 + e / (osb.EARTH_M_PER_DEG * math.cos(math.radians(LAT0)))
        c.telemetry = dict(jc.parse_telemetry(telem_bytes(GOOD)),
                           lat=lat, lon=lon, sat_count=sats)
        sw.drones[did] = c
    return sw


def check_inside_gate(rep):
    def ll(n, e):
        return [LAT0 + n / osb.EARTH_M_PER_DEG,
                LON0 + e / (osb.EARTH_M_PER_DEG * math.cos(math.radians(LAT0)))]
    rect = osb.normalize_obstacle(*(ll(10, -5) + ll(20, 5)))
    rect["id"] = 1
    poly = osb.normalize_polygon_obstacle([ll(-20, -5), ll(-20, 5), ll(-10, 0)])
    poly["id"] = 2
    sw = _swarm_with({1: (15, 0, 14), 2: (-17, 0, 14), 3: (0, 0, 14),
                      4: (15, 1, 3), 5: (-11, 4, 14)})
    hits = [(d, ob["id"]) for d, ob in sf.drones_inside_obstacles(sw, [rect, poly])]
    rep.check(hits == [(1, 1), (2, 2)], "inside-obstacle gate found %s, "
              "expected drone 1 in #1 and drone 2 in #2 (drone 4 has no fix, "
              "drone 5 is inside the bbox but outside the triangle)" % hits)
    # With ellipses on, the gate tests the shape actually AVOIDED: the 10 m
    # square #1 is avoided as its circle (r = 7.07 m round (15, 0)), so drone
    # 6 at (15, 6.5) — outside the square, inside the circle — must be found
    # too, and the bbox prefilter must reach it.
    sw = _swarm_with({1: (15, 0, 14), 6: (15, 6.5, 14), 7: (15, 7.5, 14)})
    hits = [(d, ob["id"]) for d, ob in sf.drones_inside_obstacles(
        sw, [rect], 1.5, 5.0)]
    rep.check(hits == [(1, 1), (6, 1)], "inside-obstacle gate with ellipses "
              "found %s, expected drones 1 and 6 in #1's circle (drone 7 is "
              "outside it)" % hits)
    hits = [(d, ob["id"]) for d, ob in sf.drones_inside_obstacles(
        sw, [rect], 1.5, 0.0)]
    rep.check(hits == [(1, 1)], "inside-obstacle gate with ellipses OFF "
              "found %s, expected only drone 1" % hits)


def check_shapes_reload(rep):
    tmp = tempfile.mkdtemp(prefix="bench_shapes_")
    path = os.path.join(tmp, "shapes.json")
    w = ShapesWriter(path)
    try:
        w.add_obstacle(LAT0, LON0, LAT0 + 0.0002, LON0 + 0.0002, label="a")
        r = ShapesReader(path)
        meta = {}
        sf.apply_shapes_reload(r, meta, "bench")
        rep.check(len(meta.get("obstacles") or []) == 1 and
                  not meta.get("shapes_error"), "reload did not publish the "
                  "obstacle: %s" % meta)
        with open(path, "w", encoding="utf-8") as f:
            f.write("{ this is not json")
        sf.apply_shapes_reload(r, meta, "bench")
        rep.check(len(meta.get("obstacles") or []) == 1,
                  "a corrupt shapes.json wiped the obstacles mid-flight")
        rep.check(meta.get("shapes_error"), "a corrupt shapes.json was not "
                  "reported")
        ok, why = r.check_for_start(False, None)
        rep.check(not ok, "Start allowed with a corrupt shapes.json")
    finally:
        w.close()


def check_rotation_verdicts(rep):
    L = sf.PROBE_SPEED_MPS * sf.PROBE_PULSE_S

    def verdict(n_disp, e_disp):
        p = sf.RotationProbe(swarm=None)
        p._disp = {}
        for phase, (dn, de) in (("pulse_n", n_disp), ("pulse_e", e_disp)):
            p._disp[phase + "_start"] = (LAT0, LON0)
            p._disp[phase + "_end"] = (
                LAT0 + dn / osb.EARTH_M_PER_DEG,
                LON0 + de / (osb.EARTH_M_PER_DEG * math.cos(math.radians(LAT0))))
        return p._evaluate()[2]
    cases = {"OK": ((L, 0), (0, L)), "ROTATED": ((0, L), (-L, 0)),
             "SWAPPED": ((0, L), (L, 0)), "DEAD": ((0.05, 0), (0, 0.05)),
             "SKEWED": ((L * math.cos(math.radians(40)),
                         L * math.sin(math.radians(40))),
                        (-L * math.sin(math.radians(40)),
                         L * math.cos(math.radians(40))))}
    for want, (dn, de) in cases.items():
        got = verdict(dn, de)
        rep.check(got == want, "rotation check verdict %s, expected %s"
                  % (got, want))
    p = sf.RotationProbe(swarm=None)
    p._disp = {}
    rep.check(p._evaluate()[2] == "NO GPS", "no displacement is not NO GPS")


# ------------------------------------------------------- degenerate geometry

def check_degenerate(rep):
    olf = osb.OlfatiSaber(r0_coh=150.0, c_vm=0.5, scale=10.0)
    av = osb.ObstacleAvoidance(c_vm=0.5)
    swarms = {
        "coincident": [(0.0, 0.0)] * 4,
        "single": [(0.0, 0.0)],
        "pair touching": [(0.0, 0.0), (1e-9, 0.0)],
        "collinear": [(0.0, 10.0 * i) for i in range(5)],
        "ten": [(5.0 * (i % 4), 7.0 * (i // 4)) for i in range(10)],
        "far apart": [(0.0, 0.0), (5000.0, 5000.0)],
    }
    rect = (10.0, 20.0, -5.0, 5.0)
    poly = [(-20.0, -5.0), (-20.0, 5.0), (-10.0, 0.0)]
    fence = [(-50.0, -50.0), (-50.0, 50.0), (50.0, 50.0), (50.0, -50.0)]
    probes = [(10.0, 0.0), (15.0, 0.0), (15.0, 5.0), (-15.0, 0.0),
              (-20.0, -5.0), (50.0, 50.0), (60.0, 0.0), (0.0, 0.0)]
    for name, pos in swarms.items():
        for i, p in enumerate(pos):
            nb = [(q, (0.0, 0.0)) for j, q in enumerate(pos) if j != i]
            try:
                out = olf.GetSwarmAcceleration(p, (0.0, 0.0), nb, d_ref=0.8)
            except Exception as e:
                rep.fail("OlfatiSaber raised %r on a %s swarm" % (e, name))
                break
            if not finite(out):
                rep.fail("OlfatiSaber gave %r on a %s swarm" % (out, name))
                break
    for p in probes:
        try:
            out = av.GetObstacleForce(p, (1.0, 0.0), [rect], fence, [poly])
        except Exception as e:
            rep.fail("ObstacleAvoidance raised %r at %s" % (e, p))
            continue
        rep.check(finite(out), "ObstacleAvoidance gave %r at %s" % (out, p))
    for name, pos in swarms.items():
        ids = list(range(1, len(pos) + 1))
        positions = dict(zip(ids, pos))
        try:
            hull = ConvexHullHeading()
            ds = DemoStitchHeading()
            for _ in range(20):
                h = hull.update(positions, 0.05)
                s = ds.update(positions, 30.0, 30.0, 0.05)
            rep.check(all(v is None or finite(v) for v in h.values()) and
                      finite(*s.values()), "heading modes gave a non-finite "
                      "target on a %s swarm" % name)
        except Exception as e:
            rep.fail("heading modes raised %r on a %s swarm" % (e, name))
        if len(pos) < 2:
            continue
        try:
            plane = sp.SwarmPlane()
            alts = {d: 10.0 for d in ids}
            plane.enter(positions, alts, 0.0, 8.0)
            for _ in range(20):
                out = plane.update(olf, positions, alts,
                                   {d: (0.0, 0.0) for d in ids}, 0.0, 0.8,
                                   0.0, 0.05)
            rep.check(all(finite(v) for v in out.values()),
                      "vertical plane gave a non-finite command on a %s "
                      "swarm" % name)
            for d, a in plane.alt_cmd.items():
                rep.check(plane.min_alt <= a <= plane.max_alt,
                          "plane altitude %.1f outside [%.0f, %.0f]"
                          % (a, plane.min_alt, plane.max_alt))
        except Exception as e:
            rep.fail("vertical plane raised %r on a %s swarm" % (e, name))
    rep.check(sp.separation_3d((0.0, 0.0), None, (3.0, 4.0), None) == 5.0,
              "separation_3d without altitudes is not the horizontal distance")


# --------------------------------------------------------------- wire bits

def check_fence_force(rep):
    """The geofence's soft inward push, through the entry point the control
    loop calls (GetObstacleForce), not fence_force on its own."""
    av = osb.ObstacleAvoidance()
    fence = [(-60.0, -60.0), (-60.0, 60.0), (60.0, 60.0), (60.0, -60.0)]
    for pos, axis, sign in (((0.0, 57.5), 1, -1.0), ((57.5, 0.0), 0, -1.0),
                            ((0.0, -57.5), 1, 1.0), ((-57.5, 0.0), 0, 1.0)):
        f = av.GetObstacleForce(pos, (0.0, 0.0), [], fence, [])
        rep.check(f[axis] * sign > 0.2, "a drone 2.5 m inside the geofence "
                  "at %s gets %s from GetObstacleForce, no inward push"
                  % (pos, tuple(round(v, 3) for v in f)))
    f = av.GetObstacleForce((0.0, 0.0), (0.0, 0.0), [], fence, [])
    rep.check(abs(f[0]) + abs(f[1]) < 1e-9, "the geofence pushes a drone at "
              "its centre: %s" % (f,))
    # A footprint polygon must repel through the same call (it is how every
    # building on the automatic map reaches the control law).
    ring = [(-5.0, 10.0), (5.0, 10.0), (5.0, 20.0), (-5.0, 20.0)]
    f = av.GetObstacleForce((0.0, 7.5), (0.0, 0.0), [], None, [ring])
    rep.check(f[1] < -0.2, "a drone 2.5 m west of a footprint polygon gets "
              "%s, no push west" % (f,))


def check_parse_scan(rep):
    scan = ("LINKSCAN:band=BAND_DUAL:mode=AUTO:bw=BANDWIDTH_40MHZ:freq=2441:"
            "sq=80:down=75:up=70:if=2400-2420@-90,2420-2440@-88")
    got = MqttCommandSender.parse_scan(scan)
    rep.check(got.get("bw") == "BANDWIDTH_40MHZ" and got.get("sq") == "80"
              and got.get("if", "").startswith("2400-2420"),
              "parse_scan misread a scan: %s" % got)
    for junk in (None, "", "LINK:1:2:3", "LINKSCAN:", "LINKSCAN:::==:x"):
        try:
            out = MqttCommandSender.parse_scan(junk)
        except Exception as e:
            rep.fail("parse_scan raised %r on %r" % (e, junk))
            continue
        rep.check(isinstance(out, dict), "parse_scan returned %r" % (out,))


def check_trailer(rep):
    def page(n):
        return (n + 4095) // 4096
    rep.check(page(isu.FEED_SECTION_BYTES) == page(isu.FEED_BLOCKS_BYTES),
              "the scene-plane trailer crosses a page: an old Unity/new "
              "controller pair would fail to open the feed (CLAUDE.md)")
    mm = mmap.mmap(-1, isu.FEED_SECTION_BYTES)     # anonymous, never named
    try:
        isu.write_standoff_trailer(mm, 2, 7, 34.25, isu.FEED_TR_STATUS_LOCKED,
                                   facade_id=3, view_count=4)
        got = isu.read_standoff_trailer(mm)
        rep.check(got and abs(got["standoff_m"] - 34.25) < 1e-4 and
                  got["facade_id"] == 3 and got["view_count"] == 4 and
                  not got["torn"], "trailer round trip failed: %s" % got)
    finally:
        mm.close()


CHECKS = [check_parse_telemetry, check_telemetry_keeps_last_good,
          check_telemetry_freshness, check_remap_clears_telemetry,
          check_heading_hold, check_yaw_stick, check_target_heading,
          check_set_velocity, check_spacing_and_heading, check_feed,
          check_inside_gate, check_shapes_reload, check_rotation_verdicts,
          check_degenerate, check_fence_force, check_parse_scan,
          check_trailer]


def main():
    rep = Report("unit_checks")
    import io
    import contextlib
    for fn in CHECKS:
        rep.phase(fn.__name__)
        before = len(rep.fails)
        sink = io.StringIO()
        try:
            # The modules print (e.g. "Telemetry parse error"); keep the log
            # readable and only show it when the check itself failed.
            with contextlib.redirect_stdout(sink):
                fn(rep)
        except Exception as e:
            import traceback
            rep.fail("%s raised %r" % (fn.__name__, e))
            traceback.print_exc()
        if len(rep.fails) > before:
            sys.stdout.write(sink.getvalue())
    return rep.finish("%d groups, %d assertions over joystick_controller, "
                      "swarm_flocking, the control laws and the wire helpers"
                      % (len(CHECKS), rep.n_checks))


if __name__ == "__main__":
    sys.exit(main())
