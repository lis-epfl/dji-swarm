"""
Simulated flights for the pre-flight bench (software in the loop)
=================================================================
    python bench/sitl_scenarios.py flight   --run-dir DIR [--drones N]
    python bench/sitl_scenarios.py rotation --run-dir DIR
    python bench/sitl_scenarios.py limits   --run-dir DIR
    python bench/sitl_scenarios.py joystick --run-dir DIR

Each scenario runs the REAL scripts (swarm_flocking.py, swarm_gui.py,
joystick_controller.py) unmodified, through bench/sitl_run.py, against the
simulated fleet in bench/fake_ds_wrapper.py, and drives them the way the
operator does: a fake joystick on UDP and the GUI's own HTTP routes.

flight    The operator's flocking.config.psd1 (via dji-flocking.ps1
          -PrintArgs), flown on the direct-MQTT command path against fake RC
          brokers, with the server slots deliberately cross-wired so the
          identity probe must catch and remap them. Arm gates (no joystick,
          stale sha, a drone inside a rectangle or a footprint, two server
          slots on one RC), full stick into a building footprint and a
          rectangle (closest approach proven, intrusion checked in every
          phase), a map edit while swarming, the three heading modes with
          point-inwards and the demostitch fan, the vertical plane, a clip
          (pose bearing from heading, not the slipping gimbal_yaw), the
          gimbal, the geofence's soft push and a breach (the breached drone
          leaves the flock), a lost GPS fix and a frozen feed with the stick
          held (the dropped drone must brake), an RC outage and reconnect,
          joystick loss mid-manoeuvre (neutral sticks, then STOP), the
          min-separation stop on a non-adjacent pair, two re-cross-wired
          Starts with the GUI Stop button between, garbled telemetry, and a
          clean shutdown.
rotation  The GUI "Rotation check" on the server command path: refused while
          two drones are too close, then one aircraft flying its commands
          rotated 90 deg and one with N/E swapped.
limits    Bench-owned settings the operator's config may never exercise:
          --slow and the --max-alt ceiling, on the server command path.
joystick  joystick_controller.py: VS toggle, stick response, the s2 LAND
          edge, and a clean shutdown.

Exit codes and the RESULT line follow bench/common.py.
"""

import argparse
import csv
import glob
import json
import math
import os
import socket
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from bench.common import (  # noqa: E402
    AOS, FAIL, PASS, Proc, Report, child_env, free_ports,
    http_json, launcher_args, read_feed_headers, source_constant,
    split_command, udp_send, wait_until)

M_PER_DEG = 111320.0
LAT0, LON0 = 46.5191, 6.5668           # EPFL, as the GUI's default view

# The flight's map, local (north, east) metres from LAT0/LON0. The swarm
# starts as a ring of radius ~10 m around the origin.
RECT = (22.0, 37.0, -30.0, 30.0)        # n_min, n_max, e_min, e_max: north
BUILDING = [(-15.0, 25.0), (15.0, 25.0), (20.0, 35.0), (0.0, 45.0),
            (-20.0, 35.0)]              # footprint polygon: east
FENCE = [(-60.0, -60.0), (-60.0, 60.0), (60.0, 60.0), (60.0, -60.0)]
FAR_RECT = (-55.0, -50.0, -55.0, -50.0)  # added while swarming
# A compact 8 m building west, 2 m off the start ring's centre line (the
# bench's formation is exactly symmetric, and a drone dead on an obstacle's
# axis has no side to slide to, ellipse or not). Small enough to be avoided
# as its ellipse (a circle: 1.7 m past the walls), so flying west the swarm
# must slide round it. As a flat-faced square it stalls a drone behind it.
COMPACT = (-2.0, 6.0, -30.0, -22.0)
# A point outside COMPACT's footprint but inside its ellipse: Start there
# must be refused like a drone inside the footprint.
IN_COMPACT_ELLIPSE = (2.0, -21.0)
# Seconds of full stick after the leading drones enter the avoidance radius:
# without avoidance a 3 m/s formation would then be ~3 m inside the obstacle.
OBSTACLE_PUSH_S = 3.0
# With the stick shields on, the closest any drone may come to the obstacle
# it is pushed at (measured ~2.7 m; ~1.3 m with the obstacle shield removed).
OBSTACLE_SHIELD_FLOOR_M = 2.0
SITL_RUN = os.path.join(AOS, "bench", "sitl_run.py")

# Lines that mean something went wrong inside a child, whatever the scenario.
ERROR_PATTERNS = (
    r"Traceback \(most recent call last\)",
    r"\] (send_vs|update_telemetry) error:",
    r"flocking error:",
    r"Telemetry parse error",
    r"TRIPWIRE",
    r"\[image-stream \d+\] frame error",
    r"\[gui feed\] WARNING",
    r"\[mqtt-cmd \d+\] (publish|diag subscribe|no MQTT client)",
    r"ds_wrapper in sys.modules is NOT the stub",
    r"physics step failed",
)


# ----------------------------------------------------------------- helpers

def latlon(n, e):
    return (LAT0 + n / M_PER_DEG,
            LON0 + e / (M_PER_DEG * math.cos(math.radians(LAT0))))


def layout(n_drones, spacing=10.0):
    """Start positions (north, east): a centre drone and a ring, so the
    convex hull has an interior drone; small fleets get a line/triangle."""
    if n_drones == 1:
        return [(0.0, 0.0)]
    if n_drones == 2:
        return [(0.0, -spacing / 2), (0.0, spacing / 2)]
    if n_drones == 3:
        r = spacing / math.sqrt(3.0)
        return [(r * math.cos(math.radians(a)), r * math.sin(math.radians(a)))
                for a in (0.0, 120.0, 240.0)]
    ring = n_drones - 1
    r = max(spacing, spacing / (2.0 * math.sin(math.pi / ring)))
    pts = [(0.0, 0.0)]
    for k in range(ring):
        a = 2.0 * math.pi * k / ring
        pts.append((r * math.cos(a), r * math.sin(a)))
    return pts


def bearing(dn, de):
    return math.degrees(math.atan2(de, dn))


def angdiff(a, b):
    return abs(((a - b + 180.0) % 360.0) - 180.0)


class Joystick(object):
    """readController.py stand-in: JSON on UDP at 20 Hz while enabled."""

    def __init__(self, port):
        self.port = port
        self.enabled = False
        self.state = {"lx": 0.0, "ly": 0.0, "lz": 0.0, "ax": 1.0, "az": 0.0,
                      "s1": 0, "s2": 0}
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._run = True
        threading.Thread(target=self._loop, daemon=True).start()

    def set(self, **kw):
        self.state.update(kw)

    def _loop(self):
        while self._run:
            if self.enabled:
                s = self.state
                pkt = {"linear": {"x": s["lx"], "y": s["ly"], "z": s["lz"]},
                       "angular": {"x": s["ax"], "y": 0.0, "z": s["az"]},
                       "switches": {"s1": s["s1"], "s2": s["s2"]}}
                try:
                    self._sock.sendto(json.dumps(pkt).encode(),
                                      ("127.0.0.1", self.port))
                except OSError:
                    pass
            time.sleep(0.05)

    def close(self):
        self._run = False


class StubCtl(object):
    """Client for the fake fleet's control port."""

    def __init__(self, port):
        self.port = port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(3.0)

    def call(self, op, **kw):
        kw["op"] = op
        self.sock.sendto(json.dumps(kw).encode(), ("127.0.0.1", self.port))
        try:
            data, _ = self.sock.recvfrom(65535)
        except socket.timeout:
            return {"ok": False, "error": "control port timeout"}
        return json.loads(data.decode("utf-8"))

    def state(self):
        r = self.call("state")
        return {int(k): v for k, v in (r.get("drones") or {}).items()}

    def phase(self, name=None):
        """The current phase's stats (or the named one)."""
        st = self.call("stats")
        phases = st.get("phases") or []
        if name is not None:
            phases = [p for p in phases if p["name"] == name]
        return phases[-1] if phases else None

    def events(self, cmd=None):
        p = self.phase() or {}
        return [e for e in p.get("events", []) if cmd is None or e[2] == cmd]


class Feed(object):
    """Listens where the GUI would (scenarios without a GUI)."""

    def __init__(self, port):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", port))
        self.sock.settimeout(0.3)
        self.last = None
        self.count = 0
        self._run = True
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while self._run:
            try:
                data, _ = self.sock.recvfrom(65535)
            except (socket.timeout, OSError):
                continue
            try:
                self.last = json.loads(data.decode("utf-8"))
                self.count += 1
            except ValueError:
                pass

    def meta(self):
        return (self.last or {}).get("meta") or {}

    def close(self):
        self._run = False
        self.sock.close()


def scan_errors(rep, proc, label, allow=()):
    """Fail on any ERROR_PATTERNS line. allow lists (first, end, regex):
    lines first..end-1 matching regex are expected (a fault the scenario
    injected on purpose) and skipped."""
    import re
    lines = proc.text()
    allowed = [(a, b, re.compile(rx)) for a, b, rx in allow]
    for pat in ERROR_PATTERNS:
        rx = re.compile(pat)
        hits = [l for i, l in enumerate(lines) if rx.search(l) and not any(
            a <= i < b and arx.search(l) for a, b, arx in allowed)]
        if hits:
            rep.fail("%s printed %r (%d line(s)), first: %s"
                     % (label, pat, len(hits), hits[0].strip()[:160]))


def check_rates(rep, stats, skip=("boot", "shutdown"), floor=15.0,
                min_duration=1.5):
    """Commands and telemetry fetches must hold >= floor Hz per drone in
    every phase: a starved loop is how a blocking call shows up."""
    worst = None
    for p in stats.get("phases", []):
        if p["name"] in skip or p["duration"] < min_duration:
            continue
        for key in ("vs_hz", "fetch_hz"):
            for did, hz in p[key].items():
                if worst is None or hz < worst[0]:
                    worst = (hz, key, did, p["name"])
                if hz < floor:
                    rep.fail("%s for drone %s only %.1f Hz in phase '%s' "
                             "(need >= %.0f)" % (key.replace("_hz", ""), did,
                                                 hz, p["name"], floor))
    return worst


def stop_proc(proc, stop_port, timeout=20.0):
    udp_send(stop_port, b"stop")
    code = proc.wait(timeout)
    if code is None:
        proc.kill()
    return code


def write_fleet(run_dir, cfg):
    path = os.path.join(run_dir, "fleet.json")
    with open(path, "w", encoding="utf-8") as f:
        json.dump(cfg, f, indent=1)
    return path


def flight_log_dir(log_root):
    dirs = sorted(glob.glob(os.path.join(log_root, "flight_*")))
    return dirs[-1] if dirs else None


def csv_rows(path):
    try:
        with open(path, newline="", encoding="utf-8", errors="replace") as f:
            return list(csv.DictReader(f))
    except OSError:
        return []


# ------------------------------------------------------- scenario: flight

def scenario_flight(run_dir, n_override=None):
    rep = Report("sitl_flight")
    rep.phase("config")
    # The operator's real launch command line, so the simulated flight uses
    # the tuned values the field will use.
    try:
        cmds = launcher_args("dji-flocking.ps1")
        script, args = split_command(cmds["flocking"])
        rep.check(script == "swarm_flocking.py",
                  "dji-flocking.ps1 launches %r, expected swarm_flocking.py"
                  % script)
    except Exception as e:
        rep.fail("dji-flocking.ps1 -PrintArgs failed: %s" % e)
        return rep.finish("")
    args = strip_flags(args, {"--drones": 1, "--drone-ips": 1, "--port": 1,
                              "--cmd-port": 1, "--gui-port": 1,
                              "--gui-host": 1, "--cmd-host": 1,
                              "--log-dir": 1, "--recording-dir": 1,
                              "--shapes-file": 1, "--no-gui": 0,
                              "--no-log": 0, "--dry-run": 0})
    n = n_override or int(cmds.get("drones") or 3)
    n = max(2, min(n, 10))           # the wrapper has 10 slots
    min_sep = float(flag_value(args, "--min-separation", 3.0))
    max_alt = float(flag_value(args, "--max-alt", 30.0))
    slow = float(flag_value(args, "--slow", 1.0))
    rep.note("operator config: %d drones, args %s" % (n, " ".join(args) or "(defaults)"))

    r0_obs = float(flag_value(args, "--r0-obs", 6.0))
    # Both stick shields on (the defaults) = a full-stick obstacle push must
    # end WITHOUT the min-separation stop the formation used to pile into.
    shields = (float(flag_value(args, "--d-shield", source_constant(
        "swarm_flocking.py", "DEFAULT_D_SHIELD_M"))) > 0
        and float(flag_value(args, "--neighbour-gap", source_constant(
            "swarm_flocking.py", "DEFAULT_NEIGHBOUR_GAP_M"))) > 0)
    # Obstacle ellipses on: the compact building must be flown round, and
    # Start refused inside its ellipse. Needs the shields too (the slide
    # comes from the obstacle shield leaving the tangential stick).
    ellipses = shields and float(flag_value(
        args, "--ellipse-max-excess", source_constant(
            "olfati_saber.py", "DEFAULT_ELLIPSE_MAX_EXCESS_M"))) >= 2.0
    stitch_offset = float(flag_value(args, "--stitch-offset", 30.0))
    # The image stream always runs, into a private section (sitl_run
    # --feed-map): tested even while Unity holds the real one, and Unity
    # never sees the bench's frames.
    image_stream = True
    feed_map = "DroneFeedSharedMemory_bench_%d" % os.getpid()

    (p_joy, p_cmd, p_feed, p_http, p_ctl, p_stop_c, p_stop_g) = free_ports(7)
    # Fake RC brokers on loopback, one per aircraft (127.0.0.21, .22, ...),
    # all on one free port; sitl_run redirects the controller's <ip>:1883.
    broker_ips = ["127.0.0.%d" % (21 + i) for i in range(n)]
    p_mqtt = None
    for _ in range(20):
        cand = free_ports(1)[0]
        if all(port_free(ip, cand) for ip in broker_ips):
            p_mqtt = cand
            break
    use_mqtt = p_mqtt is not None
    if not use_mqtt:
        rep.warn("could not find a port free on %s for the fake RC brokers "
                 "- flying the server command path instead of direct MQTT"
                 % ", ".join(broker_ips))
    # Cross-wire the server slots (a 3-cycle on the first three, like the
    # 2026-07-04 flight). Only the identity probe can notice and fix it.
    slot_map = {d: d for d in range(1, n + 1)}
    if use_mqtt and n >= 3:
        slot_map.update({1: 2, 2: 3, 3: 1})
    pts = layout(n)
    fleet = {
        "lat0": LAT0, "lon0": LON0,
        "drones": [{"n": p[0], "e": p[1], "alt": 10.0,
                    "hdg": 5.0 * (i % 3 - 1)} for i, p in enumerate(pts)],
        "control_port": p_ctl,
        "oracle": os.path.join(run_dir, "oracle_flight.json"),
        "slot_map": {str(k): v for k, v in slot_map.items()},
        "brokers": ({str(i + 1): ip for i, ip in enumerate(broker_ips)}
                    if use_mqtt else {}),
        "broker_port": p_mqtt,
    }
    fleet_path = write_fleet(run_dir, fleet)
    shapes = os.path.join(run_dir, "shapes.json")
    logs = os.path.join(run_dir, "flight_logs")
    rec = os.path.join(run_dir, "recordings")
    ctl_args = ["--drones", str(n),
                "--drone-ips", ",".join(broker_ips) if use_mqtt else "server",
                "--port", str(p_joy), "--cmd-port", str(p_cmd),
                "--gui-port", str(p_feed), "--log-dir", logs,
                "--recording-dir", rec, "--shapes-file", shapes] + args
    if "--image-stream" not in ctl_args and \
            "--image-stream-pose" not in ctl_args:
        ctl_args.append("--image-stream")

    gui = Proc("gui", [sys.executable, SITL_RUN, "swarm_gui", "--stop-port",
                       str(p_stop_g), "--max-s", "240", "--",
                       "--http-port", str(p_http), "--udp-port", str(p_feed),
                       "--cmd-port", str(p_cmd), "--shapes-file", shapes,
                       "--footprint-cache",
                       os.path.join(run_dir, "footprints.json"),
                       "--geodata-cache", os.path.join(run_dir, "geodata"),
                       "--offline"],
               os.path.join(run_dir, "gui.log"))
    ctl = Proc("controller", [sys.executable, SITL_RUN, "swarm_flocking",
                              "--fleet", fleet_path, "--stop-port",
                              str(p_stop_c), "--max-s", "240"]
              + (["--mqtt-port", str(p_mqtt)] if use_mqtt else [])
              + ["--feed-map", feed_map, "--"] + ctl_args,
               os.path.join(run_dir, "controller.log"))
    stub = StubCtl(p_ctl)
    joy = Joystick(p_joy)
    base = "http://127.0.0.1:%d" % p_http
    tw = {"shields": shields, "ellipses": ellipses}
    try:
        _flight_body(rep, n, gui, ctl, stub, joy, base, p_cmd, fleet, slot_map,
                     use_mqtt, min_sep, max_alt, slow, image_stream, rec,
                     feed_map, r0_obs, stitch_offset, tw)
    except Exception as e:
        import traceback
        traceback.print_exc()
        rep.fail("scenario aborted: %r" % (e,))
    finally:
        joy.close()
        rep.phase("shutdown")
        if ctl.alive():
            stub.call("mark", name="shutdown")
            m = ctl.mark()
            code = stop_proc(ctl, p_stop_c)
            rep.check(code == 0, "controller exit code %s after Stop "
                      "(0 expected)" % code)
            rep.check(ctl.find(r"^Stopped\.$", m),
                      "controller never printed 'Stopped.' (its finally "
                      "block did not finish)")
        else:
            rep.fail("controller died during the scenario (exit %s); last "
                     "lines: %s" % (ctl.p.returncode, " | ".join(ctl.tail(5))))
        if gui.alive():
            code = stop_proc(gui, p_stop_g)
            rep.check(code == 0, "GUI exit code %s after Stop" % code)
        else:
            rep.fail("GUI died during the scenario (exit %s)"
                     % gui.p.returncode)
        ctl.kill()
        gui.kill()
    _flight_postflight(rep, n, ctl, gui, fleet, logs, tw)
    return rep.finish("%d-drone flight: gates, rect + footprint obstacles, "
                      "heading modes, plane, clip pose, fence, GPS loss, "
                      "frozen feed, RC outage, joystick loss, min-sep, GUI "
                      "Stop, remap, shutdown all OK%s"
                      % (n, "" if use_mqtt else " (server command path)"))


def strip_flags(args, takes):
    """Remove the flags the bench must own (ports, paths, command path)."""
    out, i = [], 0
    while i < len(args):
        a = args[i]
        if a in takes:
            i += 1 + takes[a]
            continue
        out.append(a)
        i += 1
    return out


def flag_value(args, flag, default):
    if flag in args:
        i = args.index(flag)
        if i + 1 < len(args):
            return args[i + 1]
    return default


def port_free(ip, port):
    """Can the fake broker bind ip:port?"""
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        s.bind((ip, port))
        return True
    except OSError:
        return False
    finally:
        s.close()


def _telemetry(base):
    status, snap = http_json("GET", base + "/telemetry?v=2", timeout=3)
    return snap if status == 200 else None


def _meta(base):
    snap = _telemetry(base) or {}
    return snap.get("meta") or {}


def _post(base, body):
    return http_json("POST", base + "/command", body)


def _sha(base):
    return (_telemetry(base) or {}).get("shapes_sha")


def _centroid(state, ids=None):
    ids = ids or sorted(state)
    return (sum(state[d]["n"] for d in ids) / len(ids),
            sum(state[d]["e"] for d in ids) / len(ids))


def _refusal(base, event, after):
    def pred():
        r = _meta(base).get("start_refused")
        if r and r.get("event") == event and r.get("t", 0) >= after:
            return r
        return None
    return wait_until(pred, 4.0)


def _armed_cmds(stub):
    """{drone: (north m/s, east m/s, yaw deg/s)} last VS: of every aircraft
    with VS on."""
    s = stub.state()
    return {d: (v["cmd"][0], v["cmd"][1], v["cmd"][2])
            for d, v in s.items() if v["vs_on"]}


def _heading_spread(hdgs):
    """Circular spread (deg) of a set of compass headings."""
    x = sum(math.cos(math.radians(h)) for h in hdgs)
    y = sum(math.sin(math.radians(h)) for h in hdgs)
    mean = math.degrees(math.atan2(y, x))
    devs = [((h - mean + 180.0) % 360.0) - 180.0 for h in hdgs]
    return max(devs) - min(devs)


def _reset_formation(rep, stub, base, pts, mark):
    """Stop (the GUI button), put every drone back on its start position
    while held, and arm again."""
    stub.call("mark", name=mark)
    if _meta(base).get("swarming"):
        _post(base, {"action": "stop"})
        rep.check(wait_until(lambda: _meta(base).get("swarming") is False,
                             3.0), "the GUI Stop button did not stop swarming")
    time.sleep(0.6)
    for i, (pn, pe) in enumerate(pts):
        stub.call("teleport", id=i + 1, n=pn, e=pe)
    time.sleep(0.8)
    _post(base, {"action": "start", "shapes_sha": _sha(base)})
    rep.check(wait_until(lambda: _meta(base).get("swarming"), 8.0),
              "could not re-arm after resetting the formation (%s)"
              % _meta(base).get("start_refused"))
    time.sleep(0.5)


def _flight_body(rep, n, gui, ctl, stub, joy, base, p_cmd, fleet, slot_map,
                 use_mqtt, min_sep, max_alt, slow, image_stream, rec, feed_map,
                 r0_obs, stitch_offset, tw):
    pts = [(d["n"], d["e"]) for d in fleet["drones"]]

    # ---------------------------------------------------------------- boot
    rep.phase("boot")
    banner = ctl.wait_for(r"--- Olfati-Saber Swarm Mode ---", 60)
    if not rep.check(banner, "controller never reached its control loop; "
                     "last lines: %s" % " | ".join(ctl.tail(8))):
        raise RuntimeError("controller did not start")
    rep.check(gui.wait_for(r"LIS_Swarm GUI server", 20),
              "GUI server never started; last lines: %s"
              % " | ".join(gui.tail(8)))
    rep.check(stub.call("ping").get("stub") is True,
              "the controller is not running on the fake ds_wrapper")
    if use_mqtt:
        if n >= 3:
            rep.check(ctl.find(r"\[idcheck\] MISMATCH DETECTED and corrected"),
                      "identity probe did not catch the cross-wired server "
                      "slots (the 2026-07-04 failure mode)")
        rep.check(len(ctl.find(r"drone \d+: LINKSCAN:")) == n,
                  "pre-flight link scan did not report every RC")
    snap = wait_until(lambda: (lambda s: s if s and s.get("feed_age") is not None
                               and s["feed_age"] < 1.0
                               and sum(1 for d in s["drones"].values()
                                       if d["telem"].get("lat")) == n
                               else None)(_telemetry(base)), 15.0)
    rep.check(snap, "GUI never showed all %d drones with telemetry" % n)
    if use_mqtt:
        link = wait_until(lambda: (lambda l: l if l and all(
            (l.get(str(d)) or {}).get("sq") is not None
            for d in range(1, n + 1)) else None)(_meta(base).get("link")), 6.0)
        rep.check(link, "RF link row never populated (LINK: diagnostics "
                  "did not reach the GUI)")

    # ---------------------------------------------------------------- map
    # A rectangle north (drawn), a building footprint east (a polygon, as
    # Pick building and the automatic map store them) and the geofence.
    stub.call("mark", name="map")
    rep.phase("map")
    la1, lo1 = latlon(RECT[0], RECT[2])
    la2, lo2 = latlon(RECT[1], RECT[3])
    st, r = _post(base, {"action": "add_obstacle", "lat1": la1, "lon1": lo1,
                         "lat2": la2, "lon2": lo2, "label": "bench wall"})
    rep.check(st == 200 and r and r.get("ok"), "add_obstacle failed: %s %s"
              % (st, r))
    st, r = _post(base, {"action": "add_building",
                         "vertices": [list(latlon(*p)) for p in BUILDING],
                         "label": "bench building", "source": "bench"})
    rep.check(st == 200 and r and r.get("ok"), "add_building failed: %s %s"
              % (st, r))
    la1, lo1 = latlon(COMPACT[0], COMPACT[2])
    la2, lo2 = latlon(COMPACT[1], COMPACT[3])
    st, r = _post(base, {"action": "add_obstacle", "lat1": la1, "lon1": lo1,
                         "lat2": la2, "lon2": lo2, "label": "bench compact"})
    rep.check(st == 200 and r and r.get("ok"), "add_obstacle (compact) "
              "failed: %s %s" % (st, r))
    st, r = _post(base, {"action": "set_geofence",
                         "vertices": [list(latlon(*p)) for p in FENCE]})
    rep.check(st == 200 and r and r.get("ok"), "set_geofence failed: %s %s"
              % (st, r))
    _watch(stub, fence=True)
    synced = wait_until(lambda: (_telemetry(base) or {}).get(
        "shapes_sync", {}).get("state") == "synced" and
        (_meta(base).get("shapes_counts") or {}).get("obstacles") == 3, 6.0)
    rep.check(synced, "controller never loaded the GUI's shapes (sync state "
              "%s)" % ((_telemetry(base) or {}).get("shapes_sync")))

    # -------------------------------------------------------------- gates
    stub.call("mark", name="gates")
    rep.phase("arm gates")
    t = time.time()
    st, r = _post(base, {"action": "start", "shapes_sha": _sha(base)})
    rep.check(st == 200, "GUI rejected Start: %s %s" % (st, r))
    rep.check(_refusal(base, "START_REFUSED_NO_JOYSTICK", t),
              "Start with no joystick was not refused")
    st, r = _post(base, {"action": "start", "shapes_sha": "0" * 16})
    rep.check(st == 409, "GUI accepted Start with a stale map sha (%s)" % st)
    joy.enabled = True
    time.sleep(0.6)
    t = time.time()
    udp_send(p_cmd, json.dumps({"action": "start", "shapes_sha": "0" * 16}))
    rep.check(_refusal(base, "START_REFUSED_SHAPES", t),
              "controller armed with a shapes sha that is not the file's")
    gate_points = [("rectangle", ((RECT[0] + RECT[1]) / 2, 0.0)),
                   ("building footprint", (0.0, 35.0))]
    if tw.get("ellipses"):
        gate_points.append(("compact building's avoidance ellipse (outside "
                            "its footprint)", IN_COMPACT_ELLIPSE))
    for label, (tn, te) in gate_points:
        stub.call("teleport", id=1, n=tn, e=te)
        time.sleep(0.6)
        t = time.time()
        _post(base, {"action": "start", "shapes_sha": _sha(base)})
        rep.check(_refusal(base, "START_REFUSED_INSIDE_OBSTACLE", t),
                  "Start with a drone inside the %s was not refused" % label)
        stub.call("teleport", id=1, n=pts[0][0], e=pts[0][1])
        time.sleep(0.6)
    if use_mqtt and n >= 2:
        # Two server slots on one RC: the identity probe cannot resolve it,
        # and arming would close drone n's loops on drone n-1's telemetry.
        bad = dict(slot_map)
        bad[n] = slot_map[n - 1]
        stub.call("slot_map", map={str(k): v for k, v in bad.items()})
        t = time.time()
        _post(base, {"action": "start", "shapes_sha": _sha(base)})
        rep.check(wait_until(lambda: (lambda r: r if r and r.get("event") ==
                                      "START_REFUSED_IDENTITY" and
                                      r.get("t", 0) >= t else None)(
            _meta(base).get("start_refused")), 12.0),
            "Start armed although the identity probe could not resolve two "
            "server slots on one RC")
        stub.call("slot_map", map={str(k): v for k, v in slot_map.items()})
        time.sleep(0.6)
    rep.check(not stub.events("ENABLE_VS"),
              "ENABLE_VS went out during a refused Start")

    # ---------------------------------------------------------------- arm
    stub.call("mark", name="arm")
    rep.phase("arm")
    _post(base, {"action": "start", "shapes_sha": _sha(base)})
    rep.check(wait_until(lambda: _meta(base).get("swarming"), 5.0),
              "swarming never started")
    time.sleep(1.0)
    enabled = sorted({e[1] for e in stub.events("ENABLE_VS")})
    rep.check(enabled == list(range(1, n + 1)),
              "ENABLE_VS reached drones %s, expected all %d" % (enabled, n))
    state = stub.state()
    rep.check(all(state[d]["vs_on"] for d in state),
              "VS not on for every simulated aircraft after Start")

    # -------------------------------------------------------- obstacles
    # Full stick at each obstacle until the leading drones are inside the
    # avoidance radius, then OBSTACLE_PUSH_S more: without avoidance the
    # formation flies on rigidly and ends up metres inside. With the stick
    # shields on (the default), the front drones lose the stick into the
    # obstacle and the rest are held back behind them, so the swarm must stop
    # in formation: a min-separation stop there FAILS. With a shield turned
    # off, the rest keep closing on the front row (the stick is the same for
    # every drone; only the front ones feel the wall), and that failsafe stop
    # is accepted. Intrusion is checked either way.
    # The formation is then reset to its start layout while held.
    for phase_name, shape, stick, axis in (
            ("fly east at building", "building", {"ly": 1.0}, 1),
            ("fly north at wall", "rect0", {"lx": 1.0}, 0)):
        stub.call("mark", name=phase_name)
        rep.phase(phase_name)
        m = ctl.mark()
        c0 = _centroid(stub.state())
        joy.set(**stick)
        t_end, t_in = time.time() + 15.0, None
        while time.time() < t_end:
            close = ((stub.phase() or {}).get("closest", {}).get(shape)
                     or [None])[0]
            if t_in is None and close is not None and close < r0_obs:
                t_in = time.time()
            if t_in is not None and time.time() - t_in > OBSTACLE_PUSH_S:
                break
            if not _meta(base).get("swarming"):
                break
            time.sleep(0.2)
        joy.set(**{k: 0.0 for k in stick})
        time.sleep(1.5)
        c1 = _centroid(stub.state())
        p = stub.phase()
        moved = c1[axis] - c0[axis]
        rep.check(moved > 4.0, "%s: the swarm moved only %.1f m on the stick"
                  % (phase_name, moved))
        rep.check(not p["intrusions"], "%s: drones entered the obstacle: %s"
                  % (phase_name, p["intrusions"]))
        close = (p["closest"].get(shape) or [None])[0]
        rep.check(close is not None and close < r0_obs,
                  "%s: closest approach %s m, never inside the %.1f m "
                  "avoidance radius - this step tested nothing"
                  % (phase_name, close, r0_obs))
        # The obstacle shield takes the stick away before the repulsion has
        # to fight it, so the front row stops farther out: ~2.7 m with it,
        # ~1.3 m without on the kinematic replica (the neighbour shield alone
        # still keeps the formation apart, so only this distance shows it).
        if tw.get("shields"):
            rep.check(close is None or close >= OBSTACLE_SHIELD_FLOOR_M,
                      "%s: closest approach %.2f m - the obstacle stick "
                      "shield should stop the front drones at least %.1f m "
                      "out" % (phase_name, close, OBSTACLE_SHIELD_FLOOR_M))
        if not _meta(base).get("swarming"):
            why = ctl.find(r"\[FAILSAFE\]", m)
            rep.check(not tw.get("shields"), "%s: the stick shields are on, "
                      "yet the formation compressed against the obstacle "
                      "until swarming stopped (%s)" % (
                          phase_name, why[0].strip() if why else
                          _meta(base).get("start_refused")))
            if rep.check(why and "drones" in why[0], "swarming stopped during "
                         "'%s', and not by the min-separation failsafe: %s"
                         % (phase_name, why[0].strip() if why else
                            _meta(base).get("start_refused"))):
                rep.note("%s: the formation compressed against the obstacle "
                         "until the min-separation failsafe stopped it (%s)"
                         % (phase_name, why[0].strip()))
        _check_bounds(rep, p, max_alt, slow)
        _reset_formation(rep, stub, base, pts, "%s reset" % phase_name)

    # Full stick west at the compact building: avoided as its ellipse, the
    # drones that meet it must slide round it and the whole formation get
    # past. Avoided as a flat-faced square, the drone behind it stalls there
    # (kinematic replica: formation stretched to 31 m, one drone left behind).
    if tw.get("ellipses"):
        phase_name = "fly west past compact building"
        stub.call("mark", name=phase_name)
        rep.phase(phase_name)
        m = ctl.mark()
        joy.set(ly=-1.0)
        far_side = COMPACT[2] - 1.0
        passed = wait_until(lambda: all(
            s["e"] < far_side for s in stub.state().values())
            or not _meta(base).get("swarming"), 30.0)
        joy.set(ly=0.0)
        time.sleep(1.5)
        p = stub.phase()
        lag = max(s["e"] for s in stub.state().values())
        rep.check(passed and lag < far_side, "%s: a drone never got past it "
                  "(the last is at east %.1f m, the far side at %.1f m) - "
                  "stalled on a flat face" % (phase_name, lag, COMPACT[2]))
        rep.check(not p["intrusions"], "%s: drones entered an obstacle: %s"
                  % (phase_name, p["intrusions"]))
        close = (p["closest"].get("rect1") or [None])[0]
        rep.check(close is not None and close < r0_obs,
                  "%s: closest approach %s m, never inside the %.1f m "
                  "avoidance radius - this step tested nothing"
                  % (phase_name, close, r0_obs))
        if not _meta(base).get("swarming"):
            why = ctl.find(r"\[FAILSAFE\]", m)
            rep.fail("%s: swarming stopped (%s)" % (
                phase_name, why[0].strip() if why else
                _meta(base).get("start_refused")))
        _check_bounds(rep, p, max_alt, slow)
        _reset_formation(rep, stub, base, pts, "%s reset" % phase_name)

    # ----------------------------------------------------- heading modes
    stub.call("mark", name="climb and yaw")
    rep.phase("climb and yaw")
    s0 = stub.state()
    joy.set(lz=1.0, az=0.5)
    time.sleep(4.0)
    joy.set(lz=0.0, az=0.0)
    time.sleep(1.5)
    s1 = stub.state()
    dh = sum(angdiff(s1[d]["hdg"], s0[d]["hdg"]) for d in s1) / n
    climb = sum(s1[d]["alt"] - s0[d]["alt"] for d in s1) / n
    rep.check(dh > 45.0, "yaw stick turned the drones only %.0f deg" % dh)
    rep.check(climb > 4.0, "climb stick raised the drones only %.1f m" % climb)
    _check_bounds(rep, stub.phase(), max_alt, slow)

    stub.call("mark", name="convexhull")
    rep.phase("convexhull")
    _post(base, {"action": "heading", "value": "convexhull"})
    # A map edit while swarming must reach the controller without a Start.
    la1, lo1 = latlon(FAR_RECT[0], FAR_RECT[2])
    la2, lo2 = latlon(FAR_RECT[1], FAR_RECT[3])
    st, r = _post(base, {"action": "add_obstacle", "lat1": la1, "lon1": lo1,
                         "lat2": la2, "lon2": lo2, "label": "bench far"})
    rep.check(st == 200 and r and r.get("ok"), "add_obstacle while swarming "
              "failed: %s %s" % (st, r))
    _watch(stub, fence=True, far=True)
    rep.check(wait_until(lambda: (_meta(base).get("shapes_counts") or {}).get(
        "obstacles") == 4 and (_telemetry(base) or {}).get(
        "shapes_sync", {}).get("state") == "synced", 5.0),
        "an obstacle added while swarming never reached the controller")
    time.sleep(4.0)
    meta = _meta(base)
    rep.check(meta.get("swarming"), "a map edit while swarming stopped it")
    rep.check(meta.get("heading_mode") == "convexhull",
              "heading mode is %r, not convexhull" % meta.get("heading_mode"))
    boundary = meta.get("hull_boundary") or []
    rep.check(boundary, "no hull boundary published")
    s = stub.state()
    cn, ce = _centroid(s)
    for d in boundary:
        out = bearing(s[d]["n"] - cn, s[d]["e"] - ce)
        rep.check(angdiff(s[d]["hdg"], out) < 35.0,
                  "hull drone %d faces %.0f deg, outward is %.0f"
                  % (d, s[d]["hdg"], out))
    stub.call("mark", name="point inwards")
    _post(base, {"action": "point_inwards", "value": True})
    time.sleep(6.5)
    meta = _meta(base)
    s = stub.state()
    cn, ce = _centroid(s)
    for d in meta.get("hull_boundary") or []:
        inward = bearing(cn - s[d]["n"], ce - s[d]["e"])
        rep.check(angdiff(s[d]["hdg"], inward) < 35.0,
                  "point-inwards: hull drone %d faces %.0f deg, inward is %.0f"
                  % (d, s[d]["hdg"], inward))
    _post(base, {"action": "point_inwards", "value": False})

    stub.call("mark", name="demostitch")
    rep.phase("demostitch")
    _post(base, {"action": "heading", "value": "demostitch"})
    time.sleep(5.0)
    meta = _meta(base)
    rep.check(meta.get("heading_mode") == "demostitch",
              "heading mode is %r, not demostitch" % meta.get("heading_mode"))
    if n % 2 == 1:
        rep.check(meta.get("stitch_centre") is not None,
                  "demostitch published no centre drone for odd N")
    if n >= 2:
        spread = _heading_spread([v["hdg"] for v in stub.state().values()])
        want = stitch_offset * (n - 1) * 0.6
        rep.check(spread > want, "demostitch: headings span only %.0f deg; "
                  "a %d-drone fan at %.0f deg/rank should span ~%.0f"
                  % (spread, n, stitch_offset, stitch_offset * (n - 1)))
    _post(base, {"action": "heading", "value": "manual"})
    time.sleep(1.0)

    # -------------------------------------------------------------- plane
    stub.call("mark", name="plane on")
    rep.phase("vertical plane")
    _post(base, {"action": "plane", "value": True})
    time.sleep(6.0)
    meta = _meta(base)
    plane = meta.get("plane") or {}
    rep.check(meta.get("plane_mode") and plane.get("on"),
              "vertical plane did not engage (plane_mode=%s, status=%s); "
              "controller said: %s" % (meta.get("plane_mode"), plane,
                                       " | ".join(ctl.find(r"\[plane\]")[-2:])))
    s = stub.state()
    alts = [s[d]["cmd"][3] for d in s]
    rep.check(max(alts) - min(alts) > 2.0, "per-drone altitude setpoints "
              "did not spread on the wall (%.1f m)" % (max(alts) - min(alts)))
    rep.check(meta.get("swarming"), "swarming stopped while forming the wall")
    stub.call("mark", name="plane off")
    _post(base, {"action": "plane", "value": False})
    off = wait_until(lambda: (lambda p: not p.get("on") and not p.get("ramping"))(
        _meta(base).get("plane") or {}), 20.0)
    rep.check(off, "the wall never finished ramping back")
    time.sleep(0.5)
    s = stub.state()
    alts = [s[d]["cmd"][3] for d in s]
    rep.check(max(alts) - min(alts) < 1.0, "altitude setpoints still %.1f m "
              "apart after the wall ramped off" % (max(alts) - min(alts)))
    _check_bounds(rep, stub.phase(), max_alt, slow)

    # ----------------------------------------------------- gimbal + clip
    stub.call("mark", name="gimbal and clip")
    rep.phase("gimbal and clip")
    _post(base, {"action": "gimbal", "value": -45})
    time.sleep(0.8)
    s = stub.state()
    rep.check(all(abs(s[d]["cmd"][4] + 45.0) < 0.01 for d in s),
              "gimbal slider did not reach every drone's VS: stream")
    if image_stream:
        hdrs = read_feed_headers(n, name=feed_map)
        rep.check(hdrs is not None, "the image-stream section was never "
                  "created")
        for d, (fid, _hdg, ctime) in sorted((hdrs or {}).items()):
            rep.check(fid == d - 1 and ctime > 0, "feed block %d not written "
                      "(droneId=%s capture_time=%s)" % (d, fid, ctime))
    _post(base, {"action": "record_start"})
    time.sleep(3.0)
    _post(base, {"action": "record_stop"})
    done = wait_until(lambda: (lambda r: r if r.get("last") and not r.get("on")
                               and not r.get("finalizing") else None)(
        _meta(base).get("recording") or {}), 25.0)
    rep.check(done, "clip never finished saving (recording=%s)"
              % _meta(base).get("recording"))
    clips = sorted(glob.glob(os.path.join(rec, "clip_*")))
    if rep.check(clips, "no clip folder under %s" % rec):
        mp4s = glob.glob(os.path.join(clips[-1], "*.mp4"))
        rep.check(len(mp4s) == n and all(os.path.getsize(m) > 1000
                                         for m in mp4s),
                  "clip has %d usable MP4(s), expected %d" % (len(mp4s), n))
        for d in range(1, n + 1):
            rows = csv_rows(os.path.join(clips[-1], "drone%d_frames.csv" % d))
            rep.check(len(rows) >= 10, "drone %d frame index has only %d "
                      "rows" % (d, len(rows)))
        _check_clip_pose(rep, clips[-1], n)

    # ------------------------------------------------------ geofence
    stub.call("mark", name="fence approach")
    rep.phase("geofence")
    k = n
    s = stub.state()
    cn, ce = _centroid(s, [d for d in s if d != k])
    edge_e = max(p[1] for p in FENCE)
    stub.call("teleport", id=k, n=cn, e=edge_e - 2.5)
    tw["fence_approach"] = (time.time() + 0.4, None, k)
    time.sleep(1.5)
    tw["fence_approach"] = (tw["fence_approach"][0], time.time(), k)
    stub.call("mark", name="fence breach")
    stub.call("teleport", id=k, n=max(p[0] for p in FENCE) + 20.0, e=0.0)
    removed = wait_until(lambda: k in (_meta(base).get("removed") or []), 3.0)
    rep.check(removed, "drone %d outside the geofence was not removed" % k)
    t_removed = time.time()
    time.sleep(1.0)
    dis = sorted({e[1] for e in stub.events("DISABLE_VS")})
    rep.check(dis == [k], "DISABLE_VS went to %s, expected only drone %d"
              % (dis, k))
    rep.check(_meta(base).get("swarming"), "a single fence breach stopped "
              "the whole swarm")
    s = stub.state()
    cn, ce = _centroid(s, [d for d in s if d != k])
    stub.call("teleport", id=k, n=cn - 20.0, e=ce)
    time.sleep(1.0)
    tw["fenced_out"] = (t_removed + 0.5, time.time(), k)

    # ---------------------------------------- GPS dropout, frozen feed
    # The stick is held, so a dropped drone that kept its last command would
    # still be flying it: it must be braked instead.
    for phase_name, j, op, gone, back in (
            ("gps dropout", 2 if n >= 3 else 1, "nofix",
             r"\[drone %d\] dropped from swarm: sats=",
             r"\[drone %d\] GPS fix acquired"),
            ("frozen telemetry", 3 if n >= 4 else 1, "freeze",
             r"\[drone %d\] dropped from swarm: telemetry frozen",
             r"\[drone %d\] telemetry flowing again")):
        stub.call("mark", name=phase_name)
        rep.phase(phase_name)
        m = ctl.mark()
        joy.set(lx=-0.5)
        time.sleep(0.8)
        stub.call(op, id=j, s=4.0)
        rep.check(ctl.wait_for(gone % j, 3.5, m),
                  "drone %d was not dropped from the swarm" % j)
        time.sleep(1.0)
        cmds = _armed_cmds(stub)
        mine = cmds.get(j)
        rep.check(mine is not None and math.hypot(mine[0], mine[1]) < 0.05
                  and abs(mine[2]) < 0.5,
                  "drone %d, dropped from the swarm, is still commanded %s "
                  "(it should be braked: no position, no failsafes)"
                  % (j, mine and tuple(round(v, 2) for v in mine)))
        others = [math.hypot(c[0], c[1]) for d, c in cmds.items() if d != j]
        rep.check(others and max(others) > 0.5, "the rest of the swarm was "
                  "not flying the stick (%s)" % others)
        joy.set(lx=0.0)
        rep.check(ctl.wait_for(back % j, 6.0, m),
                  "drone %d did not rejoin after its feed came back" % j)
        rep.check(_meta(base).get("swarming"),
                  "'%s' on one drone stopped the swarm" % phase_name)
        time.sleep(0.5)

    # ------------------------------------------------------- RC outage
    if use_mqtt:
        stub.call("mark", name="rc outage")
        rep.phase("RC outage")
        r_ = 1
        m = ctl.mark()
        stub.call("rc_outage", id=r_, s=2.5)
        back = ctl.wait_for(r"\[mqtt-cmd %d\] connected" % r_, 15.0, m)
        rep.check(back, "the command channel to RC %d never reconnected "
                  "after a 2.5 s outage" % r_)
        tw.setdefault("allow", []).append(
            (m, ctl.mark(), r"\[mqtt-cmd %d\] publish" % r_))
        stub.call("mark", name="after rc outage")
        time.sleep(2.5)
        p = stub.phase()
        hz = p["vs_hz"].get(str(r_), 0.0)
        rep.check(hz >= 15.0, "VS: to drone %d only %.1f Hz after its RC "
                  "came back" % (r_, hz))
        link = wait_until(lambda: (_meta(base).get("link") or {}).get(
            str(r_), {}).get("sq") is not None, 4.0)
        rep.check(link, "link diagnostics from RC %d did not resume after "
                  "the reconnect (diag topic not resubscribed?)" % r_)
        rep.check(_meta(base).get("swarming"), "an RC outage stopped the "
                  "swarm")

    # ------------------------------------------------- joystick loss
    # Lost mid-manoeuvre: the swarm must fly NEUTRAL sticks during the grace
    # period, not the last packet's.
    stub.call("mark", name="joystick loss")
    rep.phase("joystick loss")
    m = ctl.mark()
    joy.set(lx=-0.6, az=0.5)
    time.sleep(1.0)
    joy.enabled = False
    time.sleep(2.0)
    cmds = _armed_cmds(stub)
    if rep.check(cmds and _meta(base).get("swarming"),
                 "the swarm stopped within 2 s of losing the joystick"):
        vn = sum(c[0] for c in cmds.values()) / len(cmds)
        yaw = sum(abs(c[2]) for c in cmds.values()) / len(cmds)
        rep.check(abs(vn) < 0.4 and yaw < 12.0,
                  "with the joystick lost the swarm still flies the last "
                  "stick (mean north %.2f m/s, mean |yaw| %.0f deg/s)"
                  % (vn, yaw))
    joy.set(lx=0.0, az=0.0)
    stopped = wait_until(lambda: _meta(base).get("swarming") is False, 8.0)
    rep.check(stopped, "swarm kept flying with no joystick")
    rep.check(ctl.find(r"\[joystick\] LOST", m), "no JOYSTICK LOST report")
    rep.check(ctl.find(r"\[FAILSAFE\] no joystick", m),
              "joystick-loss auto-STOP did not fire")
    time.sleep(1.0)
    dis = sorted({e[1] for e in stub.events("DISABLE_VS")})
    rep.check(dis == list(range(1, n + 1)),
              "after joystick loss DISABLE_VS reached %s, expected all" % dis)

    # ------------------------------------------- restart + min-sep
    stub.call("mark", name="restart")
    rep.phase("restart")
    joy.enabled = True
    time.sleep(0.8)
    _post(base, {"action": "start", "shapes_sha": _sha(base)})
    rep.check(wait_until(lambda: _meta(base).get("swarming"), 8.0),
              "swarming did not restart")
    time.sleep(1.5)
    rep.check(_meta(base).get("removed") == [],
              "Stop/Start did not clear the geofence breach list")
    en = sorted({e[1] for e in stub.events("ENABLE_VS")})
    rep.check(en == list(range(1, n + 1)), "restart re-armed %s, expected "
              "all (the fenced-out drone too)" % en)
    stub.call("mark", name="min-separation")
    rep.phase("min-separation")
    # A pair that is neither drone 1's nor adjacent in id order.
    a_, b_ = (2, n) if n >= 4 else (1, n)
    s = stub.state()
    stub.call("teleport", id=a_, n=s[b_]["n"], e=s[b_]["e"] + 1.0,
              alt=s[b_]["alt"])
    stopped = wait_until(lambda: _meta(base).get("swarming") is False, 3.0)
    rep.check(stopped, "drones %d and %d 1 m apart did not stop the swarm "
              "(min-separation %.1f m)" % (a_, b_, min_sep))
    time.sleep(1.0)
    dis = sorted({e[1] for e in stub.events("DISABLE_VS")})
    rep.check(dis == list(range(1, n + 1)),
              "after the min-separation stop DISABLE_VS reached %s" % dis)
    s = stub.state()
    stub.call("teleport", id=a_, n=s[b_]["n"], e=s[b_]["e"] - 12.0)
    time.sleep(0.6)

    # -------------------- re-cross-wired mid-session, twice, GUI Stop between
    # An RC re-plugged / a server slot reconnected while held: the Start-edge
    # identity probe must remap telemetry and the swarm must then arm and
    # fly normally (not trip a failsafe on telemetry from the old slots).
    # Swapped, then swapped back after the operator's own Stop button.
    if use_mqtt and n >= 3:
        a_, b_ = n - 1, n
        swapped = dict(slot_map)
        swapped[a_], swapped[b_] = slot_map[b_], slot_map[a_]
        for i, smap in enumerate((swapped, slot_map)):
            stub.call("mark", name="re-cross-wired start %d" % (i + 1))
            rep.phase("re-cross-wired Start %d" % (i + 1))
            stub.call("slot_map", map={str(k): v for k, v in smap.items()})
            m = ctl.mark()
            _post(base, {"action": "start", "shapes_sha": _sha(base)})
            rep.check(ctl.wait_for(r"\[idcheck\] MISMATCH DETECTED", 8.0, m),
                      "the Start-edge identity probe did not catch slots "
                      "%d/%d swapped mid-session" % (a_, b_))
            armed = wait_until(lambda: _meta(base).get("swarming"), 8.0)
            time.sleep(3.0)
            trips = ctl.find(r"\[FAILSAFE\]", m)
            rep.check(armed and _meta(base).get("swarming") and not trips,
                      "after a remap on Start the swarm did not keep flying: "
                      "%s" % (trips[0].strip() if trips else
                              "swarming=%s" % _meta(base).get("swarming")))
            stub.call("mark", name="gui stop %d" % (i + 1))
            st, _r = _post(base, {"action": "stop"})
            rep.check(st == 200, "the GUI rejected Stop (%s)" % st)
            rep.check(wait_until(lambda: _meta(base).get("swarming") is False,
                                 3.0), "the GUI Stop button did not stop "
                      "swarming")
            time.sleep(1.0)
            dis = sorted({e[1] for e in stub.events("DISABLE_VS")})
            rep.check(dis == list(range(1, n + 1)),
                      "after the GUI Stop DISABLE_VS reached %s, expected all"
                      % dis)

    # -------------------------------------------- garbled telemetry
    # One sample with a NaN position or heading from one drone, with no
    # geofence drawn (a fence masks the position case by fencing everyone
    # out). Nothing may command beyond the caps, and the swarm must not
    # keep turning once the samples are good again.
    stub.call("mark", name="garble setup")
    rep.phase("garbled telemetry")
    _post(base, {"action": "clear_geofence"})
    _watch(stub, fence=False, far=True)
    rep.check(wait_until(lambda: (_meta(base).get("shapes_counts") or {}).get(
        "fence_vertices") == 0, 5.0),
        "clearing the geofence never reached the controller")
    if not _meta(base).get("swarming"):
        _post(base, {"action": "start", "shapes_sha": _sha(base)})
        wait_until(lambda: _meta(base).get("swarming"), 8.0)
    time.sleep(1.0)
    if rep.check(_meta(base).get("swarming"), "could not arm for the "
                 "garbled-telemetry step"):
        stub.call("mark", name="garbled position")
        stub.call("garble", id=2, field="lat", value="NaN", s=0.6)
        time.sleep(2.0)
        _check_bounds(rep, stub.phase(), max_alt, slow)
        if not _meta(base).get("swarming"):
            _post(base, {"action": "start", "shapes_sha": _sha(base)})
            wait_until(lambda: _meta(base).get("swarming"), 8.0)
            time.sleep(1.0)
        stub.call("mark", name="garbled heading")
        stub.call("garble", id=2, field="heading", value="NaN", s=0.6)
        time.sleep(1.5)
        stub.call("mark", name="after garbled heading")
        time.sleep(2.5)
        p = stub.phase()
        _check_bounds(rep, p, max_alt, slow)
        if _meta(base).get("swarming"):
            spin = max(p["max_yaw"].values() or [0.0])
            rep.check(spin < 15.0, "with the stick centred the swarm is "
                      "still yawing at %.0f deg/s, 2 s after one NaN heading "
                      "sample (the shared target heading never recovers)"
                      % spin)


def _watch(stub, fence, far=False):
    # Watched rects are named by position: rect0 RECT, rect1 COMPACT, rect2
    # FAR_RECT.
    polys = {"building": [list(p) for p in BUILDING]}
    rects = [list(RECT), list(COMPACT)] + ([list(FAR_RECT)] if far else [])
    stub.call("watch", rects=rects, polys=polys,
              fence=[list(p) for p in FENCE] if fence else None)


def _check_clip_pose(rep, clip, n):
    """The recorded camera bearing must come from `heading`, never from
    `gimbal_yaw` (which slips per aircraft; the fake fleet makes it slip)."""
    try:
        with open(os.path.join(clip, "session.json"), encoding="utf-8") as f:
            meta = (json.load(f) or {}).get("meta") or {}
    except (OSError, ValueError) as e:
        rep.fail("clip session.json unreadable: %s" % e)
        return
    rep.check(meta.get("pose_yaw_source") == "heading",
              "the clip's poses took their bearing from %r, not 'heading' "
              "(the gimbal-yaw gotcha)" % meta.get("pose_yaw_source"))
    sys.path.insert(0, AOS)
    from dji_camera_pose import quat_from_gimbal

    def dot(a, b):
        return abs(sum(x * y for x, y in zip(a, b)))
    good = bad = 0
    for d in range(1, n + 1):
        for row in csv_rows(os.path.join(clip, "drone%d_frames.csv" % d)):
            try:
                if int(float(row["pose_status"])) == 0:
                    continue
                q = [float(row[k]) for k in ("quat_x", "quat_y", "quat_z",
                                             "quat_w")]
                gp, gr = float(row["gimbal_pitch"]), float(row["gimbal_roll"])
                qh = quat_from_gimbal(float(row["heading"]), gp, gr)
                qg = quat_from_gimbal(float(row["gimbal_yaw"]), gp, gr)
            except (KeyError, ValueError, TypeError):
                continue
            if dot(q, qh) > 0.9999:
                good += 1
            elif dot(q, qg) > 0.9999:
                bad += 1
    rep.check(good > 0 and bad == 0, "clip poses: %d frames match the "
              "heading, %d match gimbal_yaw instead" % (good, bad))


def _check_bounds(rep, phase, max_alt, slow):
    max_yaw = source_constant("joystick_controller.py", "MAX_YAW_RATE_DEG_S")
    max_cmd = source_constant("swarm_flocking.py", "MAX_CMD_MPS")
    lim = max_cmd * slow + 0.02
    for did, v in phase["max_speed"].items():
        rep.check(v <= lim, "drone %s commanded %.2f m/s (cap %.2f)"
                  % (did, v, lim))
    for did, v in phase["max_yaw"].items():
        rep.check(v <= max_yaw + 0.01, "drone %s commanded yaw "
                  "rate %.1f deg/s (cap %.0f)" % (did, v, max_yaw))
    for did, (lo, hi) in phase["alt_cmd"].items():
        if hi is not None:
            rep.check(hi <= max_alt + 0.01, "drone %s commanded %.1f m "
                      "(ceiling %.0f)" % (did, hi, max_alt))


def _debug_rows(sess):
    out = []
    for r in csv_rows(os.path.join(sess, "swarm_debug.csv")):
        try:
            out.append((float(r["t_epoch"]), int(r["drone_id"]), r))
        except (KeyError, ValueError, TypeError):
            pass
    return out


def _flight_postflight(rep, n, ctl, gui, fleet, logs, tw):
    rep.phase("post-flight")
    scan_errors(rep, ctl, "controller", allow=tw.get("allow", []))
    scan_errors(rep, gui, "GUI")
    try:
        with open(fleet["oracle"], encoding="utf-8") as f:
            stats = json.load(f)
    except (OSError, ValueError) as e:
        rep.fail("no oracle file from the fake fleet: %s" % e)
        return
    for err in stats.get("errors", [])[:5]:
        rep.fail("fleet oracle (%s, drone %s): %s"
                 % (err["phase"], err["drone"], err["msg"]))
    worst = check_rates(rep, stats, skip=("boot", "shutdown", "rc outage"))
    if worst:
        rep.note("slowest loop: %s %.1f Hz (drone %s, phase '%s')"
                 % (worst[1], worst[0], worst[2], worst[3]))
    # No drone may be inside an obstacle in any phase, not only the one that
    # flies at it (only the arm-gate step teleports a drone inside on purpose).
    for p in stats.get("phases", []):
        if p["name"] != "gates" and p.get("intrusions"):
            rep.fail("drones inside an obstacle in phase '%s': %s"
                     % (p["name"], p["intrusions"]))
    # Closest any pair may come, per phase. Nothing should bring drones
    # together in most phases. With the stick shields on, a full-stick
    # obstacle push holds pairs near the neighbour gap (4 m by default; ~3.8 m
    # measured here). With one off, the push may compress the
    # formation into the min-separation failsafe, which trips late (5 Hz
    # telemetry) and brakes over ~0.7 m, so there only a near-collision fails.
    floor = dict.fromkeys(
        ("climb and yaw", "convexhull", "point inwards", "demostitch",
         "plane on", "plane off", "gimbal and clip", "gps dropout",
         "frozen telemetry", "rc outage", "after rc outage"), 1.5)
    floor.update(dict.fromkeys(("fly east at building", "fly north at wall"),
                               2.5 if tw.get("shields") else 0.5))
    floor["fly west past compact building"] = 2.5
    for p in stats.get("phases", []):
        if p["name"] in floor and p["min_sep"]:
            d, a, b = p["min_sep"]
            if d < floor[p["name"]]:
                rep.fail("drones %d-%d came within %.2f m in phase '%s'"
                         % (a, b, d, p["name"]))
    last = stats["phases"][-1]
    dis = sorted({e[1] for e in last["events"] if e[2] == "DISABLE_VS"})
    rep.check(dis == list(range(1, n + 1)), "shutdown sent DISABLE_VS to %s, "
              "expected every drone" % dis)
    motion = [e for p in stats["phases"] for e in p["events"]
              if e[2] in ("TAKEOFF", "LAND")]
    rep.check(not motion, "swarm_flocking sent %s" % motion[:2])

    sess = flight_log_dir(logs)
    if not rep.check(sess, "no flight log session under %s" % logs):
        return
    try:
        with open(os.path.join(sess, "session.json"), encoding="utf-8") as f:
            json.load(f)
    except (OSError, ValueError) as e:
        rep.fail("session.json unreadable: %s" % e)
    events = {r.get("cmd") or "" for r in
              csv_rows(os.path.join(sess, "drone_commands.csv"))
              if r.get("type") == "EVENT"}
    for want in ("START_REFUSED_NO_JOYSTICK", "START_REFUSED_SHAPES",
                 "START_REFUSED_INSIDE_OBSTACLE", "ENABLE_VS", "DISABLE_VS",
                 "HEADING_MODE:convexhull", "HEADING_MODE:demostitch",
                 "POINT_INWARDS:True", "PLANE_MODE:True", "FENCE_BREACH",
                 "FENCE_DISABLE_VS", "JOYSTICK_LOST", "CLIP_STOP", "GPS_LOST",
                 "GPS_FIX", "TELEM_FRESH"):
        rep.check(any(e == want or e.startswith(want) for e in events),
                  "flight log has no %s event" % want)
    for prefix in ("PLANE_ENTER", "JOYSTICK_LOST_STOP", "MINSEP_STOP",
                   "CLIP_START", "GIMBAL_PITCH", "TELEM_STALE"):
        rep.check(any(e.startswith(prefix) for e in events),
                  "flight log has no %s event" % prefix)
    if any(e.startswith("IDCHECK") for e in events):
        rep.check("START_REFUSED_IDENTITY" in events or any(
            e.startswith("START_REFUSED_IDENTITY") for e in events),
            "flight log has no START_REFUSED_IDENTITY event")
    rows = _debug_rows(sess)
    rep.check(len(rows) > 100, "swarm_debug.csv has only %d rows" % len(rows))

    def col(r, k):
        v = r.get(k)
        return None if v in (None, "", "None") else float(v)
    obs_n = [col(r, "v_n_obs") for _, _, r in rows]
    obs_e = [col(r, "v_e_obs") for _, _, r in rows]
    rep.check(min([v for v in obs_n if v is not None] or [0.0]) < -0.05,
              "the wall's repulsion never engaged (the drawn rectangle did "
              "not reach the control law)")
    rep.check(min([v for v in obs_e if v is not None] or [0.0]) < -0.05,
              "the building's repulsion never engaged (the polygon did not "
              "reach the control law)")
    fa = tw.get("fence_approach")
    if fa and fa[1]:
        t0, t1, k = fa
        push = [col(r, "v_e_obs") for t, d, r in rows
                if d == k and t0 <= t <= t1 and col(r, "v_e_obs") is not None]
        rep.check(push and min(push) < -0.2, "a drone 2.5 m inside the "
                  "geofence got no inward push from it (v_e_obs %s)"
                  % (min(push) if push else "never logged"))
    fo = tw.get("fenced_out")
    if fo:
        t0, t1, k = fo
        nb = [int(float(r["n_neighbours"])) for t, d, r in rows
              if d != k and t0 <= t <= t1 and r.get("n_neighbours")]
        rep.check(nb and max(nb) <= n - 2, "a fenced-out drone was still a "
                  "flocking neighbour (n_neighbours up to %s with %d drones)"
                  % (max(nb) if nb else "?", n))


# ----------------------------------------------------- scenario: rotation

def scenario_rotation(run_dir):
    rep = Report("sitl_rotation")
    rep.phase("boot")
    n = 3
    p_joy, p_cmd, p_feed, p_ctl, p_stop = free_ports(5)
    fleet = {
        "lat0": LAT0, "lon0": LON0,
        "drones": [{"n": 0.0, "e": e, "alt": 8.0} for e in (-15.0, 0.0, 15.0)],
        "control_port": p_ctl,
        "oracle": os.path.join(run_dir, "oracle_rotation.json"),
    }
    fleet_path = write_fleet(run_dir, fleet)
    feed = Feed(p_feed)
    ctl = Proc("controller", [
        sys.executable, SITL_RUN, "swarm_flocking", "--fleet", fleet_path,
        "--stop-port", str(p_stop), "--max-s", "150", "--",
        "--drones", str(n), "--drone-ips", "server", "--port", str(p_joy),
        "--cmd-port", str(p_cmd), "--gui-port", str(p_feed),
        "--log-dir", os.path.join(run_dir, "flight_logs"),
        "--recording-dir", os.path.join(run_dir, "recordings"),
        "--shapes-file", os.path.join(run_dir, "shapes.json")],
        os.path.join(run_dir, "controller.log"))
    stub = StubCtl(p_ctl)
    want = {"1": "OK", "2": "ROTATED", "3": "SWAPPED"}
    try:
        if not rep.check(ctl.wait_for(r"--- Olfati-Saber Swarm Mode ---", 60),
                         "controller never reached its control loop: %s"
                         % " | ".join(ctl.tail(8))):
            raise RuntimeError("no controller")
        rep.check(wait_until(lambda: feed.count > 3, 5.0),
                  "no telemetry feed datagrams")
        # Two drones 2 m apart: the probe's pulses could collide them, so it
        # must refuse without arming anything.
        stub.call("mark", name="rotation refused")
        rep.phase("rotation check refused")
        stub.call("teleport", id=2, n=0.0, e=-13.0)
        time.sleep(0.8)
        t_req = time.time()
        udp_send(p_cmd, json.dumps({"action": "rotation_check"}))
        refused = wait_until(lambda: (lambda r: r if r.get("state") ==
                                      "refused" and r.get("t", 0) >= t_req
                                      else None)(
            feed.meta().get("rotation_check") or {}), 6.0, step=0.25)
        rep.check(refused, "the rotation check did not refuse with drones 2 m "
                  "apart (state %s)" % feed.meta().get("rotation_check"))
        time.sleep(1.0)
        rep.check(not stub.events("ENABLE_VS"), "the refused rotation check "
                  "still armed a drone")
        stub.call("teleport", id=2, n=0.0, e=0.0)
        time.sleep(0.8)
        stub.call("rotate", id=2, deg=90.0)
        stub.call("swap", id=3, on=True)
        stub.call("mark", name="rotation check")
        rep.phase("rotation check")
        t_req = time.time()
        udp_send(p_cmd, json.dumps({"action": "rotation_check"}))
        done = wait_until(lambda: (lambda r: r if r.get("state") in
                                   ("done", "refused") and
                                   r.get("t", 0) >= t_req else None)(
            feed.meta().get("rotation_check") or {}), 60.0, step=0.25)
        if rep.check(done, "rotation check never finished: %s"
                     % feed.meta().get("rotation_check")):
            rep.check(done["state"] == "done", "rotation check %s: %s"
                      % (done["state"], done.get("msg")))
            got = {k: v.get("verdict") for k, v in
                   (done.get("results") or {}).items()}
            rep.check(got == want, "verdicts %s, expected %s" % (got, want))
        p = stub.phase()
        order = [(e[1], e[2]) for e in p["events"]
                 if e[2] in ("ENABLE_VS", "DISABLE_VS")]
        rep.check(order == [(d, c) for d in (1, 2, 3)
                            for c in ("ENABLE_VS", "DISABLE_VS")],
                  "probe did not arm the drones one at a time: %s" % order)
        rep.check(not feed.meta().get("swarming"),
                  "the rotation check started swarming")
    except Exception as e:
        rep.fail("scenario aborted: %r" % (e,))
    finally:
        rep.phase("shutdown")
        feed.close()
        if ctl.alive():
            code = stop_proc(ctl, p_stop)
            rep.check(code == 0, "controller exit code %s" % code)
        else:
            rep.fail("controller died (exit %s)" % ctl.p.returncode)
        ctl.kill()
    rep.phase("post-run")
    scan_errors(rep, ctl, "controller")
    try:
        with open(fleet["oracle"], encoding="utf-8") as f:
            stats = json.load(f)
        for err in stats.get("errors", [])[:5]:
            rep.fail("fleet oracle: %s" % err["msg"])
        # The server path reconnects per command: ~4.5 Hz, by design.
        check_rates(rep, stats, floor=3.0)
    except (OSError, ValueError) as e:
        rep.fail("no oracle file: %s" % e)
    return rep.finish("rotation check: OK / ROTATED / SWAPPED verdicts "
                      "correct on the server command path")


# ------------------------------------------------------- scenario: limits

LIMITS_SLOW = 0.3
LIMITS_MAX_ALT = 12.0


def scenario_limits(run_dir):
    """--slow and the --max-alt ceiling, with the bench's own settings: the
    operator's config (Slow 1.0, MaxAlt 100) never reaches either, so the
    flight scenario cannot tell a broken scale or a missing clamp."""
    rep = Report("sitl_limits")
    rep.phase("boot")
    n = 3
    p_joy, p_cmd, p_feed, p_ctl, p_stop = free_ports(5)
    fleet = {
        "lat0": LAT0, "lon0": LON0,
        "drones": [{"n": 0.0, "e": e, "alt": 10.0} for e in (-15.0, 0.0, 15.0)],
        "control_port": p_ctl,
        "oracle": os.path.join(run_dir, "oracle_limits.json"),
    }
    fleet_path = write_fleet(run_dir, fleet)
    feed = Feed(p_feed)
    ctl = Proc("controller", [
        sys.executable, SITL_RUN, "swarm_flocking", "--fleet", fleet_path,
        "--stop-port", str(p_stop), "--max-s", "120", "--",
        "--drones", str(n), "--drone-ips", "server", "--port", str(p_joy),
        "--cmd-port", str(p_cmd), "--gui-port", str(p_feed),
        "--log-dir", os.path.join(run_dir, "flight_logs"),
        "--recording-dir", os.path.join(run_dir, "recordings"),
        "--shapes-file", os.path.join(run_dir, "shapes.json"),
        "--slow", str(LIMITS_SLOW), "--max-alt", str(LIMITS_MAX_ALT)],
        os.path.join(run_dir, "controller.log"))
    stub = StubCtl(p_ctl)
    joy = Joystick(p_joy)
    try:
        if not rep.check(ctl.wait_for(r"--- Olfati-Saber Swarm Mode ---", 60),
                         "controller never reached its control loop: %s"
                         % " | ".join(ctl.tail(8))):
            raise RuntimeError("no controller")
        joy.enabled = True
        time.sleep(0.8)
        udp_send(p_cmd, json.dumps({"action": "start"}))
        if not rep.check(wait_until(lambda: feed.meta().get("swarming"), 8.0),
                         "swarming never started: %s"
                         % feed.meta().get("start_refused")):
            raise RuntimeError("not armed")
        time.sleep(1.0)
        stub.call("mark", name="full stick")
        rep.phase("full stick, --slow %.1f, --max-alt %.0f"
                  % (LIMITS_SLOW, LIMITS_MAX_ALT))
        c0 = _centroid(stub.state())
        joy.set(lx=1.0, az=1.0, lz=1.0)
        time.sleep(7.0)
        joy.set(lx=0.0, az=0.0, lz=0.0)
        time.sleep(1.0)
        s = stub.state()
        c1 = _centroid(s)
        p = stub.phase()
        rep.check(c1[0] - c0[0] > 1.5, "full stick moved the swarm only "
                  "%.1f m north" % (c1[0] - c0[0]))
        _check_bounds(rep, p, LIMITS_MAX_ALT, LIMITS_SLOW)
        top = max(v["alt"] for v in s.values())
        rep.check(top > LIMITS_MAX_ALT - 1.0, "the climb never reached the "
                  "ceiling (%.1f m), so the clamp went untested" % top)
        udp_send(p_cmd, json.dumps({"action": "stop"}))
        rep.check(wait_until(lambda: feed.meta().get("swarming") is False,
                             3.0), "Stop did not stop swarming")
    except Exception as e:
        rep.fail("scenario aborted: %r" % (e,))
    finally:
        joy.close()
        rep.phase("shutdown")
        feed.close()
        if ctl.alive():
            stub.call("mark", name="shutdown")
            code = stop_proc(ctl, p_stop)
            rep.check(code == 0, "controller exit code %s" % code)
        else:
            rep.fail("controller died (exit %s)" % ctl.p.returncode)
        ctl.kill()
    rep.phase("post-run")
    scan_errors(rep, ctl, "controller")
    try:
        with open(fleet["oracle"], encoding="utf-8") as f:
            stats = json.load(f)
        for err in stats.get("errors", [])[:5]:
            rep.fail("fleet oracle: %s" % err["msg"])
        check_rates(rep, stats, floor=3.0)
    except (OSError, ValueError) as e:
        rep.fail("no oracle file: %s" % e)
    return rep.finish("--slow %.1f caps every command at %.2f m/s and "
                      "--max-alt %.0f holds the climb"
                      % (LIMITS_SLOW, 6.0 * LIMITS_SLOW, LIMITS_MAX_ALT))


# ----------------------------------------------------- scenario: joystick

def scenario_joystick(run_dir):
    rep = Report("sitl_joystick")
    rep.phase("boot")
    p_joy, p_feed, p_ctl, p_stop = free_ports(4)
    fleet = {"lat0": LAT0, "lon0": LON0,
             "drones": [{"n": 0.0, "e": 0.0, "alt": 6.0}],
             "control_port": p_ctl,
             "oracle": os.path.join(run_dir, "oracle_joystick.json")}
    fleet_path = write_fleet(run_dir, fleet)
    feed = Feed(p_feed)
    ctl = Proc("controller", [
        sys.executable, SITL_RUN, "joystick_controller", "--fleet",
        fleet_path, "--stop-port", str(p_stop), "--max-s", "90", "--",
        "--port", str(p_joy), "--gui-port", str(p_feed),
        "--log-dir", os.path.join(run_dir, "flight_logs")],
        os.path.join(run_dir, "controller.log"))
    stub = StubCtl(p_ctl)
    joy = Joystick(p_joy)
    try:
        if not rep.check(ctl.wait_for(r"--- UDP Joystick Mode ---", 40),
                         "joystick_controller never started: %s"
                         % " | ".join(ctl.tail(8))):
            raise RuntimeError("no controller")
        joy.enabled = True
        time.sleep(0.5)
        stub.call("mark", name="enable")
        rep.phase("VS toggle")
        joy.set(s1=1)
        time.sleep(0.4)
        joy.set(s1=0)
        rep.check(wait_until(lambda: stub.events("ENABLE_VS"), 2.0),
                  "s1 rising edge did not send ENABLE_VS")
        stub.call("mark", name="stick")
        rep.phase("stick")
        n0 = stub.state()[1]["n"]
        joy.set(lx=0.8)
        time.sleep(2.5)
        s = stub.state()[1]
        rep.check(s["cmd"][0] > 1.5, "full-ish forward stick commanded only "
                  "%.2f m/s north" % s["cmd"][0])
        rep.check(s["n"] - n0 > 1.0, "the aircraft did not move north")
        joy.set(lx=0.0)
        rep.check(feed.count > 3 and "1" in (feed.last or {}).get("drones", {}),
                  "no GUI feed from joystick_controller")
        stub.call("mark", name="s2")
        rep.phase("s2 edge")
        joy.set(s2=0.999)
        time.sleep(0.6)
        rep.check(not stub.events("LAND"), "s2=0.999 triggered LAND")
        joy.set(s2=1)
        time.sleep(0.6)
        joy.set(s2=0)
        rep.check(stub.events("LAND"), "s2 rising edge did not send LAND")
    except Exception as e:
        rep.fail("scenario aborted: %r" % (e,))
    finally:
        joy.close()
        rep.phase("shutdown")
        feed.close()
        if ctl.alive():
            stub.call("mark", name="shutdown")
            m = ctl.mark()
            code = stop_proc(ctl, p_stop)
            rep.check(code == 0, "joystick_controller exit code %s" % code)
            rep.check(ctl.find(r"^Stopped\.$", m), "no 'Stopped.' line")
        else:
            rep.fail("joystick_controller died (exit %s)" % ctl.p.returncode)
        ctl.kill()
    rep.phase("post-run")
    scan_errors(rep, ctl, "joystick_controller")
    try:
        with open(fleet["oracle"], encoding="utf-8") as f:
            stats = json.load(f)
        for err in stats.get("errors", [])[:5]:
            rep.fail("fleet oracle: %s" % err["msg"])
        last = stats["phases"][-1]
        rep.check(any(e[2] == "DISABLE_VS" for e in last["events"]),
                  "shutdown sent no DISABLE_VS")
        # joystick_controller always sends through DroneSwarmServer, which
        # reconnects per command: ~4.5 Hz, by design.
        check_rates(rep, stats, floor=3.0)
    except (OSError, ValueError, IndexError) as e:
        rep.fail("no oracle file: %s" % e)
    return rep.finish("joystick_controller: VS toggle, stick, LAND edge, "
                      "shutdown OK")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("scenario", choices=("flight", "rotation", "limits",
                                         "joystick"))
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--drones", type=int)
    a = ap.parse_args()
    os.makedirs(a.run_dir, exist_ok=True)
    if a.scenario == "flight":
        return scenario_flight(a.run_dir, a.drones)
    if a.scenario == "rotation":
        return scenario_rotation(a.run_dir)
    if a.scenario == "limits":
        return scenario_limits(a.run_dir)
    return scenario_joystick(a.run_dir)


if __name__ == "__main__":
    sys.exit(main())
