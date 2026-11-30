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
          phase), full stick past a compact building that is avoided as its
          ellipse, off its axis and (with the slide on) dead on it, a map
          edit while swarming, the three heading modes with point-inwards
          and the demostitch fan, in convex-hull mode a drone left alone in
          the flock (it gets the yaw stick) and the look-direction gap fill,
          the vertical plane, a clip (pose bearing from heading, not the
          slipping gimbal_yaw), the gimbal, the geofence's soft push with
          the obstacle force's damping and a breach (the breached drone
          leaves the flock, and the swarm law's centroid), the damper and
          hollow-core terms in the flight log, a lost GPS fix and a frozen
          feed with the stick
          held (the dropped drone must brake), an RC outage and reconnect,
          joystick loss mid-manoeuvre (neutral sticks, then STOP), the
          min-separation stop on a non-adjacent pair, two re-cross-wired
          Starts with the GUI Stop button between, garbled telemetry, and a
          clean shutdown.
rotation  The GUI "Rotation check" on the server command path: refused while
          two drones are too close, then one aircraft flying its commands
          rotated 90 deg and one with N/E swapped.
limits    Bench-owned settings the operator's config may never exercise:
          --slow and the --max-alt ceiling, on the server command path, and
          a vertical-plane wall flown into that ceiling with the climb stick
          held (it must keep its shape).
joystick  joystick_controller.py: GUI Start refused with no joystick, s1
          never arms, GUI Start/Stop/toggle, stick response, the s2 LAND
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
# it is pushed at (measured 3.3-3.4 m). Since the obstacle force got its own
# damping (2026-11-26) the drones also stop outside this floor with the
# obstacle shield removed, so the shield itself is checked on the logged
# stick (_check_law_log): this floor now only catches a missing force.
OBSTACLE_SHIELD_FLOOR_M = 2.0
# The compact building as the controller avoids it: the smallest ellipse round
# a square is its circumscribed circle.
COMPACT_C = ((COMPACT[0] + COMPACT[1]) / 2.0, (COMPACT[2] + COMPACT[3]) / 2.0)
COMPACT_R = math.hypot(COMPACT[1] - COMPACT[0], COMPACT[3] - COMPACT[2]) / 2.0
# Flock-membership probe (see _membership_probe): how far the probe drone
# stands off the ellipse, and how far the flock's centroid track passes on
# either side of it (one side with the fenced-out drone counted, the other
# without). The split rule's tie band is 0.1 x the ellipse's half-width
# (0.57 m here) and its aim limit 0.6 x (3.4 m).
PROBE_STANDOFF_M = 3.5
PROBE_TRACK_M = 1.6
# Where a fenced-out drone is put for that probe, and where a drone is parked
# while the others are staged: both clear of every shape on the map.
PROBE_OUT_E = -45.0
PARK_NE = (-45.0, 20.0)
# Yaw stick used to turn a lone drone and to rotate the hull command frame
# (yaw_stick_rate: about 21 deg/s at 0.7 with expo 0.5).
HULL_YAW_STICK = 0.7
# The obstacle-damping probe: a drone is put this far inside the geofence's
# east edge, standing still, while its telemetry reports this speed (m/s)
# toward the fence.
FENCE_PROBE_DEPTH_M = 2.5
DAMPING_PROBE_MPS = 2.0
SITL_RUN = os.path.join(AOS, "bench", "sitl_run.py")
# The controller and the GUI stop themselves after this long (a scenario that
# hangs must not outlive the bench's 300 s timeout).
FLIGHT_MAX_S = 285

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


def wrap180(a):
    """Signed angle in [-180, 180): + = clockwise, as compass headings."""
    return ((a + 180.0) % 360.0) - 180.0


class Joystick(object):
    """rcjoy bridge stand-in (readController.py's JSON) on UDP at 20 Hz while
    enabled. As the real sources do since 2026-07-06, s1 is a LATCHED toggle
    (+1 or -1, +1 at start: the bridge's C1 flips it) and s2 a float dial in
    [-0.999, 0.999]. A fake that stepped s1 0 -> 1 -> 0 hid
    joystick_controller.py arming VS on the first packet."""

    def __init__(self, port):
        self.port = port
        self.enabled = False
        self.state = {"lx": 0.0, "ly": 0.0, "lz": 0.0, "ax": 1.0, "az": 0.0,
                      "s1": 1, "s2": 0.0}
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

def scenario_flight(run_dir, n_override=None, launcher_extra=()):
    rep = Report("sitl_flight")
    rep.phase("config")
    # The operator's real launch command line, so the simulated flight uses
    # the tuned values the field will use. launcher_extra (--launcher-args)
    # adds launcher parameters on top of the config, to try the flight
    # under other settings without touching flocking.config.psd1.
    try:
        cmds = launcher_args("dji-flocking.ps1", extra=launcher_extra)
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
    # The swarm law's settings as the command line asks for them. Their
    # values are provisional, so every check below reads them here and adapts.
    law = _law_settings(args)
    rep.note("law settings asked for: %s" % ", ".join(
        "%s %g" % kv for kv in sorted(law.items())))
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
                       str(p_stop_g), "--max-s", str(FLIGHT_MAX_S), "--",
                       "--http-port", str(p_http), "--udp-port", str(p_feed),
                       "--cmd-port", str(p_cmd), "--shapes-file", shapes,
                       "--footprint-cache",
                       os.path.join(run_dir, "footprints.json"),
                       "--geodata-cache", os.path.join(run_dir, "geodata"),
                       "--offline"],
               os.path.join(run_dir, "gui.log"))
    ctl = Proc("controller", [sys.executable, SITL_RUN, "swarm_flocking",
                              "--fleet", fleet_path, "--stop-port",
                              str(p_stop_c), "--max-s", str(FLIGHT_MAX_S)]
              + (["--mqtt-port", str(p_mqtt)] if use_mqtt else [])
              + ["--feed-map", feed_map, "--"] + ctl_args,
               os.path.join(run_dir, "controller.log"))
    stub = StubCtl(p_ctl)
    joy = Joystick(p_joy)
    base = "http://127.0.0.1:%d" % p_http
    tw = {"shields": shields, "ellipses": ellipses, "law": law,
          # The slide only acts on obstacles that are avoided as ellipses.
          "slide": ellipses and law["slide"] > 0,
          "damper": law["c_damp"] > 0 and law["d_damp"] > 0,
          "core": law["c_core"] > 0 and n >= 3,
          "min_sep": min_sep}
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
    return rep.finish("%d-drone flight: gates, rect + footprint + ellipse "
                      "obstacles%s, heading modes, lone hull drone%s, plane, "
                      "clip pose, fence, law terms%s, GPS loss, frozen feed, "
                      "RC outage, joystick loss, min-sep, GUI Stop, remap, "
                      "shutdown all OK%s"
                      % (n, " (slide, dead on)" if tw["slide"] else "",
                         ", gap fill" if law["look_gap_shift"] > 0 else "",
                         ", flock membership" if "membership" in tw else "",
                         "" if use_mqtt else " (server command path)"))


def _law_settings(args):
    """The swarm law's settings the controller's command line asks for: the
    flag when the launcher passes it, else the script's own default."""
    def val(flag, filename, const):
        return float(flag_value(args, flag, source_constant(filename, const)))
    return {
        "c2_beta": val("--c2-beta", "swarm_law.py", "DEFAULT_C2_BETA"),
        "max_obs": val("--max-obs", "swarm_law.py", "DEFAULT_MAX_OBS"),
        "c_damp": val("--c-damp", "swarm_law.py", "DEFAULT_C_DAMP"),
        "d_damp": val("--d-damp", "swarm_law.py", "DEFAULT_D_DAMP_M"),
        "c_core": val("--c-core", "swarm_law.py", "DEFAULT_C_CORE"),
        "slide": val("--slide-head-on", "swarm_law.py",
                     "DEFAULT_SLIDE_HEAD_ON"),
        "look_gap_shift": val("--look-gap-shift", "swarm_flocking.py",
                              "DEFAULT_LOOK_GAP_SHIFT_DEG"),
    }


def _check_law_banner(rep, ctl, law):
    """The controller prints the law's settings from the objects its loop
    uses (not from its arguments). They must be the ones asked for: a setting
    that never reaches ObstacleAvoidance / LawSettings / run() shows here."""
    import re

    def num(text):
        return float(text) if text else 0.0

    def same(got, want, what, flag):
        rep.check(abs(got - want) < 0.006, "the control loop runs %s %g, the "
                  "command line asks for %g (%s does not reach the law)"
                  % (what, got, want, flag))
    line = (ctl.find(r"^\s*Obstacle force: ") or [""])[0]
    m = re.search(r"Obstacle force: (?:damping ([-+.\deE]+)|no damping)"
                  r"(?:, ceiling ([-+.\deE]+) m/s|, no ceiling)", line)
    if rep.check(m, "no 'Obstacle force:' line in the controller's banner "
                 "(%r)" % line.strip()):
        same(num(m.group(1)), law["c2_beta"], "obstacle damping", "--c2-beta")
        same(num(m.group(2)), law["max_obs"], "an obstacle-force ceiling of",
             "--max-obs")
    line = (ctl.find(r"^\s*Swarm law: ") or [""])[0]
    m = re.search(r"Swarm law: damper (?:OFF|([.\d]+) within ([.\d]+) m), "
                  r"hollow core (?:OFF|ON \(gain ([.\d]+)\)), slide round "
                  r"ellipses (?:OFF|ON \(head-on ([.\d]+)\))", line)
    if rep.check(m, "no 'Swarm law:' line in the controller's banner (%r)"
                 % line.strip()):
        on = law["c_damp"] > 0 and law["d_damp"] > 0
        same(num(m.group(1)), law["c_damp"] if on else 0.0, "a damper gain of",
             "--c-damp")
        same(num(m.group(2)), law["d_damp"] if on else 0.0,
             "a damper range of", "--d-damp")
        same(num(m.group(3)), law["c_core"], "a hollow-core gain of",
             "--c-core")
        same(num(m.group(4)), law["slide"], "a slide head-on fraction of",
             "--slide-head-on")
    line = (ctl.find(r"^\s*Hull look-direction gap fill: ") or [""])[0]
    m = re.search(r"gap fill: (?:OFF|up to ([-+.\deE]+) deg)", line)
    if rep.check(m, "no 'Hull look-direction gap fill:' line in the "
                 "controller's banner (%r)" % line.strip()):
        same(num(m.group(1)), law["look_gap_shift"], "a look-gap shift of",
             "--look-gap-shift")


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


def _fly_west_past_compact(rep, stub, base, ctl, joy, phase_name, r0_obs,
                           max_alt, slow, stalled):
    """Full stick west at the compact building until every drone is past it
    (or 30 s): all must get past, none through it, and swarming must not
    stop."""
    stub.call("mark", name=phase_name)
    rep.phase(phase_name)
    m = ctl.mark()
    t0 = time.time()
    joy.set(ly=-1.0)
    far_side = COMPACT[2] - 1.0
    passed = wait_until(lambda: all(
        s["e"] < far_side for s in stub.state().values())
        or not _meta(base).get("swarming"), 30.0)
    took = time.time() - t0
    joy.set(ly=0.0)
    time.sleep(1.5)
    p = stub.phase()
    lag = max(s["e"] for s in stub.state().values())
    rep.check(passed and lag < far_side, "%s: a drone never got past it "
              "(the last is at east %.1f m, the far side at %.1f m) - %s"
              % (phase_name, lag, COMPACT[2], stalled))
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
    rep.note("%s: all past after %.1f s, closest approach %s m, closest "
             "pair %s m" % (phase_name, took, close,
                            (p.get("min_sep") or ["?"])[0]))
    return t0, t0 + took


def _settled_headings(stub, ids, timeout=7.0, still_deg=1.0):
    """Wait until none of `ids` has turned more than still_deg in 0.8 s (or
    the timeout), and return every drone's true heading."""
    deadline = time.time() + timeout
    prev = stub.state()
    while True:
        time.sleep(0.8)
        cur = stub.state()
        if (all(angdiff(cur[d]["hdg"], prev[d]["hdg"]) <= still_deg
                for d in ids) or time.time() >= deadline):
            return {d: cur[d]["hdg"] for d in cur}
        prev = cur


def _look_gap(base):
    return _meta(base).get("look_gap") or {}


def _lone_hull_drone(rep, stub, base, ctl, joy, n, tw):
    """Convex-hull heading with every other drone out of the flock (no GPS
    fix): the one left has no hull, so after LONE_HULL_AFTER_S it gets the
    yaw stick. It first turns its nose on to the command frame (the frame is
    not snapped to the drone), then follows the stick. When the others are
    back the hull rule takes over again."""
    stub.call("mark", name="lone hull drone")
    rep.phase("lone drone in hull mode")
    boundary = _meta(base).get("hull_boundary") or []
    # The command frame was seeded with the swarm's mean heading when hull
    # mode came on, and the yaw stick has not moved since.
    frame = tw.get("frame_yaw", 0.0)
    s = stub.state()
    # A hull drone, so the hull rule has a heading for it once the rest are
    # back (an interior drone just holds whatever heading it has); the one
    # facing nearest the frame, so its swing on to the frame is short.
    k = (min(boundary, key=lambda d: angdiff(s[d]["hdg"], frame))
         if boundary else n)
    others = [d for d in range(1, n + 1) if d != k]
    m = ctl.mark()
    for d in others:
        stub.call("nofix", id=d, s=25.0)
    lone = wait_until(lambda: _meta(base).get("hull_lone") == k, 5.0)
    rep.check(lone, "drone %d, alone in the flock in convex-hull mode, was "
              "never given the yaw stick (hull_lone=%r)"
              % (k, _meta(base).get("hull_lone")))
    on_frame = _settled_headings(stub, [k], timeout=6.0)[k]
    rep.check(angdiff(on_frame, frame) <= 10.0, "the lone drone %d faces "
              "%.0f deg; alone in convex-hull mode it must turn its nose on "
              "to the command frame (%.0f deg)" % (k, on_frame, frame))
    s0 = stub.state()
    joy.set(az=HULL_YAW_STICK)
    time.sleep(2.5)
    joy.set(az=0.0)
    s1 = stub.state()
    turned = wrap180(s1[k]["hdg"] - s0[k]["hdg"])
    # ~21 deg/s for 2.5 s; the lone branch removed, it holds its heading.
    rep.check(turned > 25.0, "the yaw stick turned the lone drone %d by "
              "%.0f deg in 2.5 s (about 50 expected, clockwise): alone in "
              "convex-hull mode it does not follow the stick" % (k, turned))
    rep.note("lone hull drone %d: on the command frame within %.1f deg, "
             "then %+.0f deg with the yaw stick in 2.5 s (needs > +25)"
             % (k, angdiff(on_frame, frame), turned))
    held = max(angdiff(s1[d]["hdg"], s0[d]["hdg"]) for d in others)
    rep.check(held < 3.0, "a drone with no GPS fix turned %.0f deg while "
              "the lone drone had the yaw stick (it must be braked)" % held)
    rep.check(ctl.find(r"\[heading\] drone %d is alone in the flock" % k, m),
              "the controller never said drone %d was alone" % k)
    for d in others:
        stub.call("nofix", id=d, s=0.0)
    back = wait_until(lambda: _meta(base).get("hull_lone") is None
                      and len(_meta(base).get("hull_boundary") or []) >= 3,
                      6.0)
    rep.check(back, "the hull rule did not take over again when the other "
              "drones were back (hull_lone=%r, boundary=%r)"
              % (_meta(base).get("hull_lone"),
                 _meta(base).get("hull_boundary")))
    rep.check(_meta(base).get("swarming"), "losing every drone but one "
              "stopped the swarm")
    tw["lone"] = k


def _hull_outward(rep, stub, base, what, tol=35.0):
    """Every hull drone must face outward from the centroid, within tol."""
    s = stub.state()
    cn, ce = _centroid(s)
    for d in _meta(base).get("hull_boundary") or []:
        out = bearing(s[d]["n"] - cn, s[d]["e"] - ce)
        rep.check(angdiff(s[d]["hdg"], out) < tol,
                  "%s: hull drone %d faces %.0f deg, outward is %.0f"
                  % (what, d, s[d]["hdg"], out))


def _hull_rule_targets(stub):
    """{drone: heading the plain hull rule asks for, or None} for the TRUE
    positions: heading_convexhull itself, with no gap fill and no filter."""
    from heading_convexhull import ConvexHullHeading
    return ConvexHullHeading(target_filter_s=0.0).update(
        {d: (v["n"], v["e"]) for d, v in stub.state().items()}, 0.05)


def _hull_rule(rep, stub, what, tol=5.0):
    """Every hull drone must sit on the plain hull rule's heading."""
    want = _hull_rule_targets(stub)
    s = stub.state()
    for d, target in sorted(want.items()):
        if target is not None:
            rep.check(angdiff(s[d]["hdg"], target) <= tol,
                      "%s: hull drone %d faces %.0f deg, the hull rule asks "
                      "for %.0f" % (what, d, s[d]["hdg"], target))


def _gap_fill(rep, stub, base, joy, n, tw, h0):
    """The look-direction gap fill. h0 are the headings the plain hull rule
    settled on (cameras down: no look direction). With the cameras forward,
    the yaw stick rotates the command frame until its forward direction lies
    between two hull drones' headings: exactly that pair must turn toward it,
    by the shift the controller publishes. Rotated on to a drone's heading,
    the pair must return."""
    stub.call("mark", name="look gap")
    rep.phase("hull look-direction gap fill")
    shift_max = tw["law"]["look_gap_shift"]
    coverage = source_constant("swarm_flocking.py", "LOOK_GAP_COVERAGE_DEG")
    off = _look_gap(base)
    rep.check(not off.get("on") and not off.get("shift_deg"),
              "the gap fill is on with the cameras pointing down (%s)" % off)
    hull = sorted(_meta(base).get("hull_boundary") or [])
    widest = off.get("max_gap_deg") or 0.0
    # The largest turn this formation can ask for: the look direction in the
    # middle of the widest gap between hull headings.
    best = min(max(widest / 2.0 - coverage, 0.0), shift_max)
    if not rep.check(len(hull) >= 3 and best >= 4.0, "the hull (%s, widest "
                     "heading gap %.0f deg) leaves the gap fill nothing to "
                     "turn - this step tested nothing" % (hull, widest)):
        return
    _post(base, {"action": "gimbal", "value": -10})
    rep.check(wait_until(lambda: _look_gap(base).get("on"), 3.0),
              "the gap fill never came on with the cameras forward and "
              "--look-gap-shift %g (%s)" % (shift_max, _look_gap(base)))
    # Rotate the frame into a gap. The feed is 5 Hz and the frame turns
    # ~21 deg/s, so it coasts a few degrees past the trigger: still well
    # inside the gap's middle band.
    joy.set(az=HULL_YAW_STICK)
    wait_until(lambda: (_look_gap(base).get("shift_deg") or 0.0)
               >= 0.7 * best, 8.0, step=0.05)
    joy.set(az=0.0)
    time.sleep(0.6)
    lg = _look_gap(base)
    s = lg.get("shift_deg") or 0.0
    pair = lg.get("pair") or []
    if not rep.check(lg.get("on") and len(pair) == 2 and s >= 4.0
                     and all(d in hull for d in pair),
                     "rotating the command frame never put its forward "
                     "direction in a gap the fill acts on (look_gap=%s, up "
                     "to %.0f deg expected here)" % (lg, best)):
        return
    now = _settled_headings(stub, hull, timeout=6.0)
    rule = _hull_rule_targets(stub)
    want = {pair[0]: s, pair[1]: -s}
    turns = {d: wrap180(now[d] - h0[d]) for d in hull}
    for d in hull:
        if rule.get(d) is None:
            continue
        # Off the plain hull rule's heading by exactly the published turn
        # (the heading hold rests anywhere within its 1.5 deg deadband).
        off_rule = wrap180(now[d] - rule[d])
        if d in want:
            rep.check(abs(off_rule - want[d]) <= 3.5, "gap fill: drone %d of "
                      "the pair %s is %+.1f deg off its hull heading, "
                      "%+.1f expected (toward the look direction)"
                      % (d, pair, off_rule, want[d]))
        else:
            rep.check(abs(off_rule) <= 3.5, "gap fill: hull drone %d is not "
                      "in the pair %s, yet it is %+.1f deg off its hull "
                      "heading (it turned %+.1f)"
                      % (d, pair, off_rule, turns[d]))
    rep.note("gap fill: pair %s turned %s deg (published shift %.1f, widest "
             "gap %.0f deg)" % (pair, ", ".join(
                 "%+.1f" % turns[d] for d in pair), s, widest))
    tw["gap_fill"] = (pair, s)
    # On to a drone's heading: nothing to fill, the pair goes back.
    joy.set(az=HULL_YAW_STICK)
    zero = wait_until(lambda: (lambda g: g.get("on") and
                               g.get("shift_deg") == 0.0)(_look_gap(base)),
                      8.0, step=0.05)
    joy.set(az=0.0)
    if rep.check(zero, "rotating the command frame on to a hull drone's "
                 "heading never brought the gap-fill shift back to 0 (%s)"
                 % _look_gap(base)):
        back = _settled_headings(stub, hull, timeout=6.0)
        rule = _hull_rule_targets(stub)
        on_rule = [d for d in hull if rule.get(d) is not None]
        worst = max(on_rule, key=lambda d: angdiff(back[d], rule[d]))
        rep.check(angdiff(back[worst], rule[worst]) <= 3.5, "gap fill: with "
                  "the look direction on a drone's heading, drone %d is "
                  "still %+.1f deg off its hull heading"
                  % (worst, wrap180(back[worst] - rule[worst])))


def _stage(stub, targets, clear_m=5.0, pause=0.35):
    """Teleport ARMED drones to `targets` {id: (n, e)} one at a time, each
    only when its target is clear of every other aircraft, with a pause so
    the controller sees each move before the next. No snapshot it can take
    then shows a pair inside min-separation. False if it cannot be done."""
    todo = dict(targets)
    parked = 0
    while todo:
        s = stub.state()
        for d, (tn, te) in sorted(todo.items()):
            if all(math.hypot(s[o]["n"] - tn, s[o]["e"] - te) >= clear_m
                   for o in s if o != d):
                stub.call("teleport", id=d, n=tn, e=te)
                del todo[d]
                break
        else:
            # Every target is blocked by a drone that has yet to move: park
            # one out of the way first.
            if parked >= len(targets):
                return False
            d = sorted(todo)[0]
            stub.call("teleport", id=d, n=PARK_NE[0],
                      e=PARK_NE[1] + 8.0 * parked)
            parked += 1
        time.sleep(pause)
    return True


def _membership_probe(rep, stub, base, joy, n, k, tw):
    """A fenced-out drone is not a member of the flock the swarm law works
    on (its centroid, the slide's split, the hollow core).

    Observable: the slide's split rule. A swarm that flies squarely at an
    ellipse splits in halves about the track of ITS CENTROID. The probe drone
    stands in front of the compact building, on its axis, and the rest of the
    flock is placed so that the centroid's track passes PROBE_TRACK_M south
    of the probe: on a west stick the probe must slide NORTH. The fenced-out
    drone k is put where, counted in, it moves that track to PROBE_TRACK_M
    north of the probe: the probe would then slide SOUTH."""
    stub.call("mark", name="flock membership")
    rep.phase("flock membership")
    flock = [d for d in range(1, n + 1) if d != k]
    probe, rest = flock[0], flock[1:]
    f, q = len(flock), len(rest)
    axis_n, centre_e = COMPACT_C
    # The rest: mean north such that the flock's centroid is PROBE_TRACK_M
    # south of the axis; two rows 10 m apart, columns 9 m apart, east of the
    # probe and clear of every shape.
    mean_n = axis_n - PROBE_TRACK_M * f / q
    targets = {probe: (axis_n, centre_e + COMPACT_R + PROBE_STANDOFF_M)}
    for i, d in enumerate(rest):
        row = 0.0 if (q % 2 and i == q - 1) else (-5.0 if i % 2 == 0 else 5.0)
        targets[d] = (mean_n + row, -4.0 + 9.0 * (i // 2))
    # Drone k: with it, the centroid is PROBE_TRACK_M NORTH of the axis.
    out_n = axis_n + PROBE_TRACK_M * (2 * f + 1)
    stub.call("teleport", id=k, n=out_n, e=PROBE_OUT_E)
    # The probe last: cohesion pulls it toward the others (about 0.4 m/s
    # here), so the stick goes on as soon as the controller has its new fix.
    probe_at = targets.pop(probe)
    if not rep.check(_stage(stub, targets) and _stage(stub,
                                                      {probe: probe_at}),
                     "could not stage the flock for the membership probe"):
        return
    time.sleep(0.15)
    s = stub.state()
    c_flock = _centroid(s, flock)[0]
    c_all = _centroid(s)[0]
    pn = s[probe]["n"]
    # The staging is the test: say so if it is not what it must be. (The
    # split rule ties within 0.57 m of a track and aims within 3.4 m.)
    rep.check(pn - c_flock > 0.9 and c_all - pn > 0.9
              and abs(c_flock - axis_n) < 0.5 * COMPACT_R
              and abs(c_all - axis_n) < 0.5 * COMPACT_R,
              "membership probe staged wrongly: probe north %.1f, flock "
              "centroid %.1f, centroid with drone %d %.1f, axis %.1f"
              % (pn, c_flock, k, c_all, axis_n))
    rep.check(_meta(base).get("swarming") and k in (
        _meta(base).get("removed") or []), "the membership probe needs the "
        "swarm armed with drone %d fenced out (swarming=%s, removed=%s)"
        % (k, _meta(base).get("swarming"), _meta(base).get("removed")))
    t0 = time.time() + 0.3
    joy.set(ly=-1.0)
    time.sleep(1.1)
    t1 = time.time()
    joy.set(ly=0.0)
    time.sleep(0.5)
    tw["membership"] = (t0, t1, probe, k)
    s = stub.state()
    rep.note("flock membership probe staged: probe drone %d at north %.1f, "
             "flock centroid track %.1f, with drone %d counted %.1f; after "
             "the pulse the probe is at north %.1f"
             % (probe, pn, c_flock, k, c_all, s[probe]["n"]))
    p = stub.phase()
    rep.check(not p["intrusions"], "flock membership: drones entered an "
              "obstacle: %s" % p["intrusions"])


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
    _check_law_banner(rep, ctl, tw["law"])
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
        t_push = time.time()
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
        tw.setdefault("pushes", []).append((t_push, time.time(), phase_name))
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
        rep.note("%s: closest approach %s m (drone %s), closest pair %s m"
                 % (phase_name, close, (p["closest"].get(shape) or [0, "?"])[1],
                    (p.get("min_sep") or ["?"])[0]))
        tw["pushes"][-1] += (axis, (p["closest"].get(shape) or [0, None])[1])
        _reset_formation(rep, stub, base, pts, "%s reset" % phase_name)

    # Full stick west at the compact building: avoided as its ellipse, the
    # drones that meet it must slide round it and the whole formation get
    # past. Avoided as a flat-faced square, the drone behind it stalls there
    # (kinematic replica: formation stretched to 31 m, one drone left behind).
    if tw.get("ellipses"):
        phase_name = "fly west past compact building"
        _fly_west_past_compact(rep, stub, base, ctl, joy, phase_name, r0_obs,
                               max_alt, slow, "stalled on a flat face")
        # With the slide on, once more DEAD ON the building's axis: the
        # centroid's track and the centre drone both aim at its centre. The
        # ellipse alone leaves that drone no sideways stick (its normal is
        # straight back along the stick); the slide turns the stick it loses
        # along the surface. Here the drone gets past either way (cohesion
        # and the obstacle force move it off the axis within seconds), so
        # the slide itself is proven on the logged stick, post-flight.
        on_axis = [(pn + COMPACT_C[0], pe) for pn, pe in pts]
        _reset_formation(rep, stub, base,
                         on_axis if tw.get("slide") else pts,
                         "%s reset" % phase_name)
        if tw.get("slide"):
            phase_name = "fly west dead on compact building"
            # (when, the drone that starts on the axis: the centre one)
            tw["dead_on"] = _fly_west_past_compact(
                rep, stub, base, ctl, joy, phase_name, r0_obs, max_alt, slow,
                "stalled dead on its axis (no slide round the ellipse?)"
            ) + (1,)
            _reset_formation(rep, stub, base, pts, "%s reset" % phase_name)

    # ----------------------------------------------------- heading modes
    stub.call("mark", name="climb and yaw")
    rep.phase("climb and yaw")
    s0 = stub.state()
    t_open = time.time()
    # 0.8 on the yaw stick: about 26 deg/s with the expo curve (0.5 gave
    # 12.5 deg/s, 51 deg in this step against the 45 it must exceed).
    joy.set(lz=1.0, az=0.8)
    time.sleep(4.0)
    joy.set(lz=0.0, az=0.0)
    time.sleep(1.5)
    tw["open_flight"] = (t_open, time.time())
    s1 = stub.state()
    dh = sum(angdiff(s1[d]["hdg"], s0[d]["hdg"]) for d in s1) / n
    climb = sum(s1[d]["alt"] - s0[d]["alt"] for d in s1) / n
    rep.check(dh > 45.0, "yaw stick turned the drones only %.0f deg" % dh)
    rep.check(climb > 4.0, "climb stick raised the drones only %.1f m" % climb)
    rep.note("climb and yaw: %.0f deg (needs > 45), %.1f m (needs > 4)"
             % (dh, climb))
    _check_bounds(rep, stub.phase(), max_alt, slow)

    stub.call("mark", name="convexhull")
    rep.phase("convexhull")
    gap_fill = tw["law"]["look_gap_shift"] > 0
    if gap_fill:
        # Cameras down: no look direction, so the hull rule alone sets the
        # headings (the gap fill's own step turns the cameras forward).
        _post(base, {"action": "gimbal", "value": -90})
    hdgs = [math.radians(v["hdg"]) for v in stub.state().values()]
    tw["frame_yaw"] = math.degrees(math.atan2(
        sum(math.sin(h) for h in hdgs), sum(math.cos(h) for h in hdgs)))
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
    _hull_outward(rep, stub, base, "convexhull")
    if tw.get("core"):
        # The hollow core pushes the middle drone out on to the ring. That
        # takes a while at the core's ceiling (about 15 s here with gain 1.5).
        t_core = time.time()
        full = wait_until(lambda: len(_meta(base).get("hull_boundary")
                                      or []) == n, 25.0)
        rep.check(full, "hollow core on (--c-core %g), yet only %s of %d "
                  "drones are on the hull after 25 s"
                  % (tw["law"]["c_core"],
                     _meta(base).get("hull_boundary"), n))
        rep.note("hollow core: all %d drones on the hull %.0f s after the "
                 "check began" % (n, time.time() - t_core))
    if n >= 3:
        _lone_hull_drone(rep, stub, base, ctl, joy, n, tw)
        h0 = _settled_headings(stub, range(1, n + 1))
        # Back under the hull rule: the lone drone too is on its heading.
        _hull_rule(rep, stub, "after the lone drone")
        if gap_fill:
            _gap_fill(rep, stub, base, joy, n, tw, h0)
    stub.call("mark", name="point inwards")
    rep.phase("point inwards")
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
    # The obstacle force's damping (--c2-beta) acts on the MEASURED velocity:
    # the drone arrives standing still, but its first fixes from there report
    # it flying at the fence. The push logged for that first fix must be the
    # damped one (post-flight; cohesion pulls the drone away within 0.3 s).
    stub.call("garble", id=k, field="vy", value="%.2f" % DAMPING_PROBE_MPS,
              s=0.3)
    t_tp = time.time()
    stub.call("teleport", id=k, n=cn, e=edge_e - FENCE_PROBE_DEPTH_M)
    tw["fence_damping"] = (t_tp, t_tp + 0.8, k)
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
    # Not a member of the swarm law's flock either. Only the slide (or the
    # hollow core) reads the flock's centroid; the probe uses the slide.
    if tw.get("slide") and 3 <= n <= 8:
        _membership_probe(rep, stub, base, joy, n, k, tw)
        s = stub.state()
        cn, ce = _centroid(s, [d for d in s if d != k])
        stub.call("mark", name="after flock membership")
        stub.call("teleport", id=k, n=cn - 20.0, e=ce)
        time.sleep(0.6)
    elif tw.get("core"):
        rep.warn("hollow core on with the slide off: nothing in this flight "
                 "shows that a fenced-out drone is left out of the swarm "
                 "law's flock (the probe needs the slide)")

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
    # Dead on, the formation splits round the building (3.6 m measured).
    floor["fly west dead on compact building"] = 2.5
    floor.update(dict.fromkeys(("lone hull drone", "look gap",
                                "flock membership"), 1.5))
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
            tw["session"] = (json.load(f) or {}).get("meta") or {}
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
    _check_law_log(rep, rows, events, tw, col)


def _check_law_log(rep, rows, events, tw, col):
    """The swarm law's terms, as swarm_debug.csv logged them."""
    law = tw["law"]

    def mag(r, a, b):
        x, y = col(r, a), col(r, b)
        return None if x is None or y is None else math.hypot(x, y)

    def window(t0, t1, did=None):
        return [r for t, d, r in rows
                if t0 <= t <= t1 and (did is None or d == did)]
    if "lone" in tw:
        for want in ("HULL_LONE:%d" % tw["lone"], "HULL_LONE:0"):
            rep.check(want in events, "flight log has no %s event" % want)
    # Obstacle pushes: the proximity is logged; the stick shield took the
    # stick off the drone that came closest; and with the damper on, a pair
    # held near the neighbour gap was damped while it closed.
    pushed = []
    for push in tw.get("pushes", []):
        t0, t1, name = push[:3]
        got = window(t0, t1)
        pushed += got
        if len(push) < 5 or push[4] is None:
            continue
        axis, front = push[3], push[4]
        des, stick = ("v_n_des", "v_n_stick") if axis == 0 else (
            "v_e_des", "v_e_stick")
        near = [r for r in window(t0, t1, front)
                if col(r, "obs_prox") is not None and col(r, des)]
        if not near or not tw.get("shields"):
            continue
        r = max(near, key=lambda r: col(r, "obs_prox"))
        if col(r, "obs_prox") < 0.1:
            continue        # never near: the obs_prox check below says so
        kept = col(r, stick) / col(r, des)
        rep.check(kept < 0.5, "%s: at its closest (obs_prox %.2f) drone %d "
                  "still flies %.0f %% of the stick into the obstacle - the "
                  "obstacle stick shield should have taken it off"
                  % (name, col(r, "obs_prox"), front, 100.0 * kept))
        rep.note("%s: at obs_prox %.2f drone %d keeps %.0f %% of the stick "
                 "into the obstacle" % (name, col(r, "obs_prox"), front,
                                        100.0 * kept))
    if rep.check(pushed, "no swarm_debug rows from the obstacle pushes"):
        prox = max([col(r, "obs_prox") or 0.0 for r in pushed])
        rep.check(prox > 0.1, "obs_prox reached only %.2f while the swarm "
                  "was pushed at an obstacle (1 = at the surface)" % prox)
        damp = max([mag(r, "v_n_damp", "v_e_damp") or 0.0 for r in pushed])
        # Pairs are held near the neighbour gap, inside the damper's range,
        # and close on each other as the front row stops: about 0.1 x the
        # gain was measured (0.034 m/s at 0.3).
        need = 0.03 * law["c_damp"]
        if tw.get("damper"):
            rep.check(damp > need, "the close-range damper (--c-damp %g "
                      "within %g m) never acted while the swarm was pushed "
                      "at an obstacle: largest term %.3f m/s (needs %.3f)"
                      % (law["c_damp"], law["d_damp"], damp, need))
        rep.note("obstacle pushes: obs_prox up to %.2f (needs > 0.1), "
                 "damper term up to %.3f m/s (needs > %.3f)"
                 % (prox, damp, need))
    every = [r for _, _, r in rows]
    if not tw.get("damper"):
        damp = max([mag(r, "v_n_damp", "v_e_damp") or 0.0 for r in every]
                   or [0.0])
        rep.check(damp == 0.0, "the damper is off, yet swarm_debug.csv logs "
                  "a damper term of %.3f m/s" % damp)
    # The hollow core: pushes somebody in open flight, or is exactly off.
    if tw.get("core"):
        of = tw.get("open_flight")
        core = max([mag(r, "v_n_core", "v_e_core") or 0.0
                    for r in (window(of[0], of[1]) if of else [])] or [0.0])
        rep.check(core > 0.05, "hollow core on (--c-core %g), yet no drone "
                  "got a core term in open flight (largest %.3f m/s)"
                  % (law["c_core"], core))
        rep.note("hollow core: term up to %.2f m/s in open flight" % core)
    else:
        core = max([mag(r, "v_n_core", "v_e_core") or 0.0 for r in every]
                   or [0.0])
        rep.check(core == 0.0, "the hollow core is off, yet swarm_debug.csv "
                  "logs a core term of %.3f m/s" % core)
    # The obstacle force's damping. The drone's first fix after the teleport
    # is FENCE_PROBE_DEPTH_M inside the east edge and reports
    # DAMPING_PROBE_MPS toward it: the push logged for that fix (the largest
    # of the window: the drone is pulled away at once) must be the one
    # GetObstacleForce gives with the gain asked for, not the undamped one.
    fd = tw.get("fence_damping")
    ses = tw.get("session") or {}
    if fd and all(key in ses for key in ("d_obs", "r0_obs", "c_obs", "scale")):
        t0, t1, k = fd
        got = [col(r, "v_e_obs") for r in window(t0, t1, k)]
        got = [v for v in got if v is not None]
        from olfati_saber import ObstacleAvoidance

        def push(c2_beta, speed):
            av = ObstacleAvoidance(
                d_obs_m=ses["d_obs"], r0_obs_m=ses["r0_obs"],
                c_obs=ses["c_obs"], scale=ses["scale"], c2_beta=c2_beta,
                max_obs=law["max_obs"])
            edge = max(p[1] for p in FENCE)
            return av.GetObstacleForce(
                (0.0, edge - FENCE_PROBE_DEPTH_M), (0.0, speed), [], FENCE,
                [])[1]
        plain = push(0.0, 0.0)
        want = push(law["c2_beta"], DAMPING_PROBE_MPS)
        if rep.check(got, "no swarm_debug rows for the obstacle-damping "
                     "probe (drone %d)" % k):
            if law["c2_beta"] > 0:
                rep.check(plain - want > 0.15, "the obstacle-damping probe "
                          "cannot tell --c2-beta %g from 0 (%.2f against "
                          "%.2f m/s) - this step tested nothing"
                          % (law["c2_beta"], want, plain))
            rep.check(abs(min(got) - want) < 0.1, "obstacle damping "
                      "(--c2-beta %g): a drone %.1f m inside the fence that "
                      "reports %.0f m/s toward it was pushed %.2f m/s; "
                      "%.2f expected (%.2f with no damping). The gain or "
                      "the measured velocity does not reach the obstacle "
                      "force" % (law["c2_beta"], FENCE_PROBE_DEPTH_M,
                                 DAMPING_PROBE_MPS, min(got), want, plain))
            rep.note("obstacle damping probe: pushed %.2f m/s, %.2f expected "
                     "with --c2-beta %g, %.2f with none"
                     % (min(got), want, law["c2_beta"], plain))
    # The slide, dead on the axis. The plain shield only takes stick off; so
    # near the axis the drone is left almost no sideways stick (0.04-0.18 of
    # what it lost, measured on drones 1-2 m off the axis). The slide turns
    # what it lost along the ellipse (0.98 measured).
    do = tw.get("dead_on")
    if do:
        t0, t1, d = do
        lost = []
        for r in window(t0, t1, d):
            des, st_e, st_n = (col(r, "v_e_des"), col(r, "v_e_stick"),
                               col(r, "v_n_stick"))
            if None in (des, st_e, st_n) or des > -0.5:
                continue
            if st_e - des > 0.3:
                lost.append((float(r["t_epoch"]), abs(st_n) / (st_e - des)))
        lost = [x for t, x in lost if t <= lost[0][0] + 1.0]
        if rep.check(lost, "dead on the compact building, drone %d never "
                     "lost stick to the obstacle shield" % d):
            turned = sum(lost) / len(lost)
            rep.check(turned > 0.5, "dead on the compact building's axis, "
                      "drone %d was left %.2f of the stick it lost as "
                      "sideways stick (0.98 with the slide, under 0.2 with "
                      "the plain shield): the slide round the ellipse did "
                      "not act" % (d, turned))
            rep.note("slide, dead on the axis: drone %d got %.2f of the "
                     "stick it lost back as sideways stick (needs > 0.5)"
                     % (d, turned))
    # Flock membership: which way the probe slid (see _membership_probe).
    mb = tw.get("membership")
    if mb:
        t0, t1, probe, k = mb
        slid = [col(r, "v_n_stick") for r in window(t0, t1, probe)]
        slid = [v for v in slid if v is not None]
        if rep.check(slid, "no swarm_debug rows for the membership probe"):
            mean = sum(slid) / len(slid)
            rep.check(mean > 0.15, "flock membership: the probe drone %d "
                      "slid %s (mean north stick %+.2f m/s); north is its "
                      "side of the flock's track. The fenced-out drone %d "
                      "is counted in the swarm law's flock, or the slide "
                      "did not act" % (probe, "SOUTH" if mean < -0.15 else
                                       "nowhere", mean, k))
            rep.note("flock membership probe: drone %d slid north at "
                     "%+.2f m/s (mean stick, needs > +0.15)" % (probe, mean))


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
# The limits flight starts low enough for a wall to have room to climb: its
# entry stagger puts the upper drones 2 m above the start altitude.
LIMITS_START_ALT = 8.0
# Full climb stick held this long after the wall's top drone is on the
# ceiling. With the raw stick in every setpoint the lower drones keep climbing
# at 0.3-0.9 m/s (--slow 0.3) and the 4 m wall is flat within this time.
WALL_HOLD_S = 6.0


def _wall_into_ceiling(rep, stub, feed, joy, p_cmd, min_sep):
    """A vertical-plane wall flown into the --max-alt ceiling with the climb
    stick held: it must arrive and keep its vertical spread (the stick moves
    it as a rigid body, only as far as its top drone has room). With the
    stick added to every setpoint and clamped away at the ceiling, the lower
    drones ratchet up and the wall goes flat against it."""
    def setpoints():
        return [v["cmd"][3] for v in stub.state().values()
                if v["cmd"][3] is not None]

    def spread(vals):
        return max(vals) - min(vals) if vals else 0.0
    stub.call("mark", name="wall at ceiling")
    rep.phase("wall into the ceiling")
    udp_send(p_cmd, json.dumps({"action": "plane", "value": True}))
    on = wait_until(lambda: (feed.meta().get("plane") or {}).get("on"), 5.0)
    if not rep.check(on, "the vertical plane did not engage (plane=%s, "
                     "plane_mode=%s)" % (feed.meta().get("plane"),
                                         feed.meta().get("plane_mode"))):
        return
    time.sleep(2.0)
    before = setpoints()
    rep.check(spread(before) > 2.0 and max(before) < LIMITS_MAX_ALT - 0.5,
              "the wall's altitude setpoints %s leave nothing to test (they "
              "must be spread, and below the %.0f m ceiling)"
              % (before, LIMITS_MAX_ALT))
    joy.set(lz=1.0)
    arrived = wait_until(lambda: max(setpoints()) >= LIMITS_MAX_ALT - 0.01,
                         10.0)
    rep.check(arrived, "full climb stick never took the wall's top drone to "
              "the %.0f m ceiling (setpoints %s): the climb stick does not "
              "reach the wall" % (LIMITS_MAX_ALT, setpoints()))
    time.sleep(WALL_HOLD_S)
    after = setpoints()
    true_alts = [v["alt"] for v in stub.state().values()]
    joy.set(lz=0.0)
    # The lattice's own vertical velocity closes the wall a little in this
    # time (3.9 -> 3.3 m measured); flat against the ceiling it reads ~0.
    rep.check(spread(after) > 0.6 * spread(before), "the wall went flat "
              "against the ceiling: setpoints spread %.2f m before the "
              "climb, %.2f m after %.0f s of full stick at the ceiling (%s)"
              % (spread(before), spread(after), WALL_HOLD_S, after))
    rep.check(spread(true_alts) > 0.5 * spread(before), "the aircraft are "
              "only %.2f m apart in altitude at the ceiling (%.2f m wall)"
              % (spread(true_alts), spread(before)))
    rep.check(max(after) <= LIMITS_MAX_ALT + 0.01, "a wall setpoint is at "
              "%.2f m, above the %.0f m ceiling" % (max(after),
                                                    LIMITS_MAX_ALT))
    p = stub.phase()
    sep = (p.get("min_sep") or [None])[0]
    rep.check(sep is not None and sep >= min_sep, "a pair came within %s m "
              "on the wall at the ceiling (min-separation %.1f m)"
              % (sep, min_sep))
    rep.check(feed.meta().get("swarming"), "swarming stopped with the wall "
              "at the ceiling")
    _check_bounds(rep, p, LIMITS_MAX_ALT, LIMITS_SLOW)
    rep.note("wall at the ceiling: setpoint spread %.2f m before, %.2f m "
             "after %.0f s of full climb stick; closest pair %s m"
             % (spread(before), spread(after), WALL_HOLD_S, sep))
    stub.call("mark", name="wall off")
    udp_send(p_cmd, json.dumps({"action": "plane", "value": False}))
    off = wait_until(lambda: (lambda pl: not pl.get("on") and
                              not pl.get("ramping"))(
        feed.meta().get("plane") or {"on": True}), 20.0)
    rep.check(off, "the wall never finished ramping back (%s)"
              % feed.meta().get("plane"))
    time.sleep(0.5)


def scenario_limits(run_dir):
    """--slow and the --max-alt ceiling, with the bench's own settings: the
    operator's config (Slow 1.0, MaxAlt 100) never reaches either, so the
    flight scenario cannot tell a broken scale or a missing clamp. Also a
    vertical-plane wall flown into that ceiling."""
    rep = Report("sitl_limits")
    rep.phase("boot")
    n = 3
    p_joy, p_cmd, p_feed, p_ctl, p_stop = free_ports(5)
    fleet = {
        "lat0": LAT0, "lon0": LON0,
        "drones": [{"n": 0.0, "e": e, "alt": LIMITS_START_ALT}
                   for e in (-15.0, 0.0, 15.0)],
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
        _wall_into_ceiling(rep, stub, feed, joy, p_cmd, source_constant(
            "swarm_flocking.py", "DEFAULT_MIN_SEPARATION_M"))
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
    return rep.finish("--slow %.1f caps every command at %.2f m/s, "
                      "--max-alt %.0f holds the climb, and a wall flown "
                      "into that ceiling keeps its shape"
                      % (LIMITS_SLOW, 6.0 * LIMITS_SLOW, LIMITS_MAX_ALT))


# ----------------------------------------------------- scenario: joystick

def gui_command(port, action):
    """What swarm_gui.py's /command route forwards for a button press."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        msg = {"action": action}
        if action == "start":
            msg["shapes_sha"] = None
        sock.sendto(json.dumps(msg).encode(), ("127.0.0.1", port))
    finally:
        sock.close()


def scenario_joystick(run_dir):
    rep = Report("sitl_joystick")
    rep.phase("boot")
    p_joy, p_feed, p_ctl, p_stop, p_cmd = free_ports(5)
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
        "--cmd-port", str(p_cmd),
        "--log-dir", os.path.join(run_dir, "flight_logs")],
        os.path.join(run_dir, "controller.log"))
    stub = StubCtl(p_ctl)
    joy = Joystick(p_joy)
    try:
        if not rep.check(ctl.wait_for(r"--- UDP Joystick Mode ---", 40),
                         "joystick_controller never started: %s"
                         % " | ".join(ctl.tail(8))):
            raise RuntimeError("no controller")
        # Start with no joystick: refused, visibly (the GUI's chip + toast).
        stub.call("mark", name="no joystick")
        rep.phase("Start, no joystick")
        rep.check(wait_until(lambda: feed.meta().get("joystick") is False,
                             3.0), "the feed never said joystick: false")
        gui_command(p_cmd, "start")
        rep.check(wait_until(lambda: (feed.meta().get("start_refused") or {})
                             .get("event") == "NO_JOYSTICK", 3.0),
                  "Start with no joystick was not refused in the feed meta")
        rep.check(not stub.events("ENABLE_VS"),
                  "Start with no joystick sent ENABLE_VS")

        # The switches never arm: s1 is +1 on the first packet, then toggles.
        stub.call("mark", name="switches")
        rep.phase("s1 does not arm")
        joy.enabled = True
        time.sleep(1.0)
        joy.set(s1=-1)
        time.sleep(0.4)
        joy.set(s1=1)
        time.sleep(0.6)
        rep.check(not stub.events("ENABLE_VS"),
                  "the joystick's s1 sent ENABLE_VS (only the GUI's Start may)")
        rep.check(feed.meta().get("swarming") is False,
                  "the feed reports VS on before any Start")

        stub.call("mark", name="enable")
        rep.phase("GUI Start")
        gui_command(p_cmd, "start")
        rep.check(wait_until(lambda: stub.events("ENABLE_VS"), 2.0),
                  "the GUI's Start did not send ENABLE_VS")
        rep.check(wait_until(lambda: feed.meta().get("swarming") is True,
                             2.0), "the feed does not report VS on")
        rep.check("start_refused" not in feed.meta(),
                  "the old refusal is still in the feed after Start")
        time.sleep(0.5)
        s = stub.state()[1]
        # Seeded from telemetry (6 m) BEFORE ENABLE_VS, never the
        # constructor's 0.00 ("descend to the ground").
        rep.check(s["cmd"][3] is not None and s["cmd"][3] > 5.5,
                  "the altitude command after Start is %r, expected ~6 m"
                  % (s["cmd"][3],))
        rep.check(s["alt"] > 5.5, "the aircraft descended to %.2f m on Start"
                  % s["alt"])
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
        stub.call("mark", name="stop")
        rep.phase("GUI Stop")
        gui_command(p_cmd, "stop")
        rep.check(wait_until(lambda: stub.events("DISABLE_VS"), 2.0),
                  "the GUI's Stop did not send DISABLE_VS")
        rep.check(wait_until(lambda: feed.meta().get("swarming") is False,
                             2.0), "the feed still reports VS on after Stop")
        # Toggle re-arms (the GUI's /command also forwards "toggle").
        stub.call("mark", name="toggle")
        rep.phase("GUI toggle")
        gui_command(p_cmd, "toggle")
        rep.check(wait_until(lambda: stub.events("ENABLE_VS"), 2.0),
                  "the GUI's toggle did not send ENABLE_VS")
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
    return rep.finish("joystick_controller: GUI Start/Stop, s1 inert, stick, LAND edge, "
                      "shutdown OK")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("scenario", choices=("flight", "rotation", "limits",
                                         "joystick"))
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--drones", type=int)
    ap.add_argument("--launcher-args", default="",
                    help="flight only: dji-flocking.ps1 parameters on top of "
                         "the config, e.g. \"-CCore 1.5 -SlideHeadOn 0\" "
                         "(to try the flight under other settings)")
    a = ap.parse_args()
    os.makedirs(a.run_dir, exist_ok=True)
    if a.scenario == "flight":
        return scenario_flight(a.run_dir, a.drones, a.launcher_args.split())
    if a.scenario == "rotation":
        return scenario_rotation(a.run_dir)
    if a.scenario == "limits":
        return scenario_limits(a.run_dir)
    return scenario_joystick(a.run_dir)


if __name__ == "__main__":
    sys.exit(main())
