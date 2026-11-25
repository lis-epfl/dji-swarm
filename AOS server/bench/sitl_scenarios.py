"""
Simulated flights for the pre-flight bench (software in the loop)
=================================================================
    python bench/sitl_scenarios.py flight   --run-dir DIR [--drones N]
    python bench/sitl_scenarios.py rotation --run-dir DIR
    python bench/sitl_scenarios.py joystick --run-dir DIR

Each scenario runs the REAL scripts (swarm_flocking.py, swarm_gui.py,
joystick_controller.py) unmodified, through bench/sitl_run.py, against the
simulated fleet in bench/fake_ds_wrapper.py, and drives them the way the
operator does: a fake joystick on UDP and the GUI's own HTTP routes.

flight    The operator's flocking.config.psd1 (via dji-flocking.ps1
          -PrintArgs), flown on the direct-MQTT command path against fake RC
          brokers, with the server slots deliberately cross-wired so the
          identity probe must catch and remap them. Arm gates, flying at an
          obstacle, the three heading modes, the vertical plane, a clip, the
          gimbal, a geofence breach, a lost GPS fix, joystick loss, the
          min-separation stop, and a clean shutdown.
rotation  The GUI "Rotation check" on the server command path, with one
          aircraft flying its commands rotated 90 deg and one with N/E swapped.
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
    AOS, FAIL, PASS, Proc, Report, child_env, feed_map_exists, free_ports,
    http_json, launcher_args, read_feed_headers, source_constant,
    split_command, udp_send, wait_until)

M_PER_DEG = 111320.0
LAT0, LON0 = 46.5191, 6.5668           # EPFL, as the GUI's default view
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


def scan_errors(rep, proc, label):
    for pat in ERROR_PATTERNS:
        hits = proc.find(pat)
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

    image_stream = "--image-stream" in args or "--image-stream-pose" in args
    if image_stream and feed_map_exists():
        rep.warn("DroneFeedSharedMemory is already open (Unity or another "
                 "controller) — the image-stream path is not tested this run")
        args = [a for a in args if a not in ("--image-stream",
                                             "--image-stream-pose")]
        image_stream = False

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
    if image_stream and "--image-stream" not in ctl_args and \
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
              + ["--"] + ctl_args,
               os.path.join(run_dir, "controller.log"))
    stub = StubCtl(p_ctl)
    joy = Joystick(p_joy)
    base = "http://127.0.0.1:%d" % p_http
    try:
        _flight_body(rep, n, gui, ctl, stub, joy, base, p_cmd, fleet, slot_map,
                     use_mqtt, min_sep, max_alt, slow, image_stream, rec)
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
    _flight_postflight(rep, n, ctl, gui, fleet, logs)
    return rep.finish("%d-drone flight: gates, obstacle, heading modes, "
                      "plane, clip, fence, dropout, joystick loss, min-sep, "
                      "shutdown all OK%s" % (n, "" if use_mqtt else
                                            " (server command path)"))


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


def _flight_body(rep, n, gui, ctl, stub, joy, base, p_cmd, fleet, slot_map,
                 use_mqtt, min_sep, max_alt, slow, image_stream, rec):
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
    stub.call("mark", name="map")
    rep.phase("map")
    obst = (22.0, 37.0, -30.0, 30.0)          # n_min, n_max, e_min, e_max
    fence = [(-60.0, -60.0), (-60.0, 60.0), (60.0, 60.0), (60.0, -60.0)]
    la1, lo1 = latlon(obst[0], obst[2])
    la2, lo2 = latlon(obst[1], obst[3])
    st, r = _post(base, {"action": "add_obstacle", "lat1": la1, "lon1": lo1,
                         "lat2": la2, "lon2": lo2, "label": "bench wall"})
    rep.check(st == 200 and r and r.get("ok"), "add_obstacle failed: %s %s"
              % (st, r))
    st, r = _post(base, {"action": "set_geofence",
                         "vertices": [list(latlon(*p)) for p in fence]})
    rep.check(st == 200 and r and r.get("ok"), "set_geofence failed: %s %s"
              % (st, r))
    stub.call("watch", rects=[list(obst)], fence=[list(p) for p in fence])
    synced = wait_until(lambda: (_telemetry(base) or {}).get(
        "shapes_sync", {}).get("state") == "synced" and
        (_meta(base).get("shapes_counts") or {}).get("obstacles") == 1, 6.0)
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
    stub.call("teleport", id=1, n=(obst[0] + obst[1]) / 2, e=0.0)
    time.sleep(0.6)
    t = time.time()
    _post(base, {"action": "start", "shapes_sha": _sha(base)})
    rep.check(_refusal(base, "START_REFUSED_INSIDE_OBSTACLE", t),
              "Start with a drone inside an obstacle was not refused")
    stub.call("teleport", id=1, n=pts[0][0], e=pts[0][1])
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

    # ---------------------------------------------------------------- fly
    stub.call("mark", name="fly at obstacle")
    rep.phase("fly at obstacle")
    c0 = _centroid(stub.state())
    joy.set(lx=0.6)
    time.sleep(6.0)
    joy.set(lx=0.0)
    time.sleep(2.0)
    c1 = _centroid(stub.state())
    p = stub.phase()
    rep.check(c1[0] - c0[0] > 4.0, "swarm did not fly north on the stick "
              "(moved %.1f m)" % (c1[0] - c0[0]))
    rep.check(not p["intrusions"], "drones entered the obstacle: %s"
              % p["intrusions"])
    rep.check(_meta(base).get("swarming"), "swarming stopped while flying "
              "at the obstacle (start_refused=%s)"
              % _meta(base).get("start_refused"))
    _check_bounds(rep, p, max_alt, slow)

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
    time.sleep(6.0)
    meta = _meta(base)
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

    stub.call("mark", name="demostitch")
    rep.phase("demostitch")
    _post(base, {"action": "heading", "value": "demostitch"})
    time.sleep(3.0)
    meta = _meta(base)
    rep.check(meta.get("heading_mode") == "demostitch",
              "heading mode is %r, not demostitch" % meta.get("heading_mode"))
    if n % 2 == 1:
        rep.check(meta.get("stitch_centre") is not None,
                  "demostitch published no centre drone for odd N")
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
        hdrs = read_feed_headers(n)
        rep.check(hdrs is not None, "DroneFeedSharedMemory was never created")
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

    # ------------------------------------------------------ geofence
    stub.call("mark", name="fence breach")
    rep.phase("geofence breach")
    k = n
    stub.call("teleport", id=k, n=80.0, e=0.0)
    removed = wait_until(lambda: k in (_meta(base).get("removed") or []), 3.0)
    rep.check(removed, "drone %d outside the geofence was not removed" % k)
    time.sleep(1.0)
    dis = sorted({e[1] for e in stub.events("DISABLE_VS")})
    rep.check(dis == [k], "DISABLE_VS went to %s, expected only drone %d"
              % (dis, k))
    rep.check(_meta(base).get("swarming"), "a single fence breach stopped "
              "the whole swarm")
    s = stub.state()
    cn, ce = _centroid(s, [d for d in s if d != k])
    stub.call("teleport", id=k, n=cn - 20.0, e=ce)

    # ------------------------------------------------------- dropout
    stub.call("mark", name="gps dropout")
    rep.phase("GPS dropout")
    j = 2
    m = ctl.mark()
    stub.call("nofix", id=j, s=3.0)
    time.sleep(4.5)
    rep.check(ctl.find(r"\[drone %d\] dropped from swarm" % j, m),
              "drone %d with 3 satellites was not dropped from the swarm" % j)
    rep.check(ctl.find(r"\[drone %d\] GPS fix acquired" % j, m),
              "drone %d did not rejoin after its fix came back" % j)
    rep.check(_meta(base).get("swarming"), "a GPS dropout stopped the swarm")

    # ------------------------------------------------- joystick loss
    stub.call("mark", name="joystick loss")
    rep.phase("joystick loss")
    m = ctl.mark()
    joy.enabled = False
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
    rep.check(wait_until(lambda: _meta(base).get("swarming"), 5.0),
              "swarming did not restart")
    time.sleep(1.5)
    rep.check(_meta(base).get("removed") == [],
              "Stop/Start did not clear the geofence breach list")
    en = sorted({e[1] for e in stub.events("ENABLE_VS")})
    rep.check(en == list(range(1, n + 1)), "restart re-armed %s, expected "
              "all (the fenced-out drone too)" % en)
    stub.call("mark", name="min-separation")
    rep.phase("min-separation")
    s = stub.state()
    stub.call("teleport", id=1, n=s[2]["n"], e=s[2]["e"] + 1.0,
              alt=s[2]["alt"])
    stopped = wait_until(lambda: _meta(base).get("swarming") is False, 3.0)
    rep.check(stopped, "two drones 1 m apart did not stop the swarm "
              "(min-separation %.1f m)" % min_sep)
    time.sleep(1.0)
    dis = sorted({e[1] for e in stub.events("DISABLE_VS")})
    rep.check(dis == list(range(1, n + 1)),
              "after the min-separation stop DISABLE_VS reached %s" % dis)
    s = stub.state()
    stub.call("teleport", id=1, n=s[2]["n"], e=s[2]["e"] - 12.0)
    time.sleep(0.6)

    # ------------------------------------- re-cross-wired mid-session
    # An RC re-plugged / a server slot reconnected while held: the Start-edge
    # identity probe must remap telemetry and the swarm must then arm and
    # fly normally (not trip a failsafe on telemetry from the old slots).
    if use_mqtt and n >= 3:
        stub.call("mark", name="re-cross-wired start")
        rep.phase("re-cross-wired Start")
        a_, b_ = n - 1, n
        new_map = dict(slot_map)
        new_map[a_], new_map[b_] = slot_map[b_], slot_map[a_]
        stub.call("slot_map", map={str(k): v for k, v in new_map.items()})
        m = ctl.mark()
        _post(base, {"action": "start", "shapes_sha": _sha(base)})
        rep.check(ctl.wait_for(r"\[idcheck\] MISMATCH DETECTED", 5.0, m),
                  "the Start-edge identity probe did not catch slots %d/%d "
                  "swapped mid-session" % (a_, b_))
        armed = wait_until(lambda: _meta(base).get("swarming"), 5.0)
        time.sleep(3.0)
        trips = ctl.find(r"\[FAILSAFE\]", m)
        rep.check(armed and _meta(base).get("swarming") and not trips,
                  "after a remap on Start the swarm did not keep flying: %s"
                  % (trips[0].strip() if trips else
                     "swarming=%s" % _meta(base).get("swarming")))

    # -------------------------------------------- garbled telemetry
    # One sample with a NaN position or heading from one drone, with no
    # geofence drawn (a fence masks the position case by fencing everyone
    # out). Nothing may command beyond the caps, and the swarm must not
    # keep turning once the samples are good again.
    stub.call("mark", name="garble setup")
    rep.phase("garbled telemetry")
    _post(base, {"action": "clear_geofence"})
    stub.call("watch", rects=[list(r) for r in [(22.0, 37.0, -30.0, 30.0)]],
              fence=None)
    wait_until(lambda: (_meta(base).get("shapes_counts") or {}).get(
        "fence_vertices") == 0, 5.0)
    if not _meta(base).get("swarming"):
        _post(base, {"action": "start", "shapes_sha": _sha(base)})
        wait_until(lambda: _meta(base).get("swarming"), 5.0)
    time.sleep(1.0)
    if rep.check(_meta(base).get("swarming"), "could not arm for the "
                 "garbled-telemetry step"):
        stub.call("mark", name="garbled position")
        stub.call("garble", id=2, field="lat", value="NaN", s=0.6)
        time.sleep(2.0)
        _check_bounds(rep, stub.phase(), max_alt, slow)
        if not _meta(base).get("swarming"):
            _post(base, {"action": "start", "shapes_sha": _sha(base)})
            wait_until(lambda: _meta(base).get("swarming"), 5.0)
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


def _flight_postflight(rep, n, ctl, gui, fleet, logs):
    rep.phase("post-flight")
    scan_errors(rep, ctl, "controller")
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
    worst = check_rates(rep, stats)
    if worst:
        rep.note("slowest loop: %s %.1f Hz (drone %s, phase '%s')"
                 % (worst[1], worst[0], worst[2], worst[3]))
    safe = {"fly at obstacle", "climb and yaw", "convexhull", "demostitch",
            "plane on", "plane off", "gimbal and clip", "gps dropout"}
    for p in stats.get("phases", []):
        if p["name"] in safe and p["min_sep"]:
            d, a, b = p["min_sep"]
            if d < 1.5:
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
                 "PLANE_MODE:True", "FENCE_BREACH", "FENCE_DISABLE_VS",
                 "JOYSTICK_LOST", "CLIP_STOP"):
        rep.check(any(e == want or e.startswith(want) for e in events),
                  "flight log has no %s event" % want)
    for prefix in ("PLANE_ENTER", "JOYSTICK_LOST_STOP", "MINSEP_STOP",
                   "CLIP_START", "GIMBAL_PITCH"):
        rep.check(any(e.startswith(prefix) for e in events),
                  "flight log has no %s event" % prefix)
    dbg = csv_rows(os.path.join(sess, "swarm_debug.csv"))
    rep.check(len(dbg) > 100, "swarm_debug.csv has only %d rows" % len(dbg))
    obs = [float(r["v_n_obs"]) for r in dbg if r.get("v_n_obs") not in
           (None, "", "None")]
    rep.check(obs and min(obs) < -0.05, "obstacle repulsion never engaged "
              "(the drawn obstacle did not reach the control law)")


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
        stub.call("rotate", id=2, deg=90.0)
        stub.call("swap", id=3, on=True)
        stub.call("mark", name="rotation check")
        rep.phase("rotation check")
        udp_send(p_cmd, json.dumps({"action": "rotation_check"}))
        done = wait_until(lambda: (lambda r: r if r.get("state") in
                                   ("done", "refused") else None)(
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
    ap.add_argument("scenario", choices=("flight", "rotation", "joystick"))
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--drones", type=int)
    a = ap.parse_args()
    os.makedirs(a.run_dir, exist_ok=True)
    if a.scenario == "flight":
        return scenario_flight(a.run_dir, a.drones)
    if a.scenario == "rotation":
        return scenario_rotation(a.run_dir)
    return scenario_joystick(a.run_dir)


if __name__ == "__main__":
    sys.exit(main())
