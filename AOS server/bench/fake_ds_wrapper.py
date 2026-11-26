"""
Bench stand-in for ds_wrapper: a simulated fleet behind the real API
====================================================================
`bench/sitl_run.py` puts this module into ``sys.modules["ds_wrapper"]``
before it runs a real controller script, so `swarm_flocking.py` and
`joystick_controller.py` fly simulated aircraft with no code change.

What it simulates:
- The three wrapper calls the controllers use: ``isHWDecoderEnabled``,
  ``sendWayPointData`` and ``getImageAndTelemetryData``, with the real
  signatures, slot range check (``ValueError`` outside 1..10) and return
  shapes (a fresh uint8 array: 1920x1080 YUV, an 8-byte length, then the
  17-field telemetry string at offset 3110408).
- One aircraft per slot, kinematic: velocity follows the ``VS:`` command
  with a first-order lag, yaw follows the commanded RATE, and altitude
  follows the absolute throttle setpoint, exactly the frame the app sets
  (GROUND / VELOCITY / ANGULAR_VELOCITY / POSITION: pitch = north m/s,
  roll = east m/s). With VS off the aircraft brakes to a GPS hover.
  Telemetry is fresh at about 5 Hz and repeats in between, like the fleet.
- Optionally each aircraft's RC: a minimal MQTT 3.1.1 broker on a loopback
  address (127.0.0.2x), so the controller's real direct-MQTT command
  path (``mqtt_command_sender.py``) runs too, with ``LINK:`` diagnostics at
  1 Hz, ``LINKSCAN:`` replies and the identity probe's ``IDCHECK:`` routing.
  A permuted ``slot_map`` reproduces the 2026-07-04 cross-wired fleet.

What it checks (the oracle):
- Every command is parsed the way ``SwarmActivity.onCommandReceived``
  parses it; anything the app would reject, ignore or crash on is an error.
- Per phase (the harness names phases with a ``mark``): per-drone command
  and telemetry-fetch rates, the largest commanded speed / yaw rate /
  altitude, every one-shot command, the true minimum 3D separation, true
  intrusion into watched obstacles (rectangles and polygons), and each
  watched shape's closest approach (so a check can prove the drones were
  actually pressed against it).
- Telemetry is realistic where code could confuse fields: ``gimbal_yaw``
  carries a per-drone slip from ``heading`` (as on the real fleet), and the
  attitude jitters, so a hovering aircraft never looks like a frozen feed.

Fault injection and queries go through a loopback UDP control port: JSON
requests, JSON replies (``ping``, ``mark``, ``stats``, ``state``,
``teleport``, ``push``, ``rotate``, ``swap``, ``nofix``, ``freeze``,
``garble``, ``slot_map``, ``watch``, ``link``, ``rc_outage``, ``stop``,
``dump``).

Without ``configure()`` the module is inert: unit checks import controller
modules through it, and any wrapper call then raises.
"""

import atexit
import json
import math
import random
import re
import socket
import struct
import sys
import threading
import time

import numpy as np

# Marker the harness checks, so a run can never silently use the real .pyd.
BENCH_STUB = True

IMAGE_BYTES = 1920 * 1080 * 3 // 2          # 3,110,400
TELEMETRY_OFFSET = IMAGE_BYTES + 8          # 3,110,408
MAX_SLOTS = 10                              # DroneSwarm_Wrapper MAXDRONESLOTS
M_PER_DEG = 111320.0                        # olfati_saber.EARTH_M_PER_DEG

COMMAND_TOPIC = "MQTTWayPoints"             # mqtt_command_sender.COMMAND_TOPIC
DIAG_TOPIC = "LISSwarmDiag"                 # MQTTEmbedded.DIAG_TOPIC
BROKER_PORT = 1883

PHYS_HZ = 50.0
TELEM_HZ = 5.0
VEL_TAU_S = 0.3
ALT_TAU_S = 0.8
MAX_CLIMB_MPS = 3.0
MAX_FC_YAW_DEG_S = 100.0
ENABLE_DELAY_S = 0.2        # the app's enableVirtualStick is async
FETCH_LATENCY_S = 0.02      # a real fetch blocks ~30 ms (GIL released)
# DroneSwarmServer's send path connects, publishes and disconnects per
# command (~220 ms). Modelled because callers depend on it: the identity
# probe subscribes and then sends through the server, and an instant send
# beats the subscription to the broker.
SERVER_SEND_LATENCY_S = 0.2

# What Java's Double.parseDouble accepts from Python's "%.2f": plain decimals.
# "nan"/"inf" (Python's spelling) throw NumberFormatException in the app.
_JAVA_DOUBLE = re.compile(r"^[+-]?(\d+\.?\d*|\.\d+)([eE][+-]?\d+)?$")

_MAX_ERRORS = 200

# Telemetry string field positions (joystick_controller.parse_telemetry).
FIELD_INDEX = {"lat": 0, "lon": 1, "alt": 2, "heading": 3, "gimbal_pitch": 4,
               "sat_count": 7, "vx": 11, "vy": 12, "vz": 13, "vs_on_off": 16}


def _wrap180(deg):
    return ((deg + 180.0) % 360.0) - 180.0


class _Phase(object):
    """Per-phase oracle counters (one phase = one step of a scenario)."""

    def __init__(self, name, t0, ids):
        self.name = name
        self.t0 = t0
        self.t1 = None
        self.vs = {d: 0 for d in ids}
        self.fetch = {d: 0 for d in ids}
        self.max_speed = {d: 0.0 for d in ids}
        self.max_yaw = {d: 0.0 for d in ids}
        self.alt_cmd = {d: [None, None] for d in ids}   # while VS is on
        self.events = []                                # [t, drone, cmd, via]
        self.min_sep = [float("inf"), None, None]
        self.intrusions = {}                            # drone -> depth m
        self.fence_out = []
        # Closest approach to each watched shape: name -> [boundary distance
        # m (negative = inside), drone]. An obstacle check whose drones never
        # got near the obstacle proves nothing; the scenario asserts on this.
        self.closest = {}

    def as_dict(self, now):
        t1 = self.t1 if self.t1 is not None else now
        dur = max(t1 - self.t0, 1e-6)
        return {
            "name": self.name, "t0": self.t0, "t1": t1, "duration": dur,
            "vs_hz": {str(d): round(c / dur, 2) for d, c in self.vs.items()},
            "fetch_hz": {str(d): round(c / dur, 2)
                         for d, c in self.fetch.items()},
            "vs_count": {str(d): c for d, c in self.vs.items()},
            "max_speed": {str(d): round(v, 3)
                          for d, v in self.max_speed.items()},
            "max_yaw": {str(d): round(v, 2) for d, v in self.max_yaw.items()},
            "alt_cmd": {str(d): v for d, v in self.alt_cmd.items()},
            "events": self.events,
            "min_sep": (None if self.min_sep[1] is None
                        else [round(self.min_sep[0], 3), self.min_sep[1],
                              self.min_sep[2]]),
            "intrusions": {str(d): round(v, 3)
                           for d, v in self.intrusions.items()},
            "fence_out": sorted(self.fence_out),
            "closest": {k: [round(v[0], 3), v[1]]
                        for k, v in self.closest.items()},
        }


class _Drone(object):
    def __init__(self, did, n, e, alt, hdg):
        self.did = did
        self.n, self.e, self.alt, self.hdg = float(n), float(e), float(alt), float(hdg)
        self.vn = self.ve = self.vz = 0.0
        self.vs_on = False
        self.enable_at = None
        # vn, ve, yaw rate, altitude, gimbal pitch, gimbal yaw (last VS:)
        self.cmd = (0.0, 0.0, 0.0, None, 0.0, 0.0)
        self.gimbal_pitch = 0.0
        self.rot_deg = 0.0
        self.swap = False
        self.push = (0.0, 0.0, 0.0)          # vn, ve, until
        self.nofix_until = 0.0
        self.freeze_until = 0.0
        self.garble = None                   # (field, text, until)
        self.telem = b""
        self.next_telem = 0.0
        self.link = [80, 75, 70]             # LINK:<sq>:<down>:<up>
        self.link_silent = False
        # Real gimbal_yaw carries a per-aircraft offset from the heading that
        # re-rolls at every fast yaw (CLAUDE.md, gimbal-yaw gotcha). Never 0
        # here, so code that reads gimbal_yaw where it means heading flies
        # visibly wrong instead of passing by coincidence.
        self.gimbal_slip = _wrap180(17.0 + 23.0 * did)
        # Attitude jitter: an airborne aircraft's telemetry never repeats for
        # long, and the controller treats a long repeat as a frozen feed.
        self.rng = random.Random(did)


class Fleet(object):
    def __init__(self, cfg):
        self.cfg = cfg
        self.lat0 = float(cfg.get("lat0", 46.5191))
        self.lon0 = float(cfg.get("lon0", 6.5668))
        self.m_per_deg_lon = M_PER_DEG * math.cos(math.radians(self.lat0))
        self.hw = int(cfg.get("hw_decoder", 1))
        self.fetch_latency = float(cfg.get("fetch_latency_s", FETCH_LATENCY_S))
        self.server_latency = float(cfg.get("server_latency_s",
                                            SERVER_SEND_LATENCY_S))
        self.lock = threading.RLock()
        self.drones = {}
        for i, d in enumerate(cfg["drones"]):
            did = i + 1
            self.drones[did] = _Drone(did, d.get("n", 0.0), d.get("e", 0.0),
                                      d.get("alt", 10.0), d.get("hdg", 0.0))
            self.drones[did].next_telem = time.time() + 0.03 * i
        # Server slot -> RC (= drone) id. Identity unless a scenario permutes
        # it to reproduce a cross-wired DroneSwarmServer.
        self.slot_map = {int(k): int(v) for k, v in
                         (cfg.get("slot_map") or {}).items()}
        if not self.slot_map:
            self.slot_map = {d: d for d in self.drones}
        self.phases = [_Phase("boot", time.time(), sorted(self.drones))]
        self.errors = []
        self.watch_rects = []      # [(n_min, n_max, e_min, e_max)]
        self.watch_polys = []      # [(name, [(n, e), ...])]
        self.watch_fence = None    # [(n, e), ...]
        self.oracle_path = cfg.get("oracle")
        self.stop_cb = None
        self._image = np.zeros(TELEMETRY_OFFSET, np.uint8)
        self._running = True
        self.brokers = {}
        broker_port = int(cfg.get("broker_port") or BROKER_PORT)
        for did, ip in (cfg.get("brokers") or {}).items():
            self.brokers[int(did)] = _Broker(self, int(did), ip, broker_port)
        for d in self.drones.values():
            d.telem = self._telem_bytes(d, time.time())
        threading.Thread(target=self._physics, daemon=True,
                         name="BenchPhysics").start()
        if self.brokers:
            threading.Thread(target=self._diag_loop, daemon=True,
                             name="BenchLinkDiag").start()
        port = cfg.get("control_port")
        if port:
            self._ctl = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._ctl.bind(("127.0.0.1", int(port)))
            threading.Thread(target=self._control_loop, daemon=True,
                             name="BenchControl").start()
        atexit.register(self.dump)

    # ------------------------------------------------------------ oracle

    def error(self, msg, did=None):
        with self.lock:
            if len(self.errors) < _MAX_ERRORS:
                self.errors.append({"t": time.time(), "drone": did,
                                    "phase": self.phases[-1].name,
                                    "msg": msg})

    def mark(self, name):
        now = time.time()
        with self.lock:
            self.phases[-1].t1 = now
            self.phases.append(_Phase(name, now, sorted(self.drones)))

    def stats(self):
        now = time.time()
        with self.lock:
            return {"phases": [p.as_dict(now) for p in self.phases],
                    "errors": list(self.errors),
                    "slot_map": {str(k): v for k, v in self.slot_map.items()}}

    def state(self):
        with self.lock:
            out = {}
            for did, d in self.drones.items():
                out[str(did)] = {
                    "n": d.n, "e": d.e, "alt": d.alt, "hdg": d.hdg,
                    "vn": d.vn, "ve": d.ve, "vs_on": d.vs_on,
                    "cmd": list(d.cmd), "gimbal_pitch": d.gimbal_pitch,
                }
            return out

    def dump(self):
        if not self.oracle_path:
            return
        try:
            with open(self.oracle_path, "w", encoding="utf-8") as f:
                json.dump(self.stats(), f, indent=1)
        except OSError:
            pass

    # ----------------------------------------------------------- wrapper

    def fetch(self, slot):
        rc = self.slot_map.get(slot)
        with self.lock:
            if rc is None or rc not in self.drones:
                tb = b""
            else:
                tb = self.drones[rc].telem
                ph = self.phases[-1]
                ph.fetch[rc] = ph.fetch.get(rc, 0) + 1
        out = np.empty(TELEMETRY_OFFSET + len(tb), np.uint8)
        out[:TELEMETRY_OFFSET] = self._image
        if tb:
            out[TELEMETRY_OFFSET:] = np.frombuffer(tb, np.uint8)
        return out

    def server_send(self, slot, cmd):
        """sendWayPointData: DroneSwarmServer publishes to slot's RC broker."""
        rc = self.slot_map.get(slot)
        if rc is None or rc not in self.drones:
            self.error("command sent to server slot %d, which has no "
                       "aircraft: %r" % (slot, cmd[:60]))
            return
        broker = self.brokers.get(rc)
        if broker is not None:
            broker.route(COMMAND_TOPIC, cmd.encode("utf-8"))
        self.handle_command(rc, cmd, "server")

    def handle_command(self, did, cmd, via):
        """SwarmActivity.onCommandReceived, plus the oracle."""
        now = time.time()
        with self.lock:
            d = self.drones[did]
            ph = self.phases[-1]
            if cmd.startswith(("LINK:", "LINKSCAN:", "AIRLINKRES:")):
                return                  # the app drops its own diag echoes
            if cmd.startswith("VS:"):
                parts = cmd[3:].split(":")
                if not 4 <= len(parts) <= 6:
                    self.error("VS: with %d fields (the app needs 4-6): %r"
                               % (len(parts), cmd), did)
                    return
                vals = []
                for tok in parts:
                    tok = tok.strip()
                    if not _JAVA_DOUBLE.match(tok):
                        self.error("VS: field %r would throw "
                                   "NumberFormatException in the app: %r"
                                   % (tok, cmd), did)
                        return
                    vals.append(float(tok))
                    if not math.isfinite(vals[-1]):
                        self.error("non-finite VS: field: %r" % cmd, did)
                        return
                vn, ve, yaw, alt = vals[:4]
                gp = vals[4] if len(vals) > 4 else d.cmd[4]
                gy = vals[5] if len(vals) > 5 else d.cmd[5]
                d.cmd = (vn, ve, yaw, alt, gp, gy)
                ph.vs[did] = ph.vs.get(did, 0) + 1
                ph.max_speed[did] = max(ph.max_speed.get(did, 0.0),
                                        math.hypot(vn, ve))
                ph.max_yaw[did] = max(ph.max_yaw.get(did, 0.0), abs(yaw))
                if d.vs_on:
                    lo, hi = ph.alt_cmd.get(did) or [None, None]
                    ph.alt_cmd[did] = [alt if lo is None else min(lo, alt),
                                       alt if hi is None else max(hi, alt)]
                    if alt < 0.99:
                        self.error("VS altitude %.2f m while VS is on "
                                   "(below the 1 m floor)" % alt, did)
                return
            ph.events.append([round(now, 3), did, cmd[:120], via])
            if cmd == "ENABLE_VS":
                if not d.vs_on and d.enable_at is None:
                    d.enable_at = now + ENABLE_DELAY_S
            elif cmd == "DISABLE_VS":
                d.vs_on = False
                d.enable_at = None
            elif cmd in ("TAKEOFF", "LAND"):
                pass                    # recorded; the scenario judges it
            elif cmd.startswith("AIRLINK:"):
                broker = self.brokers.get(did)
                if broker is not None:
                    for field in cmd[len("AIRLINK:"):].split(":"):
                        broker.route(DIAG_TOPIC, ("AIRLINKRES:%s (applied)"
                                                  % field).encode())
            elif cmd == "LINKDIAG":
                broker = self.brokers.get(did)
                if broker is not None:
                    broker.route(DIAG_TOPIC, (
                        "LINKSCAN:band=BAND_DUAL:mode=AUTO:"
                        "bw=BANDWIDTH_40MHZ:freq=2441:sq=%d:down=%d:up=%d:"
                        "if=?" % tuple(d.link)).encode())
            elif cmd.startswith("IDCHECK:"):
                pass                    # inert marker; the app ignores it
            else:
                self.error("unknown command (the app ignores it): %r"
                           % cmd[:80], did)

    # ----------------------------------------------------------- physics

    def _telem_bytes(self, d, now):
        lat = self.lat0 + d.n / M_PER_DEG
        lon = self.lon0 + d.e / self.m_per_deg_lon
        sats = 3 if now < d.nofix_until else 14
        tilt_n = max(-25.0, min(25.0, d.vn * 4.0))
        tilt_e = max(-25.0, min(25.0, d.ve * 4.0))
        # Body pitch/roll from the world tilt (cosmetic, but plausible).
        h = math.radians(d.hdg)
        pitch = -(tilt_n * math.cos(h) + tilt_e * math.sin(h))
        roll = -tilt_n * math.sin(h) + tilt_e * math.cos(h)
        pitch += d.rng.uniform(-0.3, 0.3)
        roll += d.rng.uniform(-0.3, 0.3)
        s = ("%.8f:%.8f:%.2f:%.2f:%.2f:%.2f:%.2f:%d:%.2f:%.2f:%.2f:"
             "%.2f:%.2f:%.2f:%d:%.2f:%d" % (
                 lat, lon, d.alt, _wrap180(d.hdg), d.gimbal_pitch, 0.0,
                 _wrap180(d.hdg + d.gimbal_slip), sats, pitch, roll,
                 _wrap180(d.hdg),
                 d.vn, d.ve, -d.vz, 0, 0.0, 1 if d.vs_on else 0))
        if d.garble is not None and now < d.garble[2]:
            parts = s.split(":")
            parts[FIELD_INDEX[d.garble[0]]] = d.garble[1]
            s = ":".join(parts)
        return s.encode("ascii")

    def _physics(self):
        last = time.time()
        while self._running:
            time.sleep(1.0 / PHYS_HZ)
            now = time.time()
            dt = min(now - last, 0.2)
            last = now
            try:
                self._step(dt, now)
            except Exception as e:          # never die silently
                self.error("physics step failed: %r" % (e,))

    def _step(self, dt, now):
        a_v = 1.0 - math.exp(-dt / VEL_TAU_S)
        with self.lock:
            for d in self.drones.values():
                if d.enable_at is not None and now >= d.enable_at:
                    d.vs_on = True
                    d.enable_at = None
                if d.vs_on:
                    cvn, cve, cyaw, calt, cgp, _cgy = d.cmd
                    if d.swap:
                        cvn, cve = cve, cvn
                    if d.rot_deg:
                        r = math.radians(d.rot_deg)
                        cvn, cve = (cvn * math.cos(r) - cve * math.sin(r),
                                    cvn * math.sin(r) + cve * math.cos(r))
                    tvn, tve = cvn, cve
                    yaw_rate = max(-MAX_FC_YAW_DEG_S,
                                   min(MAX_FC_YAW_DEG_S, cyaw))
                    alt_t = d.alt if calt is None else max(0.0, calt)
                    d.gimbal_pitch = max(-90.0, min(60.0, cgp))
                else:
                    tvn = tve = 0.0
                    yaw_rate = 0.0
                    alt_t = d.alt
                d.vn += (tvn - d.vn) * a_v
                d.ve += (tve - d.ve) * a_v
                pvn, pve, until = d.push
                if now >= until:
                    pvn = pve = 0.0
                d.n += (d.vn + pvn) * dt
                d.e += (d.ve + pve) * dt
                d.vz = max(-MAX_CLIMB_MPS,
                           min(MAX_CLIMB_MPS, (alt_t - d.alt) / ALT_TAU_S))
                d.alt = max(0.0, d.alt + d.vz * dt)
                d.hdg = _wrap180(d.hdg + yaw_rate * dt)
                if now >= d.next_telem:
                    d.next_telem = now + 1.0 / TELEM_HZ
                    if now >= d.freeze_until:
                        d.telem = self._telem_bytes(d, now)
            self._truth(now)

    def _truth(self, now):
        ph = self.phases[-1]
        ds = list(self.drones.values())
        for i, a in enumerate(ds):
            for b in ds[i + 1:]:
                dn, de, da = a.n - b.n, a.e - b.e, a.alt - b.alt
                sep = math.sqrt(dn * dn + de * de + da * da)
                if sep < ph.min_sep[0]:
                    ph.min_sep = [sep, a.did, b.did]
        shapes = [("rect%d" % i, [(n0, e0), (n0, e1), (n1, e1), (n1, e0)])
                  for i, (n0, n1, e0, e1) in enumerate(self.watch_rects)]
        shapes += list(self.watch_polys)
        for d in ds:
            for name, poly in shapes:
                dist = _boundary_dist(d.n, d.e, poly)
                inside = _inside(d.n, d.e, poly)
                if inside and dist > ph.intrusions.get(d.did, 0.0):
                    ph.intrusions[d.did] = dist
                signed = -dist if inside else dist
                best = ph.closest.get(name)
                if best is None or signed < best[0]:
                    ph.closest[name] = [signed, d.did]
            if self.watch_fence and not _inside(d.n, d.e, self.watch_fence):
                if d.did not in ph.fence_out:
                    ph.fence_out.append(d.did)

    def _diag_loop(self):
        while self._running:
            time.sleep(1.0)
            with self.lock:
                msgs = [(did, "LINK:%d:%d:%d" % tuple(self.drones[did].link))
                        for did in self.brokers
                        if not self.drones[did].link_silent]
            for did, m in msgs:
                self.brokers[did].route(DIAG_TOPIC, m.encode())

    # ----------------------------------------------------------- control

    def _control_loop(self):
        while self._running:
            try:
                data, addr = self._ctl.recvfrom(65535)
            except ConnectionResetError:
                continue        # Windows: a previous reply's peer had gone
            except OSError:
                return
            try:
                req = json.loads(data.decode("utf-8"))
                reply = self._control(req)
            except Exception as e:
                reply = {"ok": False, "error": repr(e)}
            try:
                self._ctl.sendto(json.dumps(reply).encode("utf-8"), addr)
            except OSError:
                pass

    def _control(self, req):
        op = req.get("op")
        now = time.time()
        if op == "ping":
            return {"ok": True, "n": len(self.drones), "stub": BENCH_STUB}
        if op == "mark":
            self.mark(str(req.get("name", "phase")))
            return {"ok": True}
        if op == "stats":
            return dict(self.stats(), ok=True)
        if op == "state":
            return {"ok": True, "drones": self.state()}
        if op == "dump":
            self.dump()
            return {"ok": True}
        if op == "stop":
            if self.stop_cb is not None:
                self.stop_cb()
            return {"ok": True}
        if op == "slot_map":
            with self.lock:
                self.slot_map = {int(k): int(v)
                                 for k, v in (req.get("map") or {}).items()}
            return {"ok": True}
        if op == "watch":
            with self.lock:
                self.watch_rects = [tuple(r) for r in req.get("rects") or []]
                self.watch_polys = [
                    (str(name), [tuple(p) for p in poly])
                    for name, poly in (req.get("polys") or {}).items()]
                fence = req.get("fence")
                self.watch_fence = [tuple(p) for p in fence] if fence else None
            return {"ok": True}
        did = int(req.get("id", 0))
        if did not in self.drones:
            return {"ok": False, "error": "no drone %r" % did}
        d = self.drones[did]
        with self.lock:
            if op == "teleport":
                d.n = float(req.get("n", d.n))
                d.e = float(req.get("e", d.e))
                d.alt = float(req.get("alt", d.alt))
                d.vn = d.ve = 0.0
                d.next_telem = now      # fresh fix on the next step
            elif op == "push":
                d.push = (float(req.get("vn", 0.0)), float(req.get("ve", 0.0)),
                          now + float(req.get("s", 1.0)))
            elif op == "rotate":
                d.rot_deg = float(req.get("deg", 0.0))
            elif op == "swap":
                d.swap = bool(req.get("on", True))
            elif op == "nofix":
                d.nofix_until = now + float(req.get("s", 1.0))
                d.next_telem = now
            elif op == "freeze":
                d.freeze_until = now + float(req.get("s", 1.0))
            elif op == "garble":
                field = str(req.get("field", "lat"))
                if field not in FIELD_INDEX:
                    return {"ok": False, "error": "no field %r" % field}
                d.garble = (field, str(req.get("value", "NaN")),
                            now + float(req.get("s", 1.0)))
                d.next_telem = now
            elif op == "rc_outage":
                # The RC drops off the network for s seconds (power cycle,
                # cable pull): live sessions die, new connects are refused.
                broker = self.brokers.get(did)
                if broker is None:
                    return {"ok": False, "error": "drone %d has no broker" % did}
                broker.outage(float(req.get("s", 2.0)))
            elif op == "link":
                if "silent" in req:
                    d.link_silent = bool(req["silent"])
                if "sq" in req:
                    d.link = [int(req["sq"]), int(req.get("down", 70)),
                              int(req.get("up", 70))]
            else:
                return {"ok": False, "error": "unknown op %r" % op}
        return {"ok": True}


def _boundary_dist(n, e, poly):
    """Distance (m) from (n, e) to the nearest edge of a closed polygon."""
    best = float("inf")
    for i in range(len(poly)):
        an, ae = poly[i]
        bn, be = poly[(i + 1) % len(poly)]
        dn, de = bn - an, be - ae
        L2 = dn * dn + de * de
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((n - an) * dn +
                                                  (e - ae) * de) / L2))
        pn, pe = an + t * dn, ae + t * de
        best = min(best, math.hypot(n - pn, e - pe))
    return best


def _inside(n, e, poly):
    inside = False
    j = len(poly) - 1
    for i in range(len(poly)):
        ni, ei = poly[i]
        nj, ej = poly[j]
        if (ei > e) != (ej > e):
            cross_n = ni + (e - ei) * (nj - ni) / (ej - ei)
            if n < cross_n:
                inside = not inside
        j = i
    return inside


# ------------------------------------------------------------------ MQTT
# A minimal MQTT 3.1.1 broker: CONNECT, PUBLISH (QoS 0/1), SUBSCRIBE,
# UNSUBSCRIBE, PINGREQ, DISCONNECT. Enough for paho-mqtt as used by
# mqtt_command_sender.py, and it routes publishes to subscribers like
# Moquette does (the sender's own VS stream echoes back to it).

def _enc_len(n):
    out = bytearray()
    while True:
        b = n % 128
        n //= 128
        out.append(b | (0x80 if n else 0))
        if not n:
            return bytes(out)


def _pkt(first, body=b""):
    return bytes([first]) + _enc_len(len(body)) + body


def _mstr(s):
    b = s.encode("utf-8") if isinstance(s, str) else s
    return struct.pack("!H", len(b)) + b


class _Session(object):
    def __init__(self, broker, sock):
        self.broker = broker
        self.sock = sock
        self.subs = set()
        self.wlock = threading.Lock()
        self.alive = True

    def send(self, data):
        try:
            with self.wlock:
                self.sock.sendall(data)
        except OSError:
            self.alive = False

    def _read(self, n):
        buf = b""
        while len(buf) < n:
            chunk = self.sock.recv(n - len(buf))
            if not chunk:
                raise EOFError
            buf += chunk
        return buf

    def run(self):
        fleet = self.broker.fleet
        try:
            while self.alive:
                first = self._read(1)[0]
                length, mult = 0, 1
                for _ in range(4):
                    b = self._read(1)[0]
                    length += (b & 0x7F) * mult
                    if not b & 0x80:
                        break
                    mult *= 128
                body = self._read(length) if length else b""
                kind, flags = first >> 4, first & 0x0F
                if kind == 1:                                   # CONNECT
                    self.send(_pkt(0x20, b"\x00\x00"))
                elif kind == 3:                                 # PUBLISH
                    qos = (flags >> 1) & 3
                    tlen = struct.unpack("!H", body[:2])[0]
                    topic = body[2:2 + tlen].decode("utf-8", "replace")
                    pos = 2 + tlen
                    if qos:
                        pid = body[pos:pos + 2]
                        pos += 2
                    payload = body[pos:]
                    if qos == 1:
                        self.send(_pkt(0x40, pid))
                    elif qos == 2:
                        fleet.error("QoS 2 publish (the fleet never uses it)",
                                    self.broker.did)
                    self.broker.route(topic, payload)
                    # Moquette's intercept: every publish is a command.
                    fleet.handle_command(self.broker.did,
                                         payload.decode("utf-8", "replace"),
                                         "mqtt")
                elif kind == 8:                                 # SUBSCRIBE
                    pid, pos, granted = body[:2], 2, bytearray()
                    while pos < len(body):
                        tlen = struct.unpack("!H", body[pos:pos + 2])[0]
                        topic = body[pos + 2:pos + 2 + tlen].decode("utf-8")
                        qos = body[pos + 2 + tlen]
                        pos += 3 + tlen
                        self.subs.add(topic)
                        granted.append(min(qos, 1))
                    self.send(_pkt(0x90, pid + bytes(granted)))
                elif kind == 10:                                # UNSUBSCRIBE
                    pid, pos = body[:2], 2
                    while pos < len(body):
                        tlen = struct.unpack("!H", body[pos:pos + 2])[0]
                        self.subs.discard(
                            body[pos + 2:pos + 2 + tlen].decode("utf-8"))
                        pos += 2 + tlen
                    self.send(_pkt(0xB0, pid))
                elif kind == 12:                                # PINGREQ
                    self.send(_pkt(0xD0))
                elif kind == 14:                                # DISCONNECT
                    break
                elif kind == 4:                                 # PUBACK
                    pass
                else:
                    fleet.error("unexpected MQTT packet type %d" % kind,
                                self.broker.did)
        except (EOFError, OSError, IndexError, struct.error):
            pass
        finally:
            self.alive = False
            self.broker.drop(self)
            try:
                self.sock.close()
            except OSError:
                pass


class _Broker(object):
    def __init__(self, fleet, did, ip, port=BROKER_PORT):
        self.fleet = fleet
        self.did = did
        self.ip = ip
        self.sessions = []
        self.lock = threading.Lock()
        self.port = port
        self.outage_until = 0.0
        # Usually NOT 1883: a local broker service (Mosquitto on the bench
        # PC) holds 0.0.0.0:1883 under another account, and Windows refuses
        # that port to everyone else. bench/sitl_run.py --mqtt-port redirects
        # the controller's connections to <ip>:1883 onto this port instead.
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.bind((ip, port))            # raises if taken: caller handles
        self.sock.listen(8)
        threading.Thread(target=self._accept, daemon=True,
                         name="BenchBroker%d" % did).start()

    def outage(self, seconds):
        with self.lock:
            self.outage_until = time.time() + seconds
            dead, self.sessions = self.sessions, []
        for s in dead:
            s.alive = False
            try:
                s.sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                s.sock.close()
            except OSError:
                pass

    def _accept(self):
        while True:
            try:
                conn, _ = self.sock.accept()
            except OSError:
                return
            if time.time() < self.outage_until:
                conn.close()                # the RC is "off": refuse
                continue
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            s = _Session(self, conn)
            with self.lock:
                self.sessions.append(s)
            threading.Thread(target=s.run, daemon=True,
                             name="BenchMqtt%d" % self.did).start()

    def drop(self, s):
        with self.lock:
            if s in self.sessions:
                self.sessions.remove(s)

    def route(self, topic, payload):
        pkt = _pkt(0x30, _mstr(topic) + payload)
        with self.lock:
            targets = [s for s in self.sessions
                       if s.alive and (topic in s.subs or "#" in s.subs)]
        for s in targets:
            s.send(pkt)


# ------------------------------------------------------- the wrapper API

_fleet = None


def configure(cfg):
    """Create the simulated fleet. Called once by bench/sitl_run.py."""
    global _fleet
    if _fleet is not None:
        raise RuntimeError("fake ds_wrapper already configured")
    _fleet = Fleet(cfg)
    print("[bench] fake ds_wrapper: %d simulated aircraft%s (no hardware is "
          "touched)" % (len(_fleet.drones),
                        ", RC brokers on " + ", ".join(
                            sorted(b.ip for b in _fleet.brokers.values()))
                        if _fleet.brokers else ""), flush=True)
    return _fleet


def fleet():
    return _fleet


def _need_fleet():
    if _fleet is None:
        raise RuntimeError("fake ds_wrapper: no simulated fleet configured "
                           "(the bench imports controller modules through it "
                           "for unit checks only)")
    return _fleet


def _check_slot(n):
    if not isinstance(n, int) or isinstance(n, bool):
        raise TypeError("DroneNumber must be an int, got %r" % (n,))
    if n < 1 or n > MAX_SLOTS:
        raise ValueError("DroneNumber must be 1..%d, got %d" % (MAX_SLOTS, n))


def isHWDecoderEnabled():
    return _need_fleet().hw


def sendWayPointData(data, DroneNumber):
    f = _need_fleet()
    _check_slot(DroneNumber)
    if isinstance(data, bytes):
        data = data.decode("utf-8")
    if not isinstance(data, str):
        raise TypeError("data must be a str, got %r" % (type(data),))
    if not data:
        return 0
    if f.server_latency > 0:
        time.sleep(f.server_latency)
    f.server_send(DroneNumber, data)
    return 1


def getImageAndTelemetryData(DroneNumber):
    f = _need_fleet()
    _check_slot(DroneNumber)
    if f.fetch_latency > 0:
        time.sleep(f.fetch_latency)
    return f.fetch(DroneNumber)


def getEncodedImageData(data, DroneNumber):
    raise RuntimeError("getEncodedImageData is not used by the flight path "
                       "and is not simulated")
