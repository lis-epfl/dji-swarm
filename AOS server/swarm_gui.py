"""
LIS_Swarm browser GUI server
============================
Serves a satellite map (default view: EPFL Lausanne) showing every drone in the
swarm with its live position + heading, a complete graph of inter-drone lines
with the distance between each pair labelled in metres, and a per-drone status
panel. Up to 10 drones; works fine with 1, 2, or any number.

DATA SOURCE
-----------
This server NEVER imports or touches ds_wrapper. It only LISTENS on a local UDP
port for telemetry pushed by the running flight controller
(joystick_controller.py / swarm_flocking.py), which embed
swarm_telemetry_feed.TelemetryFeedPublisher and publish by default.

That separation means you run this in its own terminal, with no elevation and
on any Python >= 3.7 (it does not need the cp37 wrapper):

    python swarm_gui.py
    # then open http://127.0.0.1:8000 in a browser

To view from a tablet/phone on the same network, bind all interfaces:
    python swarm_gui.py --http-host 0.0.0.0
    # then browse to http://<this-PC-ip>:8000

The map tiles are fetched from the internet, so the GUI PC needs connectivity;
no API key is required. The layer control offers Esri World Imagery (the
default) plus swisstopo basemaps — SWISSIMAGE, the cadastral webmap (ground-true
building and parcel outlines) and the LiDAR relief (every building and tree at
its TRUE position, also as an overlay: satellite tiles lean tall buildings off
their footprints). The swisstopo layers cover Switzerland/Liechtenstein only.

The map's "Pick building" tool resolves a click to a real building outline via
/footprint (see building_footprint.py: the cadastral survey first, OSM as the
fallback) and stores it as a polygon obstacle; one edge of that outline can then
be kept as a PLANAR inspection wall, which is what gives clip_replay.py
--set-plane-from-facade a wall azimuth that is not snapped to a compass axis.

SHAPES: this server is the ONLY writer of shapes.json (shapes_sync.py). Every
map edit is saved here and the controller is told to reload; the controller's
5 Hz feed carries only the sha of what it loaded, which ControllerSync compares
(a chip shows any disagreement, and Start carries the sha the page rendered).

AUTOMATIC OBSTACLE MAP (automap.py, routes /automap/*): building obstacles from
the Swiss cadastral survey + swisstopo LiDAR, prepared in the background, built
on a button press as a draft the pilot verifies, then confirmed in one save.
Its numpy/OpenCV work runs in auto_obstacles.py SUBPROCESSES, so this server's
own imports stay stdlib-only. Why those data sources: OBSTACLE_DATA_SOURCES.md.
"""

import argparse
import json
import os
import socket
import threading
import time
import urllib.parse
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# Shared shapes validation + shapes.json persistence (olfati_saber.py is pure
# stdlib, no ds_wrapper — safe to import here). The GUI keeps its own store so
# obstacles/geofence can be drawn, saved, and shown with NO controller running.
from olfati_saber import (
    DEFAULT_ELLIPSE_CAP,
    DEFAULT_ELLIPSE_MAX_EXCESS_M,
    DEFAULT_SHAPES_FILE,
    ShapesError,
    avoidance_ellipse,
    ellipse_ring_latlon,
)
# shapes.json has ONE writer: this server. Every edit is a ShapesWriter
# transaction (validated, saved atomically, identified by the sha of the file
# bytes); the controller only reads the file, when a {"action":
# "reload_shapes"} hint arrives and again at every swarming Start. The 5 Hz
# feed carries the controller's shapes_sha instead of the lists themselves,
# and ControllerSync below compares the two. See shapes_sync.py.
from shapes_sync import ShapesConflict, ShapesLocked, ShapesWriter

# Click-a-building footprint lookup (OSM Overpass + an on-disk cache). Pure
# stdlib like the rest of this server's imports — see building_footprint.py for
# why OSM rather than a swisstopo layer.
from building_footprint import (
    DEFAULT_CACHE_FILE,
    DEFAULT_RADIUS_M,
    CadastreFootprints,
    FootprintCache,
)
# Automatic building-obstacle map: data access is stdlib (swiss_geodata), the
# numpy/OpenCV processing runs in auto_obstacles.py subprocesses that
# automap.AutoMapService launches - so this server's import chain stays
# stdlib-only and a native crash there cannot take the Stop button with it.
import swiss_geodata
from automap import AutoMapService

# Demostitch offset bounds shared with the controller (heading_demostitch.py
# is pure stdlib, no ds_wrapper — safe to import here too).
from heading_demostitch import OFFSET_MIN_DEG, OFFSET_MAX_DEG

# Vertical-plane gain bounds, shared with the controller the same way (
# swarm_plane.py is pure stdlib too) so the GUI and the CLI cannot drift apart.
from swarm_plane import PLANE_GAIN_MIN, PLANE_GAIN_MAX


STATIC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "gui")

_CONTENT_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".js": "application/javascript; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".json": "application/json; charset=utf-8",
    ".svg": "image/svg+xml",
    ".png": "image/png",
    ".ico": "image/x-icon",
}


class SwarmState:
    """Thread-safe store of the latest telemetry received over UDP."""

    def __init__(self):
        self._lock = threading.Lock()
        self._drones = {}        # id(str) -> {"telem", "send_hz", "recv_hz", "rx"}
        self._meta = {}          # swarm-level fields, e.g. {"d_ref_m": 5.0}
        self._last_packet = 0.0

    def update(self, payload):
        now = time.time()
        with self._lock:
            self._last_packet = now
            if "meta" in payload:
                self._meta = payload.get("meta") or {}
            for did, d in payload.get("drones", {}).items():
                # Accept both the rich {"telem":..., "send_hz":...} form and a
                # bare telemetry dict (older/simpler publishers).
                if isinstance(d, dict) and "telem" in d:
                    telem, send_hz, recv_hz = d.get("telem") or {}, d.get("send_hz"), d.get("recv_hz")
                else:
                    telem, send_hz, recv_hz = (d or {}), None, None
                self._drones[str(did)] = {
                    "telem": telem, "send_hz": send_hz, "recv_hz": recv_hz, "rx": now}

    def snapshot(self):
        now = time.time()
        with self._lock:
            drones = {
                did: {"telem": rec["telem"], "send_hz": rec["send_hz"],
                      "recv_hz": rec["recv_hz"], "age": round(now - rec["rx"], 2)}
                for did, rec in self._drones.items()
            }
            feed_age = round(now - self._last_packet, 2) if self._last_packet else None
            return {"server_time": now, "feed_age": feed_age,
                    "meta": dict(self._meta), "drones": drones}


class ControllerSync:
    """Is the running controller flying the shapes this GUI shows?

    The writer calls hint() after every save (and after adopting an external
    change); udp_listener calls on_feed() for every telemetry datagram, which
    compares the controller's published shapes_sha with ours and re-sends the
    hint at most once a second while they differ — so a lost UDP hint costs a
    second, not a flight. state() is what /telemetry reports to the browser:

      none        no controller feed (or a joystick_controller, which has no
                  shapes at all)
      synced      same sha
      syncing     different sha for < SYNC_GRACE_S (a reload in flight)
      out_of_sync different sha for longer — the controller is NOT flying
                  what the map shows; its Start check refuses to arm
      error       the controller's copy of shapes.json is corrupt/unreadable
      other_file  the controller reads a different shapes file
      old         a controller that predates shape sync (it still echoes the
                  full obstacle lists and never reloads) — restart it
    """

    SYNC_GRACE_S = 3.0
    HINT_EVERY_S = 1.0

    def __init__(self, writer, cmd_sock, cmd_addr):
        self.writer = writer
        self.cmd_sock = cmd_sock
        self.cmd_addr = cmd_addr
        self._lock = threading.Lock()
        self._last_hint = 0.0
        self._mismatch_since = None
        self._state = {"state": "none"}

    def hint(self, snap=None):
        snap = snap or self.writer.snapshot()
        self._last_hint = time.time()
        if self.cmd_sock is None:
            return
        try:
            self.cmd_sock.sendto(json.dumps(
                {"action": "reload_shapes", "sha": snap.sha}).encode("utf-8"),
                self.cmd_addr)
        except Exception:
            pass        # controller not up yet; the feed comparison retries

    def on_feed(self, meta):
        if not isinstance(meta, dict) or not meta:
            return                      # joystick_controller: no shapes
        mine = self.writer.snapshot().sha
        now = time.time()
        with self._lock:
            if "shapes_sha" not in meta:
                self._state = ({"state": "old"} if "obstacles" in meta
                               else {"state": "none"})
                return
            theirs = meta.get("shapes_sha")
            path = meta.get("shapes_path")
            if path and os.path.normcase(os.path.abspath(path)) != \
                    os.path.normcase(self.writer.path):
                self._state = {"state": "other_file", "path": path}
                return
            if meta.get("shapes_error"):
                self._state = {"state": "error",
                               "error": str(meta["shapes_error"])}
            elif theirs == mine:
                self._mismatch_since = None
                self._state = {"state": "synced", "sha": mine}
                return
            else:
                if self._mismatch_since is None:
                    self._mismatch_since = now
                late = now - self._mismatch_since > self.SYNC_GRACE_S
                self._state = {"state": "out_of_sync" if late else "syncing",
                               "sha": mine, "controller_sha": theirs}
            resend = now - self._last_hint >= self.HINT_EVERY_S
        if resend:
            self.hint()

    def state(self, feed_age):
        with self._lock:
            st = dict(self._state)
        # A controller that stopped publishing is not "in sync" any more.
        if feed_age is None or feed_age > 5.0:
            return {"state": "none"}
        return st


def udp_listener(state, host, port, sync=None, automap=None):
    """Receive telemetry datagrams from the flight controller forever."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((host, port))
    print(f"  UDP telemetry listener on {host}:{port}")
    while True:
        try:
            data, _ = sock.recvfrom(65535)
            payload = json.loads(data.decode("utf-8"))
            state.update(payload)
            if sync is not None and "meta" in payload:
                sync.on_feed(payload.get("meta"))
            if automap is not None:
                automap.note_telemetry()   # first fixes -> prepare there
        except Exception:
            continue  # ignore malformed packets, keep listening


def _shape_edit(writer, action, msg):
    """Apply one map edit as a ShapesWriter transaction. Returns the reply
    dict; raises ValueError / KeyError / ShapesConflict / OSError, which the
    handler maps to 400 / 404 / 409 / 500. The writer's on_change hook sends
    the controller its reload hint, so nothing is forwarded from here."""
    base = msg.get("base_sha")         # optional optimistic-concurrency check
    if action == "add_obstacle":
        new_id = writer.add_obstacle(msg.get("lat1"), msg.get("lon1"),
                                     msg.get("lat2"), msg.get("lon2"),
                                     msg.get("label"), msg.get("source"),
                                     msg.get("meta"), base_sha=base)
        return {"id": new_id}
    if action == "add_building":
        # A real footprint picked off the map (building_footprint.py). Stored
        # as a polygon obstacle that ALSO carries its bounding box, so a
        # process on an older shapes.json revision still reads a valid — and
        # conservative — rectangle (olfati_saber.py compatibility contract).
        new_id = writer.add_building(msg.get("vertices"), msg.get("label"),
                                     msg.get("source"), msg.get("meta"),
                                     base_sha=base)
        return {"id": new_id}
    if action == "add_facade":
        ob_id = msg.get("obstacle_id")
        try:
            ob_id = int(ob_id) if ob_id is not None else None
        except (TypeError, ValueError):
            ob_id = None
        new_id = writer.add_facade(msg.get("p1"), msg.get("p2"), ob_id,
                                   msg.get("label"), msg.get("source"),
                                   base_sha=base)
        return {"id": new_id}
    if action == "delete_facade":
        writer.delete_facade(int(msg.get("id")), base_sha=base)
        return {}
    if action == "clear_facades":
        writer.clear_facades(base_sha=base)
        return {}
    if action == "delete_obstacle":
        return {"n": writer.delete_obstacles([int(msg.get("id"))],
                                             base_sha=base)}
    if action == "delete_obstacles":
        ids = [int(x) for x in (msg.get("ids") or [])]
        return {"n": writer.delete_obstacles(ids, base_sha=base)}
    if action == "clear_obstacles":
        origin = msg.get("origin") or None       # None | "auto" | "manual"
        return {"n": writer.clear_obstacles(origin, base_sha=base)}
    if action == "set_geofence":
        writer.set_geofence(msg.get("vertices"), base_sha=base)
        return {}
    if action == "clear_geofence":
        writer.clear_geofence(base_sha=base)
        return {}
    raise ValueError("bad action")


SHAPE_EDIT_ACTIONS = frozenset((
    "add_obstacle", "add_building", "add_facade", "delete_facade",
    "clear_facades", "delete_obstacle", "delete_obstacles", "clear_obstacles",
    "set_geofence", "clear_geofence"))


def _ellipse_overlay(obstacles, state):
    """{"ellipses": {id: [[lat, lon], ...]}, "ellipse_params": {...}}: the
    outline of every obstacle the controller avoids as its ellipse rather
    than its footprint (olfati_saber.avoidance_ellipse — the same code, so
    the map shows exactly what is avoided). Settings come from the running
    controller's feed (meta.obstacle_params); with no controller, the
    defaults. The page re-fetches /shapes when the feed's settings differ
    from the ones reported here."""
    params = ((state.snapshot().get("meta") or {}).get("obstacle_params")
              or {}) if state is not None else {}
    if "ellipse_max_excess_m" in params:
        cap = params.get("ellipse_cap", DEFAULT_ELLIPSE_CAP)
        excess = params["ellipse_max_excess_m"]
        source = "controller"
    else:
        cap, excess, source = (DEFAULT_ELLIPSE_CAP,
                               DEFAULT_ELLIPSE_MAX_EXCESS_M, "default")
    rings = {}
    for ob in obstacles or ():
        try:
            ell = avoidance_ellipse(ob, cap, excess)
        except (KeyError, TypeError, ValueError, ZeroDivisionError):
            ell = None
        if ell is not None:
            rings[str(ob.get("id"))] = ellipse_ring_latlon(ell)
    return {"ellipses": rings,
            "ellipse_params": {"cap": cap, "max_excess_m": excess,
                               "source": source}}


def make_handler(state, cmd_sock=None, cmd_addr=None, writer=None,
                 sync=None, footprints=None, extra=None):
    """`extra` = the auto-obstacle-map routes (automap.AutoMapService), or
    None when that feature is unavailable."""

    class Handler(BaseHTTPRequestHandler):
        def _send(self, code, body, ctype):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionAbortedError):
                pass

        def _json(self, code, obj):
            self._send(code, json.dumps(obj).encode("utf-8"),
                       "application/json")

        def _query(self):
            return urllib.parse.parse_qs(
                self.path.split("?", 1)[1] if "?" in self.path else "")

        def do_GET(self):
            path = self.path.split("?", 1)[0]

            if path == "/telemetry":
                snap = state.snapshot()
                q = self._query()
                if writer is not None:
                    cur = writer.snapshot()
                    snap["shapes_sha"] = cur.sha
                    snap["shapes_notice"] = cur.notice
                    snap["shapes_sync"] = (sync.state(snap.get("feed_age"))
                                           if sync else {"state": "none"})
                    # The current page fetches geometry from /shapes only when
                    # the sha changes (?v=2). A tab still running the OLD page
                    # gets the lists inline as before, so it keeps showing
                    # obstacles across a GUI restart.
                    if q.get("v", ["1"])[0] != "2":
                        snap["shapes"] = {"obstacles": cur.obstacles,
                                          "facades": cur.facades,
                                          "geofence": cur.geofence}
                if extra is not None:
                    snap["automap"] = extra.status()
                self._json(200, snap)
                return

            if path == "/shapes":
                # Full geometry, fetched by the page only when shapes_sha
                # changes. refresh() first adopts any external edit of the
                # file, so the map never shows something the disk no longer
                # holds.
                if writer is None:
                    self._json(503, {"ok": False, "error": "no shapes store"})
                    return
                try:
                    cur = writer.refresh()
                except ShapesError as e:
                    self._json(500, {"ok": False,
                                     "error": "shapes.json on disk is "
                                              "corrupt: %s" % e})
                    return
                out = cur.as_json()
                out["ok"] = True
                out.update(_ellipse_overlay(cur.obstacles, state))
                self._json(200, out)
                return

            if path == "/footprint":
                # Building lookup for the map's "Pick building" tool. Proxied
                # here rather than fetched by the browser so the result can be
                # cached to disk — a site surveyed at the office then answers
                # in the field with no connectivity. Blocking network I/O is
                # safe: this is a ThreadingHTTPServer, so /telemetry keeps
                # being served while the lookup is slow or down.
                if footprints is None:      # --offline / --no-footprint-lookup
                    self._json(200, {"ok": False,
                                     "error": "building lookup is disabled "
                                              "(--offline)"})
                    return
                q = self._query()
                res = footprints.lookup(
                    q.get("lat", [None])[0], q.get("lon", [None])[0],
                    radius_m=q.get("radius", [DEFAULT_RADIUS_M])[0],
                    refresh=q.get("refresh", ["0"])[0] not in ("0", "",
                                                               "false"))
                if res.get("ok") and extra is not None:
                    extra.enrich_footprint(res)   # LiDAR height, if prepared
                if res.get("ok") and writer is not None:
                    covered = _covering_obstacle(writer.snapshot().obstacles,
                                                 res.get("vertices"))
                    if covered is not None:
                        res["covered_by"] = covered
                # Failures ride on a 200 with ok:false so the GUI can show the
                # reason instead of a bare network error.
                self._json(200, res)
                return

            if extra is not None and extra.handles_get(path):
                try:
                    code, obj = extra.get(path, self._query())
                except Exception as e:            # never kill the server
                    code, obj = 500, {"ok": False, "error": repr(e)}
                self._json(code, obj)
                return

            if path in ("/", ""):
                path = "/index.html"

            # Resolve + sandbox to STATIC_DIR (no path traversal).
            rel = os.path.normpath(path.lstrip("/\\"))
            full = os.path.join(STATIC_DIR, rel)
            if not os.path.abspath(full).startswith(os.path.abspath(STATIC_DIR)):
                self._send(403, b"forbidden", "text/plain")
                return
            if not os.path.isfile(full):
                self._send(404, b"not found", "text/plain")
                return

            ctype = _CONTENT_TYPES.get(os.path.splitext(full)[1].lower(),
                                       "application/octet-stream")
            with open(full, "rb") as f:
                self._send(200, f.read(), ctype)

        def do_POST(self):
            # Swarm controls (Start/Stop buttons, gimbal pitch slider, heading
            # mode + point-inwards toggles, clip recording) are forwarded to
            # the flight controller (swarm_flocking.py) as a local UDP
            # datagram on the command port. Map edits are applied HERE, to
            # shapes.json (this server is its only writer); the controller is
            # then told to reload. This server never touches ds_wrapper.
            path = self.path.split("?", 1)[0]
            try:
                length = int(self.headers.get("Content-Length") or 0)
                body = self.rfile.read(length) if length else b""
                msg = json.loads(body.decode("utf-8")) if body else {}
                if not isinstance(msg, dict):
                    raise ValueError("not an object")
            except Exception:
                self._json(400, {"ok": False, "error": "bad json"})
                return

            if extra is not None and extra.handles_post(path):
                try:
                    code, obj = extra.post(path, msg)
                except Exception as e:            # never kill the server
                    code, obj = 500, {"ok": False, "error": repr(e)}
                self._json(code, obj)
                return
            if path != "/command":
                self._send(404, b"not found", "text/plain")
                return
            action = (msg.get("action") or "").lower()

            if action in SHAPE_EDIT_ACTIONS:
                if writer is None:
                    self._json(503, {"ok": False, "error": "no shapes store"})
                    return
                try:
                    reply = _shape_edit(writer, action, msg)
                except ShapesConflict as e:
                    self._json(409, {"ok": False, "sha": e.current_sha,
                                     "error": "the map changed meanwhile — "
                                              "it has been refreshed, try "
                                              "again"})
                    return
                except KeyError:
                    self._json(404, {"ok": False, "error": "no such shape"})
                    return
                except (TypeError, ValueError) as e:
                    self._json(400, {"ok": False,
                                     "error": str(e) or "bad value"})
                    return
                except ShapesError as e:
                    self._json(500, {"ok": False, "error":
                                     "shapes.json on disk is corrupt: %s" % e})
                    return
                except OSError as e:
                    self._json(500, {"ok": False,
                                     "error": "could not save shapes.json: "
                                              "%s" % e})
                    return
                reply["ok"] = True
                reply["sha"] = writer.snapshot().sha
                self._json(200, reply)
                return

            if action == "start":
                # Arm only if the controller will fly what the operator SEES.
                # The page sends the sha of the shapes it rendered; if the
                # store moved on (another tab, an external edit) the map is
                # stale — refuse, let the page refresh, press again. The
                # controller repeats this check against the file itself.
                out = {"action": "start"}
                if writer is not None and "shapes_sha" in msg:
                    try:
                        cur = writer.refresh()
                    except ShapesError as e:
                        self._json(409, {"ok": False, "error":
                                         "shapes.json is corrupt: %s" % e})
                        return
                    if msg.get("shapes_sha") != cur.sha:
                        self._json(409, {"ok": False, "sha": cur.sha,
                                         "error": "the obstacle map changed "
                                                  "— it has been refreshed; "
                                                  "check it and press Start "
                                                  "again"})
                        return
                    out["shapes_sha"] = cur.sha
                st = sync.state(state.snapshot().get("feed_age")) if sync else {}
                if st.get("state") == "old":
                    self._json(409, {"ok": False, "error":
                                     "the running controller predates "
                                     "obstacle-map sync (it cannot reload "
                                     "shapes.json) — restart "
                                     "swarm_flocking.py"})
                    return
                if extra is not None:
                    why = extra.start_blocker()
                    if why:
                        self._json(409, {"ok": False, "error": why})
                        return
            elif action in ("stop", "toggle"):
                out = {"action": action}
            elif action == "gimbal":
                # Gimbal pitch slider: forward the numeric target (deg). The
                # controller clamps it to the drone's tilt range.
                try:
                    out = {"action": "gimbal", "value": float(msg.get("value"))}
                except (TypeError, ValueError):
                    self._json(400, {"ok": False, "error": "bad value"})
                    return
            elif action == "heading":
                # Heading-mode selector (manual | convexhull | demostitch).
                value = (str(msg.get("value") or "")).lower()
                if value not in ("manual", "convexhull", "demostitch"):
                    self._json(400, {"ok": False, "error": "bad value"})
                    return
                out = {"action": "heading", "value": value}
            elif action == "point_inwards":
                # Convex-hull facing toggle: boundary drones face the centroid.
                out = {"action": "point_inwards", "value": bool(msg.get("value"))}
            elif action == "stitch_offset":
                # Demostitch per-rank fan offset (deg), from the GUI's number
                # input; bounds shared with the controller's CLI validation.
                try:
                    v = float(msg.get("value"))
                except (TypeError, ValueError):
                    self._json(400, {"ok": False, "error": "bad value"})
                    return
                if not (OFFSET_MIN_DEG <= v <= OFFSET_MAX_DEG):
                    self._json(400, {"ok": False, "error": "out of range"})
                    return
                out = {"action": "stitch_offset", "value": v}
            elif action == "plane":
                # Vertical-plane ("wall") toggle. Forwarded as a request only —
                # the controller owns the transition and refuses (clearing the
                # flag back) if the drones' altitudes disagree too much.
                out = {"action": "plane", "value": bool(msg.get("value"))}
            elif action == "plane_gain":
                # Restoring pull onto the plane (m/s per m of offset); bounds
                # shared with the controller's CLI validation.
                try:
                    v = float(msg.get("value"))
                except (TypeError, ValueError):
                    self._json(400, {"ok": False, "error": "bad value"})
                    return
                if not (PLANE_GAIN_MIN <= v <= PLANE_GAIN_MAX):
                    self._json(400, {"ok": False, "error": "out of range"})
                    return
                out = {"action": "plane_gain", "value": v}
            elif action == "rotation_check":
                # Open-loop actuation probe: forwarded as a plain request; the
                # controller runs it only while swarming is held and reports
                # progress/results back via meta.rotation_check.
                out = {"action": "rotation_check"}
            elif action in ("record_start", "record_stop"):
                # Clip recording (video + the flight data for the window).
                # Zero-arg on purpose: the duration cap lives on the
                # controller's CLI, so there is nothing to validate and this
                # server stays free of a clip_recorder import — that module
                # needs cv2, and the GUI must keep running unprivileged on any
                # plain Python >= 3.7.
                out = {"action": action}
            else:
                self._json(400, {"ok": False, "error": "bad action"})
                return
            if cmd_sock is not None:
                try:
                    cmd_sock.sendto(json.dumps(out).encode("utf-8"), cmd_addr)
                except Exception:
                    pass  # controller not up yet; button is best-effort
            self._json(200, {"ok": True})

        def log_message(self, *args):
            pass  # quiet; telemetry polling would otherwise spam the console

    return Handler


def _covering_obstacle(obstacles, ring):
    """The id of an existing obstacle that already covers a picked footprint
    (at least 80 % of its wall vertices lie inside it), or None. Lets "Pick
    building" on a building that is already part of an auto-map block keep a
    FACADE against it without stacking a duplicate obstacle on top — two
    overlapping obstacles would double the repulsion near their shared walls.
    Vertices, not the centroid: a concave building's centroid can lie outside
    it, and an auto block is buffered, so the wall line sits inside it."""
    if not ring or len(ring) < 3:
        return None
    try:
        pts = [(float(v[0]), float(v[1])) for v in ring]
    except (TypeError, ValueError, IndexError):
        return None
    from olfati_saber import obstacles_near, point_in_polygon, polygon_to_ne
    lats = [p[0] for p in pts]
    lons = [p[1] for p in pts]
    for ob in obstacles_near(obstacles, min(lats), max(lats), min(lons),
                             max(lons), 0.0):
        hits = 0
        for la, lo in pts:
            if ob.get("kind") == "poly" and ob.get("vertices"):
                inside = point_in_polygon(0.0, 0.0,
                                          polygon_to_ne(ob["vertices"], la, lo))
            else:
                inside = (ob["lat_min"] <= la <= ob["lat_max"]
                          and ob["lon_min"] <= lo <= ob["lon_max"])
            hits += inside
        if hits >= 0.8 * len(pts):
            return ob["id"]
    return None


def main():
    ap = argparse.ArgumentParser(description="LIS_Swarm browser GUI server")
    ap.add_argument("--http-host", default="127.0.0.1",
                    help="HTTP bind address (use 0.0.0.0 to expose on the LAN)")
    ap.add_argument("--http-port", type=int, default=8000, help="HTTP port")
    ap.add_argument("--udp-host", default="127.0.0.1",
                    help="UDP telemetry bind address (match the controller's --gui-host)")
    ap.add_argument("--udp-port", type=int, default=5099,
                    help="UDP telemetry port (match the controller's --gui-port)")
    ap.add_argument("--cmd-host", default="127.0.0.1",
                    help="Host to send Start/Stop commands to (the controller; "
                         "default 127.0.0.1 — it runs on this same PC)")
    ap.add_argument("--cmd-port", type=int, default=5098,
                    help="UDP port the controller listens on for Start/Stop "
                         "commands (match swarm_flocking.py --cmd-port)")
    ap.add_argument("--shapes-file", default=DEFAULT_SHAPES_FILE,
                    metavar="PATH",
                    help="JSON file the drawn obstacles/geofence persist to "
                         f"(default {DEFAULT_SHAPES_FILE}; relative paths "
                         "resolve against this script's directory — keep it "
                         "matching swarm_flocking.py --shapes-file). This "
                         "server is the file's only writer; a second GUI on "
                         "the same file refuses to start.")
    ap.add_argument("--footprint-cache", default=DEFAULT_CACHE_FILE,
                    metavar="PATH",
                    help="JSON file the picked building footprints are cached "
                         f"to (default {DEFAULT_CACHE_FILE}; relative paths "
                         "resolve against this script's directory). Lets a "
                         "building picked once be re-picked offline.")
    ap.add_argument("--offline", action="store_true",
                    help="No outbound geodata requests at all (swisstopo "
                         "LiDAR/terrain, cadastral survey, OpenStreetMap): "
                         "the automatic obstacle map and Pick building use "
                         "only what is already cached in --geodata-cache / "
                         "--footprint-cache — prepare the site at the office. "
                         "Map tiles are fetched by the browser and are "
                         "unaffected.")
    ap.add_argument("--no-footprint-lookup", action="store_true",
                    help="Older name for --offline (it used to disable only "
                         "Pick building's OSM queries; every outbound geodata "
                         "query is covered now).")
    ap.add_argument("--geodata-cache", default=swiss_geodata.DEFAULT_CACHE_DIR,
                    metavar="DIR",
                    help="Folder for downloaded LiDAR/terrain tiles, cadastral "
                         "footprints and prepared site indexes (default "
                         "geodata_cache/ next to this script; ~15 MB per km², "
                         "capped at 2 GB).")
    ap.add_argument("--geodata-contact", default="", metavar="TEXT",
                    help="Optional contact (e.g. an e-mail) appended to the "
                         "User-Agent of geodata requests, as swisstopo's "
                         "fair-use notes invite. Empty by default.")
    ap.add_argument("--open", action="store_true",
                    help="Open the GUI in the default browser on startup")
    args = ap.parse_args()

    if not os.path.isfile(os.path.join(STATIC_DIR, "index.html")):
        ap.error(f"missing GUI assets: {os.path.join(STATIC_DIR, 'index.html')}")

    state = SwarmState()

    shapes_path = args.shapes_file
    if not os.path.isabs(shapes_path):
        shapes_path = os.path.join(
            os.path.dirname(os.path.abspath(__file__)), shapes_path)
    try:
        writer = ShapesWriter(shapes_path,
                              owner_info="swarm_gui.py port %d" % args.http_port)
    except ShapesLocked as e:
        # Two GUIs on one file would each keep their own copy and silently
        # lose each other's edits — and Windows lets both bind the same HTTP
        # port without complaint. (dji-flocking.ps1 always starts one.)
        print("swarm_gui.py: %s" % e)
        print("  A GUI is already running for this shapes file — use that "
              "one (http://127.0.0.1:%d), or stop it first." % args.http_port)
        raise SystemExit(2)
    loaded = writer.snapshot()
    n_auto = sum(1 for o in loaded.obstacles if o.get("origin") == "auto")
    print(f"  Shapes: {len(loaded.obstacles)} obstacle(s)"
          f"{f' ({n_auto} from the auto map)' if n_auto else ''}, "
          f"{len(loaded.facades)} facade(s), "
          f"geofence {'set' if loaded.geofence else 'none'} ({shapes_path})")
    if loaded.notice:
        print(f"  NOTE: {loaded.notice}")

    offline = bool(args.offline or args.no_footprint_lookup)
    here = os.path.dirname(os.path.abspath(__file__))
    geodata_dir = args.geodata_cache
    if not os.path.isabs(geodata_dir):
        geodata_dir = os.path.join(here, geodata_dir)
    geodata = swiss_geodata.GeoData(cache_dir=geodata_dir, offline=offline,
                                    contact=args.geodata_contact)

    # Footprints picked off the map are cached beside shapes.json so a site
    # surveyed with connectivity still answers in the field without it.
    # Cadastral survey first (true ground walls + EGID), OSM as the fallback.
    cache_path = args.footprint_cache
    if not os.path.isabs(cache_path):
        cache_path = os.path.join(here, cache_path)
    footprints = CadastreFootprints(FootprintCache(cache_path), geodata,
                                    offline=offline)

    # Outbound UDP socket for forwarding button presses (and shapes reload
    # hints) to the controller (swarm_flocking.py). Co-located on this PC, so
    # the default target is 127.0.0.1:5098.
    cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    cmd_addr = (args.cmd_host, args.cmd_port)
    sync = ControllerSync(writer, cmd_sock, cmd_addr)

    # The automatic obstacle map (background preparation, Build -> draft ->
    # Confirm, Edit buildings, Snap to LiDAR).
    automap = AutoMapService(writer, state, cache_dir=geodata_dir,
                             offline=offline, contact=args.geodata_contact)

    def on_shapes_change(snap):
        sync.hint(snap)               # the controller reloads
        automap.note_shapes(snap)     # a new geofence -> prepare it
    writer.on_change = on_shapes_change

    t = threading.Thread(target=udp_listener,
                         args=(state, args.udp_host, args.udp_port, sync,
                               automap),
                         daemon=True, name="UdpTelemetryListener")
    t.start()

    httpd = ThreadingHTTPServer(
        (args.http_host, args.http_port),
        make_handler(state, cmd_sock, cmd_addr, writer, sync, footprints,
                     automap))
    url = f"http://{'127.0.0.1' if args.http_host in ('0.0.0.0', '') else args.http_host}:{args.http_port}"
    print("LIS_Swarm GUI server")
    print(f"  Open: {url}")
    print(f"  Waiting for telemetry from a running controller "
          f"(joystick_controller.py / swarm_flocking.py).")
    print(f"  Start/Stop buttons -> {args.cmd_host}:{args.cmd_port} "
          f"(swarm_flocking.py --cmd-port).")
    print("  Ctrl+C to stop.")

    if args.open:
        threading.Timer(0.5, lambda: webbrowser.open(url)).start()

    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        httpd.server_close()
        writer.close()


if __name__ == "__main__":
    main()
