"""
Automatic building-obstacle map: the GUI server's half (stdlib only)
====================================================================
Owns the operator workflow; the numpy/OpenCV work runs in auto_obstacles.py
SUBPROCESSES (one-shot jobs), never in this process, which hosts the Stop
button and must neither stall on a GIL-bound loop nor die with a native crash.

  1. Background preparation, BEFORE the button is pressed. Whenever there is
     an area of interest - the geofence (at startup and whenever it is set),
     the area around the drones' first GPS fixes, or the map view after it
     has been idle at street zoom - a `prepare` job downloads and caches the
     cadastral footprints + LiDAR for it and computes every building's
     outline and height into a "site index". Nothing on the map changes.
  2. "Build obstacle map" (POST /automap/build) slices the prepared index for
     the geofence (or the view): instant when prepared, otherwise it prepares
     first with progress shown. The result is a DRAFT held here - per
     building, coloured by height - which the pilot verifies on the map by
     clicking buildings to drop or restore them.
  3. "Confirm" runs a `merge` job (merge touching buildings into blocks,
     simplify outward) and stores the blocks with ONE ShapesWriter
     transaction, replacing the previous automatic map. One save, one reload
     hint. Start is refused while a draft is open.

Nothing rebuilds the map on its own: only Build/Confirm and the pilot's own
edits change it. "Edit buildings" re-opens the draft of the stored survey from
the cached site index (no network). "Snap to LiDAR" runs a `snap` job for a
hand-drawn rectangle.
"""

import json
import math
import os
import subprocess
import sys
import threading
import time
import uuid

import swiss_geodata as sg
from olfati_saber import obstacles_near, point_in_polygon, polygon_to_ne
from shapes_sync import ShapesConflict

HERE = os.path.dirname(os.path.abspath(__file__))
WORKER = os.path.join(HERE, "auto_obstacles.py")
SWISS_BBOX = (45.80, 5.90, 47.85, 10.55)        # lat_min, lon_min, lat_max, lon_max
PREP_MARGIN_M = 40.0
DRONE_PREP_RADIUS_M = 300.0
MAX_AREA_M2 = 1.5e6
JOB_TIMEOUT_S = 600.0


class _Job(object):
    """One auto_obstacles.py subprocess: JSON in, progress lines, JSON out."""

    def __init__(self, svc, kind, payload, foreground):
        self.svc = svc
        self.kind = kind
        self.foreground = foreground
        self.id = uuid.uuid4().hex[:10]
        d = os.path.join(svc.cache_dir, "jobs")
        os.makedirs(d, exist_ok=True)
        self.inp = os.path.join(d, self.id + ".in.json")
        self.out = os.path.join(d, self.id + ".out.json")
        payload = dict(payload, kind=kind, cache_dir=svc.cache_dir,
                       offline=svc.offline, contact=svc.contact)
        with open(self.inp, "w", encoding="utf-8") as f:
            json.dump(payload, f)
        self.stage = "starting"
        self.frac = 0.0
        self.proc = None
        self.cancelled = False

    def run(self):
        """Blocking. Returns (ok, result_or_error)."""
        flags = 0x08000000 if os.name == "nt" else 0     # CREATE_NO_WINDOW
        try:
            self.proc = subprocess.Popen(
                [self.svc.python, WORKER, "job", self.inp, self.out],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, cwd=HERE,
                creationflags=flags)
        except OSError as e:
            return False, "could not start the worker: %s" % e
        t0 = time.time()
        for raw in iter(self.proc.stdout.readline, b""):
            try:
                msg = json.loads(raw.decode("utf-8", "replace"))
                pr = msg.get("progress") or {}
                self.stage = str(pr.get("stage") or self.stage)[:80]
                if pr.get("frac") is not None:
                    self.frac = float(pr["frac"])
            except ValueError:
                pass
            if time.time() - t0 > JOB_TIMEOUT_S:
                self.cancel()
        self.proc.wait()
        try:
            if self.cancelled:
                return False, "cancelled"
            with open(self.out, "r", encoding="utf-8") as f:
                res = json.load(f)
            return bool(res.get("ok")), (res.get("result") if res.get("ok")
                                         else res.get("error"))
        except (OSError, ValueError):
            return False, "the worker crashed (exit %s)" % self.proc.returncode
        finally:
            for p in (self.inp, self.out):
                try:
                    os.remove(p)
                except OSError:
                    pass

    def cancel(self):
        self.cancelled = True
        try:
            if self.proc and self.proc.poll() is None:
                self.proc.kill()
        except OSError:
            pass


def _ring_lv95(ring_wgs84):
    return [sg.wgs84_to_lv95(v[0], v[1]) for v in ring_wgs84]


def _box_of(pts, margin=0.0):
    es = [p[0] for p in pts]
    ns = [p[1] for p in pts]
    return (min(es) - margin, min(ns) - margin, max(es) + margin,
            max(ns) + margin)


def _box_area(b):
    return max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])


def _covers(outer, inner):
    return (outer[0] <= inner[0] + 0.5 and outer[1] <= inner[1] + 0.5
            and outer[2] >= inner[2] - 0.5 and outer[3] >= inner[3] - 0.5)


def _pip(x, y, ring):
    inside = False
    j = len(ring) - 1
    for i in range(len(ring)):
        xi, yi = ring[i]
        xj, yj = ring[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            inside = not inside
        j = i
    return inside


class AutoMapService(object):
    """Everything under /automap/*, plus the small status block /telemetry
    carries. Thread-safe: HTTP handler threads, job threads and the
    telemetry listener all call in."""

    def __init__(self, writer, state, cache_dir=sg.DEFAULT_CACHE_DIR,
                 offline=False, contact="", python=None):
        self.writer = writer
        self.state = state
        self.cache_dir = os.path.abspath(cache_dir)
        self.offline = bool(offline)
        self.contact = contact or ""
        self.python = python or sys.executable
        self._lock = threading.RLock()
        self.available = None            # None = checking
        self.unavailable_reason = ""
        self._bg_queue = []              # boxes waiting for background prep
        self._job = None                 # the running _Job
        self._prep = {"state": "idle"}
        self._draft = None
        self._build_wait = None          # area waiting for a foreground prep
        self._snaps = {}
        self._seen_drones = False
        self._fence_sha = None
        threading.Thread(target=self._check_worker, daemon=True,
                         name="AutoMapCheck").start()
        threading.Thread(target=self._loop, daemon=True,
                         name="AutoMapPrep").start()

    # ---- availability ----

    def _check_worker(self):
        try:
            r = subprocess.run([self.python, "-c", "import numpy, cv2"],
                               capture_output=True, timeout=60,
                               creationflags=0x08000000 if os.name == "nt" else 0)
            ok = r.returncode == 0
            why = "" if ok else (r.stderr or b"").decode("utf-8", "replace")[-200:]
        except (OSError, subprocess.SubprocessError) as e:
            ok, why = False, str(e)
        with self._lock:
            self.available = ok
            self.unavailable_reason = ("" if ok else
                                       "needs numpy + OpenCV in %s (%s)"
                                       % (self.python, why.strip()))
        if ok:
            self._seed_initial()

    def _seed_initial(self):
        snap = self.writer.snapshot()
        if snap.geofence:
            self.prepare_area(snap.geofence, "geofence")
        elif snap.obstacles:
            pts = [(o["lat_min"], o["lon_min"]) for o in snap.obstacles] + \
                  [(o["lat_max"], o["lon_max"]) for o in snap.obstacles]
            box = _box_of([sg.wgs84_to_lv95(a, b) for a, b in pts],
                          PREP_MARGIN_M)
            if _box_area(box) <= MAX_AREA_M2:
                self._enqueue(box, "existing obstacles")

    # ---- sites (prepared indexes) ----

    def _sites(self):
        """Prepared site indexes - only those made by the CURRENT processing
        (an index from older code is ignored and re-prepared, never served)."""
        p = os.path.join(self.cache_dir, "sites", "index.json")
        try:
            with open(p, "r", encoding="utf-8") as f:
                return [s for s in json.load(f)
                        if s.get("version") == sg.SITE_FORMAT_VERSION]
        except (OSError, ValueError):
            return []

    def _covering_site(self, box):
        best = None
        for s in self._sites():
            if _covers(s["box_lv95"], box) and os.path.isfile(
                    os.path.join(self.cache_dir, "sites", s["file"])):
                if best is None or s["created"] > best["created"]:
                    best = s
        return best

    def _load_site(self, entry):
        with open(os.path.join(self.cache_dir, "sites", entry["file"]),
                  "r", encoding="utf-8") as f:
            return json.load(f)

    # ---- background preparation ----

    def prepare_area(self, ring_wgs84, reason):
        """Queue background preparation for an area (a lat/lon ring)."""
        if not ring_wgs84 or len(ring_wgs84) < 2:
            return "bad area"
        box = _box_of(_ring_lv95(ring_wgs84), PREP_MARGIN_M)
        if _box_area(box) > MAX_AREA_M2:
            return "area too large to prepare (> %.1f km2)" % (MAX_AREA_M2 / 1e6)
        return self._enqueue(box, reason)

    def _enqueue(self, box, reason):
        with self._lock:
            if self._covering_site(box) is not None:
                return "ready"
            for b, _ in self._bg_queue:
                if _covers(b, box):
                    return "queued"
            job = self._job
            if job is not None and getattr(job, "box", None) and \
                    _covers(job.box, box):
                return "running"
            self._bg_queue.append((box, reason))
            return "queued"

    def note_telemetry(self):
        """Called by the telemetry listener: the first drone fixes of the
        session are an area of interest - prepare around them."""
        if self._seen_drones or not self.available:
            return
        snap = self.state.snapshot()
        pts = []
        for d in (snap.get("drones") or {}).values():
            t = d.get("telem") or {}
            la, lo = t.get("lat"), t.get("lon")
            if isinstance(la, (int, float)) and isinstance(lo, (int, float)) \
                    and abs(la) > 1e-6 and SWISS_BBOX[0] < la < SWISS_BBOX[2] \
                    and SWISS_BBOX[1] < lo < SWISS_BBOX[3]:
                pts.append(sg.wgs84_to_lv95(la, lo))
        if pts:
            self._seen_drones = True
            self._enqueue(_box_of(pts, DRONE_PREP_RADIUS_M), "drones")

    def note_shapes(self, snap):
        """Called after every shapes save: a new geofence is an area of
        interest."""
        if snap.geofence and self.available:
            key = json.dumps(snap.geofence)
            if key != self._fence_sha:
                self._fence_sha = key
                self.prepare_area(snap.geofence, "geofence")

    def _loop(self):
        while True:
            time.sleep(0.5)
            with self._lock:
                if self._job is not None or not self.available:
                    continue
                if self._build_wait is not None:
                    box, reason = self._build_wait["box"], "build"
                    fg = True
                elif self._bg_queue:
                    box, reason = self._bg_queue.pop(0)
                    if self._covering_site(box) is not None:
                        continue
                    fg = False
                else:
                    continue
                job = _Job(self, "prepare", {"box_lv95": list(box)}, fg)
                job.box = box
                job.reason = reason
                self._job = job
                self._prep = {"state": "running", "reason": reason}
            ok, res = job.run()
            with self._lock:
                self._job = None
                if ok:
                    self._prep = {"state": "ready", "reason": reason,
                                  "buildings": res.get("buildings"),
                                  "unknown": res.get("unknown"),
                                  "structures": res.get("structures"),
                                  "sources": res.get("sources"),
                                  "t": time.time()}
                elif res == "cancelled":
                    self._prep = {"state": "idle"}
                    if not job.foreground:
                        self._bg_queue.append((box, reason))
                else:
                    self._prep = {"state": "error", "reason": reason,
                                  "error": str(res)[:300], "t": time.time()}
                if fg and self._build_wait is not None:
                    wait = self._build_wait
                    self._build_wait = None
                    if ok:
                        self._open_draft_locked(wait["area"], wait["opts"])
                    else:
                        self._prep["build_error"] = str(res)[:300]

    # ---- the draft ----

    def _area_for_build(self, msg):
        """The Build area: the geofence if one is set, else the view the
        browser sends. Returns (ring_wgs84, error)."""
        fence = self.writer.snapshot().geofence
        if fence:
            return fence, None
        v = msg.get("view")
        try:
            la0, lo0, la1, lo1 = (float(x) for x in v)
        except (TypeError, ValueError):
            return None, "no geofence and no view"
        ring = [[la0, lo0], [la0, lo1], [la1, lo1], [la1, lo0]]
        box = _box_of(_ring_lv95(ring))
        if _box_area(box) > MAX_AREA_M2:
            return None, ("the view is too large (%.1f km2) - zoom in or draw a "
                          "geofence" % (_box_area(box) / 1e6))
        return ring, None

    def _drone_points(self):
        snap = self.state.snapshot()
        out = []
        for did, d in (snap.get("drones") or {}).items():
            t = d.get("telem") or {}
            la, lo = t.get("lat"), t.get("lon")
            if isinstance(la, (int, float)) and isinstance(lo, (int, float)) \
                    and abs(la) > 1e-6 and (d.get("age") or 0) < 10:
                out.append((did, la, lo))
        return out

    def _open_draft_locked(self, area, opts, excluded=(), survey_id=None):
        box = _box_of(_ring_lv95(area), PREP_MARGIN_M / 2)
        entry = self._covering_site(box)
        if entry is None:
            raise ValueError("no prepared data for this area")
        site = self._load_site(entry)
        area_lv = _ring_lv95(area)
        abox = _box_of(area_lv, 10.0)
        drones = self._drone_points()
        existing = [o for o in self.writer.snapshot().obstacles
                    if o.get("origin") != "auto"]
        blds = []
        for b in site["buildings"]:
            fp = b["footprint_lv95"]
            fbox = _box_of(fp)
            if fbox[2] < abox[0] or fbox[0] > abox[2] or fbox[3] < abox[1] \
                    or fbox[1] > abox[3]:
                continue
            ce = sum(p[0] for p in fp) / len(fp)
            cn = sum(p[1] for p in fp) / len(fp)
            if not (_pip(ce, cn, area_lv) or any(_pip(p[0], p[1], area_lv)
                                                 for p in fp)
                    or any(_pip(p[0], p[1], fp) for p in area_lv)):
                continue
            flags = []
            if b.get("height_source") == "unknown":
                flags.append(b.get("note") or "height unknown")
            if b.get("class") == "structure":
                flags.append("not in the cadastre - check it on the imagery")
            for did, la, lo in drones:
                ring = b["footprint_wgs84"]
                if point_in_polygon(0.0, 0.0, polygon_to_ne(ring, la, lo)):
                    flags.append("drone %s is inside it" % did)
            cla = sum(v[0] for v in b["footprint_wgs84"]) / len(fp)
            clo = sum(v[1] for v in b["footprint_wgs84"]) / len(fp)
            for o in obstacles_near(existing, cla, cla, clo, clo, 0.0):
                verts = o.get("vertices") or [
                    [o["lat_min"], o["lon_min"]], [o["lat_min"], o["lon_max"]],
                    [o["lat_max"], o["lon_max"]], [o["lat_max"], o["lon_min"]]]
                if point_in_polygon(0.0, 0.0, polygon_to_ne(verts, cla, clo)):
                    flags.append("overlaps your obstacle #%s" % o["id"])
            blds.append({
                "bid": b["bid"], "label": b.get("label"), "egid": b.get("egid"),
                "class": b.get("class"), "height_m": b.get("height_m"),
                "top_amsl_m": b.get("top_amsl_m"),
                "ground_amsl_m": b.get("ground_amsl_m"),
                "height_source": b.get("height_source"),
                "lidar_year": b.get("lidar_year"), "area_m2": b.get("area_m2"),
                "rings": b["outline_wgs84"], "flags": flags,
                "drone_inside": any(f.startswith("drone ") for f in flags)})
        self._draft = {"id": uuid.uuid4().hex[:8], "site": entry["file"],
                       "site_id": site["id"], "area": area,
                       "opts": self._clean_opts(opts),
                       "buildings": blds, "off": set(excluded),
                       "on": set(), "created": time.time(),
                       "survey_id": survey_id, "sources": site.get("sources")}
        return self._draft

    @staticmethod
    def _clean_opts(opts):
        o = {"min_height_m": 0.0, "buffer_m": 0.5, "gap_m": 2.0}
        for k, lo, hi in (("min_height_m", 0.0, 100.0), ("buffer_m", 0.0, 5.0),
                          ("gap_m", 0.0, 10.0)):
            try:
                v = float((opts or {}).get(k, o[k]))
                if lo <= v <= hi:
                    o[k] = v
            except (TypeError, ValueError):
                pass
        return o

    def _selected(self, d, b):
        if b["bid"] in d["on"]:
            return True
        if b["bid"] in d["off"]:
            return False
        if b["drone_inside"]:
            return False                 # never default-select a drone's pad
        h = b.get("height_m")
        return not (h is not None and h < d["opts"]["min_height_m"])

    def _draft_json(self, full):
        d = self._draft
        if d is None:
            return None
        sel = [b for b in d["buildings"] if self._selected(d, b)]
        out = {"id": d["id"], "opts": d["opts"], "site": d["site_id"],
               "n": len(d["buildings"]), "n_selected": len(sel),
               "n_unknown": sum(1 for b in sel if b.get("height_m") is None),
               "n_structures": sum(1 for b in sel if b.get("class") == "structure"),
               "n_flagged": sum(1 for b in d["buildings"] if b["flags"]),
               "replaces": sum(1 for o in self.writer.snapshot().obstacles
                               if o.get("origin") == "auto"),
               "sources": d.get("sources"), "editing": d.get("survey_id")}
        if full:
            out["area"] = d["area"]
            out["buildings"] = [dict(b, on=self._selected(d, b))
                                for b in d["buildings"]]
        return out

    # ---- status + routing ----

    def status(self):
        with self._lock:
            job = self._job
            prep = dict(self._prep)
            if job is not None:
                prep.update({"state": "running", "stage": job.stage,
                             "frac": round(job.frac, 2),
                             "reason": getattr(job, "reason", "")})
            prep["queued"] = len(self._bg_queue)
            return {"available": self.available,
                    "why": self.unavailable_reason, "offline": self.offline,
                    "prep": prep,
                    "building": self._build_wait is not None,
                    "draft": self._draft_json(False)}

    def start_blocker(self):
        with self._lock:
            if self._draft is not None:
                return ("an obstacle-map draft is open — Confirm or Cancel it "
                        "first")
            if self._build_wait is not None:
                return "the obstacle map is still being built"
        return None

    def handles_get(self, path):
        return path.startswith("/automap/")

    def handles_post(self, path):
        return path.startswith("/automap/")

    def get(self, path, query):
        with self._lock:
            if path == "/automap/draft":
                d = self._draft_json(True)
                return (200, dict(d, ok=True)) if d else \
                    (404, {"ok": False, "error": "no draft"})
            if path == "/automap/status":
                return 200, dict(self.status(), ok=True)
        return 404, {"ok": False, "error": "not found"}

    def post(self, path, msg):
        if not self.available and path != "/automap/cancel":
            return 503, {"ok": False, "error": self.unavailable_reason
                         or "still checking for numpy + OpenCV"}
        try:
            if path == "/automap/prepare":
                if self.offline and msg.get("reason") == "view":
                    pass                       # cache-only prep is still useful
                v = msg.get("view")
                if v:
                    la0, lo0, la1, lo1 = (float(x) for x in v)
                    ring = [[la0, lo0], [la1, lo1]]
                else:
                    ring = self.writer.snapshot().geofence
                    if not ring:
                        return 400, {"ok": False, "error": "no area"}
                return 200, {"ok": True, "state": self.prepare_area(
                    ring, str(msg.get("reason") or "view")[:20])}
            if path == "/automap/build":
                return self._build(msg)
            if path == "/automap/toggle":
                return self._toggle(msg)
            if path == "/automap/options":
                with self._lock:
                    if self._draft is None:
                        return 404, {"ok": False, "error": "no draft"}
                    self._draft["opts"] = self._clean_opts(
                        dict(self._draft["opts"], **(msg.get("opts") or {})))
                    return 200, dict(self._draft_json(False), ok=True)
            if path == "/automap/cancel":
                with self._lock:
                    self._draft = None
                    if self._build_wait is not None:
                        self._build_wait = None
                        if self._job is not None and self._job.foreground:
                            self._job.cancel()
                return 200, {"ok": True}
            if path == "/automap/confirm":
                return self._confirm(msg)
            if path == "/automap/edit":
                return self._edit(msg)
            if path == "/automap/snap":
                return self._snap(msg)
            if path == "/automap/snap_accept":
                return self._snap_accept(msg)
        except ValueError as e:
            return 400, {"ok": False, "error": str(e)}
        return 404, {"ok": False, "error": "not found"}

    # ---- actions ----

    def _build(self, msg):
        with self._lock:
            if self._swarming():
                return 409, {"ok": False, "error": "swarming is armed — the "
                             "obstacle map is built before takeoff"}
            area, err = self._area_for_build(msg)
            if err:
                return 400, {"ok": False, "error": err}
            opts = self._clean_opts(msg.get("opts"))
            box = _box_of(_ring_lv95(area), PREP_MARGIN_M / 2)
            if self._covering_site(box) is not None:
                self._open_draft_locked(area, opts)
                return 200, dict(self._draft_json(False), ok=True)
            # Not prepared yet: prepare in the foreground (pre-empting any
            # background job), then open the draft when it lands.
            self._build_wait = {"box": _box_of(_ring_lv95(area), PREP_MARGIN_M),
                                "area": area, "opts": opts}
            if self._job is not None and not self._job.foreground:
                self._job.cancel()
            return 202, {"ok": True, "pending": True}

    def _toggle(self, msg):
        with self._lock:
            d = self._draft
            if d is None:
                return 404, {"ok": False, "error": "no draft"}
            bids = msg.get("bids") or ([msg.get("bid")] if msg.get("bid") else [])
            for bid in bids:
                b = next((x for x in d["buildings"] if x["bid"] == bid), None)
                if b is None:
                    continue
                now = self._selected(d, b)
                want = (not now) if msg.get("on") is None else bool(msg["on"])
                d["on"].discard(bid)
                d["off"].discard(bid)
                (d["on"] if want else d["off"]).add(bid)
            return 200, dict(self._draft_json(False), ok=True,
                             states={bid: self._selected(
                                 d, next(x for x in d["buildings"]
                                         if x["bid"] == bid))
                                 for bid in bids
                                 if any(x["bid"] == bid for x in d["buildings"])})

    def _swarming(self):
        meta = (self.state.snapshot().get("meta") or {})
        fa = self.state.snapshot().get("feed_age")
        return bool(meta.get("swarming")) and fa is not None and fa < 5.0

    def _confirm(self, msg):
        with self._lock:
            d = self._draft
            if d is None:
                return 404, {"ok": False, "error": "no draft"}
            if self._swarming():
                return 409, {"ok": False, "error": "swarming is armed"}
            selected = [b["bid"] for b in d["buildings"] if self._selected(d, b)]
            excluded = [b["bid"] for b in d["buildings"]
                        if not self._selected(d, b)]
            site_path = os.path.join(self.cache_dir, "sites", d["site"])
            sid = d.get("survey_id") or ("s" + time.strftime("%Y%m%d-%H%M%S"))
            opts = dict(d["opts"])
            area = d["area"]
            sources = d.get("sources")
        job = _Job(self, "merge", {"site_path": site_path, "selected": selected,
                                   "opts": opts, "survey_id": sid}, True)
        ok, res = job.run()
        if not ok:
            return 500, {"ok": False, "error": "merge failed: %s" % res}
        obstacles = res.get("obstacles") or []
        survey = {"id": sid, "created": time.time(),
                  "site": d["site"], "excluded": excluded[:2000],
                  "area": [[round(v[0], 7), round(v[1], 7)] for v in area],
                  "opts": opts, "buildings": len(selected),
                  "blocks": len(obstacles), "sources": sources}
        replace = [o["id"] for o in self.writer.snapshot().obstacles
                   if o.get("origin") == "auto"]
        try:
            ids = self.writer.add_obstacles(obstacles, replace_ids=replace,
                                            survey=survey,
                                            base_sha=msg.get("base_sha"))
        except ShapesConflict as e:
            return 409, {"ok": False, "sha": e.current_sha,
                         "error": "the map changed meanwhile - check it and "
                                  "Confirm again"}
        except ValueError as e:
            return 400, {"ok": False, "error": str(e)}
        except OSError as e:
            return 500, {"ok": False, "error": "could not save: %s" % e}
        with self._lock:
            if self._draft is d:
                self._draft = None
        warn = []
        for did, la, lo in self._drone_points():
            for o in obstacles:
                if point_in_polygon(0.0, 0.0, polygon_to_ne(o["vertices"], la, lo)):
                    warn.append("drone %s is inside '%s' — Start will be "
                                "refused until it is moved or that obstacle "
                                "is removed" % (did, o.get("label")))
        return 200, {"ok": True, "n": len(ids), "replaced": len(replace),
                     "flags": (res.get("report") or {}).get("flags") or [],
                     "warnings": warn, "sha": self.writer.snapshot().sha}

    def _edit(self, msg):
        sid = msg.get("survey")
        snap = self.writer.snapshot()
        survey = next((s for s in snap.surveys if s.get("id") == sid), None)
        if survey is None:
            return 404, {"ok": False, "error": "that automatic map is not on "
                                               "file any more"}
        with self._lock:
            if not os.path.isfile(os.path.join(self.cache_dir, "sites",
                                               survey.get("site", ""))):
                return 410, {"ok": False, "error": "its LiDAR/cadastre data is "
                             "no longer cached — build the map again"}
            entry = next((s for s in self._sites()
                          if s["file"] == survey["site"]), None)
            if entry is None:
                return 410, {"ok": False, "error": "site index missing — build "
                                                   "the map again"}
            self._draft = None
            self._open_draft_locked(survey["area"], survey.get("opts"),
                                    excluded=survey.get("excluded") or (),
                                    survey_id=sid)
            return 200, dict(self._draft_json(False), ok=True)

    def _snap(self, msg):
        try:
            ob_id = int(msg.get("obstacle_id"))
        except (TypeError, ValueError):
            return 400, {"ok": False, "error": "bad obstacle id"}
        ob = next((o for o in self.writer.snapshot().obstacles
                   if o["id"] == ob_id), None)
        if ob is None:
            return 404, {"ok": False, "error": "no such obstacle"}
        ring = ob.get("vertices") or [
            [ob["lat_min"], ob["lon_min"]], [ob["lat_min"], ob["lon_max"]],
            [ob["lat_max"], ob["lon_max"]], [ob["lat_max"], ob["lon_min"]]]
        # Any prepared site that covers the rectangle itself supplies the
        # cadastral candidates (the raster window comes from the tile cache
        # either way). Requiring a margin here made a building near the edge
        # of the prepared area fall back to LiDAR blobs.
        box = _box_of(_ring_lv95(ring), 0.0)
        with self._lock:
            entry = self._covering_site(box)
        site_path = (os.path.join(self.cache_dir, "sites", entry["file"])
                     if entry else None)
        job = _Job(self, "snap", {"ring_wgs84": ring, "site_path": site_path},
                   True)
        ok, res = job.run()
        if not ok:
            return 500, {"ok": False, "error": str(res)}
        if not res.get("ok") or not res.get("obstacle"):
            return 200, {"ok": False, "error": res.get("error")
                         or "no match in the LiDAR"}
        with self._lock:
            self._snaps[ob_id] = res
        return 200, {"ok": True, "obstacle_id": ob_id,
                     "outline": res["obstacle"]["vertices"],
                     "height_m": res.get("height_m"), "iou": res.get("iou"),
                     "lean": res.get("lean"), "egid": res.get("egid"),
                     "label": res["obstacle"].get("label"),
                     "lidar_year": res.get("lidar_year")}

    def _snap_accept(self, msg):
        try:
            ob_id = int(msg.get("obstacle_id"))
        except (TypeError, ValueError):
            return 400, {"ok": False, "error": "bad obstacle id"}
        with self._lock:
            res = self._snaps.pop(ob_id, None)
        if res is None:
            return 404, {"ok": False, "error": "no snap suggestion pending"}
        try:
            new_id = self.writer.replace_obstacle(ob_id, res["obstacle"],
                                                  base_sha=msg.get("base_sha"))
        except KeyError:
            return 404, {"ok": False, "error": "that obstacle is gone"}
        except ShapesConflict as e:
            return 409, {"ok": False, "sha": e.current_sha,
                         "error": "the map changed meanwhile - snap again"}
        except (ValueError, OSError) as e:
            return 500, {"ok": False, "error": str(e)}
        return 200, {"ok": True, "id": new_id, "sha": self.writer.snapshot().sha}

    # ---- Pick building: heights from a prepared site ----

    def enrich_footprint(self, res):
        """Add the prepared LiDAR height (as obstacle metadata) to a
        /footprint result, when a site index covers that building. No job, no
        network: a lookup in data the background preparation already made."""
        try:
            ring = res.get("vertices") or []
            if len(ring) < 3:
                return res
            lv = _ring_lv95(ring)
            ce = sum(p[0] for p in lv) / len(lv)
            cn = sum(p[1] for p in lv) / len(lv)
            with self._lock:
                entry = self._covering_site((ce - 1, cn - 1, ce + 1, cn + 1))
                if entry is None:
                    return res
                if getattr(self, "_site_cache", (None,))[0] != entry["file"]:
                    self._site_cache = (entry["file"], self._load_site(entry))
                site = self._site_cache[1]
            egid = res.get("egid")
            best = None
            for b in site["buildings"]:
                if b.get("class") != "building":
                    continue
                if egid and b.get("egid") == egid:
                    best = b
                    break
                if best is None and _pip(ce, cn, b["footprint_lv95"]):
                    best = b
            if best is None:
                return res
            meta = {"class": "building",
                    "height_source": best.get("height_source") or "unknown",
                    "lidar_year": best.get("lidar_year")}
            for k in ("height_m", "top_amsl_m", "ground_amsl_m"):
                if best.get(k) is not None:
                    meta[k] = best[k]
            if best.get("egid"):
                meta["egids"] = [best["egid"]]
            res["meta"] = meta
        except (OSError, ValueError, KeyError, TypeError):
            pass
        return res
