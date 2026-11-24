"""
shapes.json synchronisation: ONE writer (the GUI), any number of readers
=======================================================================
Obstacles, facades and the geofence live in shapes.json. Until the
auto-obstacle map, the GUI and the flight controller BOTH applied every edit
and BOTH wrote the file, and the controller echoed the full lists back to the
GUI in every 5 Hz telemetry datagram. That stopped scaling: past ~40-60
polygons one datagram exceeds the UDP limit, sendto fails silently and the GUI
goes blind (drones, telemetry, everything). So the roles are now split:

  ShapesWriter (swarm_gui.py)   the ONLY process that writes the file. Every
                                edit is a transaction on an immutable snapshot,
                                saved atomically (olfati_saber.write_bytes_atomic)
                                and identified by the sha of the exact bytes.
  ShapesReader (swarm_flocking) reads the file when told to (a tiny
                                {"action": "reload_shapes"} UDP hint after each
                                GUI save) and re-verifies it at the swarming
                                Start edge. It never writes, never polls.

The controller's telemetry then carries only `shapes_sha` (+ counts); the GUI
compares it with its own and re-sends the hint while they differ.

Failure rules (each one closes a hole found in review):
  - A corrupt file is NEVER read as "no obstacles, no geofence". The reader
    keeps its previous snapshot and reports `error` (Start is refused while
    it persists); the writer moves the bad file aside and restores `.bak`.
  - Lost updates: a transaction may carry the `base_sha` the browser was
    looking at; if the file moved on meanwhile it raises ShapesConflict (409).
  - External edits (a hand edit, an old process) are adopted at the next
    transaction rather than overwritten.
  - Two GUI instances on one file would each keep their own memory and lose
    each other's edits, and Windows lets both bind :8000 silently - so the
    writer takes an exclusive lock on `<file>.lock` and a second one fails.

Pure stdlib + olfati_saber; Python 3.7. `python shapes_sync.py` self-checks.
"""

import os
import threading
import time

from olfati_saber import (
    MAX_FACADES,
    MAX_OBSTACLES,
    MAX_SURVEYS,
    ShapesError,
    empty_shapes_doc,
    load_shapes_doc,
    normalize_obstacle,
    normalize_polygon_obstacle,
    parse_shapes,
    read_file_bytes,
    serialize_shapes,
    shapes_sha,
    validate_facade,
    validate_fence,
    write_bytes_atomic,
)

__all__ = ["Snapshot", "ShapesWriter", "ShapesReader", "ShapesConflict",
           "ShapesLocked", "normalize_record"]


class ShapesConflict(Exception):
    """The file changed since the caller's base_sha (HTTP 409)."""

    def __init__(self, current_sha):
        Exception.__init__(self, "shapes changed meanwhile (now %s)" % current_sha)
        self.current_sha = current_sha


class ShapesLocked(RuntimeError):
    """Another writer (normally another swarm_gui.py) owns the file."""


class Snapshot(object):
    """One immutable view of the file. NEVER mutate its lists or records -
    transactions build new ones; readers share these without a lock."""

    __slots__ = ("obstacles", "geofence", "facades", "next_id", "surveys",
                 "sha", "notice", "loaded_at")

    def __init__(self, doc, sha, notice=None):
        self.obstacles = doc.get("obstacles") or []
        self.geofence = doc.get("geofence")
        self.facades = doc.get("facades") or []
        self.next_id = doc.get("next_id")
        self.surveys = doc.get("surveys") or []
        self.sha = sha
        self.notice = notice
        self.loaded_at = time.time()

    def doc(self):
        """A doc whose LISTS are fresh copies (records are shared: replace a
        record, never edit one in place)."""
        return {"obstacles": list(self.obstacles), "geofence": self.geofence,
                "facades": list(self.facades), "next_id": self.next_id,
                "surveys": list(self.surveys)}

    def as_json(self):
        return {"sha": self.sha, "obstacles": self.obstacles,
                "facades": self.facades, "geofence": self.geofence,
                "surveys": self.surveys, "notice": self.notice}


def normalize_record(rec):
    """Validate one obstacle record from a bulk add (auto map, snap) and
    return the stored form (without id) or None. Accepts a polygon
    {"vertices": [[lat, lon], ...], ...} or a rect {"lat1","lon1","lat2",
    "lon2"} / {"lat_min",...}; label/source and whitelisted metadata ride
    along."""
    if not isinstance(rec, dict):
        return None
    label, source = rec.get("label"), rec.get("source")
    if rec.get("vertices") is not None:
        return normalize_polygon_obstacle(rec.get("vertices"), label, source,
                                          rec)
    if "lat1" in rec:
        return normalize_obstacle(rec.get("lat1"), rec.get("lon1"),
                                  rec.get("lat2"), rec.get("lon2"),
                                  label, source, rec)
    return normalize_obstacle(rec.get("lat_min"), rec.get("lon_min"),
                              rec.get("lat_max"), rec.get("lon_max"),
                              label, source, rec)


def _alloc_ids(doc, n):
    """n fresh obstacle ids. `next_id` only ever grows, so a deleted id is
    never handed out again (a facade's obstacle_id or a --set-plane-from-shape
    id can then never silently re-point at a different building). A file from
    an older writer has no next_id; max+1 is the fallback."""
    used = [o["id"] for o in doc["obstacles"]]
    start = max([doc.get("next_id") or 1] + [i + 1 for i in used])
    doc["next_id"] = start + n
    return list(range(start, start + n))


class ShapesWriter(object):
    """The single writer. Methods are transactions: they validate, save
    atomically, swap the snapshot and then call `on_change(snapshot)`
    (outside the lock) - which is where swarm_gui sends the reload hint.

    Validation failures raise ValueError (nothing saved); a stale base_sha
    raises ShapesConflict; a failed save raises OSError (nothing swapped)."""

    def __init__(self, path, lock=True, owner_info=""):
        self.path = os.path.abspath(path)
        self._tx = threading.Lock()
        self._lockfile = None
        self.on_change = None
        if lock:
            self._acquire_instance_lock(owner_info)
        self._snap = self._load_initial()

    # ---- instance lock ----

    def _acquire_instance_lock(self, info):
        lp = self.path + ".lock"
        fd = os.open(lp, os.O_RDWR | os.O_CREAT, 0o644)
        f = os.fdopen(fd, "r+b")
        try:
            f.seek(0)
            if os.name == "nt":
                import msvcrt
                msvcrt.locking(f.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(f.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            holder = ""
            try:
                f.seek(1)
                holder = f.read(300).decode("utf-8", "replace").strip()
            except OSError:
                pass
            f.close()
            raise ShapesLocked("%s is already owned by another GUI%s"
                               % (self.path, (" (" + holder + ")") if holder
                                  else ""))
        # Byte 0 is the lock; the owner description goes after it so a second
        # instance can still read it.
        f.seek(1)
        f.truncate()
        f.write(("pid %d %s" % (os.getpid(), info)).encode("utf-8"))
        f.flush()
        self._lockfile = f

    def close(self):
        if self._lockfile is not None:
            try:
                self._lockfile.close()
            except OSError:
                pass
            self._lockfile = None

    # ---- loading ----

    def _load_initial(self):
        try:
            doc, sha = load_shapes_doc(self.path)
            return Snapshot(doc, sha)
        except ShapesError as e:
            stamp = time.strftime("%Y%m%d-%H%M%S")
            bad = self.path + ".corrupt-" + stamp
            notice = "shapes file was corrupt (%s)" % e
            try:
                os.replace(self.path, bad)
                notice += "; kept as %s" % os.path.basename(bad)
            except OSError:
                pass
            bak = self.path + ".bak"
            try:
                if not os.path.isfile(bak):
                    # load_shapes_doc reads a missing file as EMPTY - never
                    # "restore" that over a corrupt file without saying so.
                    raise ShapesError("no .bak to restore")
                doc, _ = load_shapes_doc(bak)
                sha = write_bytes_atomic(self.path, serialize_shapes(doc),
                                         backup=False)
                notice += ("; restored the previous version from .bak "
                           "(%d obstacles)" % len(doc["obstacles"]))
            except (OSError, ShapesError) as e2:
                doc, sha = empty_shapes_doc(), None
                notice += "; starting with no shapes (%s)" % e2
            print("WARNING: " + notice)
            return Snapshot(doc, sha, notice=notice)

    def snapshot(self):
        return self._snap

    def _current_locked(self):
        """The snapshot, after adopting any external change on disk."""
        try:
            data = read_file_bytes(self.path)
        except FileNotFoundError:
            data = None
        sha = shapes_sha(data)
        if sha == self._snap.sha:
            return self._snap, False
        doc = parse_shapes(data) if data is not None else empty_shapes_doc()
        self._snap = Snapshot(doc, sha,
                              notice="adopted an external change to the file")
        return self._snap, True

    def refresh(self):
        """Adopt an external change now (e.g. before serving the browser).
        Returns the snapshot; raises ShapesError if the disk copy is corrupt."""
        with self._tx:
            snap, changed = self._current_locked()
        if changed and self.on_change:
            self.on_change(snap)
        return snap

    def transact(self, fn, base_sha=None):
        """Run fn(doc) on a copy of the current doc and save the result.
        Returns (fn's result, new snapshot)."""
        with self._tx:
            cur, adopted = self._current_locked()
            if base_sha is not None and base_sha != cur.sha:
                raise ShapesConflict(cur.sha)
            doc = cur.doc()
            result = fn(doc)
            data = serialize_shapes(doc)          # ValueError on NaN
            if shapes_sha(data) == cur.sha:
                snap = cur
            else:
                sha = write_bytes_atomic(self.path, data)
                snap = Snapshot(doc, sha)
                self._snap = snap
                adopted = True
        if adopted and self.on_change:
            self.on_change(snap)
        return result, snap

    # ---- obstacle transactions ----

    def add_obstacle(self, lat1, lon1, lat2, lon2, label=None, source=None,
                     meta=None, base_sha=None):
        ob = normalize_obstacle(lat1, lon1, lat2, lon2, label, source, meta)
        if ob is None:
            raise ValueError("bad obstacle corners")
        return self.add_obstacles([ob], base_sha=base_sha)[0]

    def add_building(self, vertices, label=None, source=None, meta=None,
                     base_sha=None):
        ob = normalize_polygon_obstacle(vertices, label, source, meta)
        if ob is None:
            raise ValueError("bad footprint")
        return self.add_obstacles([ob], base_sha=base_sha)[0]

    def add_obstacles(self, records, replace_ids=(), survey=None,
                      base_sha=None):
        """Bulk add (the auto map's Confirm is ONE transaction = one save =
        one reload hint). `replace_ids` are deleted in the same step; facades
        that pointed at a replaced obstacle are left in place (they are inert
        for flight). Returns the new ids in input order."""
        clean = []
        for i, rec in enumerate(records):
            ob = normalize_record(rec)
            if ob is None:
                raise ValueError("record %d is not a valid obstacle" % i)
            clean.append(ob)
        drop = set(int(x) for x in replace_ids)

        def tx(doc):
            kept = [o for o in doc["obstacles"] if o["id"] not in drop]
            if len(kept) + len(clean) > MAX_OBSTACLES:
                raise ValueError("obstacle cap reached (%d max)" % MAX_OBSTACLES)
            ids = _alloc_ids(doc, len(clean))
            added = []
            for ob, new_id in zip(clean, ids):
                rec = dict(ob)
                rec["id"] = new_id
                added.append(rec)
            doc["obstacles"] = kept + added
            if survey:
                sid = survey.get("id")
                doc["surveys"] = ([s for s in doc["surveys"]
                                   if s.get("id") != sid]
                                  + [dict(survey)])[-MAX_SURVEYS:]
            return ids
        ids, _ = self.transact(tx, base_sha)
        return ids

    def replace_obstacle(self, old_id, record, base_sha=None):
        """Swap one obstacle for another (snap: drawn rectangle -> true
        outline). Facades pointing at the old id follow the new one."""
        ob = normalize_record(record)
        if ob is None:
            raise ValueError("bad replacement obstacle")
        old_id = int(old_id)

        def tx(doc):
            if not any(o["id"] == old_id for o in doc["obstacles"]):
                raise KeyError(old_id)
            new_id = _alloc_ids(doc, 1)[0]
            rec = dict(ob)
            rec["id"] = new_id
            doc["obstacles"] = ([o for o in doc["obstacles"]
                                 if o["id"] != old_id] + [rec])
            doc["facades"] = [dict(f, obstacle_id=new_id)
                              if f.get("obstacle_id") == old_id else f
                              for f in doc["facades"]]
            return new_id
        new_id, _ = self.transact(tx, base_sha)
        return new_id

    def set_obstacle_meta(self, ob_id, meta, base_sha=None):
        from olfati_saber import clean_obstacle_meta
        clean = clean_obstacle_meta(meta)
        ob_id = int(ob_id)

        def tx(doc):
            out, hit = [], False
            for o in doc["obstacles"]:
                if o["id"] == ob_id:
                    o = dict(o)
                    o.update(clean)
                    hit = True
                out.append(o)
            doc["obstacles"] = out
            return hit
        hit, _ = self.transact(tx, base_sha)
        return hit

    def delete_obstacles(self, ids, base_sha=None):
        drop = set(int(x) for x in ids)

        def tx(doc):
            before = len(doc["obstacles"])
            doc["obstacles"] = [o for o in doc["obstacles"]
                                if o["id"] not in drop]
            return before - len(doc["obstacles"])
        n, _ = self.transact(tx, base_sha)
        return n

    def delete_obstacle(self, ob_id, base_sha=None):
        return self.delete_obstacles([ob_id], base_sha)

    def clear_obstacles(self, origin=None, base_sha=None):
        """origin None = all, "auto" = only auto-map blocks, "manual" = only
        the rest (absent origin counts as manual)."""
        if origin not in (None, "auto", "manual"):
            raise ValueError("bad origin")

        def keep(o):
            if origin is None:
                return False
            is_auto = o.get("origin") == "auto"
            return is_auto if origin == "manual" else not is_auto

        def tx(doc):
            before = len(doc["obstacles"])
            doc["obstacles"] = [o for o in doc["obstacles"] if keep(o)]
            if origin in (None, "auto"):
                live = set(o.get("survey") for o in doc["obstacles"])
                doc["surveys"] = [s for s in doc["surveys"]
                                  if s.get("id") in live]
            return before - len(doc["obstacles"])
        n, _ = self.transact(tx, base_sha)
        return n

    # ---- facades / geofence ----

    def add_facade(self, p1, p2, obstacle_id=None, label=None, source=None,
                   base_sha=None):
        pair = validate_facade(p1, p2)
        if pair is None:
            raise ValueError("bad facade")

        def tx(doc):
            if len(doc["facades"]) >= MAX_FACADES:
                raise ValueError("facade cap reached (%d max)" % MAX_FACADES)
            rec = {"id": max([f["id"] for f in doc["facades"]] or [0]) + 1,
                   "p1": pair[0], "p2": pair[1]}
            if obstacle_id is not None:
                rec["obstacle_id"] = int(obstacle_id)
            if label:
                rec["label"] = str(label)[:80]
            if source:
                rec["source"] = str(source)[:120]
            doc["facades"] = doc["facades"] + [rec]
            return rec["id"]
        fa_id, _ = self.transact(tx, base_sha)
        return fa_id

    def delete_facade(self, fa_id, base_sha=None):
        fa_id = int(fa_id)

        def tx(doc):
            doc["facades"] = [f for f in doc["facades"] if f["id"] != fa_id]
        self.transact(tx, base_sha)

    def clear_facades(self, base_sha=None):
        def tx(doc):
            doc["facades"] = []
        self.transact(tx, base_sha)

    def set_geofence(self, vertices, base_sha=None):
        fence = validate_fence(vertices)
        if fence is None:
            raise ValueError("bad geofence")

        def tx(doc):
            doc["geofence"] = fence
        self.transact(tx, base_sha)

    def clear_geofence(self, base_sha=None):
        def tx(doc):
            doc["geofence"] = None
        self.transact(tx, base_sha)


class ShapesReader(object):
    """The controller's side: read when told, keep the last good snapshot.

    `reload()` is cheap when nothing changed (one file read + sha). It never
    replaces a good snapshot with a corrupt file - it sets `error` instead,
    which the Start interlock refuses on."""

    def __init__(self, path):
        self.path = os.path.abspath(path)
        self._lock = threading.Lock()
        self._snap = Snapshot(empty_shapes_doc(), None)
        self.error = None
        self.reload()

    def snapshot(self):
        return self._snap

    def reload(self):
        """Re-read the file if it changed. True when a new snapshot was
        adopted."""
        with self._lock:
            try:
                data = read_file_bytes(self.path)
            except FileNotFoundError:
                data = None
            except OSError as e:
                self.error = "unreadable: %s" % e
                return False
            sha = shapes_sha(data)
            if sha == self._snap.sha:
                self.error = None
                return False
            try:
                doc = (parse_shapes(data) if data is not None
                       else empty_shapes_doc())
            except ShapesError as e:
                self.error = "corrupt: %s" % e
                return False
            self._snap = Snapshot(doc, sha)
            self.error = None
            return True

    def check_for_start(self, gui_sha_given=False, gui_sha=None):
        """The arm-edge check. Re-reads the disk (adopting a change), then
        refuses on a corrupt file or on a GUI that shows something else.
        Returns (ok, reason)."""
        self.reload()
        if self.error:
            return False, "shapes.json %s" % self.error
        if gui_sha_given and gui_sha != self._snap.sha:
            return False, ("the GUI shows shapes %s but the file holds %s - "
                           "wait for the map to sync and press Start again"
                           % (gui_sha, self._snap.sha))
        return True, ""


# ---------- self-check ----------

def _selftest():
    import shutil
    import tempfile

    ok = [True]

    def check(name, cond, detail=""):
        print("  {:<56} {}{}".format(name, "PASS" if cond else "FAIL",
                                     "" if cond else "  <- " + str(detail)))
        if not cond:
            ok[0] = False

    lat0, lon0 = 46.5197, 6.5665
    d = 1e-4

    def box(i, size=1.0):
        la, lo = lat0 + i * 3 * d, lon0
        return [[la, lo], [la, lo + size * d], [la + size * d, lo + size * d],
                [la + size * d, lo]]

    tmpdir = tempfile.mkdtemp(prefix="shapes_sync_selftest_")
    try:
        path = os.path.join(tmpdir, "shapes.json")
        w = ShapesWriter(path, owner_info="selftest")
        changes = []
        w.on_change = lambda snap: changes.append(snap.sha)
        check("empty start: no file, sha None", w.snapshot().sha is None)

        a = w.add_building(box(0), "A", "test")
        rect = w.add_obstacle(lat0, lon0 + 5 * d, lat0 + d, lon0 + 6 * d)
        check("ids 1, 2", (a, rect) == (1, 2), (a, rect))
        r = ShapesReader(path)
        check("reader sees the writer's sha", r.snapshot().sha == w.snapshot().sha)
        check("on_change fired once per save", len(changes) == 2, changes)

        ids = w.add_obstacles(
            [{"vertices": box(i), "origin": "auto", "height_m": 10 + i,
              "survey": "s1"} for i in range(1, 4)],
            survey={"id": "s1", "note": "test"})
        check("bulk add = one save", len(changes) == 3 and ids == [3, 4, 5],
              (changes, ids))
        check("bulk add keeps metadata",
              w.snapshot().obstacles[-1].get("height_m") == 13)

        w.delete_obstacles([5])
        new = w.add_building(box(9), "B")
        check("deleted ids are never reused", new == 6, new)

        stale = w.snapshot().sha
        w.add_building(box(10), "C")
        try:
            w.add_building(box(11), "D", base_sha=stale)
            conflict = False
        except ShapesConflict:
            conflict = True
        check("stale base_sha -> ShapesConflict (no lost update)", conflict)

        # External edit: adopted, not overwritten.
        doc, _ = load_shapes_doc(path)
        doc["obstacles"] = doc["obstacles"] + [dict(
            normalize_polygon_obstacle(box(20), "HAND"), id=99)]
        write_bytes_atomic(path, serialize_shapes(doc))
        w.add_building(box(21), "E")
        labels = [o.get("label") for o in w.snapshot().obstacles]
        check("external edit adopted, then the new edit applied",
              "HAND" in labels and "E" in labels, labels)
        check("ids continue past the external record",
              w.snapshot().obstacles[-1]["id"] == 100,
              w.snapshot().obstacles[-1]["id"])

        n_auto = w.clear_obstacles(origin="auto")
        snap = w.snapshot()
        check("clear auto keeps manual",
              n_auto == 2 and all(o.get("origin") != "auto"
                                  for o in snap.obstacles), n_auto)
        check("clear auto drops orphaned surveys", snap.surveys == [],
              snap.surveys)

        # Reader: reload on change; corrupt file keeps the previous snapshot.
        check("reader reload adopts the change", r.reload() is True)
        good = r.snapshot()
        with open(path, "wb") as fh:
            fh.write(b'{"obstacles": [{"id": 1}]}')
        check("corrupt file: reader keeps the previous snapshot",
              r.reload() is False and r.snapshot() is good
              and r.error is not None, r.error)
        ok_start, why = r.check_for_start()
        check("corrupt file: Start refused", not ok_start, why)

        # Writer restart on a corrupt file: moved aside, .bak restored.
        w.close()
        w2 = ShapesWriter(path)
        check("writer restores .bak over a corrupt file",
              w2.snapshot().notice and "restored" in w2.snapshot().notice
              and len(w2.snapshot().obstacles) > 0, w2.snapshot().notice)
        check("corrupt copy kept aside",
              any(".corrupt-" in f for f in os.listdir(tmpdir)))
        check("reader recovers once the file is good again",
              r.reload() is True and r.error is None)
        ok_start, why = r.check_for_start(True, w2.snapshot().sha)
        check("Start ok when GUI sha == disk sha", ok_start, why)
        ok_start, _ = r.check_for_start(True, "deadbeefdeadbeef")
        check("Start refused when the GUI shows something else", not ok_start)

        # Single instance.
        try:
            ShapesWriter(path)
            locked = False
        except ShapesLocked as e:
            locked = "pid" in str(e)
        check("second writer refused (names the owner)", locked)

        # Concurrency: a reader hammering reload while the writer saves.
        errors = []
        stop = threading.Event()

        def hammer():
            while not stop.is_set():
                try:
                    r.reload()
                    if r.error:
                        errors.append(r.error)
                except Exception as e:      # noqa: BLE001
                    errors.append(repr(e))
        t = threading.Thread(target=hammer)
        t.start()
        for i in range(40):
            w2.add_building(box(30 + i), "L%d" % i)
        stop.set()
        t.join()
        r.reload()
        check("40 saves under a hammering reader: no errors",
              not errors and r.snapshot().sha == w2.snapshot().sha,
              errors[:3])

        try:
            w2.add_obstacles([{"vertices": box(0)}] * (MAX_OBSTACLES + 1))
            capped = False
        except ValueError:
            capped = True
        check("cap enforced on bulk add", capped)
        w2.close()
    finally:
        shutil.rmtree(tmpdir, ignore_errors=True)

    print("\n%s" % ("ALL PASS" if ok[0] else "FAILURES ABOVE"))
    return 0 if ok[0] else 1


if __name__ == "__main__":
    import sys
    print("shapes_sync self-check")
    sys.exit(_selftest())
