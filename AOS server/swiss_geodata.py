"""
Swiss open geodata for the automatic building-obstacle map
==========================================================
Data ACCESS only (download, cache, decode, reproject). The processing that
turns it into obstacles lives in auto_obstacles.py. WHY these sources and not
the others (swissBUILDINGS3D, swissTLM3D, vector tiles, GWR, the raw LiDAR
point cloud...) is written up in OBSTACLE_DATA_SOURCES.md — read that before
swapping one out.

  Footprints   cadastral survey (amtliche Vermessung / AV), "Bodenbedeckung"
               layer ms:LCSF where Art = 'Gebaeude', from the geodienste.ch
               WFS: the official, surveyed GROUND outline of every building
               with its federal EGID. OSM Overpass is the fallback.
  Heights      swissSURFACE3D Raster (DSM, 0.5 m) minus swissALTI3D (DTM, 2 m),
               both 1 km Cloud-Optimized GeoTIFF tiles from swisstopo's STAC
               API. The DSM is the classified LiDAR point cloud gridded; it
               needs no native libraries, the point cloud (LAZ/COPC) would.

Everything is cached under geodata_cache/ (gitignored, size-capped), so a site
prepared at the office answers in the field with no network — `offline=True`
makes every call cache-only.

Coordinates: LV95 (EPSG:2056) <-> WGS84 is done here with swisstopo's rigorous
formulas (no pyproj): ellipsoid -> ECEF -> CH1903+ datum shift -> Bessel ->
Swiss oblique Mercator. Checked against swisstopo's REFRAME service to < 2 cm
(self-test fixtures). Like REFRAME and every Swiss web map, "WGS84" here means
ETRS89/CHTRS95; DJI's GNSS (ITRF, current epoch) sits ~0.8 m from that in 2026,
far below its own 1-2 m error. Heights are LN02 (the DSM/DTM file names say so:
_2056_5728).

Fair use (swisstopo + geodienste.ch terms): STAC is the sanctioned bulk path;
api3 identify/find are interactive-only and are never crawled from here; the
cadastral WFS is kept to ~10 requests/minute and <= 500 m boxes (per-host
throttle, persisted on disk so separate processes share it). Every request
names this app in its User-Agent; `contact` (config, empty by default) adds an
address if the operator wants swisstopo to be able to reach them.

TLS: geodienste.ch's chain ends at "SwissSign Gold CA - G2", which a stock
Windows/Python 3.7 trust store may not hold until something else has fetched
it. certs/swisssign_gold_ca_g2.pem (public root, SHA-256 62:DD:0B:E9...7B:95)
is ADDED to the default store - verification is never disabled.

Stdlib at import time; numpy + OpenCV are imported inside the raster functions
only, so swarm_gui.py may import this for the cadastral "Pick building" lookup.

    python swiss_geodata.py                    # offline self-check
    python swiss_geodata.py probe LAT LON      # live probe (needs internet)
    python swiss_geodata.py probe LAT LON --offline   # same, cache only
"""

import hashlib
import json
import math
import os
import ssl
import struct
import threading
import time
import urllib.error
import urllib.parse
import urllib.request

__all__ = ["wgs84_to_lv95", "lv95_to_wgs84", "GeoData", "OfflineError",
           "GeoDataError", "DEFAULT_CACHE_DIR"]

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CACHE_DIR = os.path.join(HERE, "geodata_cache")
CERT_FILE = os.path.join(HERE, "certs", "swisssign_gold_ca_g2.pem")

STAC_ROOT = "https://data.geo.admin.ch/api/stac/v1"
DSM_COLLECTION = "ch.swisstopo.swisssurface3d-raster"
DTM_COLLECTION = "ch.swisstopo.swissalti3d"
AV_WFS = "https://geodienste.ch/db/av_0/deu"
# Vaud gates its cadastral DATA on geodienste.ch ("Freigabe erforderlich": the
# WFS answers an EMPTY collection there - verified at EPFL 2026-11-24), but
# publishes the same survey's building layer (vd.batiment, ORIGINE "MOVD") on
# the canton's public, queryable ArcGIS REST map service. Queried only when a
# box touches Vaud's (generous) LV95 extent.
VD_BUILDINGS = ("https://www.ogc.vd.ch/public/rest/services/OGC/wmsVD/"
                "MapServer/276/query")
VD_EXTENT_LV95 = (2490000.0, 1110000.0, 2600000.0, 1210000.0)
OVERPASS = ("https://overpass-api.de/api/interpreter",
            "https://overpass.kumi.systems/api/interpreter")

APP_UA = "LIS_Swarm-obstacle-map/1.0 (drone swarm ground station)"
# Version of the prepared "site index" (auto_obstacles.prepare). Bump it
# whenever the processing changes what a site index contains: the GUI then
# ignores (and re-prepares over) indexes made by older processing, instead of
# serving stale outlines from the cache. Kept here because both the stdlib GUI
# side (automap.py) and the numpy side (auto_obstacles.py) need it.
SITE_FORMAT_VERSION = 2
# Minimum spacing between requests per host (s). geodienste.ch's terms ask for
# ~10 requests/minute; Overpass instances rate-limit bursts.
HOST_MIN_INTERVAL_S = {"geodienste.ch": 6.5, "overpass-api.de": 1.0,
                       "overpass.kumi.systems": 1.0, "www.ogc.vd.ch": 1.0}
AV_MAX_BOX_M = 500.0
DEFAULT_CACHE_CAP_MB = 2048


class GeoDataError(Exception):
    """A source could not deliver (network, HTTP, format)."""


class OfflineError(GeoDataError):
    """Offline mode and the data is not in the cache."""


# ---------------------------------------------------------------------------
# LV95 <-> WGS84 (swisstopo, "Formulas and constants for the calculation of
# the Swiss conformal cylindrical projection and for the transformation
# between coordinate systems")
# ---------------------------------------------------------------------------

_GRS80_A = 6378137.0
_GRS80_E2 = 0.00669438002290
_BESSEL_A = 6377397.155
_BESSEL_E2 = 0.006674372230614
_BESSEL_E = math.sqrt(_BESSEL_E2)
# CHTRS95 (= ETRS89 ~ "WGS84" of web maps) minus CH1903+, metres, ECEF.
_SHIFT = (674.374, 15.056, 405.346)
_PHI0 = math.radians(46.0 + 57.0 / 60 + 8.66 / 3600)
_LAM0 = math.radians(7.0 + 26.0 / 60 + 22.50 / 3600)
_ALPHA = math.sqrt(1 + _BESSEL_E2 / (1 - _BESSEL_E2) * math.cos(_PHI0) ** 4)
_B0 = math.asin(math.sin(_PHI0) / _ALPHA)
_R = (_BESSEL_A * math.sqrt(1 - _BESSEL_E2)
      / (1 - _BESSEL_E2 * math.sin(_PHI0) ** 2))
_K = (math.log(math.tan(math.pi / 4 + _B0 / 2))
      - _ALPHA * math.log(math.tan(math.pi / 4 + _PHI0 / 2))
      + _ALPHA * _BESSEL_E / 2
      * math.log((1 + _BESSEL_E * math.sin(_PHI0))
                 / (1 - _BESSEL_E * math.sin(_PHI0))))


def _geodetic_to_ecef(phi, lam, h, a, e2):
    n = a / math.sqrt(1 - e2 * math.sin(phi) ** 2)
    return ((n + h) * math.cos(phi) * math.cos(lam),
            (n + h) * math.cos(phi) * math.sin(lam),
            (n * (1 - e2) + h) * math.sin(phi))


def _ecef_to_geodetic(x, y, z, a, e2):
    lam = math.atan2(y, x)
    p = math.hypot(x, y)
    phi = math.atan2(z, p * (1 - e2))
    for _ in range(8):
        n = a / math.sqrt(1 - e2 * math.sin(phi) ** 2)
        h = p / math.cos(phi) - n
        phi = math.atan2(z, p * (1 - e2 * n / (n + h)))
    n = a / math.sqrt(1 - e2 * math.sin(phi) ** 2)
    return phi, lam, p / math.cos(phi) - n


def wgs84_to_lv95(lat, lon, h=0.0):
    """WGS84 (ETRS89) degrees -> LV95 (E, N) metres."""
    x, y, z = _geodetic_to_ecef(math.radians(lat), math.radians(lon), h,
                                _GRS80_A, _GRS80_E2)
    phi, lam, _ = _ecef_to_geodetic(x - _SHIFT[0], y - _SHIFT[1],
                                    z - _SHIFT[2], _BESSEL_A, _BESSEL_E2)
    s = (_ALPHA * math.log(math.tan(math.pi / 4 + phi / 2))
         - _ALPHA * _BESSEL_E / 2
         * math.log((1 + _BESSEL_E * math.sin(phi))
                    / (1 - _BESSEL_E * math.sin(phi))) + _K)
    b = 2 * (math.atan(math.exp(s)) - math.pi / 4)
    l = _ALPHA * (lam - _LAM0)
    l_bar = math.atan(math.sin(l) / (math.sin(_B0) * math.tan(b)
                                     + math.cos(_B0) * math.cos(l)))
    b_bar = math.asin(math.cos(_B0) * math.sin(b)
                      - math.sin(_B0) * math.cos(b) * math.cos(l))
    y_ = _R * l_bar
    x_ = _R / 2 * math.log((1 + math.sin(b_bar)) / (1 - math.sin(b_bar)))
    return 2600000.0 + y_, 1200000.0 + x_


def lv95_to_wgs84(e, n, h=0.0):
    """LV95 (E, N) metres -> WGS84 (ETRS89) (lat, lon) degrees."""
    y_ = e - 2600000.0
    x_ = n - 1200000.0
    l_bar = y_ / _R
    b_bar = 2 * (math.atan(math.exp(x_ / _R)) - math.pi / 4)
    b = math.asin(math.cos(_B0) * math.sin(b_bar)
                  + math.sin(_B0) * math.cos(b_bar) * math.cos(l_bar))
    l = math.atan(math.sin(l_bar) / (math.cos(_B0) * math.cos(l_bar)
                                     - math.sin(_B0) * math.tan(b_bar)))
    lam = _LAM0 + l / _ALPHA
    phi = b
    for _ in range(10):
        s = (1 / _ALPHA * (math.log(math.tan(math.pi / 4 + b / 2)) - _K)
             + _BESSEL_E * math.log(math.tan(
                 math.pi / 4 + math.asin(_BESSEL_E * math.sin(phi)) / 2)))
        phi = 2 * math.atan(math.exp(s)) - math.pi / 2
    x, y, z = _geodetic_to_ecef(phi, lam, h, _BESSEL_A, _BESSEL_E2)
    phi2, lam2, _ = _ecef_to_geodetic(x + _SHIFT[0], y + _SHIFT[1],
                                      z + _SHIFT[2], _GRS80_A, _GRS80_E2)
    return math.degrees(phi2), math.degrees(lam2)


def lv95_bbox_of_wgs84(lat_min, lon_min, lat_max, lon_max):
    """LV95 box containing a WGS84 box (corners + edge midpoints)."""
    pts = [wgs84_to_lv95(la, lo)
           for la in (lat_min, 0.5 * (lat_min + lat_max), lat_max)
           for lo in (lon_min, 0.5 * (lon_min + lon_max), lon_max)]
    return (min(p[0] for p in pts), min(p[1] for p in pts),
            max(p[0] for p in pts), max(p[1] for p in pts))


def wgs84_bbox_of_lv95(e_min, n_min, e_max, n_max):
    pts = [lv95_to_wgs84(e, n) for e in (e_min, e_max) for n in (n_min, n_max)]
    return (min(p[0] for p in pts), min(p[1] for p in pts),
            max(p[0] for p in pts), max(p[1] for p in pts))


# ---------------------------------------------------------------------------
# Minimal GeoTIFF tag reader (georeference + NoData; pixels come from OpenCV)
# ---------------------------------------------------------------------------

_TIFF_TYPES = {1: ("B", 1), 2: ("s", 1), 3: ("H", 2), 4: ("I", 4),
               5: ("II", 8), 11: ("f", 4), 12: ("d", 8), 16: ("Q", 8)}


def read_tiff_tags(data):
    """{tag: value} of the FIRST IFD of a classic or Big TIFF held in `data`
    (bytes of at least the header + first IFD). Values: tuple of numbers, or
    str for ASCII."""
    bo = {b"II": "<", b"MM": ">"}.get(data[:2])
    if bo is None:
        raise GeoDataError("not a TIFF")
    version = struct.unpack(bo + "H", data[2:4])[0]
    big = version == 43
    if big:
        ifd = struct.unpack(bo + "Q", data[8:16])[0]
        n = struct.unpack(bo + "Q", data[ifd:ifd + 8])[0]
        pos, esize, cfmt, vsize = ifd + 8, 20, "Q", 8
    elif version == 42:
        ifd = struct.unpack(bo + "I", data[4:8])[0]
        n = struct.unpack(bo + "H", data[ifd:ifd + 2])[0]
        pos, esize, cfmt, vsize = ifd + 2, 12, "I", 4
    else:
        raise GeoDataError("unknown TIFF version %d" % version)
    tags = {}
    for i in range(n):
        ent = data[pos + i * esize: pos + (i + 1) * esize]
        tag, typ = struct.unpack(bo + "HH", ent[:4])
        count = struct.unpack(bo + cfmt, ent[4:4 + vsize])[0]
        if typ not in _TIFF_TYPES:
            continue
        fmt, size = _TIFF_TYPES[typ]
        total = size * count
        if total <= vsize:
            raw = ent[4 + vsize: 4 + vsize + total]
        else:
            off = struct.unpack(bo + cfmt, ent[4 + vsize: 4 + 2 * vsize])[0]
            raw = data[off: off + total]
            if len(raw) < total:
                continue                     # outside the bytes we were given
        if typ == 2:
            tags[tag] = raw.split(b"\0", 1)[0].decode("latin-1")
        elif typ == 5:
            vals = struct.unpack(bo + "I" * (2 * count), raw)
            tags[tag] = tuple(vals[k] / float(vals[k + 1] or 1)
                              for k in range(0, len(vals), 2))
        else:
            tags[tag] = struct.unpack(bo + fmt * count, raw)
    return tags


def geotiff_georef(tags):
    """(west, north, px, py, nodata) of a north-up GeoTIFF: the top-left
    corner of the top-left pixel (PixelIsArea) and the pixel size."""
    try:
        sx, sy = tags[33550][0], tags[33550][1]
        i, j, _, x, y, _ = tags[33922][:6]
    except (KeyError, IndexError, ValueError):
        raise GeoDataError("GeoTIFF without ModelPixelScale/ModelTiepoint")
    west = x - i * sx
    north = y + j * sy
    nodata = None
    if 42113 in tags:
        try:
            nodata = float(str(tags[42113]).strip())
        except ValueError:
            pass
    return west, north, sx, sy, nodata


# ---------------------------------------------------------------------------
# The access object
# ---------------------------------------------------------------------------

def _atomic_write(path, data):
    d = os.path.dirname(path)
    if d and not os.path.isdir(d):
        os.makedirs(d, exist_ok=True)
    tmp = "%s.tmp-%d-%d" % (path, os.getpid(), threading.get_ident())
    with open(tmp, "wb") as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def _ssl_context():
    ctx = ssl.create_default_context()
    if os.path.isfile(CERT_FILE):
        try:
            ctx.load_verify_locations(cafile=CERT_FILE)
        except (OSError, ssl.SSLError):
            pass
    return ctx


class GeoData(object):
    """Cached, throttled, optionally offline access to the sources above.
    Thread-safe enough for one worker process; the on-disk cache and the
    throttle file are shared safely between processes (atomic writes)."""

    def __init__(self, cache_dir=DEFAULT_CACHE_DIR, offline=False, contact="",
                 cache_cap_mb=DEFAULT_CACHE_CAP_MB, log=None):
        self.cache_dir = os.path.abspath(cache_dir)
        self.offline = bool(offline)
        self.ua = APP_UA if not contact else "%s; %s" % (APP_UA, contact)
        self.cache_cap = int(cache_cap_mb) * 1024 * 1024
        self._ctx = _ssl_context()
        self._lock = threading.Lock()
        self.log = log or (lambda msg: None)

    # ---- low level ----

    def _path(self, *parts):
        return os.path.join(self.cache_dir, *parts)

    def _throttle(self, host):
        gap = HOST_MIN_INTERVAL_S.get(host)
        if not gap:
            return
        tf = self._path("throttle.json")
        with self._lock:
            try:
                with open(tf, "r", encoding="utf-8") as f:
                    last = json.load(f)
            except (OSError, ValueError):
                last = {}
            wait = float(last.get(host, 0.0)) + gap - time.time()
            if wait > 0:
                self.log("waiting %.1f s (fair use: %s)" % (wait, host))
                time.sleep(wait)
            last[host] = time.time()
            try:
                _atomic_write(tf, json.dumps(last).encode("utf-8"))
            except OSError:
                pass

    def http_get(self, url, timeout=30.0, data=None, retries=2):
        """GET (or POST with `data`) -> bytes. Raises OfflineError /
        GeoDataError. 429/5xx are retried with backoff; 403 is not (a fair-use
        block must not be hammered)."""
        if self.offline:
            raise OfflineError("offline: %s" % url.split("?")[0])
        host = urllib.parse.urlsplit(url).hostname or ""
        err = None
        for attempt in range(retries + 1):
            self._throttle(host)
            req = urllib.request.Request(
                url, data=data, headers={"User-Agent": self.ua})
            try:
                with urllib.request.urlopen(req, timeout=timeout,
                                            context=self._ctx) as r:
                    return r.read()
            except urllib.error.HTTPError as e:
                err = "%s: HTTP %s" % (host, e.code)
                if e.code == 403 or e.code == 404 or e.code < 429:
                    break
            except Exception as e:        # timeout, DNS, TLS, reset
                err = "%s: %s" % (host, e)
            time.sleep(1.5 * (attempt + 1))
        raise GeoDataError(err or "request failed")

    def _cached_json(self, rel, fetch):
        """JSON cached at rel; fetch() is called (online) on a miss."""
        p = self._path(rel)
        if os.path.isfile(p):
            try:
                with open(p, "r", encoding="utf-8") as f:
                    return json.load(f)
            except (OSError, ValueError):
                pass
        obj = fetch()
        _atomic_write(p, json.dumps(obj).encode("utf-8"))
        return obj

    # ---- STAC: which tile file holds the LiDAR / terrain at a place ----

    def tile_keys(self, e_min, n_min, e_max, n_max):
        """1 km tile keys "EEEE-NNNN" (south-west corner, km) covering a box."""
        keys = []
        for ek in range(int(math.floor(e_min / 1000.0)),
                        int(math.floor((e_max - 1e-6) / 1000.0)) + 1):
            for nk in range(int(math.floor(n_min / 1000.0)),
                            int(math.floor((n_max - 1e-6) / 1000.0)) + 1):
                keys.append("%d-%d" % (ek, nk))
        return keys

    def stac_asset(self, collection, key, gsd):
        """The newest-year asset of `collection` for tile `key` at `gsd` m:
        {"href", "year", "item"}; None when swisstopo has no such tile
        (outside Switzerland). Cached per tile, so it works offline."""
        rel = os.path.join("stac", collection, "%s_%s.json" % (key, gsd))

        def fetch():
            ek, nk = (int(v) for v in key.split("-"))
            la0, lo0 = lv95_to_wgs84(ek * 1000 + 500, nk * 1000 + 500)
            url = ("%s/collections/%s/items?bbox=%.6f,%.6f,%.6f,%.6f&limit=100"
                   % (STAC_ROOT, collection, lo0 - 1e-5, la0 - 1e-5,
                      lo0 + 1e-5, la0 + 1e-5))
            doc = json.loads(self.http_get(url).decode("utf-8"))
            best = None
            gtag = "_%s_2056" % (("%g" % gsd))
            for feat in doc.get("features") or []:
                fid = feat.get("id", "")
                if not fid.endswith("_" + key):
                    continue
                try:
                    year = int(fid.split("_")[-2])
                except (ValueError, IndexError):
                    continue
                for name, asset in (feat.get("assets") or {}).items():
                    if (name.endswith(".tif") and gtag in name
                            and (best is None or year > best["year"])):
                        best = {"href": asset["href"], "year": year,
                                "item": fid}
            return best or {"href": None}
        rec = self._cached_json(rel, fetch)
        return rec if rec and rec.get("href") else None

    def tile_file(self, href):
        """Local path of a whole COG tile, downloading it once."""
        name = href.rsplit("/", 1)[-1]
        coll = href.split("/")[3] if href.count("/") >= 4 else "misc"
        p = self._path("tiles", coll, name)
        if os.path.isfile(p):
            try:
                os.utime(p, None)           # LRU touch
            except OSError:
                pass
            return p
        self.log("downloading %s" % name)
        data = self.http_get(href, timeout=180.0)
        _atomic_write(p, data)
        self._enforce_cap(keep=p)
        return p

    def _enforce_cap(self, keep=None):
        root = self._path("tiles")
        files = []
        for d, _, names in os.walk(root):
            for n in names:
                fp = os.path.join(d, n)
                try:
                    st = os.stat(fp)
                except OSError:
                    continue
                files.append((st.st_mtime, st.st_size, fp))
        total = sum(f[1] for f in files)
        for _, size, fp in sorted(files):
            if total <= self.cache_cap:
                break
            if fp == keep:
                continue
            try:
                os.remove(fp)
                total -= size
            except OSError:
                pass

    def read_tile(self, path):
        """(array float32 with NaN for NoData, (west, north, px, py))."""
        import numpy as np
        import cv2
        with open(path, "rb") as f:
            head = f.read(65536)
        west, north, px, py, nodata = geotiff_georef(read_tiff_tags(head))
        buf = np.fromfile(path, dtype=np.uint8)
        arr = cv2.imdecode(buf, cv2.IMREAD_UNCHANGED)
        if arr is None or arr.ndim != 2:
            raise GeoDataError("OpenCV could not decode %s"
                               % os.path.basename(path))
        arr = arr.astype(np.float32, copy=False)
        if nodata is not None:
            arr[arr == nodata] = np.nan
        arr[arr < -1000] = np.nan
        return arr, (west, north, px, py)

    def raster_window(self, collection, gsd, e_min, n_min, e_max, n_max,
                      progress=None):
        """Mosaic of the newest tiles of `collection` at `gsd` covering the
        LV95 box, snapped outward to the pixel grid. Returns (array, west,
        north, gsd, years) - NaN where no data. years = {tile: year}."""
        import numpy as np
        west = math.floor(e_min / gsd) * gsd
        north = math.ceil(n_max / gsd) * gsd
        east = math.ceil(e_max / gsd) * gsd
        south = math.floor(n_min / gsd) * gsd
        w = int(round((east - west) / gsd))
        h = int(round((north - south) / gsd))
        out = np.full((h, w), np.nan, dtype=np.float32)
        years = {}
        keys = self.tile_keys(west, south, east, north)
        for k, key in enumerate(keys):
            if progress:
                progress(k, len(keys), key)
            asset = self.stac_asset(collection, key, gsd)
            if asset is None:
                continue
            arr, (tw, tn, px, py) = self.read_tile(self.tile_file(asset["href"]))
            if abs(px - gsd) > 1e-6 or abs(py - gsd) > 1e-6:
                raise GeoDataError("%s: pixel %g m, expected %g"
                                   % (asset["item"], px, gsd))
            years[key] = asset["year"]
            # Overlap of this tile with the window, in window pixel indices.
            c0 = int(round((tw - west) / gsd))
            r0 = int(round((north - tn) / gsd))
            rs, cs = max(0, r0), max(0, c0)
            re_, ce = min(h, r0 + arr.shape[0]), min(w, c0 + arr.shape[1])
            if rs >= re_ or cs >= ce:
                continue
            out[rs:re_, cs:ce] = arr[rs - r0:re_ - r0, cs - c0:ce - c0]
        return out, west, north, gsd, years

    # ---- cadastral survey (AV) building footprints ----

    def cadastre_buildings(self, e_min, n_min, e_max, n_max, progress=None):
        """Every cadastral building intersecting the LV95 box, from all
        providers that cover it: [{"id", "egid", "ring": [(e, n), ...],
        "provider"}], deduplicated (a building on both is kept once).

        Returns (buildings, report) where report = {provider: "ok" | error
        text} - a provider that FAILED is not the same as one that answered
        "no buildings here", and the caller must be able to tell (a silently
        empty cadastre would mean silently unprotected buildings)."""
        report = {}
        out = {}
        providers = [("geodienste", self._fetch_geodienste)]
        if _boxes_overlap((e_min, n_min, e_max, n_max), VD_EXTENT_LV95):
            # "vd2": the cache of the first version still held underground
            # buildings; a new name makes the old cache unreachable.
            providers.append(("vd2", self._fetch_vd))
        boxes = _split_box(e_min, n_min, e_max, n_max, AV_MAX_BOX_M)
        total = len(boxes) * len(providers)
        k = 0
        for name, fetch in providers:
            try:
                for box in boxes:
                    if progress:
                        progress(k, total, "cadastre (%s)" % name)
                    k += 1
                    for feat in self._cadastre_box(name, fetch, box):
                        # Same building from two providers: keep one. Key on
                        # EGID + rounded centroid (an EGID can own several
                        # polygons; a polygon without EGID keys on centroid).
                        ce = sum(p[0] for p in feat["ring"]) / len(feat["ring"])
                        cn = sum(p[1] for p in feat["ring"]) / len(feat["ring"])
                        dkey = "%s@%d,%d" % (feat.get("egid"), round(ce),
                                             round(cn))
                        out.setdefault(dkey, feat)
                report[name] = "ok"
            except OfflineError as e:
                report[name] = "offline, not cached"
            except GeoDataError as e:
                report[name] = str(e)
        return list(out.values()), report

    def _cadastre_box(self, provider, fetch, box):
        hit = self._cached_cover(provider, box)
        if hit is not None:
            return [ft for ft in hit if _ring_hits_box(ft["ring"], *box)]
        feats = fetch(*box)
        self._store_cover(provider, box, feats)
        return feats

    def _cached_cover(self, provider, box):
        idx_p = self._path("cadastre", provider, "index.json")
        try:
            with open(idx_p, "r", encoding="utf-8") as f:
                idx = json.load(f)
        except (OSError, ValueError):
            return None
        for rec in reversed(idx):
            b = rec["box"]
            if (b[0] <= box[0] + 1e-3 and b[1] <= box[1] + 1e-3
                    and b[2] >= box[2] - 1e-3 and b[3] >= box[3] - 1e-3):
                try:
                    with open(self._path("cadastre", provider, rec["file"]),
                              "r", encoding="utf-8") as f:
                        return json.load(f)
                except (OSError, ValueError):
                    continue
        return None

    def _store_cover(self, provider, box, feats):
        name = hashlib.sha1(("%.1f,%.1f,%.1f,%.1f" % tuple(box))
                            .encode()).hexdigest()[:16] + ".json"
        _atomic_write(self._path("cadastre", provider, name),
                      json.dumps(feats).encode("utf-8"))
        idx_p = self._path("cadastre", provider, "index.json")
        with self._lock:
            try:
                with open(idx_p, "r", encoding="utf-8") as f:
                    idx = json.load(f)
            except (OSError, ValueError):
                idx = []
            idx = [r for r in idx if r.get("file") != name]
            idx.append({"box": list(box), "file": name, "t": time.time()})
            _atomic_write(idx_p, json.dumps(idx[-2000:]).encode("utf-8"))

    def _fetch_geodienste(self, e0, n0, e1, n1):
        """Cadastral 'Bodenbedeckung' (ms:LCSF), Art = 'Gebaeude', from the
        geodienste.ch WFS. Cantons that gate their data (VD, NE, ...) simply
        return nothing here."""
        feats = []
        start = 0
        while True:
            q = urllib.parse.urlencode({
                "SERVICE": "WFS", "VERSION": "2.0.0", "REQUEST": "GetFeature",
                "TYPENAMES": "ms:LCSF",
                "BBOX": "%.2f,%.2f,%.2f,%.2f,urn:ogc:def:crs:EPSG::2056"
                        % (e0, n0, e1, n1),
                "SRSNAME": "urn:ogc:def:crs:EPSG::2056",
                "OUTPUTFORMAT": "application/json; subtype=geojson",
                "COUNT": "2000", "STARTINDEX": str(start)})
            doc = json.loads(self.http_get(AV_WFS + "?" + q,
                                           timeout=60.0).decode("utf-8"))
            page = doc.get("features") or []
            for ft in page:
                props = ft.get("properties") or {}
                if props.get("Art") != "Gebaeude":
                    continue
                feats.extend(_geojson_rings(
                    ft, props.get("GWR_EGID"), "geodienste",
                    "%s-%s" % (props.get("Kanton") or "", ft.get("id"))))
            if len(page) < 2000:
                break
            start += len(page)
        return feats

    def _fetch_vd(self, e0, n0, e1, n1):
        """Canton of Vaud: building layer vd.batiment (official survey,
        MOVD) from the canton's public ArcGIS REST map service."""
        feats = []
        offset = 0
        while True:
            q = urllib.parse.urlencode({
                "geometry": "%.2f,%.2f,%.2f,%.2f" % (e0, n0, e1, n1),
                "geometryType": "esriGeometryEnvelope", "inSR": "2056",
                "spatialRel": "esriSpatialRelIntersects",
                "outFields": "EGID,OBJECTID,GENRE_TXT,NOFED_NUMERO",
                "returnGeometry": "true", "outSR": "2056", "f": "geojson",
                "resultOffset": str(offset), "resultRecordCount": "2000"})
            doc = json.loads(self.http_get(VD_BUILDINGS + "?" + q,
                                           timeout=60.0).decode("utf-8"))
            if doc.get("error"):
                raise GeoDataError("vd: %s" % doc["error"])
            page = doc.get("features") or []
            for ft in page:
                props = ft.get("properties") or {}
                # vd.batiment also carries UNDERGROUND buildings ("batiment
                # s-sol": 36 of 102 at EPFL, verified 2026-11-24). They do not
                # stick out of the ground, so they are not obstacles; any part
                # that does (an entrance, a shaft) is still caught by the
                # LiDAR safety net in auto_obstacles.
                genre = str(props.get("GENRE_TXT") or "").lower()
                if "s-sol" in genre or "souterrain" in genre:
                    continue
                feats.extend(_geojson_rings(
                    ft, props.get("EGID"), "vd",
                    "VD-%s" % (props.get("OBJECTID") or ft.get("id"))))
            more = (doc.get("exceededTransferLimit")
                    or (doc.get("properties") or {}).get(
                        "exceededTransferLimit"))
            if not page or not more:
                break
            offset += len(page)
        return feats

    # ---- OSM fallback ----

    def osm_buildings(self, lat_min, lon_min, lat_max, lon_max):
        """OSM building rings in a WGS84 box (the fallback when the cadastre
        is unreachable): [{"id", "ring_wgs84", "label", "tags"}]. Cached by
        box, like the cadastre."""
        rel = os.path.join("osm", hashlib.sha1(
            ("%.6f,%.6f,%.6f,%.6f" % (lat_min, lon_min, lat_max, lon_max))
            .encode()).hexdigest()[:16] + ".json")

        def fetch():
            from building_footprint import _candidates
            q = ('[out:json][timeout:60];(way["building"](%.7f,%.7f,%.7f,%.7f);'
                 'relation["building"](%.7f,%.7f,%.7f,%.7f););out geom;'
                 % ((lat_min, lon_min, lat_max, lon_max) * 2))
            body = urllib.parse.urlencode({"data": q}).encode("utf-8")
            last = None
            for url in OVERPASS:
                try:
                    data = json.loads(self.http_get(url, timeout=90.0,
                                                    data=body).decode("utf-8"))
                    break
                except GeoDataError as e:
                    last = e
            else:
                raise last or GeoDataError("Overpass unreachable")
            return [{"id": c["source"], "ring_wgs84": c["vertices"],
                     "label": c["label"], "tags": c.get("tags") or {}}
                    for c in _candidates(data)]
        return self._cached_json(rel, fetch)

    # ---- api3 terrain height (live check only; never crawled) ----

    def api3_height(self, e, n):
        url = ("https://api3.geo.admin.ch/rest/services/height?easting=%.2f"
               "&northing=%.2f&sr=2056" % (e, n))
        return float(json.loads(self.http_get(url).decode("utf-8"))["height"])


def _ring_hits_box(ring, e0, n0, e1, n1):
    es = [p[0] for p in ring]
    ns = [p[1] for p in ring]
    return not (max(es) < e0 or min(es) > e1 or max(ns) < n0 or min(ns) > n1)


def _boxes_overlap(a, b):
    return not (a[2] < b[0] or a[0] > b[2] or a[3] < b[1] or a[1] > b[3])


def _split_box(e_min, n_min, e_max, n_max, step):
    boxes = []
    e = e_min
    while e < e_max - 1e-6:
        n = n_min
        while n < n_max - 1e-6:
            boxes.append((e, n, min(e + step, e_max), min(n + step, n_max)))
            n += step
        e += step
    return boxes


def _geojson_rings(feature, egid, provider, fid):
    """Outer rings (LV95) of a GeoJSON Polygon/MultiPolygon feature. Holes
    (courtyards) are dropped on purpose: auto_obstacles fills them anyway."""
    geom = feature.get("geometry") or {}
    if geom.get("type") == "Polygon":
        polys = [geom.get("coordinates") or []]
    elif geom.get("type") == "MultiPolygon":
        polys = geom.get("coordinates") or []
    else:
        return []
    try:
        egid = int(egid) if egid not in (None, "") else None
    except (TypeError, ValueError):
        egid = None
    out = []
    for pi, poly in enumerate(polys):
        if not poly or len(poly[0]) < 4:
            continue
        ring = [(float(c[0]), float(c[1])) for c in poly[0]]
        if ring[0] == ring[-1]:
            ring.pop()
        if len(ring) >= 3:
            out.append({"id": "%s#%d" % (fid, pi), "egid": egid,
                        "ring": ring, "provider": provider})
    return out


# ---------------------------------------------------------------------------
# self-check + live probe
# ---------------------------------------------------------------------------

# swisstopo REFRAME (geodesy.geo.admin.ch/reframe), fetched 2026-11-24.
_REFRAME_FWD = [
    ("Bern", 46.9466, 7.4440, 2600408.635174474, 1199501.6455999974),
    ("Zurich", 47.3781, 8.5402, 2683188.7422641325, 1248057.429976628),
    ("Geneva", 46.2044, 6.1432, 2500016.0114594633, 1117821.0588517769),
    ("Lugano", 46.0037, 8.9511, 2717161.185109146, 1095811.5377678375),
    ("St Moritz", 46.4908, 9.8370, 2784113.7992192265, 1151645.477327129),
    ("Basel", 47.5596, 7.5886, 2611287.8310699333, 1267664.8347411293),
    ("Lausanne", 46.5197, 6.5665, 2533075.421132874, 1152417.2416298105),
]
_REFRAME_INV = [
    (2600000.0, 1200000.0, 46.951082876677035, 7.438632495274896),
    (2533000.5, 1152000.25, 46.51594164394046, 6.565584313139697),
]


def _selftest():
    ok = [True]

    def check(name, cond, detail=""):
        print("  {:<58} {}{}".format(name, "PASS" if cond else "FAIL",
                                     "" if cond else "  <- " + str(detail)))
        if not cond:
            ok[0] = False

    worst = 0.0
    for name, lat, lon, e_ref, n_ref in _REFRAME_FWD:
        e, n = wgs84_to_lv95(lat, lon)
        worst = max(worst, math.hypot(e - e_ref, n - n_ref))
    check("WGS84 -> LV95 matches REFRAME (7 sites)", worst < 0.05,
          "%.3f m" % worst)
    worst = 0.0
    for e, n, lat_ref, lon_ref in _REFRAME_INV:
        lat, lon = lv95_to_wgs84(e, n)
        dn = (lat - lat_ref) * 111320.0
        de = (lon - lon_ref) * 111320.0 * math.cos(math.radians(lat))
        worst = max(worst, math.hypot(dn, de))
    check("LV95 -> WGS84 matches REFRAME", worst < 0.05, "%.3f m" % worst)
    rt = 0.0
    for name, lat, lon, _, _ in _REFRAME_FWD:
        la, lo = lv95_to_wgs84(*wgs84_to_lv95(lat, lon))
        rt = max(rt, abs(la - lat) * 111320, abs(lo - lon) * 76000)
    # ~1 mm residual is inherent, not an iteration fault: both directions
    # take h = 0 on their OWN ellipsoid (GRS80 forward, Bessel back), which
    # differ by ~50 m of height here.
    check("round trip < 5 mm", rt < 5e-3, "%.5f m" % rt)

    # Tag reader on a synthetic little-endian GeoTIFF header.
    def entry(tag, typ, count, val):
        return struct.pack("<HHI", tag, typ, count) + val
    doubles_ps = struct.pack("<3d", 0.5, 0.5, 0.0)
    doubles_tp = struct.pack("<6d", 0, 0, 0, 2533000.0, 1153000.0, 0)
    nod = b"-9999\0"
    n_ent = 5
    ifd_off = 8
    data_off = ifd_off + 2 + n_ent * 12 + 4
    blob_ps = data_off
    blob_tp = blob_ps + len(doubles_ps)
    blob_nd = blob_tp + len(doubles_tp)
    ifd = struct.pack("<H", n_ent)
    ifd += entry(256, 3, 1, struct.pack("<HH", 2000, 0))
    ifd += entry(257, 3, 1, struct.pack("<HH", 2000, 0))
    ifd += entry(33550, 12, 3, struct.pack("<I", blob_ps))
    ifd += entry(33922, 12, 6, struct.pack("<I", blob_tp))
    ifd += entry(42113, 2, len(nod), struct.pack("<I", blob_nd))
    ifd += struct.pack("<I", 0)
    tif = b"II*\0" + struct.pack("<I", ifd_off) + ifd + doubles_ps \
        + doubles_tp + nod
    tags = read_tiff_tags(tif)
    geo = geotiff_georef(tags)
    check("TIFF tag reader: size, georef, nodata",
          tags[256] == (2000,) and geo == (2533000.0, 1153000.0, 0.5, 0.5,
                                           -9999.0), (tags.get(256), geo))
    gd = GeoData(cache_dir=os.path.join(HERE, "geodata_cache"), offline=True)
    keys = gd.tile_keys(2532900, 1151900, 2534100, 1153100)
    check("tile keys: a 1.2 km box straddling km lines = 3x3 tiles",
          len(keys) == 9 and "2533-1152" in keys and "2534-1153" in keys, keys)
    check("tile keys: a box inside one tile = 1 tile",
          gd.tile_keys(2533100, 1152100, 2533900, 1152900) == ["2533-1152"])
    try:
        gd.http_get("https://example.invalid/")
        offline_ok = False
    except OfflineError:
        offline_ok = True
    check("offline mode never touches the network", offline_ok)
    check("bundled SwissSign root present", os.path.isfile(CERT_FILE))
    print("\n%s" % ("ALL PASS" if ok[0] else "FAILURES ABOVE"))
    return 0 if ok[0] else 1


def _probe(lat, lon, offline=False):
    import numpy as np
    gd = GeoData(offline=offline, log=lambda m: print("   ..", m))
    e, n = wgs84_to_lv95(lat, lon)
    print("probe %.6f, %.6f -> LV95 %.2f / %.2f%s"
          % (lat, lon, e, n, "  (OFFLINE: cache only)" if offline else ""))
    t0 = time.time()
    r = 60.0
    dsm, w0, n0, g, ydsm = gd.raster_window(DSM_COLLECTION, 0.5, e - r, n - r,
                                            e + r, n + r)
    dtm, w1, n1, g2, ydtm = gd.raster_window(DTM_COLLECTION, 2.0, e - r - 2,
                                             n - r - 2, e + r + 2, n + r + 2)
    print("  DSM tiles %s  DTM tiles %s  (%.1f s)"
          % (ydsm, ydtm, time.time() - t0))
    i = int((n0 - n) / 0.5)
    j = int((e - w0) / 0.5)
    i2 = int((n1 - n) / 2.0)
    j2 = int((e - w1) / 2.0)
    print("  at the point: DSM %.2f m, DTM %.2f m, height above ground %.2f m"
          % (dsm[i, j], dtm[i2, j2], dsm[i, j] - dtm[i2, j2]))
    print("  max surface within %.0f m: %.2f m (above DTM min %.2f m)"
          % (r, np.nanmax(dsm), np.nanmax(dsm) - np.nanmin(dtm)))
    if not offline:
        try:
            api = gd.api3_height(e, n)
            print("  swisstopo height service (DTM): %.2f m  -> difference "
                  "%.2f m" % (api, dtm[i2, j2] - api))
        except GeoDataError as err:
            print("  height service unavailable: %s" % err)
    t0 = time.time()
    try:
        b, rep = gd.cadastre_buildings(e - 100, n - 100, e + 100, n + 100)
        egids = sorted({x["egid"] for x in b if x["egid"]})
        by = {}
        for x in b:
            by[x["provider"]] = by.get(x["provider"], 0) + 1
        print("  cadastre: %d building polygon(s) within 100 m, %d EGIDs, "
              "by provider %s, report %s (%.1f s)"
              % (len(b), len(egids), by, rep, time.time() - t0))
    except GeoDataError as err:
        print("  cadastre unavailable: %s" % err)


if __name__ == "__main__":
    import sys
    args = sys.argv[1:]
    if args and args[0] == "probe" and len(args) >= 3:
        _probe(float(args[1]), float(args[2]), offline="--offline" in args)
        sys.exit(0)
    print("swiss_geodata self-check")
    sys.exit(_selftest())
