# Obstacle map: data sources, and why

This explains where the automatic building-obstacle map gets its data: what was chosen, what
was rejected, and the evidence for each. Read it before you swap a source or add one.
Everything here was checked live on **2026-11-24** at Bern (swisstopo/geodienste) and at
EPFL, Ecublens VD (the lab's flight site). Rerun the checks at the bottom before relying on
any number.

Code: `swiss_geodata.py` (access, cache, coordinates), `auto_obstacles.py` (processing, runs as
a subprocess), `automap.py` (GUI workflow), `building_footprint.py` (Pick building).

## What the map needs

1. **Where each building really is**: its outline at the ground. It must not shift with the
   lean of the satellite imagery.
2. **How tall it is.** Phase 1 obstacles are infinite columns, so heights are informational
   and feed the build filter. Phase 2 (height-aware avoidance) will rely on them.
3. **Access** from Python 3.7: stdlib, numpy and OpenCV only. No GDAL, pyproj, shapely or laspy.
4. **Offline use in the field.** Everything is cached under `geodata_cache/`.

## Selected

| Role | Source | Access | Why |
|---|---|---|---|
| Footprints | **Cadastral survey (AV / mensuration officielle)**, geodienste.ch WFS `https://geodienste.ch/db/av_0/deu`, layer `ms:LCSF` (Bodenbedeckung) where `Art='Gebaeude'` | WFS 2.0 `GetFeature`, `BBOX=…,urn:ogc:def:crs:EPSG::2056`, GeoJSON, `COUNT`/`STARTINDEX` paging | The official, surveyed **ground wall line** at mm precision, with the federal EGID. It doesn't lean like imagery and is accurate enough for PLANAR facades too. |
| Footprints, **Vaud** | Canton of Vaud public ArcGIS REST service `https://www.ogc.vd.ch/public/rest/services/OGC/wmsVD/MapServer/276/query` (`vd.batiment`, `ORIGINE: MOVD`) | `query?geometry=<envelope>&inSR=2056&outSR=2056&f=geojson`, paged by `resultOffset`; maxRecordCount 2000 | The same survey. It's the **only** queryable route in VD, because geodienste returns nothing there (see gotchas). 102 buildings in a 500 m box in 0.3 s. |
| Fallback footprints | OpenStreetMap via Overpass (`way["building"](bbox)`) | POST to overpass-api.de, then kumi.systems | Used only where no cadastre answers. Crowd-sourced, so each ring is **shifted onto its LiDAR building** (shift ≤ 0.5·h + 1 m, kept only if overlap improves by ≥ 0.1) to undo outlines traced from leaning imagery. |
| Surface heights | **swissSURFACE3D Raster** (DSM, 0.5 m) | STAC `https://data.geo.admin.ch/api/stac/v1/collections/ch.swisstopo.swisssurface3d-raster/items?bbox=…`; 1 km COG tiles `…_0.5_2056_5728.tif`, float32, LZW, predictor 1, 512-px tiles, NoData −9999, about 13 MB each | **This is the LiDAR point cloud, gridded.** It is true-orthographic (every roof where it really is), decodes with `cv2.imdecode`, and is about 13 MB/km² against 120–200 MB for the point cloud. At EPFL the tile is from 2025, the new LiDAR cycle. ±20 cm horizontal, ±10 cm vertical. |
| Terrain | **swissALTI3D** (DTM, 2 m) | STAC `ch.swisstopo.swissalti3d`, `…_2_2056_5728.tif`, about 1 MB/km² | Height above ground = DSM − DTM. Agreed with swisstopo's height service within 1–4 cm at EPFL and Bern. |
| Parallax-free map | WMTS `ch.swisstopo.swisssurface3d-reliefschattierung-multidirektional`, EPSG:3857, native zoom ≤ 18 | `https://wmts.geo.admin.ch/1.0.0/<layer>/default/current/3857/{z}/{x}/{y}.png`, CORS `*` | Hillshade of the LiDAR surface. Buildings and trees appear at their true positions, so obstacles line up with what's drawn (base layer, plus an overlay with an opacity slider). |

**Coordinates.** LV95 ⇄ WGS84 uses swisstopo's rigorous formulas, implemented in
`swiss_geodata.py`. They match REFRAME to **1.2–1.4 cm** at 7 sites, and those REFRAME values
are pinned in the self-test. "WGS84" here means ETRS89, as on every Swiss web map. In 2026
DJI's GNSS (ITRF, current epoch) is about 0.8 m from that, which is below its own 1–2 m error.
Heights are **LN02** (`_5728` in the file names), and the surface and terrain models share
that datum.

## Rejected, with the evidence

| Source | Why not |
|---|---|
| **The raw LiDAR point cloud** (swissSURFACE3D, LAS/LAZ) | Same measurement as the DSM raster but 10–15× the download. The Bern tile is a 120 MB `.las.zip` holding a 322 MB LAS 1.2 file. The new 2024–2030 cycle ships **COPC LAZ** (about 200 MB/km²), which needs a native LAZ decoder. Its one advantage is the point classes (building = 6, vegetation = 3). The raster plus cadastral footprints already separate buildings from everything else. **Revisit** if wires or poles are wanted: the new cycle adds power-line classes. |
| **swissBUILDINGS3D 3.0** | Per-tile files are huge. The Bern tile (about 4.4 × 3 km) is a 168 MB CityGML zip that unzips to a single 1.6 GB `.gml`. The `.gdb` needs GDAL; `.dwg` is about 560 MB. The 3D Tiles version streams fine, but its meshes are Draco-compressed (not decodable here). |
| **swissTLM3D** buildings | Whole-country download only (2.9 GB gdb, 4.8 GB gpkg). `TLM_GEBAEUDE_FOOTPRINT` has **no height** attribute, and its footprint is the roof outline projected to the terrain. |
| Base-map vector tiles (`ch.swisstopo.base.vt`, `building.render_height`) | Heights are per building part and often below the real roof. The Bundeshaus is 62.6 m but its parts read 34–54. Max zoom 14 (about 0.4 m quantization). |
| **GWR** (`ch.bfs.gebaeude_wohnungs_register`, api3 identify) | Points, not footprints. Floor counts (`gastw`) are often empty, and there is no height. api3 `identify` is interactive-only: swisstopo blocks scripted grid crawls, explicitly including AI-written ones. |
| `ch.swisstopo.vec25-gebaeude` (api3 identify) | 1:25 000 generalisation. At EPFL it returns one merged 117,425 m² polygon. |
| `ch.kantone.cadastralwebmap-farbe` identify | Returns the cadastral **parcel**, not the building. (It is still useful as a basemap: true ground outlines.) |
| api3 height and profile services | Terrain only (DTM). `elevation_model=DSM` is ignored. |
| geodienste OGC API (`/ogcapi`) | The bbox filter appeared to be ignored. The WFS works. |

## Gotchas found while building it

- **Cantonal gating on geodienste.ch.** The WFS returns an empty collection, not an error,
  for cantons whose AV `publication_data` is "Freigabe erforderlich" (release required).
  - That includes **VD** (verified at EPFL) and NE. The 2026-11 listing also names JU, LU,
    NW and OW for file downloads.
  - The WMS picture is free everywhere; that's a different thing.
  - Status per canton: `https://geodienste.ch/info/services.json?base_topics=av&topics=av`.
  - Because of this, `cadastre_buildings()` reports each provider separately ("ok" vs. an
    error), and a smooth LiDAR structure that no footprint covers is still offered as a draft
    obstacle. A gap in the cadastre never silently means an unprotected building.
- **Vaud's building layer includes underground buildings** ("bâtiment s-sol", 36 of 102 at
  EPFL). They're excluded, since they don't stick up.
  - Before this exclusion, 35 of the 41 "unknown height" buildings at EPFL were these.
  - Any part that does protrude (entrances, shafts) is still caught by the LiDAR safety net.
- **TLS.** geodienste.ch's chain ends at "SwissSign Gold CA – G2". A stock Python 3.7 on
  Windows may not trust it until something else has fetched it.
  `certs/swisssign_gold_ca_g2.pem` (SHA-256 `62:DD:0B:E9:…:7B:95`, checked against Mozilla's
  bundle and a live handshake) is **added** to the default trust store. Verification is never
  disabled.
- **The DSM is interpolated, not a per-cell maximum.** Only 21 % of cells are within 1 cm of
  the highest point in the cell. Heights therefore take the 99th percentile of a 3×3-maximum
  filter.
- **Buildings newer than the LiDAR** (footprint with no elevation) get **no height**, which
  every consumer reads as a full column. A building rebuilt *taller* on the same footprint
  keeps the old height. That can't be detected without construction dates (the GWR could
  supply them). The LiDAR year is shown in every popup.
- **A campus is one structure.** At EPFL, 69 cadastral buildings touch, so merging them is
  unavoidable: separate polygons trap a drone on a party wall. Two consequences:
  - Enclosed open spaces of 400 m² or more are kept open as **keyhole holes**; smaller
    courtyards are filled.
  - Blocks that can't be outlined within 1 m tolerance are **split into pieces** of at most
    128 vertices, abutting only inside building material. Together with the controller's
    bbox prefilter, this keeps the per-tick cost at about 1 ms for 10 drones next to EPFL's
    core.

## Parallax (why the map imagery cannot be traced)

- **SWISSIMAGE 2017–2025** is ADS100 line-scanner imagery, orthorectified on the **terrain**
  (swissALTI3D).
  - Roofs therefore lean away from the nadir line, across-track. Flight lines run west–east,
    so the lean is mostly north–south.
  - It reaches about **0.42 × height** near strip edges and changes across a strip, so no
    single lean vector describes a site.
  - Esri World Imagery leans too, by unknown amounts.
- swisstopo is switching SWISSIMAGE to a **true orthophoto** from the 2026 flights, and the
  West region including Vaud is flown in 2026. Once that reaches the WMTS (its `current`
  layer stopped at 2025 on 2026-11-24), the imagery and the obstacles will line up.
- **What the GUI does about it:**
  - Obstacles come only from true-position data.
  - The LiDAR relief layer shows true positions.
  - **Snap to LiDAR** takes a rectangle drawn on leaning imagery, finds the building it was
    traced around (shift search ≤ 0.5·h + 1 m, cadastral footprints first) and reports the
    lean it measured. On real EPFL buildings it recovered a 5.0 m offset exactly for 11 of 12
    buildings.
- Lean "ghost" overlays were considered and **not wanted**.

## Deferred: candidates for later iterations

| Candidate | What it would add | Notes |
|---|---|---|
| BAZL aviation-obstacle register `ch.bazl.luftfahrthindernis` (api3 and STAC) | Cranes (with boom radius and validity dates), masts, chimneys: temporary structures no LiDAR has | Covers objects of 25 m or more, or 60 m or more in built-up areas (some lower ones are present). Fields `maxheightagl`, `topelevationamsl` (LN02), `radius`. |
| swisstopo vegetation 3D tiles `ch.swisstopo.vegetation.3d` | Trees: per-tree position and height (`SCALE` ≈ height, r = 0.88 against DSM − DTM) | The user scoped the map to buildings only. |
| swissBUILDINGS3D 3D-Tiles batch tables | Modelled roof heights per EGID (`DACH_MAX`, `GESAMTHOEHE`) without a mesh | A cross-check for buildings the LiDAR predates. |
| GWR construction year | Flags buildings newer than the LiDAR flight | Interactive-only API: one query per user action at most. |
| SWISSIMAGE true ortho (2026+) | Lean-free imagery | Watch the WMTS time dimension. |
| New-cycle LiDAR classes | Power lines and poles | Needs a COPC/LAZ decoder. |

## Fair use, licences, attribution

- **swisstopo OGD:** free, including commercial use. Attribution "© swisstopo" is mandatory.
  STAC is the sanctioned bulk path. The User-Agent names this app; `--geodata-contact` can add
  an address (empty by default).
- **geodienste.ch:** per-canton terms, mostly "free use, source mandatory". The fair-use limit
  is about 10 requests/min at about 1 MB each, so requests use boxes of 500 m or less, spaced
  6.5 s apart with a throttle persisted across processes.
- **Canton of Vaud:** the public geoservice is used at interactive volume (one area per user
  action). Check VD's conditions (vd.ch → géoservices) before any non-research use.
- **OpenStreetMap:** ODbL. Attribute "© OpenStreetMap contributors" when its outlines are
  used.

## Re-verify

```
python swiss_geodata.py                         # offline: transform vs REFRAME, TIFF reader
python swiss_geodata.py probe 46.5197 6.5665     # live: DSM/DTM tile years, height vs the
                                                 # swisstopo height service, cadastre count
python swiss_geodata.py probe 46.5197 6.5665 --offline   # the same from cache only
python auto_obstacles.py selftest                # processing, on synthetic rasters
python auto_obstacles.py prepare --lat 46.5197 --lon 6.5665 --radius 250
```

## Decision log

**2026-11-24, plan agreed with the user:**
- Buildings only.
- Phased heights:
  - Phase 1: columns, plus a build-time height filter.
  - Phase 2: height-aware avoidance, only after Phase 1 has flown.
- Parallax is handled by the LiDAR relief layer plus Snap to LiDAR. Lean ghosts were not
  wanted.
- Workflow: the map is **built once on a button press before takeoff**, verified by the pilot
  (click buildings to drop them, add manual obstacles), then confirmed. Nothing rebuilds it
  automatically. Data is prepared in the background beforehand so the button is fast.
- The data-source rationale is documented here.

**2026-11-24, implementation findings:**
- Vaud gates the cadastral WFS. Its own REST service was added as the VD provider.
- Underground buildings are excluded.
- Large open spaces are kept as keyhole holes.
- Oversized blocks are split.
- `MAX_POLY_VERTICES` raised 64 → 256 (pieces ≤ 128); `MAX_OBSTACLES` raised 32 → 400.
