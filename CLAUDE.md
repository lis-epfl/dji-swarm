# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

**Response language:** write all responses in ASD-STE100 Simplified Technical English. Use
the approved words with their approved meanings only. Technical names (file, function, flag
and parameter names, part names) are permitted. Write short sentences: 20 words maximum in a
procedure and 25 words maximum in a description. Put one topic in each paragraph and one
instruction in each sentence. Use the active voice and the imperative for instructions. Do
not omit articles ("the", "a"). This applies to every response, also to summaries and
status reports.

**Task list:** open work lives in [`TODO.md`](TODO.md), a short list for the operator: one line
of a few words per item, finished items ticked and moved to its **Done** section. Put all
detail (context, measurements, dated outcomes) in [`TODO_NOTES.md`](TODO_NOTES.md), under a
heading with the item's name. Read both before starting a task, and update both in the same
change that completes or advances it.

**Pre-flight bench:** after any change that can affect flight, run `python preflight_bench.py`
from `AOS server/` (about 3.5 min; no hardware, admin or network) and do not call the change
done until it prints `BENCH PASSED`; quote its summary line. "Can affect flight" means the
control loop, flocking, obstacles/geofence, heading modes, the vertical plane, the failsafes,
shapes, the command or telemetry path, the GUI's command path, the launchers or
`flocking.config.psd1`, or the Android app's command parsing. Run `--hardware` only when the
operator says the drones are on the ground. A new self-check, CLI flag, GUI action or command
string goes into the bench in the same change. See
[Pre-flight bench](#pre-flight-bench-preflight_benchpy).

## What this repo is

A DJI drone-swarm control system. A PC operator drives one or more DJI Mini 3 Pro
drones with a joystick (a spare DJI RC Pro running the LIS_CONTROLLER app, see
`rc-joystick/`; the Taranis X9D is retired); commands flow to the drones and live
video + telemetry flow back. There is **no waypoint navigation in the active path** — control is direct
virtual-stick (joystick) commands. This is a rewrite of an older waypoint-based
"AOS" (Aerial Observation System) app into a leaner app called **LIS_Swarm**.

The repo has three independently-built components (a fourth, `rc-joystick/`, is in progress —
see below) plus the end-to-end data flow that ties them together. Understanding the flow is the key to working here:

```
joystick → Python script ──ds_wrapper.sendWayPointData()──► [shared memory]
                                                                   │
                                              DroneSwarmServer.exe ─┘ (reads shmem, posts to)
                                                                   │ MQTT publish
                                                                   ▼
                                       Android app (SwarmActivity) embedded MQTT broker :1883
                                                                   │
                                                      DJI VirtualStickManager → drone
   ◄───────────────────────────────────────────────────────────────────
   video (RTSP :8554) + telemetry ──► DroneSwarmServer.exe ──► [shared memory]
                                                                   │
   Python ◄──ds_wrapper.getImageAndTelemetryData()────────────────┘
```

**Command-path exception:** `swarm_flocking.py` normally skips the whole top row for
commands and publishes them **directly** to each RC's MQTT broker over a persistent
paho-mqtt connection (`mqtt_command_sender.py`). Three modes via `DroneIPs`
(flocking.config.psd1) / `--drone-ips`: an **explicit IP list** pins drone ids to switch
ports (stable numbering, verified/remapped by the identity probe); **empty/`auto`**
(default) auto-discovers the RC IPs from the running server's per-slot RTSP control
connections (`discover_rc_ips`, `Get-NetTCPConnection` to :8554) and binds them to slots
with the marker probe (`auto_bind_command_channels`) — drone id = server slot, one
identity source, mismatch impossible; **`server`** forces the legacy path through
DroneSwarmServer, which reconnects per command (~220 ms each, ~4.5 Hz max — worse with
more drones). Auto mode falls back to the server path with a loud warning when discovery
or binding fails. Video + telemetry always flow through `DroneSwarmServer.exe`: telemetry
is **not** sent over MQTT — it rides inside each drone's RTSP session as a non-video data
stream that the server's decode thread splits out. So the server is **required even when
commands bypass it**; without it the controllers have no GPS/heading/altitude, not just
no video.

## Components

### 1. `AOS server/` — PC side
- **`DroneSwarm_Wrapper/`** — C++/pybind11 module `ds_wrapper`. The Python⇄C++ bridge.
  It is **only** a shared-memory poke: it writes command bytes into a named Windows
  file-mapping (`dllmemfilemap`), `PostMessage`s the `DroneSwarmServer` window, and
  busy-waits on a status byte. See `DroneSwarm_Wrapper.cpp` for the exact byte layout
  (per-drone slots of `SHMEMSLOTSIZE`; drone N uses offset `(N-1)*SHMEMSLOTSIZE`).
- **`DroneSwarmServer/`** — MFC C++ Windows app (`DroneSwarmServer.exe`). Owns the RTSP
  video ingest **and the telemetry embedded in it** (per-drone decode thread in
  `Dialog1Dlg.cpp`: non-video RTSP packets ARE the telemetry), the per-drone session
  setup (IP entry / Connect), and the shared-memory protocol the wrapper talks to; its
  MQTT client to the drones is now only the fallback command path. The wrapper's
  `PostMessage` calls target this app's `WM_PYWRAPPER_*` message handlers.
- **Python control scripts** (run against the built `ds_wrapper.*.pyd`):
  - `joystick_controller.py` — primary single-drone joystick driver (UDP joystick or `--cli`).
    In UDP mode **only the GUI's Start/Stop enable and disable VS** (`GuiArmListener` on UDP
    :5098, the same port and actions as `swarm_flocking.py`; Start is refused without a fresh
    joystick packet, and the feed publishes `meta.swarming`/`joystick`/`start_refused`).
    The joystick's `s1` arms nothing since 2026-11-30: it is a latched toggle (+1/−1, +1 at
    start; the bridge's C1 flips it), and read as a push button it sent `ENABLE_VS` on the
    first packet. `s2` is still a LAND edge (removal deferred to the automated-takeoff work,
    see TODO.md). A joystick lost while VS is on still holds the last command (no watchdog
    here yet, see TODO.md).
  - `swarm_flocking.py` — multi-drone Olfati-Saber flocking from one joystick. Runs a
    **read-only pre-flight link scan** at startup (`LINKDIAG` per RC, `--no-link-scan` /
    `LinkScan` config key to skip): each aircraft reports its live radio config plus its own
    per-frequency interference sweep, printed to the console and stored in the flight log's
    `session.json`. It changes nothing — it is the band scan DJI's per-link AUTO channel
    selection is silently working against. Also
    hosts `RotationProbe` — the GUI's **Rotation check** button: while swarming is HELD,
    each drone in turn is VS-armed and flies a 0.6 m/s open-loop pulse north then east
    at its current altitude; the GPS displacement gives a per-drone rotation/gain
    verdict (OK / SKEWED / ROTATED / DEAD / VS FAIL, in `meta["rotation_check"]` and the
    flight log). Run it before Start — any verdict other than OK means that aircraft
    executes velocity commands in the wrong direction (2026-07-05 flight: several
    aircraft flew commands rotated 90–180°, suspected FC compass/yaw error, so the
    cohesion loop closed with flipped sign → one drone ejected + pair collapse to the
    min-sep failsafe). Deliberately NOT `--slow`-scaled (needs ~2 m displacement to
    clear GPS noise); refuses to run if any pair is closer than min-separation + ~5 m.
  - `olfati_saber.py` — the flocking math, extracted from `swarm_flocking.py`: the
    `OlfatiSaber` cohesion/velocity-consensus class, plus `ObstacleAvoidance` — a port of
    the Unity sim's `GetObstacleForce` β-agent term for 2D **virtual obstacles** (axis-
    aligned rectangles *and* real building-footprint polygons, `poly_force`) and one
    **geofence polygon** whose edges repel inward.
    - **Where shapes come from:** they are made in the GUI's **Obstacles panel**: the
      automatic **Build obstacle map** (see `automap.py`), "Draw rectangle" click-drag,
      "Pick building" click, and "Add geofence" vertex clicks.
    - **Who writes `shapes.json`:** `swarm_gui.py` is the file's **single writer**
      (`AOS server/shapes.json`, gitignored; `shapes_sync.ShapesWriter`). It saves first,
      then sends the controller a `{"action": "reload_shapes"}` UDP hint. The controller
      only **reads** the file (`shapes_sync.ShapesReader`): on that hint, and again at every
      swarming Start.
    - **What lives here:** shape validation, the per-key **metadata whitelist**
      (`OBSTACLE_META`: `origin`, `height_m`, `top_amsl_m`, `egids`, `survey`, …), strict
      parsing (`parse_shapes`, raising `ShapesError`), atomic sha-stamped saves
      (`write_bytes_atomic`), and the bbox prefilter `obstacles_near`.
    - **Before touching the file format,** read the
      [shapes.json compatibility gotcha](#critical-gotchas).
    `d_obs`/`r0_obs` params are PHYSICAL
    metres (divided by `scale` internally — Unity's raw d_obs=5.0 scaled would be 50 m
    physical). Geofence is also a hard cutoff: a drone outside it is braked, gets a
    per-drone DISABLE_VS, and leaves the flock (not a neighbour, excluded from hull
    heading, still covered by min-separation) until swarming is Stop→Started, which clears
    the breach list (`meta["removed"]` shows it in the GUI). It also holds the two **stick
    shields** (`shield_frames`/`remove_inward`, `neighbour_shield`; see the
    [stick-shield gotcha](#critical-gotchas)) and the **avoidance ellipses**
    (`avoidance_ellipse`, `ellipse_frame`, `ell_force`; see the
    [ellipse gotcha](#critical-gotchas)). Pure Python, no `ds_wrapper`
    import, testable standalone.
    Since 2026-11-26 it also holds three terms ported from the sim (see the
    [sim-ported terms gotcha](#critical-gotchas)): the obstacle force's own damping and
    ceiling (`c2_beta`, `max_obs`, `GetObstacleForceProx`; its gate is now the sim's
    unsquared `beta_bump`), the close-range damper (`close_damping`) and the hollow swarm
    core (`core_force`, `CoreRadiusFilter`). They agree with the sim's replica to 2e-14.
  - `swarm_law.py` — the composed horizontal law: `FlockLaw.begin_tick()` once per tick, then
    `FlockLaw.command()` per drone, sum that drone's command.
    - **The sum:** the shielded stick (or the slide), cohesion (or the wall's correction),
      the obstacle/geofence force, the close-range damper and the hollow core; then the
      `MAX_CMD_MPS` clamp and `--slow`. It was inline in `swarm_flocking.run()` until
      2026-11-26; with every new term off it gives that sum exactly (the self-check
      asserts `==`).
    - **Why it is its own module:** the closed-loop replica (`bench/law_replica.py`) flies
      the same code against a fleet model with the measured delays, and that is how the
      defaults at its top were chosen. Change a default there and change the launcher's
      literal and `flocking.config.psd1` with it.
    - Read the [sim-ported terms gotcha](#critical-gotchas) before changing a gain.
    - Pure Python, no `ds_wrapper` import; `python swarm_law.py` self-checks.
  - `swarm_slide.py` — **slide round buildings** (the sim's S7, with S10's ellipse rules):
    `aimed_at()` once per tick, `slide_command()` per drone.
    - The part of the stick the obstacle shield removes is turned along the obstacle on
      head-on approaches, so a drone flown square at a compact building flows round it.
    - **Which way round, in this order:** halves of the formation when the swarm flies
      squarely at it; the centroid's side when the building hides the centroid from the
      drone; else the way the stick already leans.
    - **Only obstacles avoided as ellipses slide.** Rectangles, footprints and the geofence
      keep the plain shield: the sim's S8 study lost 7× more drones sliding along flat
      faces, and the fence is a boundary, not something to go round.
    - Ellipses are handled first and walls and the fence after, so the sideways slide is
      itself shielded from a wall beside it. With no ellipse in range the result is the
      plain shield's, bit for bit.
    - It matches the sim's replica to 5e-15 m/s on 11,000 scenes (18 golden outputs are
      pinned in its self-check). Pure Python; `python swarm_slide.py` self-checks.
  - `heading_convexhull.py` — GLOBAL_CONVEXHULL heading control (port of the Unity VR sim's
    `AttitudeAlgorithm.cs`), used by `swarm_flocking.py`: drones on the swarm's convex hull
    face outward along their vertex bisector (point-inwards flips it), interior drones hold
    heading, stick yaw is ignored. Emits target headings in compass deg; `swarm_flocking.py`
    converts them to yaw rates via `heading_hold_rate`. Mode + point-inwards are **runtime
    settings owned by the GUI** (Heading selector in `swarm_gui.py`'s controls bar →
    `/command` POST → UDP :5098 → `command_listener` → `meta["heading_mode"]`); the
    `--heading`/`--point-inwards` CLI flags only seed them. Pure Python, no `ds_wrapper` import.
    Two additions from the sim (2026-11-26). The **look-direction gap fill**
    (`update(..., look_deg=...)`, read-out `look_gap`): the two hull drones whose targets
    bracket the look direction turn toward it by `clamp(gap − 20°, 0, --look-gap-shift)`,
    so a swarm split round a building keeps a camera on where it flies. The look direction
    is `cmd_frame_yaw`, the frame the yaw stick rotates in this mode; the fill is off with
    the gimbal at or below −60°. And **a lone drone gets the yaw stick**
    (`swarm_flocking.py`, `LONE_HULL_AFTER_S`): one drone has no hull, so after 1 s alone in
    the flock it servos its nose onto `cmd_frame_yaw` (`meta["hull_lone"]`, EVENT
    `HULL_LONE`). The sim snaps the pilot's frame to the drone instead; here that would
    turn the direction a held stick is flying.
  - `swarm_plane.py` — VERTICAL-PLANE ("wall") swarming, port of the Unity sim's
    `SwarmPlaneController.cs`: a GUI toggle (`--plane-mode` / `PlaneMode` seeds it) that
    swaps the plane the cohesion law is constrained to, from horizontal to a **vertical
    wall** facing the stick-steered `target_yaw`, so the operator faces a billboard of
    drones. Binary, like the sim — there is no tilt angle. It calls
    `OlfatiSaber.GetSwarmAcceleration` **unmodified**, on coordinates projected into the
    wall's axes (`n`/`e1` horizontal, `e2` = up); the potential is isotropic, so the basis
    is all that changes. Its vertical component becomes a **per-drone altitude setpoint**
    (`alt += v_up·dt`, leashed to a reference altitude the climb stick moves) — the only
    per-drone altitude anywhere in this repo, because DJI VS gives absolute-altitude
    control and no vertical-velocity channel. Deviations from the sim, all deliberate:
    azimuth comes from the PC-owned `target_yaw` not a drone's compass; the plane is
    centroid-pinned (the sim's anchor drone is pilot-flown, which has no analogue here);
    the restoring gain is in physical m/s-per-m and clamped so obstacle/geofence
    repulsion always outranks it; **entry seeds an alternating vertical stagger** because
    a wall seeded flat is a horizontal line in its own axes — the saddle this fleet
    already gets stuck in; and exit **ramps** the per-drone setpoints together at a
    bounded rate instead of stepping back to the shared scalar. Pure Python, no
    `ds_wrapper` import; `python swarm_plane.py` runs a self-check that flies a
    kinematic 3-drone swarm into a wall. See the [vertical-plane gotchas](#critical-gotchas).
    At the altitude limits the wall moves with the climb stick only as far as its top (or
    bottom) drone has room (`_limit_stick`), so a stick held at `MaxAlt` no longer flattens
    the wall against the ceiling (spread 9.16 m → 0.00 m before). The sim fixed the
    ceiling only.
  - `heading_demostitch.py` — DEMOSTITCH heading control, the third Heading-selector mode
    (between manual and convexhull), used by `swarm_flocking.py`: the laterally-middle drone
    (positions projected perpendicular to the stick-steered global yaw) points exactly at the
    global yaw and each neighbour fans out by `meta["stitch_offset"]`° per rank
    (`--stitch-offset`/GUI Offset input, default 30), so adjacent camera views keep partial
    overlap for image stitching. Stick yaw integrates the shared `target_yaw` exactly like
    manual (world-frame translation too); centre re-election is continuous as the yaw rotates,
    guarded by a 1.5 m lateral rank-hysteresis margin plus a 0.5 s low-pass on the offset
    component only (the full target would lag the stick). `meta["stitch_centre"]` feeds the
    GUI's CENTRE pill (odd drone counts only). Pure Python, no `ds_wrapper` import;
    `python heading_demostitch.py` runs a self-check.
  - `response_monitor.py` — pure module: `ResponseMonitor`, a sliding-window
    least-squares fit of the rotation+gain between the velocity commands actually sent
    to each drone (post `--slow`) and its GPS-derived velocity (healthy ≈ 0° / gain 1).
    Fed by the flocking loop while swarming, logged to `swarm_debug.csv`
    (`resp_rot_deg`/`resp_gain`) and shown live in the GUI drone cards
    (`meta["resp"]`), so a drone executing commands in the wrong frame is visible
    in-flight instead of only in offline log analysis. A GPS displacement is divided by
    the whole number of 0.2 s sample periods it spans (`sample_span`), never by the
    arrival interval, which jitters. No `ds_wrapper` import.
  - `udp_joystick_receiver.py` — receives joystick JSON over UDP :5055 (used by the above).
    Also owns `JoystickWatchdog`, the pure policy for what an ARMED swarm flies when that
    feed goes stale (see the [arm-gate gotcha](#critical-gotchas));
    `python udp_joystick_receiver.py --selftest` checks it, bare it's a live listener.
  - `joyreporter.py` — pygame joystick debug readout.
  - `building_footprint.py` — the **"Pick building"** lookup: one map click → a real
    building outline.
    - **Sources, in order** (`CadastreFootprints`):
      1. the **Swiss cadastral survey** (via `swiss_geodata.py`): the official surveyed
         ground wall line with its EGID, from geodienste.ch, or Vaud's own service in VD;
      2. **OpenStreetMap via Overpass** as the fallback.
    - **Offline:** a `FootprintCache` keyed by GEOMETRY means a click inside a ring already
      on file hits, so a site surveyed at the office answers in the field with no
      connectivity.
    - **Plumbing:** proxied through `swarm_gui.py`'s `/footprint` route, which adds the
      building's LiDAR height from a prepared site and a `covered_by` id when an obstacle
      already covers it. A facade picked there then reuses that obstacle instead of stacking
      a duplicate.
    - **History:** an earlier version of this note said the federal sources "do not work".
      That was true only of api3 `identify` layers (vec25 merges blocks; the cadastral
      webmap returns parcels). The cadastral WFS does work: see
      [`OBSTACLE_DATA_SOURCES.md`](AOS%20server/OBSTACLE_DATA_SOURCES.md).
    - **OSM is crowd-sourced, not surveyed:** `clip_scene_plane.analyse()` warns when a
      facade's source is `osm:` (cadastral ones are `av:<provider>:<EGID>`).
    - Pure stdlib; `python building_footprint.py` self-checks offline.
  - `swiss_geodata.py` — data ACCESS for the automatic obstacle map, stdlib at import (numpy
    and OpenCV are imported inside the raster functions only).
    - **Coordinates:** rigorous LV95⇄WGS84, matching swisstopo REFRAME within 1.4 cm, with
      pinned fixtures.
    - **Network:** throttled, cached HTTP with the bundled `certs/swisssign_gold_ca_g2.pem`
      (geodienste.ch's root, which Python 3.7 may lack).
    - **Rasters:** STAC lookup of swisstopo tiles, then whole-tile download and
      `cv2.imdecode` of swissSURFACE3D Raster (DSM 0.5 m, the LiDAR point cloud gridded) and
      swissALTI3D (DTM 2 m).
    - **Footprints:** `cadastre_buildings()` = geodienste.ch WFS `ms:LCSF` where
      `Art='Gebaeude'`, plus Vaud's REST layer `vd.batiment` (geodienste returns nothing
      for VD). It reports each provider separately, and underground buildings are excluded.
      `osm_buildings()` is the fallback.
    - **Offline:** cache under `geodata_cache/` (gitignored, 2 GB cap). `offline=True` means
      cache only.
    - **Why these sources and not the others** (swissBUILDINGS3D, TLM, vector tiles, GWR,
      the raw point cloud) is in **`AOS server/OBSTACLE_DATA_SOURCES.md`**. Read it before
      swapping one.
    - `python swiss_geodata.py` self-checks offline; `… probe LAT LON [--offline]` runs a
      live check.
  - `auto_obstacles.py` — the numpy/OpenCV processing for the automatic map. It only ever
    runs as a **subprocess** (`job IN OUT`), never inside the GUI. Three steps:
    - **`prepare`** builds a per-area "site index": every building's outline (footprint
      plus roof-continuous overhang, never into a neighbour), its height above ground (99th
      percentile of the 3×3-max nDSM; **known only if ≥ 80 % of the footprint is elevated**,
      else none = full column), its top and its ground elevation (LN02). It also finds
      smooth "LiDAR-only" structures that no footprint covers, and shifts OSM rings onto
      the LiDAR.
    - **`merge`** combines the kept buildings into blocks. Touching buildings are merged,
      because separate polygons trap a drone on a party wall. Open spaces of 400 m² or more
      are kept as **keyhole holes** (smaller ones are filled). Outlines are simplified
      outward and raster-proven to contain their cells. Blocks too complex for 1 m
      tolerance are **split into ≤ 128-vertex pieces**.
    - **`snap`** finds what a rectangle drawn on leaning imagery was traced around, using a
      shift search over cadastral footprints first and LiDAR components second, and
      reports the lean.
    - `python auto_obstacles.py selftest` uses synthetic rasters; `… prepare --lat --lon
      --radius` runs live.
  - `automap.py` — the GUI server's half of the automatic map (stdlib).
    - **Background preparation**, never touching shapes. Triggers: the geofence (at startup
      and when set), the drones' first fixes, and the view idle at zoom ≥ 17. Deduplicated
      by area; the site index is versioned (`SITE_FORMAT_VERSION`), so stale indexes are
      ignored.
    - **The draft:** **Build** opens a server-side draft: per building, coloured by height,
      flagged (unknown height / not in the cadastre / drone inside / overlaps your
      obstacle).
    - **Confirm** runs `merge` and makes **one** `ShapesWriter` transaction that replaces
      the previous automatic map and records a `surveys` entry. Start is refused while a
      draft is open.
    - **Other actions:** "Edit buildings" reopens a survey's draft offline; "Snap to LiDAR"
      replaces a drawn rectangle with the true outline. The routes are under `/automap/*`.
  - `shapes_sync.py` — **ShapesWriter** (GUI) and **ShapesReader** (controller).
    - **Writer:** immutable snapshots, transactions including bulk operations, and
      compare-and-swap on a `base_sha` (409). It adopts external edits and holds a
      single-instance lock (`shapes.json.lock`), so a second GUI exits.
    - **Reader:** reads the file once, then hashes and parses those bytes. On a corrupt file
      it **keeps the previous snapshot** and sets `error`, which refuses Start.
    - Neither side ever polls. `python shapes_sync.py` self-checks.
  - `swarm_gui.py` — browser GUI server: a satellite map (default EPFL Lausanne) showing
    each drone's position + heading, a complete graph of inter-drone distance lines
    (**3D** metres labelled, split into horizontal/vertical when the pair is stacked), and
    a per-drone status panel (including an **RF link** row fed by
    `meta["link"]` — see the [link diagnostics protocol](#two-protocols-you-will-touch-constantly),
    plus **Alt cmd** / **Off plane** rows while a vertical-plane wall is up). The controls
    bar owns the live runtime settings (heading mode, stitch offset, gimbal, obstacles/
    geofence, and the **Vertical plane** toggle + gain — `meta["plane_mode"]`/
    `meta["plane_gain"]`, with the controller free to refuse the toggle and echo it back off)
    plus the **Record clip** button and its REC chip (`meta["recording"]`, see
    `clip_recorder.py`; the button hides itself if the controller doesn't publish that key).
    - **Basemaps.** A **basemap switcher** (the layer control, top right) offers:
      - Esri World Imagery (the default, worldwide);
      - **SWISSIMAGE**;
      - the **swisstopo cadastral webmap**: the official cadastral survey, so its outlines
        are TRUE GROUND outlines;
      - the **LiDAR relief** (hillshade of swissSURFACE3D): every building and tree at its
        true position, also offered as an overlay with an opacity slider.

      Both of the last two are free of the roof lean that makes a satellite roofline worth
      5–7 m; see the [satellite-parallax gotcha](#critical-gotchas). The swisstopo layers
      cover Switzerland/Liechtenstein only, hence Esri stays the default. The choice
      persists in `localStorage`.
    - **The Obstacles panel** (one controls-bar button) holds every map-editing tool:
      - **Build obstacle map** (see `automap.py`: build once on the button, verify the
        draft by clicking buildings, Confirm);
      - **Pick building** (`/footprint`): **Add obstacle** stores the outline as a polygon
        obstacle, or clicking one **wall** stores it as a **facade** (amber; the popup
        carries `--set-plane-from-facade <id>`), the accurate route to a PLANAR scene plane;
      - **Draw rectangle**, whose popup has **Snap to LiDAR**;
      - the geofence tools;
      - scoped **Clear** (auto / manual / all, confirmed).
    - **`shapes.json`: this server is its single writer.** Its writer (`shapes_sync.py`)
      saves each edit, then hints the controller to reload. `ControllerSync` compares the
      controller's published `shapes_sha` with its own and re-sends the hint while they
      differ; a chip shows *syncing / NOT ON THIS MAP / error / other file / controller
      too old*.
    - **Rendering.** The page re-renders shapes only when the sha changes (`/shapes`, canvas
      renderer), or when the controller's ellipse settings differ from the ones the drawn
      **dashed avoidance ellipses** were computed with (see the [ellipse gotcha](#critical-gotchas)). It used to rebuild every shape every 200 ms, which closed popups.
    - **Start.** Start carries the sha the page rendered, and a mismatch is refused with
      409.
    - **Isolation.** It **does NOT import `ds_wrapper`**. It only LISTENS on UDP :5099 for
      telemetry pushed by a running controller, so it runs unprivileged, in its own
      terminal, on any Python ≥ 3.7. Its import chain stays stdlib; numpy and OpenCV run in
      `auto_obstacles.py` subprocesses.
    - **Flags:** `--offline` (no outbound geodata at all), `--geodata-cache`,
      `--geodata-contact`.
    - Frontend assets live in `gui/` (Leaflet + Esri World Imagery tiles, needs internet,
      no API key).
  - `swarm_telemetry_feed.py` — `TelemetryFeedPublisher` embedded by `joystick_controller.py`
    and `swarm_flocking.py`; UDP-pushes a JSON telemetry snapshot to `swarm_gui.py` at 5 Hz
    (on by default; `--no-gui` to disable, `--gui-host/--gui-port` to redirect). Best-effort
    and fire-and-forget so it can never stall the control loop.
  - `image_stream_feed.py` — `ImageStreamPublisher`, embedded by `swarm_flocking.py`
    (`--image-stream`, seeded by the `ImageStream` config key): publishes each drone's
    live frame (800×450 BGR + heading) into the `DroneFeedSharedMemory` mapping read by
    the Unity DJI scene (`ImageSharing.cs`, which feeds the stitcher). **No `ds_wrapper` import
    and zero extra wrapper calls** — it consumes the image bytes the telemetry threads
    already fetch (via `DroneController.add_frame_sink`), copies them into a latest-wins
    mailbox, and does the convert/resize/handshake on per-drone worker threads so it
    can never slow the cmd/telem rates. (In real-drone mode the Unity component's
    `enableImageWriting` must be off — its writer would fight this one.)
    The block header it writes is the **48-byte v2** `flag|droneId|heading|camPos[3]|
    camRot[4] xyzw|captureTime|poseStatus` (layout owned by `utils/imageSharingUtil.py`).
    It also owns the map's **scene-plane trailer** (`set_standoff`/`clear_standoff`): the
    PLANAR standoff the control loop computes, written at 10 Hz on its own mmap — never a
    per-drone one, whose `seek()->write()` is not GIL-atomic — and never from a thread,
    so a wedged control loop stops the heartbeat and Unity falls back, which is the whole
    point of having one. See the [scene-plane trailer gotcha](#critical-gotchas).
    The pose fields are what the sim's pose-driven **`PLANAR`** stitcher needs and a
    compass heading cannot give (one scalar is no position and one of three rotation
    DoF); `dji_camera_pose.CameraPoseSolver` supplies them, gated behind
    `--image-stream-pose`/`ImageStreamPose`. **Without that flag the blocks go out with
    `poseStatus 0`** and `PLANAR` drops every view — `StitcherThreading.planar_inputs_ready()`
    prints one `[PLANAR] unavailable: …` line and falls back to the individual feeds, so
    the symptom is a blank panorama, not a crash. `STABSTITCH` ignores pose either way.
  - `clip_recorder.py` — `ClipRecorder`, embedded by `swarm_flocking.py`: the GUI's
    **Record clip** button saves a short section of a flight WITH pictures — one
    1080p MP4 per drone plus a per-frame index CSV (`t_epoch`, raw telemetry, and the
    **solved Unity-world camera pose** `pos_*`/`quat_*` xyzw/`pose_status` from
    `dji_camera_pose.CameraPoseSolver`), and the flight data for exactly that window, in
    `recordings/clip_YYYYMMDD_HHMMSS/` (`--recording-dir`/`RecordingDir`, gitignored,
    **separate from `flight_logs/`**, which is untouched and keeps running). Auto-stops
    at `--record-max-s`/`RecordMaxSeconds` (default 120 s) so a forgotten recording can't
    fill the disk. Like the image stream it adds **zero `ds_wrapper` calls** — it registers
    another `DroneController.add_frame_sink()` consumer (frame sinks are now a **list**, so
    `image_stream_feed.py` no longer owns the hook exclusively and both can run at once),
    does one ~3 MB copy on the telemetry thread onto a 4-deep bounded queue, and encodes on
    per-drone worker threads. The windowed flight data comes from the `FlightLogger` mirror
    tee (`logger.mirror`, see `flight_logger.py`): a second logger rooted in the clip folder
    receives every row **already stamped by the primary**, so clip rows are byte-identical
    to their `flight_logs/` counterparts and join across the two. **`drone*_frames.csv`
    `t_epoch` is the authoritative timebase, not the MP4** — see the
    [video-rate gotcha](#critical-gotchas).
    **Clips are the offline feed for the sim's `PLANAR` stitcher**, which is pose-driven
    and cannot use pixels alone. The pose is solved on the telemetry thread from the same
    `ds_wrapper` fetch that produced the frame (tightest available pairing — pose/video
    skew is the dominant mosaic error term), using the **same fleet-wide
    `CameraPoseSolver` instance as the live image stream**, so a clip and the feed share
    one latched GPS origin. That origin is recorded in `session.json`
    (`pose_origin_latlon`) because it exists nowhere else once the controller exits, along
    with nominal camera intrinsics for the clip's own 1920×1080 (`camera.fx` ≈ 1260 px at
    the Mini 3 Pro's 46.4° vfov — a working default, **not** a calibration; the pinhole
    model has no distortion term, so **DJI dewarping must be ON at capture**). Frames
    taken without a GPS fix get `pose_status` 0 and are counted + warned about at stop.
    A `meta_source` callable (the same pattern `TelemetryFeedPublisher` uses) gives it the
    controller's LIVE meta, so the **facades the operator had drawn** land in `session.json`
    — the constructor's `meta=` dict is a snapshot and structurally cannot see a wall picked
    mid-flight — and at stop it derives and stores `meta["scene_plane"]` through the same
    `pick_facade` + `analyse` path `clip_replay --set-plane-from-facade` uses, warnings and
    all. Best-effort throughout: no facade, no fix or an unusable trace just means a clip
    without a stored plane, exactly as before. Its **no-flight-log** `session.json` now
    nests under `'meta'` like `FlightLogger`'s does; it used to write flat, which every
    reader (`_session_meta` does `doc.get('meta')`) got wrong the same silent way.
    `session.json` also records `meta["pose_yaw_source"]` — which telemetry field the
    stored `quat_*` took its bearing from — because a clip predating the
    [gimbal-yaw fix](#critical-gotchas) is numerically indistinguishable from a corrected
    one when that aircraft's slip happened to be small.
  - `dji_camera_pose.py` — telemetry → Unity-world camera pose (`CameraPoseSolver`,
    `quat_from_gimbal`, `camera_bearing`), the pose behind `PLANAR` on both the live
    feed and recorded clips. One instance per **fleet**, not per drone: a shared latched
    GPS origin is the entire point. The camera bearing comes from telemetry `heading`,
    **not** `gimbal_yaw` — see the [gimbal-yaw gotcha](#critical-gotchas);
    `yaw_source='gimbal'` restores the old reading for re-measuring the slip and nothing
    else. Pitch/roll still come off the gimbal. Pure module, no `ds_wrapper`;
    `python dji_pose_selftest.py` checks it against an independent axis construction
    that shares no code, and its section 8 pins the bearing *source* with the real
    measured slips as its fixture.
  - `migrate_clip_poses.py` — one-shot: re-solves the `quat_*` columns of already-recorded
    clips after the gimbal-yaw fix, since `clip_replay.py` publishes the stored pose
    verbatim and cannot correct one at replay time. Rebuilds through the same
    `dji_camera_pose.quat_from_gimbal` the recorder calls, so a migrated clip is
    byte-identical to what the fixed recorder would write. Backs each CSV up to
    `*.pre_yawfix`, writes via temp + `os.replace`, and stamps
    `meta["pose_yaw_source"]` so it is **idempotent by marker, never by inspecting the
    numbers**. **Dry run by default** — `--apply` to write; the dry run prints the
    per-drone slip it would remove, which is the number to check against the flight log
    before committing. No `ds_wrapper`, no drones.
  - `clip_replay.py` — replays a recorded clip into `DroneFeedSharedMemory` **as if the
    drones were flying**, so the Unity DJI scene + stitcher run with no change from a live
    flight: same map, same 48-byte v2 header, same 800×450 BGR payload, same per-frame
    pose, same cross-drone capture skew, real-time paced off the recorded `t_epoch`.
    Every byte goes through the same `utils.imageSharingUtil.write_memory` the live
    publisher uses, and the map name / capacity / header size are **imported from
    `image_stream_feed`** rather than restated — a live/replay wire mismatch would be
    silent (the consumer reads image bytes as a header), so it must not be possible to
    introduce one. Poses are taken from the CSV, never re-derived: re-deriving would
    relatch the GPS origin and put the replay in a different frame from the recording.
    The corollary is that a clip recorded before the
    [gimbal-yaw fix](#critical-gotchas) still carries the bad bearing in `quat_*` and no
    amount of replaying fixes it — `pose_convention_note` checks
    `meta["pose_yaw_source"]` and both warns loudly at startup and fails `--check-unity`,
    pointing at `migrate_clip_poses.py`.
    `--loop` for tuning against fixed footage, `--speed`, and `--pose-lead-s` to re-pair
    frames with earlier/later poses — the one knob for pose/video skew, which the sim's
    error budget makes the dominant term. It also **publishes the clip's standoff** into
    the feed map's scene-plane trailer, recomputed per frame from the clip's stored
    `plane_n`/`plane_d` and the replayed poses rather than republished as the stored mean
    (which is wrong at both ends of any clip where the formation translates);
    `--no-standoff` hands the value back to Unity's inspector. While it is driving,
    `standoff` is dropped from the `--check-unity` checklist and the `[unity]` watch —
    otherwise the watch reports the replayer's own writes as operator edits.
    **`--loop` runs every drone on ONE pass clock** whose period is the longest drone's
    span; shorter feeds hold their last frame to the shared boundary. Each thread used to
    re-latch its own epoch per pass, so a pass lasted that drone's own span and the
    cross-drone `capture_time` skew grew ~35 ms per loop until the stitcher dropped the
    slowest drone's view as stale — see the
    [replay-loop gotcha](#critical-gotchas). Clips are addressed by **label**
    (`--clip grass_nadir_long`): the folder keeps the recorder's `clip_<timestamp>` name —
    that timestamp is what joins a clip back to `flight_logs/`, and `session.json`'s own
    `clip` field references it — while the human name is stored **inside** the clip as
    `meta.label` in its `session.json`, so it travels with the data instead of living in a
    side index that can drift from the folders. `--list` prints the label→folder table
    (duration, posed-frame counts, and a **video-health flag**: any drone below 80% of the
    clip's nominal frame rate is `WARN`, below 50% `*BAD*`, with the starved drones named —
    a replay of a flagged clip repeats the warning at startup, because one aircraft's link
    starving its view costs the mosaic that panel and reads as a stitcher fault),
    `--clip <c> --set-label <name>` writes one and
    **refuses a name another clip already carries** (two clips answering to one `--clip`
    would silently replay the wrong footage). `--clip` still accepts a path or folder name,
    and `--recordings-dir` matches a non-default `RecordingDir`. Needs **no `ds_wrapper`,
    no DroneSwarmServer, no admin, no drones**. Supersedes `image_replay.py` for clips (that one reads
    `saved_streams/` JPEGs and writes `poseStatus 0`, so it can't drive PLANAR).
    `PyUniSharingFast` must still be in the scene — it is the only writer of the wire
    version, intrinsics and scene plane, all three of which
    `StitcherThreading.planar_inputs_ready()` requires; the settings to match are printed
    at startup, including the **measured standoff** when the clip carries one
    (`--set-plane-from-altitude` for nadir; `--set-plane-from-facade` /
    `--set-plane-from-line` / `--set-plane-from-shape` / `--set-plane-standoff`, see
    `clip_scene_plane.py`) and then **checked against what the scene is actually
    publishing** (`unity_stitch_meta.py`): the startup banner lists the inspector fields
    that disagree, `--check-unity` does only that check and exits (0 = ready, 1 = not), and
    while replaying, edits made in the inspector are echoed as `[unity]` lines
    (`--no-unity-watch` to silence) so hand-stepping the standoff under `--loop` leaves a
    record of what was tried. The startup banner is one line per topic; `-v`/`--verbose`
    gives the long form (per-drone counts, full checklist, whole plane report) and nothing
    is only in the long form except wording. GUI state rides on `meta["recording"]`
    (`{on, finalizing, elapsed, remaining, frames, dropped, last, …}`); the button hides
    itself when a controller doesn't publish it. Recording is deliberately **independent of
    swarming**: a Stop, a min-separation auto-STOP or a geofence DISABLE_VS does not cut the
    clip, and it works in `--dry-run`. No `ds_wrapper` import; `python clip_recorder.py`
    runs a self-check that records a synthetic 2-drone fleet through a full auto-stop cycle.
  - `clip_scene_plane.py` — the **scene plane** for a recorded clip: the one PLANAR input
    the field cannot measure. `ScenePlaneMode.FormationRelative` takes the plane's normal
    from the published poses and asks the operator for one scalar,
    `planarStandoffMetres` — the perpendicular distance from the formation to the surface.
    Nothing records it at capture time, but a clip does record every camera's position in a
    georeferenced frame (`meta["pose_origin_latlon"]` + the `pos_*` columns), so the
    standoff is a subtraction as soon as the **surface** has a lat/lon — computable
    **after** the flight, which is what makes it retro-fittable to footage flown with no
    obstacle drawn. **A NADIR clip needs none of that** — the surface is the ground, the
    pose frame's `y` already IS height above the launch pad, so
    **`--set-plane-from-altitude`** (`ground_plane`) takes the standoff straight from the
    flying height with no trace, no origin and no `shapes.json`, and — being a real plane
    rather than a scalar — it is re-measured per frame, so a survey that climbs is still
    described (`nadir_6drone_40m` replays 39.72→41.70 m rather than one 40.93 m average).
    Its tilt reads ~0° because `formation_normal` returns a vertical normal for drones at
    one altitude, which is the same geometry that makes those clips useless against a
    *vertical* wall. `--plane-offset` carries the one site fact it cannot know: how far the
    imaged ground lies below the pad. For a FACADE, three georeferenced sources plus an
    escape hatch, wired into
    `clip_replay.py`: **`--set-plane-from-facade [ID]`** (one wall of a real building
    footprint, picked on the GUI map with "Pick building" — it routes to
    `facade_from_line`, so the azimuth is the wall's TRUE bearing: **the accurate route,
    and the easy one**), `--set-plane-from-line LAT1,LON1,LAT2,LON2` (two points along the
    wall, any bearing — the same accuracy, typed by hand), `--set-plane-from-shape [ID]` (an
    obstacle rectangle from `shapes.json`, which the GUI draws and persists with **no
    controller running**, so no flight is needed to place one; a rectangle has no rotation
    to report, so the wall's azimuth is snapped to N/S/E/W — the last resort), and
    `--set-plane-standoff M` for a number measured any other way. `--plane-offset M` moves the surface M metres beyond the traced
    line, which is what makes a **drone hover track** (or a cadastral outline with a ledge
    in front of it) usable as the trace — see the
    [satellite-parallax gotcha](#critical-gotchas). The result is stored as `meta["scene_plane"]` **inside the
    clip** — same reasoning as `meta.label`: it is a measurement of that footage in that
    clip's latched pose frame. `clip_recorder.py` now stores one **at capture time** from
    the facade the operator had drawn, so these flags are the way to re-measure or
    retro-fit rather than a mandatory step.
    Also owns **`pick_facade`**, the auto-pick that answers "which traced wall is this
    formation filming?" — used live by `swarm_flocking.run()`, by the recorder, and by the
    offline checker, so there is one rule rather than three. It is **pure**: `now` is an
    argument and all carry-over is in a `state` the caller hands back, which is what lets
    `python clip_scene_plane.py --clip <dir> --pick [-v]` replay a clip's own clock and
    reproduce exactly what the live loop would have decided on that footage — printing
    which wall won, for what fraction, how many switches, and every candidate's reject
    reason. That is the offline half of verifying a rule whose entire job is to not flap. It refuses a trace it cannot describe the clip with (the
    formation behind the wall, or the cameras pointing away from it) and reports what the
    number is worth: the standoff's spread over the clip, the angle between the traced wall
    and the normal `PlanarStitcher._plane_from_formation` will actually derive, and the
    **seam cost in mosaic pixels per metre of plane error** (`f·B/Z²`) — see the
    [scene-plane gotcha](#critical-gotchas). Pure module: no `ds_wrapper`, no numpy, no
    OpenCV; `python clip_scene_plane.py` runs a self-check.
  - `unity_stitch_meta.py` — read-only view of **what the Unity stitcher is currently set
    to**, from `PyUniSharingFast`'s own `MetadataSharedMemory` mapping (412 B; the
    `meta*Offset` layout is mirrored here, and `plausible()` cross-checks the mapping's
    self-describing fields — block image size, header size, wire version — against this
    repo's own so a revision skew is refused instead of misread). There is **no way to push
    a setting into Unity through THIS mapping**, and that is structural, not missing work:
    the values live in serialized inspector fields and `WriteMetadata` republishes the whole
    mapping every Unity frame, so anything written here is gone in ~16 ms and the inspector
    never sees it. What is possible is the diff, which is what `clip_replay.py` prints.
    **One setting is nevertheless now driven from the PC — `planarStandoffMetres` — and it
    does not contradict the above**: it does not go through this mapping at all. It rides
    the `DroneFeedSharedMemory` trailer, which flows PC→Unity like the pixels do, and
    `PyUniSharingFast` *republishes* it here. So this module still reads a value Unity
    wrote — which is why `clip_replay.py` drops `standoff` from the checklist while it is
    the one driving. Unity also publishes the **resolved source** at offset 396
    (`standoff_source`, 0 = its own inspector field, 1 = us), because the value at 364 is a
    float either way and the scene can override us outright with
    `planarStandoffSource = Inspector`. It is reported on the live line
    (`standoff 34.26 m (from the PC)`) and is in `watch_fields`, so a mid-replay takeover
    prints an `[unity]` line rather than leaving the replayer claiming a plane it has lost. Opens the
    section with `OpenFileMappingW` rather than `mmap`, deliberately: `mmap.mmap(-1, …)`
    **creates** a missing named section, which would make "Unity is not running"
    indistinguishable from "running with everything zeroed" — and a leftover section of the
    wrong size would make Unity's own `CreateFileMapping` fail. Liveness is the heartbeat
    advancing, not the mapping existing: a stopped editor's bytes stay readable forever.
    Pure module, stdlib + `image_stream_feed`'s wire constants;
    `python unity_stitch_meta.py` self-checks the parser and every catchable mis-setting
    against a synthetic mapping, then reports on a live scene if one is up.
  - `mqtt_command_sender.py` — `MqttCommandSender`, used by `swarm_flocking.py` when
    `DroneIPs`/`--drone-ips` is set: one **persistent** paho-mqtt connection per RC broker
    (`tcp://<rc-ip>:1883`), publishing the command strings directly (the app's Moquette
    intercept fires on any publish, topic irrelevant). Auto-reconnects; QoS 0 for the
    20 Hz `VS:` stream, QoS 1 for one-shots. Exists because the server's send path
    reconnects per command (~220 ms → 1.5 Hz/drone at 3 drones). No `ds_wrapper` import.
    Also hosts the identity-probe capture (`probe_start`/`probe_wait_for`/`probe_stop`):
    the per-IP connections subscribe to `MQTTWayPoints` so
    `swarm_flocking.run_identity_check` can see which RC each server slot's marker lands
    on (see the [drone-identity gotcha](#critical-gotchas)).
    The same connections are the **app→PC return path for link diagnostics**: each
    permanently subscribes to `LISSwarmDiag` (resubscribed in `on_connect`, so it survives
    an RC power-cycle) and keeps the latest `LINK:`/`LINKSCAN:` per drone —
    `link_of()` (age-limited, `LINK_STALE_S`), `scan_of()`, `request_scan()`,
    `clear_scans()`. Messages are routed by topic, so diagnostics never pollute the
    identity-probe buffer.
  - `image_stream.py` — **standalone debug tool only; never run alongside a live
    controller.** (`clip_replay.py` is safe by contrast — it reads files, not the wrapper.) It polls the wrapper from its own process, and the shared-memory
    protocol (one status byte per drone slot, no mutex) lets a second process starve a
    running controller's cmd/telem loops down to ~1 Hz — the bug that motivated
    `image_stream_feed.py`. `image_save.py` / `image_replay.py` + utils in
    `utils/imageSharingUtil.py` complete the video/image shared-memory pipeline.
  - Standalone manual tests (no test framework): `receive_test.py` (read-only, safe),
    `test_telem.py`, `gimbal_test.py`, `altitude_test.py`, `altitude_iterator.py`.
  - `preflight_bench.py` + `bench/` — the **pre-flight bench**: one command, PASS/FAIL,
    including simulated flights of the real controller against a fake `ds_wrapper`. See
    [Pre-flight bench](#pre-flight-bench-preflight_benchpy).
- **`*.ps1` launchers (`dji-joystick.ps1`, `dji-flocking.ps1`, `dji-gui.ps1`)** — these are
  how the operator *actually* starts everything (Windows Terminal panes). They wrap the
  `python ...` invocations and expose params that map onto the scripts' CLI flags, so they
  **must be kept in sync** with the scripts. See [the launchers gotcha](#critical-gotchas)
  and [Launchers](#launchers-ps1-files--how-the-operator-actually-starts-things) below.

### 2. `lis-swarm-app/` — Android app (the drone-side controller)
Runs on the DJI RC (RC Pro). Package `com.lisswarm`, DJI SDK v5 (`5.3.0`), arm64-v8a only.
> **Force-stop DJI Fly first.** On each RC, force-stop the stock **DJI Fly** app before
> launching this app — if DJI Fly is running it holds the drone/SDK connection and this
> app fails to connect (SDK registration/aircraft link never comes up). Force-stop it in
> Android Settings → Apps → DJI Fly (not just background it).
- `com.lisswarm.ConnectionActivity` — launcher; permissions + DJI SDK registration, then opens SwarmActivity.
- `com.lisswarm.SwarmActivity` — the real workhorse. Embedded MQTT broker, command parsing,
  DJI VirtualStick send loop (20 Hz), telemetry listeners, and the video surface.
- `com.lisswarm.LISApplication` — DJI SDK install hook.
- `at.jku.icg.aos_dji_sdkv5.*` — code **kept verbatim from the original AOS app** (do not
  rewrite casually): `AOSManager`, `DroneSwarmStreamData` (RTSP + telemetry native bridge),
  `MQTTEmbedded` (Moquette broker wrapper), `DJIManager`, `NativeLib`, `LiveInfo*`.
- Native `.so` libs live in `app/src/main/jniLibs/` and `app/src/main/lib/` (RtspServer,
  ffmpeg_ext, DJI libs, etc.) — these are prebuilt; there is no NDK source here.

### 3. `rc-joystick/` — a DJI RC Pro as the swarm joystick
It replaced the Taranis X9D + `readController.py` (retired 2026-11-30: both launchers start
`rcjoy bridge`, never `readController.py`) with a **dedicated spare RC Pro that is never
linked to an aircraft**. An app on the RC streams its sticks, dials and buttons over the RC's
Ethernet (UDP :5070, the RC is the server): sticks and dials from the RC's built-in gamepad
(~70 Hz), everything else, plus the sticks' fallback, from MSDK. `rcjoy bridge` re-emits
readController.py's exact JSON on :5055, so no consumer changes. The folder imports nothing from
`AOS server/` or `lis-swarm-app/`. Contract: `rc-joystick/PROTOCOL.md`; status, checks and the
MSDK 5.3.0 RC key inventory: `rc-joystick/README.md`.
- `pc/rcjoy/` — **done**: stdlib, Python ≥ 3.7 (`python -m rcjoy selftest|monitor|bridge|fake-rc`,
  run from `rc-joystick/pc`).
  - It times everything with `time.perf_counter` (`protocol.now`). `time.monotonic` is
    `GetTickCount64` on Windows, 15.6 ms per tick, which read RTTs as 0 or 15.6 ms.
  - The monitor's `rx Hz` is only the RC's send clock (the requested `--rate`). The gamepad's rate
    at the PC is `fresh`: states whose sticks or dials changed, read at `--rate 100`.
  - `--csv` logs every state and never overwrites a file.
  - `bridge --profile sim` is for the Unity sim: spacing 0.4–1.6, readController.py's range, because
    the sim takes `angular.x` unclamped as its `d_ref`. The default flocking profile's 0.6–1.4 is
    where `swarm_flocking.py` clamps. `--ax-range` overrides either.
  - Under `--profile sim` C2 is the experiment's **identify** button, not a knob reset: it counts
    into an extra `marks` int (cumulative, so a lost datagram loses no press) that the sim's
    `ExperimentRecorder` logs as the moment of each identify. Only that profile sends the field,
    so the AOS consumers still get readController.py's exact JSON.
  - Without `--rc`, the bridge and the monitor broadcast, and also unicast to the last RC they locked
    onto (`%LOCALAPPDATA%\rcjoy\last_rc.txt`). One `--rc` is enough for every later launch, even
    when the firewall blocks broadcast replies. A loopback `--rc` (fake RC) is never saved.
  - When several RCs answer, `rcjoy/chooser.py` shows a pop-up with one button per RC. It is
    PowerShell + WinForms, because this PC's Python 3.7 has no tkinter. The fleet's RCs never
    answer :5070, so flying the swarm doesn't trigger it.
- `android/` — the **LIS_CONTROLLER** app, package **`com.liscontroller`**. Its DJI App Key in the
  manifest is bound to that package, so they change together. It is its own Gradle project with
  MSDK 5.3.0 and lis-swarm-app's build config minus Moquette; the build steps are in the README.
  - `StreamService` (foreground) owns MSDK init, the read-only `RcInputReader`, and
    `UdpStreamServer`. `MainActivity` renders the screen and feeds `GamepadInput` (joystick events
    reach only the focused window); `RcInputReader.snapshot()` merges the two sources, so the
    stream, `info` and the screen always agree.
    - 1.6's screen is minimal: a status line, chips for the IP, PC link and battery, the stick
      gates and dial sliders, the stick source and gamepad mode, C1/C2, and alerts only when
      something needs doing. Every diagnostic is behind **Details**.
    - An app resource silently replaces a library's of the same name, so check new names against
      the dependencies' `R.txt` (`DEBUGGING.md` §7). 1.6's `string/details` clashed with MSDK's.
  - **Version 1.6** (2026-09-28) is 1.5's stream on that screen, with a new icon. 1.5 ran on the
    RC Pro (Android 10) from 2026-09-25, and **over Ethernet from 2026-09-28**: 100 states/s,
    0 lost, and the IP stable across a replug. Its protocol code, gamepad path included, passed a
    JVM run against the real `RcJoystickClient`. 1.0 crashed on open (the `sdkclasses.bangcle`
    gotcha below). 1.1 was the first to run. Two MSDK facts surfaced then that any MSDK code here
    must respect:
    - **`ProductKey.KeyConnection` is TRUE on an RC Pro with no aircraft.** MSDK counts the RC's
      own link as product `UNRECOGNIZED` (`onProductConnect(0)`). An aircraft link is
      `FlightControllerKey.KeyConnection`, or a product type naming an aircraft. lis-swarm-app
      waits for product **and** FC for the same reason.
    - **MSDK's analytics replaces the process-wide crash handler**
      (`dji.v5.inner.analytics.handler`). LIS_CONTROLLER's `CrashLog.reassert` puts its own back
      on top after each SDK step.

    The async `getValue` of the RC's `KeyConnection` is rejected at first, so the liveness probe
    tries candidate keys (`PROTOCOL.md`, `rc_ok`); `KeyConnection` then answers in 0–30 ms.
  - **MSDK serves the sticks with no aircraft**: pushed on change at 6–10 per second per axis,
    ±660. Their signs match the wire's convention (+ = up / right), checked against the gamepad.
  - **The RC Pro has a built-in gamepad**: USB "DJI DJI Virtual Joystick" (`0x2ca3:0x1501`,
    Xbox 360 protocol, `xpad`), which Android names "DJI embedded joystick". It reports at **~70 Hz**
    in its fast mode; the HID's stick "up" is negative. **DJI's framework hides it from
    third-party apps** unless three global settings are on (see the
    [RC Pro gamepad gotcha](#critical-gotchas)). 1.5 takes the sticks and dials from it while the
    app is in front, with MSDK as the witness that it still delivers, the fallback when it
    doesn't, and a sign cross-check that withholds an axis rather than fly it inverted.
    `stick_src` in every `state` says which source is live.
  - **At the PC the gamepad arrives at ~60 fresh samples/s, not ~70.** The RC's screen runs at
    60 Hz, and Android hands joystick input to the app once per frame. The consumers are 20 Hz, so
    it costs nothing.
  - Open: the gamepad's **slow mode** (~100 ms between reports, so only MSDK's rate), **trigger
    unknown**.
    - On 2026-09-28 it lasted a whole morning and survived everything but a reboot. Every boot on
      record came up fast.
    - Ruled out: Wi-Fi, USB vs Ethernet, charging, battery, DJI's AndroidStatus message, MSDK's
      connection, force-stops, and DJI Fly (`DEBUGGING.md` §8).
    - The screen turns amber with "reboot the RC". Check the mode before flying.

    Also open: S5's broadcast discovery, and the zero-code RF / idle / pairing checks (README).
  - **DJI Fly must not run alongside it.**
    - The RC's home screen launches DJI Fly at every boot, as the default app of the RC's
      **role** (`RoleMgr` in `com.dpad.service`).
    - DJI Fly then takes DJI's single app link to the RC (`dji_link`) from MSDK every ~6 s. That
      makes `rc_ok` false, and the PC gets no joystick.
    - Force-stop it in Settings once it is up. A swipe restarts it within 26 ms, and
      `pm disable-user` does not survive a reboot.
    - Never change the role to get rid of it: that can factory-reset the RC.
    - The user keeps DJI Fly installed (2026-09-28).
  - Crash handling: `CrashLog` writes `crash.txt` plus a step `trace.txt` that survives native
    crashes. After a crash the app opens in safe mode, whose stage buttons bisect stream → MSDK →
    keys. `collect-debug.ps1` gathers it all over USB or network adb (`DEBUGGING.md`).
  - The APK was audited against lis-swarm-app's (`DEBUGGING.md` §7): native `DT_NEEDED`,
    SDK dex classes, assets, merged manifest, dependency versions and resource shadowing all
    match. The theme is AppCompat like lis-swarm-app's; keep it so.
  - `dji-flocking.ps1` starts `rcjoy bridge --profile flocking` and `dji-joystick.ps1`
    `--profile joystick`, in `rc-joystick/pc` with plain `python` (no conda env). `-RcIP`
    (config key `RcIP`) passes `--rc`. The bench checks the pane's command, profile and port.
- The bridge **sends only while the RC is fresh and usable**. `aircraft_linked` blocks it: a
  linked RC's sticks would also be flying that aircraft. It never pads a gap with neutral packets,
  so a dead RC reaches the swarm's [dropout failsafe](#critical-gotchas) as a lost joystick; the Unity sim's `UDPReceiverManager` neutralises the sticks after 0.5 s of silence.
  Output is ≤ 20 Hz, the consumers' rate. A sim older than 2026-10-23 reads one datagram per
  frame, so any frame slower than the sender queued packets in the socket buffer (64 KB, ~22 s
  of input) and the swarm flew them late, in order. The sim now reads everything queued and keeps
  only the newest packet.
  `s2` is clamped to ±0.999 because `joystick_controller.py` reads `int(s2) == 1` as LAND.

## Two protocols you will touch constantly

**Command string** (Python → app; MQTT payload to the RC's broker, published either
directly by `mqtt_command_sender.py` (normal, persistent connection, QoS 0 for the `VS:`
stream / QoS 1 for one-shots) or via `sendWayPointData` → `DroneSwarmServer` (fallback,
~4.5 Hz — its Paho client reconnects per command)):
```
VS:pitch:roll:yaw:throttle:gimbal_pitch:gimbal_yaw
ENABLE_VS | DISABLE_VS | TAKEOFF | LAND
AIRLINK:mode=<MANUAL|AUTO>:band=<2G4|5G8|DUAL>:bw=<40|20|10|5>:video=<WxH@fps>
                                                              (named, any subset)
LINKDIAG                                                       (read-only)
```
Parsed in `SwarmActivity.onCommandReceived`. Fields: `pitch`/`roll` = velocity m/s,
`yaw` = **yaw RATE deg/s** (DJI VS angular-velocity mode; + = clockwise),
`throttle` = **absolute altitude m**, gimbal angles abs deg. The PC keeps an absolute
target heading and runs a heading-hold P controller (`joystick_controller.heading_hold_rate`)
that emits this rate — see the [yaw gotcha](#critical-gotchas).

`AIRLINK:` is a one-shot radio/camera-stream setup (`SwarmActivity.applyAirlinkSettings`)
sent per drone by `swarm_flocking.py` at startup when `AirlinkBands`/`AirlinkBandwidth`/
`VideoMode` (config) or the matching `--airlink-*`/`--video-mode` flags are set. Its fields
are **named, not positional**, and any subset may be sent (`-` = leave unchanged) — so an RC
left on an older APK reports an unknown field instead of silently applying a new value to
whatever used to occupy that slot. `bw=` (`AirLinkKey.KeyBandwidth`) is the highest-value
knob for a crowded site: it narrows the spectrum each link **occupies**, whereas `video=`
only lowers the bitrate carried inside the existing channel width — and it works under DJI's
AUTO channel selection. There is deliberately **no manual-channel field** — see the
[AirLink gotcha](#critical-gotchas). Every set is read back onto the RC status line.
The AirLink keys are inherited from MSDK 5.3.0's internal `co_b` base class (not on the
public `AirLinkKey` docs for 5.3); `KeyBandwidth`/`KeyFrequencyBand`/`KeyFrequencyInterference`
etc. are all verified present in the 5.3.0 jar and the app compiles against them, but
whether the *aircraft* accepts a given set is firmware-dependent — read the RC status line.

`LINKDIAG` asks the RC for one `LINKSCAN:` reply and changes nothing.

**Link diagnostics** (app → Python; MQTT, topic `LISSwarmDiag` = `MQTTEmbedded.DIAG_TOPIC`)
are the **only** app→PC channel besides the RTSP telemetry string, which cannot carry new
fields — its producer is the native `setTelemetryData()` whose 17-argument signature is fixed
and has no source in-tree. The app publishes onto its own embedded broker via Moquette's
`Server.internalPublish`; `mqtt_command_sender.py` subscribes on every (re)connect:
```
LINK:<signal>:<down>:<up>              1 Hz, unsolicited, -1 = not reported yet
LINKSCAN:band=..:mode=..:bw=..:freq=..:sq=..:down=..:up=..:if=<from>-<to>@<rssi>,...
AIRLINKRES:<text>                      outcome of each AIRLINK: field
```
`AIRLINKRES:` exists because the RC's `tvStatus` is a **single TextView** — the next
message overwrites the previous one, and during the 2026-08-07 bench run the bandwidth
verdict was gone within 3 s, replaced by the `LINKDIAG` line. Reading ten RC screens (or ten
`adb logcat`s) to learn whether a set took is not workable, so the PC that asked for the
change is told directly: `swarm_flocking.py` prints each drone's outcomes after the settle.
Three outcomes are distinguished, and the difference matters: `REJECTED: <reason>` (the SDK
refused), `reads <v> — asked <w>, NOT APPLIED` (the set *succeeded* and the aircraft ignored
it), and `(applied)`.
`LINK:` is served purely from the app's `KeyManager.listen()` cache (**no** `getValue()`
round-trips — that polling is what got removed from `DroneSwarmStreamData`); `LINKSCAN:` is
on-demand only, does five one-shot reads, and prints `?` for any key the firmware locks —
which on this airframe is always `if=`, see the [AirLink gotchas](#critical-gotchas).
A scan taken right after an `AIRLINK:` waits `AIRLINK_SETTLE_S` first and flags any requested
value the aircraft did not adopt. Quality scales are 0-100, DJI's reading: **<40 poor,
40-60 normal, >60 good**. Available only on the direct MQTT command path (the server path has
no return channel).
Surfaced as `meta["link"]` → the GUI's per-drone **RF link** row, logged to
`swarm_debug.csv` (`link_sq`/`link_down`/`link_up`), and the startup scan lands in
`session.json` under `link_scan`.

**RC-side operator lockout:** the app's on-screen **Disable VS** button latches out all PC
motion commands (`VS:`/`ENABLE_VS`/`TAKEOFF`/`LAND` are dropped) until the on-screen
Enable VS button clears it; only `AIRLINK:`, `LINKDIAG` and `DISABLE_VS` pass through while
latched (none move the aircraft). PC-sent `DISABLE_VS` (GUI Stop, min-sep/geofence
failsafes) does NOT latch — see the [lockout gotcha](#critical-gotchas).

**Telemetry string** (app → Python; travels inside the drone's RTSP session as a
non-video data stream — NOT over MQTT — then lands in shared memory appended after the
image bytes). Colon-separated, 17 fields, produced by `DroneSwarmStreamData.setTelemetryData(...)`
and parsed by `joystick_controller.parse_telemetry`:
```
lat:lon:alt:heading:gimbal_pitch:gimbal_roll:gimbal_yaw:sat_count:
drone_pitch:drone_roll:drone_yaw:vx:vy:vz:waypoint_done:value_check:vs_on_off
```
In `getImageAndTelemetryData(droneN)`'s returned array: image YUV is `[0:3110400]`
(1920×1080), telemetry string starts at offset **3110408**.
`parse_telemetry` rejects a sample with any non-finite field (Python's `float()` accepts
`NaN`/`inf`, and one NaN lat/lon poisons the swarm's shared reference point), so
`DroneController` keeps the last good one; `set_velocity` turns a non-finite velocity or yaw
rate into 0 and keeps the previous altitude. `parse_telemetry_unchecked` is for diagnostics only.

## Critical gotchas

- **Coordinate frame (read before touching VS math).** `SwarmActivity.initVirtualStick`/
  the send loop set `FlightCoordinateSystem.GROUND` + `RollPitchControlMode.VELOCITY` +
  `YawControlMode.ANGULAR_VELOCITY` + `VerticalControlMode.POSITION`. So the `VS:` `pitch`
  field is **world-frame north velocity** and `roll` is **world-frame east velocity** — NOT
  body forward/right. The drone does world→body rotation internally. **Never rotate
  world→body in Python before filling pitch/roll** — doing so double-rotates and the
  drone scrambles directions at any heading ≠ 0. Telemetry `vx/vy/vz` are NED world-frame
  too. If anyone changes the app back to BODY mode, this whole assumption breaks.
  **DJI axis transpose (do NOT "fix" it back):** on this Mini 3 Pro / MSDK v5 combo the
  GROUND-frame `param.setPitch(...)` actually drives the aircraft **EAST** and `setRoll(...)`
  drives it **NORTH** — the transpose of the obvious mapping. So `SwarmActivity`'s send loop
  deliberately feeds the protocol's **east** field to `setPitch` and its **north** field to
  `setRoll`. Verified by the 2026-07-05 rotation-check: with the naive pitch←north/roll←east,
  every drone flew east on a north command and north on an east command, *identically at west/
  north/south headings* (heading-independent ⇒ still world frame, just N/E swapped — not a
  compass/body-frame problem). The Python side and the `VS:` protocol keep pitch=north/
  roll=east; only the app's DJI binding is transposed. Reverting `setPitch`/`setRoll` to the
  "matching" fields reintroduces the 90° swap.
- **Yaw is a RATE, not an angle (read before touching yaw).** The app's VS yaw channel is
  `YawControlMode.ANGULAR_VELOCITY`, so the `VS:` `yaw` field is **deg/s**, not an absolute
  heading. ANGLE mode (the old default) fed the FC's position controller a stepped heading
  setpoint and was visibly choppy both while turning and while holding. Absolute-heading hold
  now lives on the PC: `joystick_controller.heading_hold_rate(target_yaw, current_heading,
  ff_rate)` = stick feed-forward + `KP_YAW`×heading-error, clamped to `±MAX_YAW_RATE_DEG_S`.
  `joystick_controller` and `swarm_flocking` both keep integrating an absolute `target_yaw`
  and convert it through this helper per send. `KP_YAW` is the main tuning knob (too high +
  laggy telemetry → oscillation). Two structural guards protect the loop: the integration
  goes through `integrate_target_heading`, which clamps the target to ±`MAX_TARGET_LEAD_DEG`
  of the measured heading (anti-windup — without it a sustained turn banks up 40°+ of error
  and the drone wags for seconds after stick release), and `heading_hold_rate` has a
  ±`YAW_ERR_DEADBAND_DEG` deadband so heading noise doesn't keep the nose dithering.
  `--slow` scales the P term too (callers pass `p_scale=speed_scale`) — before 2026-07 it
  only scaled the stick feed-forward, so "slow" flights still yawed at the full clamp; keep
  the scale threaded through if you add a caller. If you
  revert the app to `ANGLE`, also send absolute heading again and drop the heading-hold helper.
  The yaw stick is shaped by `joystick_controller.yaw_stick_rate`: `YAW_RATE_DEG_S` (40,
  equal to the clamp) at full stick with `YAW_STICK_EXPO` 0.5, so half stick turns at 31 %
  of the rate (sim: `bodyYawRate`/`bodyYawExpo`). Both controllers and every heading mode
  use it; in convexhull mode it turns the command frame.
- **Gimbal needs VS enabled.** The app only sends gimbal commands inside the 20 Hz VS
  timer (`startVsSendLoop`). Gimbal moves do nothing unless VS is ENABLED.
- **The app's Disable VS button is a PC lockout latch.** Pressing it on the RC drops every
  PC motion command (`VS:`, `ENABLE_VS`, `TAKEOFF`, `LAND`) and keeps re-disabling VS at
  1 Hz until the RC's Enable VS button is pressed (`SwarmActivity.pcLockout`). It exists
  because the PC streams `VS:` at 20 Hz for the controller's lifetime and a QoS-1
  `ENABLE_VS` queued during a link blip can re-arm VS *after* an operator disable — a bare
  `disableVirtualStick()` was not an override. Consequences: a GUI **Start won't re-arm a
  latched drone** (its GUI card shows VS off) and the rotation probe reports VS FAIL for
  it — both correct; clear the latch on the RC. PC-sent `DISABLE_VS` (GUI Stop,
  min-separation/geofence failsafes) never latches, so Stop→Start cycles are unaffected.
  `AIRLINK:` and `DISABLE_VS` still pass through while latched.
- **AirLink settings are STICKY, and "send nothing" ≠ "restore defaults".** An empty
  `AirlinkBands`/`AirlinkBandwidth`/`VideoMode` means no `AIRLINK:` is sent at all — the
  radios keep whatever a *previous* run (or a bench test) last wrote, because band,
  bandwidth and camera mode all persist in the RC/aircraft/camera firmware. Blanking the
  config does NOT undo an experiment; you must explicitly set the value back
  (`AirlinkBands = @('DUAL')` is the DJI default). This is the first thing to check when
  the link "got worse" after an AirLink change. `LINKDIAG`/the startup link scan reports
  what is actually in force per RC.
- **What the Mini 3 Pro actually does with AirLink sets** (bench-verified 2026-08-07 on
  MSDK 5.3.0; the docs are contradictory, so trust this table):

  | Set | Result |
  | --- | --- |
  | `band` in AUTO mode | applies (DJI Fly exposes 2.4/5.8/dual with channel on auto) |
  | `bw` in AUTO mode | **accepted, then reverts** to 40 MHz within ~3 s |
  | `mode=MANUAL` | accepted — DJI's "unsupported" answer is about the **DJI Fly UI**, not the SDK |
  | `bw` in MANUAL mode | applies and holds (`mode=MANUAL:bw=BANDWIDTH_10MHZ`) |
  | `KeyFrequencyInterference` | never served — `if=?` always, so **no on-aircraft band scan** |

  So narrower bandwidth is only reachable via `--airlink-mode manual`, and it is bought with
  DJI's per-link interference adaptation: MANUAL **freezes the channel** (the scan's `freq=`),
  and with no interference measurement there is nothing to plan an assignment from. Entering
  MANUAL without choosing a frequency point pins the aircraft to whatever channel it was on —
  no adaptivity *and* no plan, worse than either alternative. Justify it against the logged
  `link_sq`/`link_down`/`link_up`, the only outcome metric this fleet has. `--airlink-mode
  auto` is the way back out. If channel planning is ever wanted, use the documented
  `KeyFrequencyPoint`/`KeyFrequencyPointRange` — **not** the `KeyChannelNumber` the removed
  `AirlinkChannels` path used, which is absent from the public MSDK 5 AirLink docs.
- **An AirLink set is ASYNC — never read it back immediately.** `applyAirlinkSettings` fires
  `KeyManager.setValue` and returns, and a bandwidth change renegotiates the link over
  seconds, so a `LINKDIAG` sent straight after reports the value from *before* the set —
  indistinguishable from a rejection, and the mistake that made the AUTO-mode revert above
  look like a refusal. `swarm_flocking.py` sleeps `AIRLINK_SETTLE_S` first, then compares
  requested vs reported. Two independent reports, and neither replaces the other because a
  set can be accepted and still not take: the app's `AIRLINKRES:` sees the SDK's accept/reject
  *reason*, the PC's scan re-reads the radio through a different key path later.
- **A polygon obstacle in `shapes.json` MUST also carry its bounding box.**
  `olfati_saber.load_shapes` reads `float(ob["lat_min"])` inside a loop wrapped in
  `except (OSError, ValueError, KeyError, TypeError)` that returns `([], None)` for the
  **whole file** — so one record missing those keys does not degrade one shape, it
  discards every obstacle *and the geofence*, which is a hard flight failsafe. The file is
  read by three processes (`swarm_gui.py`, `swarm_flocking.py`, `clip_scene_plane.py`) that
  can be at different versions on one machine. Hence the v2 contract: a `kind: "poly"`
  obstacle stores `vertices` **and** `lat_min/lat_max/lon_min/lon_max`, always recomputed
  from the ring by `normalize_polygon_obstacle` and never trusted from the wire. An old
  reader then sees a plain rectangle — degraded but strictly **conservative**, since the
  bbox contains the footprint, so avoidance is never weaker than the file describes. Do
  not add a shape type that cannot state a bbox. Two consequences that bite:
  `save_shapes(path, obstacles, geofence)` with no 4th argument means "**preserve the
  facades on disk**" (a read-modify-write) so pre-v2 call sites cannot erase them — pass
  `[]` to clear; and the control loop must **partition obstacles by `kind`** so a polygon
  goes to `polys_ne` XOR `rects_ne` (it satisfies both, and feeding both counts its
  repulsion twice — `olfati_saber.py`'s self-check asserts that double-count is real).
  `python olfati_saber.py` carries the version-skew regression test; run it after any
  change to the format.
- **`shapes.json` has ONE writer (the GUI), and the 5 Hz feed carries NO geometry.**
  Until 2026-11 both the GUI and the controller applied every edit and wrote the file, and
  the controller echoed the full obstacle lists in every telemetry datagram. That broke
  three ways:
  - **Feed blackout:** past about 64 KB (40–60 polygons) `sendto` fails with WinError 10040
    inside a swallowed `except`, and the GUI loses *every drone*, not just the shapes.
  - **Lost metadata:** the controller's re-normalising stripped fields it didn't know.
  - **Racing writers:** two processes wrote the same file.

  Now:
  - **One writer.** `swarm_gui.py` writes through `shapes_sync.ShapesWriter` (binary,
    per-process temp name, fsync, `.bak`, Windows `PermissionError` retry,
    `allow_nan=False`), then sends `{"action": "reload_shapes"}`.
  - **A reader that never writes.** `swarm_flocking.py` reads through `ShapesReader` and
    treats every legacy shape action from an older GUI as a reload too.
  - **sha instead of geometry.** The feed sends `shapes_sha` plus counts (`feed_meta`); the
    GUI compares shas and re-sends the hint while they differ. `clip_recorder` still gets
    the full lists through its own `meta_source`.
  - **Rules that bite:**
    - **A corrupt file never becomes "no obstacles, no geofence".** The reader keeps its
      previous snapshot and Start is refused (`meta["start_refused"]`); the GUI quarantines
      the file as `shapes.json.corrupt-*` and restores `.bak`.
    - **Metadata is a per-key whitelist** (`olfati_saber.OBSTACLE_META`): a bad value drops
      only that key.
    - **A missing `height_m` means "unknown = infinite column"**, which is also what every
      reader that strips metadata assumes. Conservative, like the bbox contract above.
    - **Ids are never reused** (top-level `next_id`).
    - **Two GUIs on one file are refused** (`shapes.json.lock`). dji-flocking.ps1 always
      starts one.
  - **Caps.** `MAX_OBSTACLES` is 400 (was 32) and `MAX_POLY_VERTICES` 256 (was 64). That is
    affordable only because the controller **prefilters by bbox** (`obstacles_near`, exact
    for avoidance, about 1 ms/tick with 10 drones next to EPFL's 43-piece core). Re-measure
    before raising them.
- **Swarming Start has more gates now, and every refusal is visible.**
  - **Shapes gate:** the GUI's rendered sha must equal the file's and the controller's
    loaded snapshot; a corrupt file also refuses.
  - **Inside-obstacle gate:** a drone horizontally inside an obstacle would get a ~6 m/s
    ejection on arming. Merged blocks and filled courtyards make that likelier.
  - **Joystick and identity gates,** as before.
  - All of them set `meta["start_refused"] = {reason, event, t}`, which the GUI shows as a
    chip plus a toast. Previously Start just re-enabled silently.
  - The GUI also refuses Start while an automatic-map **draft** is open.
- **Multi-drone = 1-based `drone_id`** everywhere, mapping to `DroneSwarmServer` shared-memory slots.
- **Drone identity has TWO independent sources when `DroneIPs` is an explicit list — keep
  them reconciled.** Commands go to the N-th `DroneIPs` entry (RC/switch-port = the
  canonical drone N); telemetry comes from DroneSwarmServer slot N (whatever IP was
  entered/scanned into that slot). If the orders disagree, every control loop closes
  across the WRONG aircraft — the 2026-07-04 4-drone flight had a 3-cycle mismatch and
  three drones spun at the yaw-rate clamp while pair spacing collapsed to 2.9 m.
  `swarm_flocking.py` probes this at startup and on every swarming Start
  (`run_identity_check`: an inert `IDCHECK:` marker is sent through the server's per-slot
  MQTT path while the per-IP command connections subscribe to `MQTTWayPoints` and watch
  where it lands), auto-remaps through `DroneController.set_telemetry_slot` (GUI/logs/flocking all follow;
  it also drops the sample held from the old slot and any fetch in flight across the
  remap, which otherwise made two drones report one aircraft and tripped min-separation
  at 0.00 m on the first Start after an RC re-plug), and refuses to arm when unresolvable
  (`--no-identity-check` / `IdentityCheck` config key to override). **Auto-discovery mode
  (empty `DroneIPs`, the script default) sidesteps the dual source entirely**: RC IPs are
  read off the running server and bound to slots by the same probe, so drone id = server
  slot and a mismatch cannot exist (numbering then follows the server's slot order for
  that session, not the switch ports). The legacy `server` path has a single identity by
  construction. The old AOS broker was immune for the same reason — it used the slot for
  both directions.
- **Fresh telemetry is only ~5 Hz per drone** even though the fetch loop runs at 20 Hz —
  ~60% of fetches return a byte-identical repeat of the previous sample (measured across
  2026-07 flight logs). Per-field fresh rates: GPS lat/lon ~5 Hz, heading/attitude ~4–5 Hz,
  gimbal ~5–6 Hz. Velocity `vx/vy` is fresh at the same 5 Hz, in the same bundle as the
  position: the "1–2 Hz" once measured was a hover artefact, because the field is truncated
  toward zero to 0.1 m/s and a hovering drone repeats 0.0 (so it cannot show a closing
  speed under ~0.2 m/s). A velocity command shows in telemetry about 0.56 s after the
  control tick, then lags 0.25 s more (15 flights, 2026-07/08). To derive velocity from GPS
  fixes, divide by the 0.2 s sample period, never by the arrival interval, which jitters
  (+19 % bias; `response_monitor.sample_span` does this). Root cause of the 5 Hz is
  app-side: `DroneSwarmStreamData.getTelemetryData()` runs once per video frame but fires
  *async* `KeyManager.getValue()` reads and immediately publishes the previous cached
  values, so freshness is capped by the DJI SDK key-update rate, not the sampling loop
  (switching to `KeyManager.listen()` push listeners is the fix if more is ever needed).
  Budget control gains accordingly: at the current 40 °/s yaw-rate clamp a drone turns up
  to 8° between fresh heading samples. Don't raise `MAX_YAW_RATE_DEG_S`/`KP_YAW` without
  checking this rate first.
- **A drone the swarm snapshot cannot place is braked, and a frozen feed counts.** While
  swarming, a drone with no telemetry, no GPS fix, or telemetry unchanged for
  `STALE_TELEMETRY_S` (1.5 s; `DroneController.telemetry_changed_at`) is left out of
  flocking, the geofence and min-separation, so each tick commands it zero velocity and zero
  yaw rate at the altitude it was last given. It rejoins on its own, with EVENTs
  `GPS_LOST`/`GPS_FIX` and `TELEM_STALE:<s>`/`TELEM_FRESH`. Before 2026-11-25 such a drone was
  simply skipped, and its send thread kept repeating its last velocity and yaw rate, blind.
  The 1.5 s comes from every flight log: airborne telemetry never repeated for more than
  0.53 s (p99.9) while healthy, and the 30 repeats over 2 s (up to 13.2 s, 2026-07-09) were
  feed stalls. On the ground identical samples last much longer, which is why it only
  applies while armed. Also on the arm edge: every drone's command is seeded with the
  shared altitude target **before** `ENABLE_VS`, because the first Start of a session would
  otherwise stream the constructor's throttle of 0.00 (in POSITION mode, "descend to the
  ground") until the first control tick, a window of ~200 ms per drone on the server path.
- **Min-separation failsafe:** `swarm_flocking.py` auto-STOPs swarming (zero velocities →
  brake → DISABLE_VS, same as GUI Stop) when any pair with a GPS fix gets closer than
  `--min-separation` (default 3 m, `MinSeparation` config key, 0 disables). Distance is
  **3D** (`swarm_plane.separation_3d`), not horizontal — vertical-plane mode stacks drones
  on purpose, and a horizontal-only check reads a forming wall as 0 m apart and stops the
  swarm the moment it starts working. The GUI's distance labels and cohesion plot use the
  same 3D measure so they can never disagree with the failsafe.
- **The stick is shielded per drone; the shields only ever REMOVE stick.** The joystick velocity is
  a feed-forward every drone receives in full, so pushed at a wall only the front row felt the β
  repulsion (and stopped only where repulsion = stick, deep in its range); the rest flew on into
  the front row until min-separation stopped the swarm. Two shields, ported from the Unity sim
  (`OlfatiSaber.cs` `ProjectCommandVelocity` / `ShieldFromNeighbours`; Python mirror
  `swarm_replica.py`), now act on each drone's copy of the stick, never on cohesion or the
  obstacle force:
  - **Obstacle shield** (`--d-shield`, 10 m): within range of an obstacle or the geofence, the
    part of the stick heading into it fades out (`olfati_saber.remove_inward`, fully at the
    surface). Flying along or away is untouched.
  - **Neighbour shield** (`--neighbour-gap` 4 m, `--neighbour-decel` 1.5 m/s²): the part closing
    on a neighbour is capped at that neighbour's speed along the line plus
    `sqrt(2·decel·(d − gap))` (`olfati_saber.neighbour_shield`). The neighbour's speed is its
    **last sent command**, not telemetry `vx/vy` (which shows a command about 0.8 s late). Off on a vertical-plane
    wall, where stacked drones are horizontally ~0 m apart by design.

  A pair held this way settles ~0.3 m inside the gap, so **keep `NeighbourGap` above
  `MinSeparation`** (both the launcher and the script warn). `swarm_debug.csv` logs each drone's
  shielded stick as `v_n_stick`/`v_e_stick` beside the raw `v_*_des`. A flat face leaves a drone
  flown square at it no sideways stick at all, so on its own the shield stalls the swarm there;
  compact obstacles therefore get [ellipses](#critical-gotchas) (next item).
- **Compact obstacles are avoided as ELLIPSES, and only compact ones.** Ported from the Unity
  sim's S10 Ellipse Avoidance (`ObstacleFootprint.cs`; replica `mvee_axis`/`ellipse_fit`/
  `ell_frame`, matched to 1 µm on 205 footprints). Each obstacle can be avoided as the smallest
  ellipse round its footprint (aspect ≤ `--ellipse-cap`, 1.5): its normal curves, so the stick
  shield leaves a drone the tangential part of the stick and it slides round instead of stalling
  (kinematic replica, 6 drones, 12 seeds: an 8×8 m building and 6×15 / 10×6 m bars passed intact
  12/12 as ellipses, 0/12 as footprints). **The sim's buildings are convex prisms; ours are not.** On the
  EPFL auto map at cap 1.5, ellipses would stand a median 22 m (worst 76 m) past the walls and 45
  of 55 would cover a neighbour, closing streets and courtyards. So an obstacle gets its ellipse
  **only if the ellipse stays within `--ellipse-max-excess` (5 m = `d_obs`) of the footprint
  everywhere** (4 of EPFL's 55 do), else it keeps its footprint: long walls and merged blocks
  stay flat, where stopping square-on is right anyway. Consequences:
  - The ellipse **contains** the footprint (conservative), and the controller partitions each
    obstacle into exactly one of rects / polys / ellipses (never two: double repulsion).
  - The **Start gate** tests the avoided shape: a drone inside an ellipse but outside the
    footprint is refused (arming would fire the full ejection). Both bbox prefilters widen by
    the excess.
  - A drone **dead on the axis** gets no sideways stick from the ellipse alone. The slide
    (`swarm_slide.py`, ported 2026-11-26) gives it one. The bench's compact building sits 2 m
    off-centre for the ellipse pass; for the slide pass the formation moves onto its axis. In
    simulation that drone gets past without the slide too (cohesion and the obstacle force
    move it off the axis in seconds), so the bench proves the slide on the logged stick.
  - The GUI draws each ellipse **dashed** round its footprint (`/shapes` `ellipses`, computed by
    the same `olfati_saber` code with the running controller's settings), so the map shows
    what is avoided. Fits are cached; `warm_ellipse_cache` fits them when shapes load, off the
    control loop (~0.24 s for EPFL's 55).
- **The terms ported from the sim feed a measured velocity back, and the fleet's delay caps
  their gains.** `swarm_law.py` adds four things to each drone's command, all ported
  2026-11-26 and not yet flown: damping in the obstacle force (`--c2-beta` 0.5), a
  close-range damper (`--c-damp` 0.4 within `--d-damp` 8 m), a hollow swarm core
  (`--c-core`, off) and the slide round ellipse obstacles (`--slide-head-on` 0.8). Each is
  off at 0.
  - **Never copy the sim's gains.** The sim reads velocity with no delay. Here a command
    shows in telemetry ~0.56 s after the tick, then lags 0.25 s. A drone damping its own
    velocity goes unstable at a gain of ~1.4, and a pair damping each other at ~0.7; the
    sim flies 1.6 and 2.0. The script refuses `--c2-beta` > 1 and `--c-damp` > 0.5.
  - **They read telemetry `vx/vy`, never the last sent command** (`cmd_k = u − g·cmd_(k−1)`
    diverges for g ≥ 1). The field is truncated to 0.1 m/s, so they are blind to a closing
    speed under ~0.2 m/s, which is the speed of the squeeze at a wall.
  - **Units:** every term is added to the velocity command as m/s. The sim adds the same
    numbers as accelerations behind a 0.75 s velocity loop.
  - **On a vertical-plane wall** the damper, the core, the slide and the neighbour shield
    are off (stacked drones are horizontally ~0 m apart). The obstacle force and the plain
    shield stay on.
  - **The damper** only opposes closing, equally on both drones, and is projected out of
    obstacles like the stick. At the sim's 3 m range it does nothing here, because
    min-separation stops the swarm first.
  - **The core** puts every drone on the hull (10 drones: 8.5 → 10), but drones on one ring
    stand 14 % closer than in the lattice, hence off by default. It needs 3 flock members,
    fades beside obstacles (inside `d_shield`; the sim fades inside `d_obs`) and re-seeds
    its radius on Start.
  - **The slide needs the damper.** In the replica it brought pairs to 1.0 m at a building
    by itself, and to 1.8 m with the damper (2.4 m with no slide).
  - **`--max-obs` is not a clip:** `f/√(1+f²/max²)` lowers the push everywhere (6.2 → 4.3
    m/s at a setting of 6), hence 0.
  - **Flock members** for the centroid, the core and the slide's aim are the placed drones
    that are not fenced out. The damper and the neighbour shield also see fenced-out ones.
  - **The replica's verdict on the loop as a whole** (`bench/law_replica.py`): open sky is
    stable at 3× the loop gain, but a row held at a wall has a gain margin of only ~1.5
    with 6 drones and under 1.25 with 10. Read TODO_NOTES.md ("Tune obstacle avoidance") before
    flying 10 drones at buildings.
- **Vertical-plane mode owns the altitude channel, and altitude frames are per-aircraft.**
  With the wall up, each drone gets its OWN `VS:` throttle value instead of the shared
  `target_alt`; everywhere else in the repo altitude is one shared scalar. Two consequences
  bite: (1) telemetry `alt` is **takeoff-relative per aircraft**, so the true vertical gap
  between two drones is `(alt_i − alt_j) + (ground_i − ground_j)` — a wall built in altitude
  space is skewed by launch-pad height differences and the 3D separation check is wrong by
  the same amount. **Launch every drone from one flat pad.** Entry is gated on the spread of
  reported altitudes (`ALT_SPREAD_GATE_M`, 3 m) since all drones were holding the same shared
  target, which makes that spread a direct measure of the mismatch; the toggle pops back off
  in the GUI when it refuses. (2) A 90° wall puts drones directly above one another, so the
  upper one's **rotor downwash** lands on the lower — a 249 g airframe's worst case, and
  something the Unity sim (independent rigid bodies) does not model at all. There is a
  non-blocking DOWNWASH advisory (chip + log) for it; the 3D min-separation check is the only
  hard stop. Also note plane mode forces heading `manual` (`convexhull`'s hull collapses to a
  line on a wall, `demostitch` ranks drones laterally and stacked drones cannot be), and
  `MAX_ALT_M` (30 m) is now a `--max-alt` / `MaxAlt` setting because a wall needs roughly
  `(N-1)·d_ref` of vertical room — check the site's legal ceiling before raising it.
- **Joystick arm gate:** swarming Start refuses to arm unless a fresh joystick packet
  arrived on :5055 inside the receiver's staleness window (the `rcjoy bridge` pane running +
  LIS_CONTROLLER streaming on the joystick RC). The GUI mirrors it via `meta["joystick"]`: Start greys out and a
  NO JOYSTICK banner chip shows. Stop / 'q' still work with no joystick; `--dry-run`
  skips the gate. **A joystick lost while armed** (`udp_joystick_receiver.JoystickWatchdog`):
  the swarm flies **neutral sticks** — velocity and climb zeroed, yaw on pure heading-hold,
  the spacing knob `angular_x` kept so `d_ref` doesn't jump — with flocking and every
  failsafe still running, for `JOYSTICK_LOST_STOP_S` (3 s, counted after the receiver's
  0.5 s staleness window), then **auto-STOPs** through the min-separation path (zero →
  brake → DISABLE_VS). EVENTs `JOYSTICK_LOST` / `JOYSTICK_RESTORED:<s>` /
  `JOYSTICK_LOST_STOP:<s>`; the NO JOYSTICK chip shows throughout. Until 2026-09 this
  branch just skipped the tick, so every drone's send thread kept repeating its last
  velocity **and yaw rate** with no min-separation or geofence check — a swarm that lost
  the joystick mid-turn kept turning. "Neutral" means `angular_x = 1.0` (`NEUTRAL_JS`),
  NOT `JoystickState()`'s 0.0, which `d_ref_from_ax` clamps to the tightest spacing
  (4 m); a `--dry-run` that never saw a joystick flies `NEUTRAL_JS` (8 m) and never
  auto-stops. `python udp_joystick_receiver.py --selftest` checks the policy.
- **Python must be 3.7.** The wrapper is built as `ds_wrapper.cp37-win_amd64.pyd`; a
  different Python won't load it. Run scripts from `AOS server/` so the `.pyd` and
  `python37.dll` resolve.
- **`DroneSwarmServer.exe` runs as Administrator**, so anything calling the wrapper
  (VSCode/terminal running the Python scripts) must also run **elevated**, or the shared
  memory / window messaging won't connect.
- **`ds_wrapper.*.pyd` and `DroneSwarmServer.exe` must sit in the same folder** (currently `AOS server/`).
- **The wrapper MUST release the GIL while it busy-waits.** Every `ds_wrapper` call spins
  on a shared-memory status byte until `DroneSwarmServer` acks: a telemetry/image fetch
  blocks ~30 ms (the decode thread only services it on its next `av_read_frame`
  iteration), and a `sendWayPointData` blocks for a full server-side MQTT
  connect→publish→disconnect. `DroneSwarm_Wrapper.cpp` wraps these waits in
  `py::gil_scoped_release` (+ `YieldProcessor()` in the spin). Removing that reintroduces
  the starvation where the 20 Hz send thread froze every other Python thread and the
  telemetry/image rate collapsed to ~3.5 Hz. The Python loops in
  `joystick_controller.DroneController.start` are drift-compensated for the same reason —
  a naive `sleep(interval)` after a ~30 ms blocking fetch can't hold 20 Hz.
- The `joystick_controller.py` "VS_Send" thread relays at 20 Hz; the app re-sends to DJI
  at its own 20 Hz. Telemetry/image fetches run at 20 Hz per drone. **Video is NOT a
  uniform 30 fps** — the app never sets a frame rate; each aircraft streams at whatever
  its camera's recording frame rate is configured to in the DJI menus, and the 2026-07
  fleet measured a mix of ~24 / 25 / ~30 fps per aircraft. All rates are still above the
  20 Hz fetch loop so nothing starves, but standardize the camera settings if the stitcher
  needs uniform frame ages. (The live stream codec is H.265 end-to-end regardless of the
  camera's recording-codec setting — the server's decoder options are `hevc_cuvid`/`hevc`
  only.) This is also why **a recorded clip's MP4 timing is only nominal**:
  `cv2.VideoWriter` takes one constant header rate and has no per-frame timestamp input, so
  `clip_recorder.py` writes a 20 fps header (the fetch rate) and records the *measured* rate
  in the clip's `session.json`. Anything that needs true frame times must join
  `frame` → `t_epoch` through `drone*_frames.csv` — frames are never duplicated or dropped
  to force a constant rate, because that would destroy the frame↔telemetry correspondence.
  Stale-command handling matters — see the UDP staleness window in
  `udp_joystick_receiver.py`.
- **Telemetry `gimbal_yaw` is NOT the camera bearing — it slips at every takeoff.** The
  field (the app's `GimbalKey.KeyGimbalAttitude` yaw) really is world-referenced: regress
  it on `heading` over the 2026-08-11 clips' 187° of rotation and the slope is 1.0000 with
  a 0.22° residual. But it carries a per-aircraft offset that is **re-rolled every
  fast yaw**: 0 on the ground pre-takeoff on every airframe on every date on file, nonzero
  airborne, and different every flight — across 30 airborne flights in `flight_logs/`,
  drone 1 spans −22° to +158°, drone 2 −15° to +50°, drone 3 −14° to +48°. It is a
  **random walk that steps during fast yaw and holds between steps**: bucketing every
  fresh sample in `flight_logs/` by yaw rate, the offset moves a median 1.30° (p95 18°)
  per sample above 25 °/s against 0.10° (p95 2.0°) below it. Drone 2 in
  `flight_20260811_161828` sat at −9°, stepped to −15.5° in 0.2 s while the aircraft
  yawed 6° — at a constant 14.7 m, **not** a takeoff — then held −15.5 ± 0.1° for nine
  minutes and 620° of cumulative yaw travel. It slips because the gimbal's yaw has **no
  absolute reference**: pitch and roll are corrected continuously by gravity (which is
  why those fields are faithful — commanded −90.0 reads −90.0), and there is no
  magnetometer in the gimbal to do the same for yaw, so an error made during a slew just
  persists. It is the gimbal that moved, not the compass — a magnetometer-referenced
  heading cannot hold a constant 15.5° error through 620° of rotation without a
  heading-dependent signature, and the 1.0000 slope says there is none. It differs *per
  aircraft* because the **maneuver history** does, not the hardware. So
  **`dji_camera_pose` takes the bearing from `heading`**. Consequences: **no stored
  constant can fix this** — not per-fleet (one derived on 2026-08-11 applied to a
  2026-07-13 flight is off by 50°) and not even per-flight, since the offset can step
  mid-flight as drone 2 did between two clips of one hover; and nothing is lost by ignoring
  the field, because `SwarmActivity.sendGimbalCommand` already issues an `ABSOLUTE_ANGLE`
  yaw of 0 at 20 Hz and the gimbal never goes there — the Mini 3 Pro's pan axis is not
  user-controllable, so there is no genuine pan for `gimbal_yaw` to carry. Why it matters
  more than the plane: the error is **differential and rotational**, so two cameras whose
  bearings disagree by `δθ` land `Z·tan(δθ)` apart on the scene plane, which no per-view
  translation can absorb and the PLANAR pose refiner is structurally unable to help with.
  The MED fleet's 18.2° spread was **11.3 m of seam at a 34.255 m standoff**, or 173 px —
  bigger than every other term in the budget combined, and the reason those clips would
  not stitch. Recorded clips bake the bearing into `quat_*`, so old ones need
  `migrate_clip_poses.py` once; `clip_replay.py` refuses to replay an unmarked clip
  quietly. `dji_pose_selftest.py` section 8 is the regression test.
- **Whether a traced scene plane is good enough is decided by the standoff, not the trace.**
  PLANAR's plane error displaces a view by `f·B·δZ/Z²` px — **quadratic in standoff**,
  linear in baseline. The 2026-08-11 MED facade clips
  (`planarStandoffMetres` **34.3 / 33.9 m**, B ≈ 10.8 m, f = 525 px at the 800×450 wire
  size) tolerate 1.0 m for a 5 px seam, so the swisstopo trace + DJI's ~2 m absolute GPS
  lands at ~10 px — usable, with the last of it closed by stepping the standoff by hand
  under `--loop`. The same 2 m at a 12 m standoff would be ~70 px, and there the stitcher's
  own plane sweep cannot rescue it either (its basin is ≈ `L·Z/B`, ±0.2–0.6 m — narrower
  than the trace error, so it starts outside the basin). Hence **film facades from 30 m+**;
  the tolerance scales as `Z²/B`, so range and a tight formation both buy more than a
  better trace. `clip_scene_plane.py` prints the pixel cost for each clip's own geometry
  rather than a verdict, because the same trace is fine at 34 m and useless at 12.
- **The scene-plane trailer grows `DroneFeedSharedMemory`, and it fits only because of page
  rounding.** The PLANAR standoff is no longer typed into Unity's inspector; the PC computes it
  and writes it into a 64-byte trailer after the 10 feed blocks, which `ImageSharing.cs` reads
  and `PyUniSharingFast` republishes into its metadata. Growing an already-sized named section
  is normally how you earn `ERROR_ACCESS_DENIED` — Windows never resizes one. It is safe here
  *only* because Windows compares **page-rounded** sizes: 10 × 1,080,048 = 10,800,480 B rounds
  to 10,801,152 (2637 × 4 KB), leaving **672 already-backed bytes**. Measured: create at the
  block size, open at +672, succeeds in either order; +673 is denied. So a new Unity and an old
  DJI_Swarm interoperate both ways round and the trailer reads zero.
  `check_wire_layout.py` asserts `page(FeedSectionBytes) == page(FeedBlocksBytes)`, because past
  672 bytes **both cross orders become fatal and the feed dies** — that bound is machine-checked,
  not a comment. Every `FEED_*` constant lives in `utils/imageSharingUtil.py`, not
  `image_stream_feed.py`, for the same reason: that checker parses the former and asserts it
  against the C#, and does not parse the latter. All five writers of the map
  (`image_stream_feed.py`, `clip_replay.py`, `image_feed_test.py`, the sim's
  `planar_feed_bench.py`, `ImageSharing.cs`) must request the same size or the first one to
  create it wins. Both sides carry a fallback to the pre-trailer size; on this side that is
  **not optional**, because `ImageStreamPublisher.__init__` runs before the aircraft arm and an
  unhandled `OSError` there takes down the flight controller, not merely the mosaic.
  Consequence: **`clip_replay.py` and a live controller must not run together any more.** They
  already fought over the blocks; now they would also fight over the trailer, with no handshake
  to arbitrate.
- **`--loop` needs one pass clock for the whole clip, or it starves a view.** Each
  `_DroneReplay` thread used to re-latch `epoch0 = time.monotonic()` at the top of every pass,
  so a pass lasted that drone's OWN recorded span. On the MED clips those are 6.4503 / 6.4850 /
  6.4655 s, so drone 2 fell **34.6 ms further behind drone 1 every loop**; after ~7 loops (~47 s)
  the cross-drone spread in `capture_time` passed `PlanarStitcher.MAX_CAPTURE_SKEW_S` (0.25 s)
  and the stitcher dropped that view as stale — for most of a ~20 minute beat cycle, with
  nothing in either process saying why, and looking fine for the first 45 s of every fresh run.
  Now every drone is scheduled against one shared epoch and one period (the longest drone's span
  plus `LOOP_GAP_S`), shorter feeds hold their last frame to the boundary, and `capture_time` is
  **monotonic across passes** rather than restarting — a reset made the first drone to wrap read
  ~0 while the others still held ~6.45, which dropped the view that had just been refreshed.
  Measured over an hour of replay: worst spread 0.12 s, zero breaches. `LOOP_GAP_S` is kept small
  (0.08 s) because it is paid as a hold, and a held frame is genuinely stale by that long, so it
  lands directly in the spread the stitcher gates on.
- **Satellite tiles are orthorectified to the ground, not to buildings — never trace a
  roofline.** The GUI's Esri World Imagery is off-nadir, so anything with height is
  displaced away from the tile's nadir point by `height × tan(off-nadir)` (~5–7 m for a
  20 m building at 15°, which dwarfs every other term in the plane budget). Ground-level
  detail — the wall/ground junction, kerbs, road markings — is where it belongs, so trace
  **only** that. Consequences when drawing a facade on the map: all buildings in one tile
  lean the same way, so the lean is measurable off any corner where a wall face is visible;
  the base of the facade *facing* the sensor is visible and traceable, while the far side's
  base is hidden under its own displaced roof and cannot be traced at all. Three ways round
  it, all better than tracing the tile:
  **(1)** the GUI's **"Pick building"**. It returns the cadastral survey's ground wall line
  (OSM only as the fallback), which carries no lean at all; pick the wall you filmed and use
  `--set-plane-from-facade`. This is the default route now. Sanity-check an OSM outline
  against the **Cadastral (swisstopo)** basemap; `analyse()` warns about `osm:` sources.
  **(2)** Swiss cadastral footprints read by hand (`map.geo.admin.ch`, true ground
  outlines, right-click gives WGS84) → `--set-plane-from-line`.
  **(3)** fly a drone along the facade a metre or two off it, trace **its GPS track**, and
  pass that offset as `clip_replay.py --plane-offset`. Still the most accurate available,
  because the aircraft's absolute GPS bias is then common-mode with the clip's and cancels
  out of the subtraction, leaving differential error (~0.5 m) instead of absolute (~2 m) —
  no map, OSM or cadastral, can do that.

  **The same lean is why obstacles are never built from imagery.**
  - **The size of the lean:** SWISSIMAGE (2017–2025) is ADS100 line-scanner imagery
    orthorectified on the TERRAIN. Roofs lean across-track (mostly north–south), up to about
    0.42 × height, and the amount varies across a flight strip.
  - **Automatic map:** its outlines come from the cadastre and the LiDAR, both true
    positions.
  - **Checking alignment:** the **LiDAR relief** layer and overlay show the true positions,
    so obstacles visibly sit on the real buildings.
  - **Hand-drawn rectangles:** **Snap to LiDAR** finds the building a rectangle drawn on the
    imagery was traced around (shift search) and reports the lean it measured.
  - **True orthophoto:** swisstopo's SWISSIMAGE becomes one from the 2026 flights (Vaud is
    flown in 2026). Once that reaches the WMTS, the imagery stops leaning.
  - Details are in `AOS server/OBSTACLE_DATA_SOURCES.md`.
- **The `.ps1` launchers are the real entry points — keep them in sync.** The operator does
  not run `python …` by hand; they run `.\dji-joystick.ps1` / `.\dji-flocking.ps1` /
  `.\dji-gui.ps1` (all in `AOS server/`). Each launcher hard-codes the `python` command line
  and maps its own params onto the scripts' CLI flags: `-Drones`→`--drones`, `-Slow`→`--slow`,
  `-NoGui`→`--no-gui`, `-HttpPort`→`--http-port`, `-Lan`→`--http-host 0.0.0.0`. **If you rename
  a script, change a CLI flag/default, or change how a script is invoked, update the matching
  launcher(s) in the same change** — otherwise the operator's normal launch path silently
  breaks even though the script "works" when run directly. The flocking/joystick launchers
  also spawn `python -m rcjoy bridge` (the UDP joystick source on :5055) in `rc-joystick/pc`,
  with `--profile flocking` / `--profile joystick`: the profile decides what `angular.x`
  carries (spacing / gimbal). `readController.py` (Taranis, sim repo) is retired; do not add
  it back.
- **Every MSDK app must ship `assets/sdkclasses.bangcle`, or it dies on launch.** MSDK 5.3.0's
  protected classes are that file: 2,328,116 bytes, inside the aircraft AAR's `classes.jar`.
  `Helper.install()` loads it before anything else runs, so an APK without it crashes on open
  ("keeps stopping") with nothing of the app's own code executed.
  - lis-swarm-app's `build.gradle` `exclude 'assets/sdkclasses.bangcle'` strips the jar copy.
    That is safe **only** because lis-swarm-app keeps a byte-identical duplicate in
    `app/src/main/assets/`. That file looks like an AOS leftover but is load-bearing: deleting it
    breaks lis-swarm-app exactly this way.
  - `rc-joystick/android` must **not** exclude it. Version 1.0 copied the exclude without the
    duplicate and crashed on open.
  - That build now **fails** if the APK lacks the file (`app/build.gradle`), and the app traces the
    payload size as its first step. `rc-joystick/android/DEBUGGING.md` is the crash procedure.
- **DJI's firmware hides the RC Pro's built-in gamepad from third-party apps.** The kernel sees
  the "DJI embedded joystick" at ~70 Hz, but `com.dji.comkey.ComKeyManager.interceptMotion`
  (system_server, `services.jar`) drops its events before they are queued for any app, unless:
  - global `dji_lab_game_mode` is on (a hidden "Lab" switch; system apps are exempt), and
  - for stick axes, `dji_motion_via_left_joystick_enabled` / `_right_` is `"1"`.

  DJI's flight apps (`config_FocusOffApps`: DJI Fly, Pilot, Agras…) never receive it. Nothing is
  logged when it drops: an app just sees no joystick events at all, however it wraps its window.
  `rc-joystick/android/enable-gamepad.ps1` sets the three settings (they persist).
  - **Only on the dedicated joystick RC, never a fleet RC.** With game mode on, stick motion
    reaches whatever app is in front, and Android turns unconsumed joystick motion into D-pad
    focus navigation, on a fleet RC that would be lis-swarm-app's screen. The script refuses an
    RC with `com.lisswarm` installed.
  - LIS_CONTROLLER consumes the events for the same reason.

## Building & running

### Launchers (`*.ps1` files) — how the operator actually starts things

> **Do not skip these when editing the Python scripts.** The day-to-day way the operator
> runs the system is the PowerShell launchers in `AOS server/`, **not** bare `python …`
> commands. Each launcher hard-codes the command line and the working directories, and
> opens the panes in Windows Terminal (`wt.exe`). The raw `python …` lines
> in the sections below are what the launchers run under the hood / for debugging.

| Launcher | Starts | Params → script flags |
| --- | --- | --- |
| `.\dji-joystick.ps1` | `joystick_controller.py` + `rcjoy bridge --profile joystick` + `swarm_gui.py` (its Start/Stop is how VS is armed) | `-Slow`→`--slow`, `-RcIP`→`rcjoy bridge --rc`, `-HttpPort`→`swarm_gui.py --http-port`, `-PrintArgs` (see below) |
| `.\dji-flocking.ps1` | `swarm_flocking.py` + `rcjoy bridge --profile flocking` + `swarm_gui.py` | reads **`flocking.config.psd1`** for defaults; CLI flags override it. `-Drones`→`--drones`, `-Slow`→`--slow`, `-GimbalPitch`→`--gimbal-pitch`, `-ConvexHull`→`--heading convexhull`, `-PointInwards`→`--point-inwards`, `-DemoStitch`→`--heading demostitch` / `-StitchOffset`→`--stitch-offset` (demostitch fan offset deg/rank, config key `StitchOffset`), `-Cvm`→`--c-vm`, `-R0`→`--r0`, `-Scale`→`--scale`, `-NoGui`→`--no-gui` (also drops the GUI pane), `-ImageStream`→`--image-stream` (in-process stitcher feed; **no** separate image_stream.py pane), `-DroneIPs`→`--drone-ips` (explicit RC IPs in drone-id order, needs ≥ Drones entries, extras ignored; **empty config `@()` = auto-discover from the running server**, `-DroneIPs server` = force legacy server path), `-NoIdentityCheck`→`--no-identity-check` (skip the command↔telemetry identity probe; config key `IdentityCheck`), `-MinSeparation`→`--min-separation` (auto-STOP distance, m; config key `MinSeparation`), `-DObs`→`--d-obs` / `-R0Obs`→`--r0-obs` / `-CObs`→`--c-obs` (virtual-obstacle/geofence repulsion cutoff, detection radius [physical m] and gain; config keys `DObs`/`R0Obs`/`CObs`; the shapes themselves are drawn in the GUI and persist in `shapes.json`), `-DShield`→`--d-shield` / `-NeighbourGap`→`--neighbour-gap` / `-NeighbourDecel`→`--neighbour-decel` (the [stick shields](#critical-gotchas): obstacle/geofence range [m], neighbour gap [m] and braking budget [m/s²], 0 m = that shield off; config keys `DShield`/`NeighbourGap`/`NeighbourDecel`), `-EllipseMaxExcess`→`--ellipse-max-excess` / `-EllipseCap`→`--ellipse-cap` (compact obstacles avoided as [ellipses](#critical-gotchas): the farthest one may stand past its footprint [m, 0 = footprints only] and its max aspect [1–2]; config keys `EllipseMaxExcess`/`EllipseCap`), `-C2Beta`→`--c2-beta` / `-MaxObs`→`--max-obs` / `-CDamp`→`--c-damp` / `-DDamp`→`--d-damp` / `-CCore`→`--c-core` / `-SlideHeadOn`→`--slide-head-on` / `-LookGapShift`→`--look-gap-shift` (the [terms ported from the sim](#critical-gotchas): obstacle damping [0–1] and force ceiling [m/s], the close-range damper's gain [0–0.5] and range [m], the hollow core's gain, the slide's head-on fraction [0–1.5] and the hull heading's gap fill [deg]; each is off at 0; config keys of the same names), `-AirlinkBands`→`--airlink-bands` / `-AirlinkBandwidth`→`--airlink-bandwidth` / `-VideoMode`→`--video-mode` (per-drone RF band + channel bandwidth in MHz `40\|20\|10\|5` + camera-stream cap, sent to each RC as an `AIRLINK:` one-shot at startup; config keys `AirlinkBands`/`AirlinkBandwidth`/`VideoMode`; empty = send nothing, which leaves whatever was last applied — **not** a reset, see the [AirLink gotcha](#critical-gotchas)), `-NoLinkScan`→`--no-link-scan` (skip the read-only pre-flight link/interference scan; config key `LinkScan`), `-AirlinkMode auto\|manual`→`--airlink-mode` (channel-selection mode; `manual` is the only way `-AirlinkBandwidth` sticks but freezes the channel, `auto` restores DJI's adaptation and is the way back out; config key `AirlinkMode`), `-RecordingDir`→`--recording-dir` / `-RecordMaxSeconds`→`--record-max-s` (root folder and per-clip duration cap for the GUI's **Record clip** button — per-drone 1080p MP4 + frame index + the flight-data CSVs for that window; config keys `RecordingDir`/`RecordMaxSeconds`; separate from `--log-dir` and gitignored), `-PlaneMode`→`--plane-mode` / `-PlaneGain`→`--plane-gain` / `-PlaneLeash`→`--plane-leash` / `-MaxAlt`→`--max-alt` (vertical-plane "wall" swarming seed, its restoring gain [m/s per m of out-of-plane offset] and vertical leash, plus the ceiling every commanded altitude is clamped to; config keys `PlaneMode`/`PlaneGain`/`PlaneLeash`/`MaxAlt`; the toggle and gain are live in the GUI — this only seeds them), `-HttpPort`→`swarm_gui.py --http-port`, `-Offline`→`swarm_gui.py --offline` (the GUI pane's obstacle map / Pick building use cached geodata only; config key `GeodataOffline`), `-RcIP`→`rcjoy bridge --rc` (the joystick RC's IPv4 address; empty = the bridge finds it, and it remembers the last RC; config key `RcIP`), `-PrintArgs` (print the pane command lines, after the config merge and validation, as one `PRINTARGS_JSON:` line and open nothing; the bench reads it), `-Config`→alternate config path |
| `.\dji-gui.ps1` | `swarm_gui.py` only | `-HttpPort`→`--http-port`, `-Lan`→`--http-host 0.0.0.0`, `-Offline`→`--offline` (no outbound geodata requests at all: swisstopo LiDAR/terrain, cadastral survey, OSM; the obstacle map and Pick building use only `geodata_cache\`; map tiles are fetched by the browser and are unaffected), `-NoBuildingLookup` (older alias of `-Offline`), `-GeodataCache`→`--geodata-cache`. Run this alone at the office to **prepare a site** (draw the geofence or pan over it) so the field can run `-Offline`. `-PrintArgs` as above |
| `.\dji-bench.ps1` | `preflight_bench.py` in **this** terminal (no panes) | `-Hardware`→`--hardware`, `-Android`→`--android`, `-Only`/`-Skip`→`--only`/`--skip`, `-Drones`→`--drones`, `-Keep`→`--keep`, `-List`→`--list`. See [Pre-flight bench](#pre-flight-bench-preflight_benchpy) |

`dji-flocking.ps1`'s launch settings live in **`AOS server/flocking.config.psd1`** (a
code-free PowerShell data file read with `Import-PowerShellDataFile`). Precedence is
baked-in launcher defaults < `flocking.config.psd1` < an explicitly-passed CLI flag (resolved
via `$PSBoundParameters`). Only the launcher reads the config — `swarm_flocking.py` itself is
unchanged, so running `python swarm_flocking.py …` directly ignores the config. Keep the
config keys and the launcher's arg-forwarding in sync with `swarm_flocking.py`'s flags.

**If you change a script's CLI flags, defaults, filename, or how it's invoked, update the
matching launcher in the same change** (see the [critical gotcha](#critical-gotchas)). Note
`dji-joystick.ps1`/`dji-flocking.ps1` also launch `python -m rcjoy bridge` — the UDP joystick
source on :5055 — from `rc-joystick/pc` in this repo (stdlib Python, no conda env).

### C++ `ds_wrapper` (Python module) and `DroneSwarmServer.exe`
Windows + Visual Studio 2022 (MFC, C++/CLI) only. Full toolchain (CUDA, FFmpeg 7.0.1 w/
NVIDIA decode, Npcap SDK, Paho MQTT C static libs) and step-by-step build is in
[AOS server/README.md](AOS%20server/README.md). Summary:
```
# from AOS server/DroneSwarm_Wrapper, in an x64 Native Tools Command Prompt for VS 2022
mkdir build && cd build
cmake -G "Visual Studio 17 2022" -A x64 ..\.
# open DroneSwarmWrapper.sln, build the `ds_wrapper` target
# copy build\<Release|Debug>\ds_wrapper.lib into DroneSwarmServer\, then build DroneSwarmServer.sln
```
The wrapper itself has no source-level tests; verify it by importing in Python (`import ds_wrapper as w`).

### Python scripts
Python 3.7. Deps: `numpy opencv-python matplotlib keyboard paho-mqtt` (and `pygame` for
`joyreporter.py`). In normal use these are started by the [`.ps1` launchers](#launchers-ps1-files--how-the-operator-actually-starts-things)
above — the raw commands below are the equivalents the launchers run (and what to use for
debugging). Run from `AOS server/` **as Administrator**, with `DroneSwarmServer.exe` already running:
```
cd "AOS server"
python receive_test.py                 # safe read-only health check of the telemetry/video path
python joystick_controller.py          # UDP joystick (default); --cli for keyboard; --drone N
python swarm_flocking.py --drones 3    # multi-drone
```
**`--dry-run` is not "nothing transmitted".** It prints the flocking commands instead of applying
them, but each drone's 20 Hz `VS:` stream still goes out (zeros, throttle **0.00**), GUI Start still
sends `ENABLE_VS`, and it needs `DroneSwarmServer` running (without it the first wrapper call spins
forever and Ctrl-C cannot stop it). Never use it as a desk test with powered aircraft connected; the
[pre-flight bench](#pre-flight-bench-preflight_benchpy) is the desk test.

The `*_test.py` scripts are manual hardware checks — start with `receive_test.py` (does not
command motion) before running anything that flies the drone.

### Pre-flight bench (`preflight_bench.py`)
`.\dji-bench.ps1` (operator) or `python preflight_bench.py` (agents), from `AOS server/`: every
check runs in its own process with a timeout (a hang is a FAIL), in parallel, and the run ends
with one PASS / WARN / SKIP / FAIL table and `BENCH PASSED` or `BENCH FAILED` (exit 0 / 1).

| Tier | Flag | Covers |
| --- | --- | --- |
| default | — | interpreter and libraries; every `.py` compiles under 3.7; flight-path imports; every `.ps1` parses (and no non-ASCII string literals in BOM-less files); each launcher's real command line, **with `flocking.config.psd1`**, against the script's flags and validation, and its joystick pane (`rcjoy bridge`: profile, flags, port), its "omit when default" literals and duplicated bounds, and unknown config keys; every command Python sends vs `SwarmActivity.onCommandReceived`, `AIRLINK:` keys, diag prefixes, topics (incl. `DroneSwarmServer`'s); the GUI page's script (`node --check`) and every action/route page → `swarm_gui.py` → `swarm_flocking.py`; the Unity wire layout (sim repo); every module self-check; `bench/unit_checks.py`; the swarm law in closed loop on a fleet model with the measured delays (`bench/law_replica.py`); four simulated flights |
| hardware | `--hardware` | **read-only**, drones on the ground, elevated, no controller running: the wrapper answers, per-slot telemetry is fresh/finite/has GPS, VS is off, video arrives; RC discovery, each broker, `LINK:` diagnostics, the link scan, the identity probe. It can only send `LINKDIAG` and `IDCHECK:` (a guard raises on anything else) |
| android | `--android` | compiles both apps with Gradle (slow; Android Studio's JBR as `JAVA_HOME`) |

Files, all in `AOS server/`: `preflight_bench.py` (runner and check **registry** — add new
checks there), `bench/common.py` (a check prints one `RESULT:` line and exits 0 PASS, 1 FAIL,
77 SKIP or 78 WARN), `bench/static_checks.py`, `bench/unit_checks.py`,
`bench/sitl_scenarios.py`, `bench/sitl_run.py`, `bench/fake_ds_wrapper.py`,
`bench/hardware_checks.py`, `bench/android_build.py`, `bench/law_replica.py` (the closed-loop
replica that flies `swarm_law.py`; `--list` and `--study NAME` give the tuning runs), and
`bench/mutants.py` (below).

**The simulated flights (SITL)** run the real scripts unmodified through `bench/sitl_run.py`,
which puts `bench/fake_ds_wrapper.py` into `sys.modules["ds_wrapper"]`, arms a **network
tripwire** (a non-loopback connect / sendto / DNS lookup raises `[bench] TRIPWIRE`), disables the
'q' key, and stops the script with Ctrl-C so its own `finally` (final `DISABLE_VS`, log close)
runs. The fake fleet is kinematic in the app's VS frame, refreshes telemetry at ~5 Hz, blocks
~20 ms per fetch and ~200 ms per server-path send like the real server, and its **oracle**
parses every command the way the app does and records per-phase command/fetch rates, the
largest commanded speed / yaw rate / altitude, every one-shot, the true minimum 3D separation,
obstacle intrusion (rectangles and polygons) and each watched shape's closest approach. Its
telemetry gives `gimbal_yaw` a per-drone slip from `heading` and jitters the attitude, as real
aircraft do, so code reading the wrong field fails instead of passing by coincidence, and a
hovering drone never looks like a frozen feed.
- `sitl_flight`: the operator's config on N drones, on the **direct-MQTT path** against fake RC
  brokers on 127.0.0.21+, with server slots cross-wired so the startup identity probe must remap.
  Driven through the real GUI's HTTP routes and a fake joystick on UDP:
  - arm gates: no joystick, stale sha, wrong sha, a drone inside a rectangle or a footprint,
    two server slots on one RC (identity unresolvable);
  - full stick into a building footprint (east) and a rectangle (north) until the leading drones
    are inside the avoidance radius, then 3 s more (closest approach proven, no min-separation
    stop while the stick shields are on), then west past a compact building that is avoided as
    its ellipse (every drone must get past it), then west again dead on its axis when the
    slide is on, the formation reset between them while held;
    Start refused with a drone inside that ellipse but outside its footprint;
  - a map edit while swarming; climb/yaw; convexhull with point-inwards, a drone alone in the
    flock (it must take the yaw stick) and the look-direction gap fill (off with the cameras
    down); the demostitch fan's spread; the vertical plane on and off; gimbal; a clip, whose
    poses must take their bearing from `heading`; the image-stream feed;
  - the geofence's soft inward push, then a breach (the breached drone must leave the flock:
    `n_neighbours` in `swarm_debug.csv`, and the slide must split round a building on a
    centroid that does not count it);
  - a GPS dropout and a frozen feed with the stick held (the dropped drone must be braked), an
    RC outage (reconnect, `VS:` rate and `LINK:` diagnostics back);
  - joystick loss mid-manoeuvre (neutral sticks during the grace period, then STOP);
  - restart, min-separation on a non-adjacent pair, two re-cross-wired Starts with the **GUI
    Stop** route between them, garbled (NaN) telemetry, shutdown;
  - then the flight logs and an intrusion check over every phase. The logs must show the
    swarm law's terms: the stick taken off at the obstacle, `obs_prox`, the damper, the
    obstacle damping at the fence, the slide's sideways stick, and a core term of exactly 0
    while the core is off. The banner at boot must give the settings asked for.
- `sitl_rotation`: the GUI Rotation check on the server path: refused with two drones 2 m
  apart (nothing armed), then with drone 2 flying its commands rotated 90° and drone 3
  N/E-swapped: verdicts must be OK / ROTATED / SWAPPED.
- `sitl_limits`: `--slow 0.3 --max-alt 12` on 3 drones on the server path, full stick and full
  climb: every command within `MAX_CMD_MPS`×0.3, the altitude held at the ceiling. The
  operator's config (`Slow` 1.0, `MaxAlt` 100) never reaches either, so `sitl_flight` cannot.
  Then the vertical-plane wall is held against the ceiling with full climb: its setpoints
  must keep more than 60 % of their spread.
- `sitl_joystick`: `joystick_controller.py`: GUI Start refused with no joystick, `s1` (sent
  latched, +1 then ±1, as the bridge does) never arms, GUI Start (altitude seeded) / Stop /
  toggle, stick response, the s2 LAND edge.

Gotchas:
- **Port 1883 on this PC belongs to a Mosquitto service** (another account), and Windows refuses
  it to everyone else, so the fake brokers listen on a free port and `sitl_run.py --mqtt-port`
  redirects the controller's connects to `127.x.x.x:1883`. `mqtt_command_sender.py` is untouched.
- Never import `swarm_flocking`/`joystick_controller` into a bench process without the stub (the
  real `.pyd` would load); read their constants with `bench.common.source_constant`.
- The server path and `joystick_controller.py` send at ~4.5 Hz by design, so those scenarios'
  rate floor is 3 Hz; the MQTT path's is 15 Hz.
- The image stream always runs, into a **private** section (`sitl_run.py --feed-map`, a
  `DroneFeedSharedMemory_bench_<pid>` name), so it is tested even while Unity holds the real one
  and Unity never sees the bench's frames.
- Full stick into an obstacle must stop the formation **without** the min-separation failsafe
  while both [stick shields](#critical-gotchas) are on (the default): a stop there FAILS, and the
  closest-pair floor in those two phases is 2.5 m (1.5 m elsewhere; measured ~3.8 m). With a shield off
  (`--d-shield 0` / `--neighbour-gap 0` in the config) the old behaviour returns: only the front
  drones feel the wall, the rest close on them until the failsafe trips late (5 Hz telemetry: at
  1.7 m for a 2.0 m setting) and brakes to ~1.0 m, and the bench accepts that stop with a 0.5 m
  near-collision floor.
- The obstacle stick shield is proven on the logged stick: at its closest, the front drone
  must keep less than 50 % of the stick into the obstacle (measured 16 %). The 2.0 m
  closest-approach floor no longer shows the shield, because the obstacle damping stops the
  drones farther out without it.
- `python bench/sitl_scenarios.py flight --run-dir DIR --launcher-args="-CCore 1.5"` flies
  the flight with other launcher parameters. On 2026-11-26 it passed with the core on, and
  with every ported term off.
- `sitl_flight` takes about 200 s of its 300 s limit.
- The MQTT path's 15 Hz rate floor has little margin: the slowest loop is ~16.8 Hz (fetches,
  6 drones, during the Start-edge identity probes). A heavily loaded PC can fail it.

Logs: `bench_logs/<time>/` (one log per check plus `summary.json`; the newest 10 runs are kept,
and the scratch data of passing checks is deleted unless `--keep`). A full default-tier pass
writes `bench_logs/last_pass.json` with a hash of everything the default tier reads: the
flight sources and config, the app's Java, `DroneSwarmServer`'s `Dialog1Dlg.cpp`, and the sim
repo's wire-layout sources. `dji-flocking.ps1` prints a reminder (it never blocks) when it
launches code the bench has not passed on (`preflight_bench.py --stamp-status`, which also names
any check that passed only as WARN or SKIP).

**Does the bench still catch what it should?** `python bench/mutants.py` (opt-in, ~2 h)
plants 49 realistic faults one at a time in a scratch copy of the working tree (a wrong field
index, a dropped force term, a failsafe step removed, the app's axis transpose reverted, a GUI
button wired to the wrong action, ...) and runs the checks expected to catch each. Every one
must be CAUGHT; a MISSED mutant is a fault class that would reach the field. Run it after
changing the bench or the code a mutant targets (a moved target reports STALE: update the
mutant). `--list`, `--only M01,N24`, `-v` (the assertions that caught each). When you add a check for a new failure mode, add the
mutant that proves it. History: on 2026-11-25 the first 21 (M01-M21) went through the then
bench, which caught 4; after the bench was extended all 27 were caught. N28/N29 (2026-11-26)
remove each stick shield; N28 first slipped through (the neighbour shield alone kept the
formation apart) until the obstacle pushes gained a 2.0 m closest-approach floor. N30/N31 drop
the obstacle ellipses from the avoidance and from the Start gate. N32-N45 (2026-11-26) are
for the terms ported from the sim: the slide, the lone hull drone, the gap fill, the wall at
the ceiling, each new setting reaching the law, the flock's members and the yaw stick's
curve. N28 slipped through a second time (with the obstacle damping the drones stop more than
2.0 m out without the shield) until the logged-stick check. The scratch copy now includes
untracked files, because a new module is imported before it is added to git. N46/N47
(2026-11-30): `joystick_controller.py`'s `s1` arms VS again, or its Start ignores the
no-joystick gate. N48/N49 (2026-11-30): the joystick pane runs the retired
`readController.py`, or the wrong rcjoy profile.

### Browser GUI (`swarm_gui.py`)
Runs in its **own** terminal (no admin, any Python ≥3.7) — it never touches `ds_wrapper`,
it just renders telemetry a controller pushes to it over UDP. Start a controller first
(both push by default), then:
```
cd "AOS server"
python swarm_gui.py --open        # serves 127.0.0.1:8000, opens a browser
python swarm_gui.py --http-host 0.0.0.0   # expose on the LAN (e.g. a tablet)
# or: .\dji-gui.ps1
```
The banner reads "Feed connected" only while a controller is publishing; "No telemetry feed"
means no controller is running (or it was started with `--no-gui`).

**Pre-flight obstacle map** (Obstacles panel, via the controls-bar button):
1. **Prepare.** It happens in the background, with nothing to press. When the geofence is set,
   the drones report their first fixes, or the view rests at zoom ≥ 17 over Switzerland, the
   GUI downloads the cadastral footprints and LiDAR for that area and computes every
   building's outline and height. The status line reads *Data ready*.
   - At the office, `.\dji-gui.ps1` alone does this, so the field can run `-Offline`.
2. **Build obstacle map.** It covers the geofence, or without one the view, and opens a
   **draft**: buildings coloured by height.
   - Red dashed: no LiDAR height (kept as a full column).
   - Amber: a structure in no footprint source; check it on the imagery.
   - Grey: dropped.
   - **Click a building** to drop or restore it.
   - Options: skip below X m, buffer, merge gap.
   - Start is refused while the draft is open.
3. **Confirm.** The kept buildings are merged into blocks and saved in one step, replacing the
   previous automatic map, and the controller reloads.
   - Manual obstacles are untouched and still work as before: **Draw rectangle** (then
     optionally **Snap to LiDAR** from its popup) and **Pick building**.
   - A stored block's popup has **Remove** and **Edit buildings**, which reopens the draft
     from cache.
   - Nothing rebuilds the map on its own.

Phase 2 (height-aware avoidance, `--height-aware off|shadow|on`) is planned but **not built**:
obstacles are infinite vertical columns; heights are informational (popups, build filter).

### Android app
Gradle 8.11.1, but **no `gradlew` wrapper script is committed** — use Android Studio or a
locally installed Gradle 8.11.x. Single module `:app`. Min SDK 26, target/compile SDK 34, arm64-v8a.
```
cd lis-swarm-app
gradle :app:assembleDebug      # or build/run from Android Studio
gradle :app:installDebug       # to a connected RC
```
DJI app key is in `AndroidManifest.xml` (`com.dji.sdk.API_KEY`).

## Version control

Single git repo rooted at `DJI_Swarm/` (monorepo); `AOS server/` and `lis-swarm-app/` are
plain subfolders. `lis-swarm-app/` was flattened in from its own repo — that history still
lives at `github.com/lis-epfl/lis-swarm-app`. The root has no remote configured yet.

The root `.gitignore` excludes build output (`build/`, `.gradle/`, `x64/`, NuGet `packages/`),
regenerable C++ binaries (`*.exe`, `*.lib`, `*.a`, `*.pyd`, `python37.dll` — rebuild via
`AOS server/README.md`), heap dumps (`*.hprof`), `__pycache__/`, the bundled WebView2
runtime, and the field-session artifacts (`flight_logs/`, `recordings/`, `saved_streams/`,
`shapes.json` with its `.bak`/`.lock`/`.corrupt-*`/`.tmp-*` siblings, `footprint_cache.json`,
and `geodata_cache/` — the swisstopo/cadastre downloads and prepared sites, ~15 MB per km²).
The bundled public root `AOS server/certs/swisssign_gold_ca_g2.pem` **is** committed. The prebuilt Android `.so` libs and assets under `lis-swarm-app/app/src/main/`
**are** committed (no source exists for them); the largest, `libdjisdk_jni.so` (~55 MB),
trips GitHub's >50 MB warning but is under the 100 MB hard limit.
