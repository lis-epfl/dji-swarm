# TODO

The project's task list, for the operator and for agents. Tick a box when a task is done
(`- [x]`), and add a dated note under it if the outcome is worth keeping (what was tested,
what failed, which commit). New tasks go in the section they fit, or under **Other**.

Agents: read this before starting work, and update it in the same change that completes or
advances a task. Don't delete finished items; tick them.

## Software

- [ ] Automate obstacle creation
      - 2026-11-24: Phase 1 implemented, not yet browser- or flight-tested.
        - **The workflow:** the GUI's Obstacles panel has **Build obstacle map**. It builds a
          draft from the Swiss cadastral survey (geodienste.ch, plus Vaud's own service)
          with swisstopo LiDAR heights. The data is prepared in the background beforehand.
          The pilot clicks buildings to drop them, then presses Confirm.
        - **Parallax:** a LiDAR relief layer, and Snap to LiDAR for drawn rectangles.
        - **Foundations:** shapes.json now has a single writer, the feed no longer carries
          geometry, Start has new gates, and the caps rose to 400 obstacles / 256 vertices.
        - **Tests:** the self-tests pass, and end-to-end runs on real EPFL data pass (`python
          auto_obstacles.py selftest`, `shapes_sync.py`, `swiss_geodata.py`).
        - Source choices are in `AOS server/OBSTACLE_DATA_SOURCES.md`.
        - **Still to do:**
          - Check the GUI in a browser.
          - Run a `dji-flocking.ps1 --dry-run` with drones on the ground (sync chip, Start
            gates).
            - 2026-11-25: that step cannot run as written. `dji-flocking.ps1` has no dry-run
              switch, and `--dry-run` still streams `VS:` and sends `ENABLE_VS` on Start (see
              CLAUDE.md). The pre-flight bench's simulated flight now covers the sync and the
              Start gates; `.\dji-bench.ps1 -Hardware` is the read-only ground check.
          - Fly it.
- [ ] Height-aware obstacle avoidance (Phase 2 of the obstacle map), ONLY after Phase 1 has
      flown.
      - Make `--height-aware off|shadow|on` (shadow first).
      - An obstacle repels only drones below its roof + clearance (`--roof-clearance`,
        5 m).
      - An altitude floor stops the swarm descending onto a roof it is over.
      - Spatial hysteresis: never eject from inside.
      - Pad elevation is latched at climb-out from the site's terrain grid
        (`geodata_cache/sites/*.dtm.npy`).
      - Plane entry is refused while a drone is over a roof.
      - Design: the approved plan, section "Phase 2".
- [ ] Check automated motor start
- [ ] Create synchronised takeoff
- [ ] Update the flocking algorithm to match `vr_swarm_simulation`
- [x] Reject non-finite telemetry. Found by the pre-flight bench on 2026-11-25
      (`sitl_flight`, "garbled telemetry"):
      - `parse_telemetry` accepts `NaN`, and one NaN lat/lon from one drone poisons the
        swarm's shared reference point.
      - `DroneController.set_velocity`'s `max(-15, min(15, v))` turns NaN into +15. With no
        geofence drawn, every drone was commanded 21.2 m/s (15 north + 15 east). With a
        geofence, every drone is fenced out instead.
      - A NaN heading yaws that drone at the 40 deg/s clamp while it lasts.
      - Suggested fix: drop non-finite samples in `parse_telemetry` (keep the last good one),
        and make `set_velocity` refuse non-finite input.
      - 2026-11-25: fixed (`joystick_controller.py`), not yet flown.
        - `parse_telemetry` returns None for a sample with any NaN/inf field, so
          `update_telemetry` keeps the last good one. It prints a warning, at most once per
          5 s per drone and field set. None of the 88 flight logs on file has a non-finite
          value in any field, so rejecting the whole sample costs nothing.
        - `set_velocity`: a non-finite velocity or yaw rate becomes 0, and a non-finite
          altitude keeps the previous one (0 would mean "descend"). `set_gimbal` ignores
          non-finite angles, because "nan" in a `VS:` string makes the app drop the command.
        - `parse_telemetry_unchecked` keeps the old behaviour for the `-Hardware` bench
          check, which reports non-finite fields from real RCs.
        - Bench: new unit checks; `sitl_flight` passes; full default tier `28 PASS, 0 WARN,
          0 SKIP, 0 FAIL in 78 s`.
- [x] Clear stale telemetry when the identity probe remaps a drone. Found by the pre-flight
      bench on 2026-11-25 (`sitl_flight`, "re-cross-wired Start"):
      - A remap on the Start edge leaves each drone holding a sample from its OLD slot for
        one fetch.
      - Two drones then report the same aircraft, and the min-separation failsafe stops the
        swarm at "0.00 m". Fail-safe, but Start after a mid-session RC re-plug never arms on
        the first press.
      - Suggested fix: clear `telemetry` on remap, and discard a fetch whose slot changed
        while it was in flight.
      - 2026-11-25: fixed as suggested, not yet flown.
        - `DroneController.set_telemetry_slot` changes the slot, clears `telemetry` and bumps
          a generation counter. `update_telemetry` drops a fetch that started under an older
          generation, and a lock makes the check and the store atomic.
        - `run_identity_check` uses it, then waits up to 1 s (`REMAP_TELEMETRY_WAIT_S`) for
          each remapped drone's first fresh sample, so Start seeds the heading and altitude
          from every drone.
        - Bench: new unit checks; in `sitl_flight` the re-cross-wired Start now remaps,
          arms and keeps flying with no failsafe.
- [x] Brake a drone that drops out of the swarm. Found 2026-11-25 while extending the bench
      (adversarial review, see Ground tests):
      - A drone with no GPS fix was skipped by the control loop ("holds last
        set_velocity"), so its send thread kept repeating its last velocity and yaw rate,
        with no geofence or min-separation check (both need its position).
      - 2026-11-25: fixed in `swarm_flocking.py`, not yet flown. Every armed drone the
        snapshot cannot place gets zero velocity and zero yaw rate at the altitude it was
        last given; fenced-out drones are left alone (VS already off). EVENTs `GPS_LOST`,
        `GPS_FIX`. Bench: `sitl_flight` holds the stick through the dropout and checks the
        dropped drone's command.
- [x] Detect a frozen telemetry feed. Found 2026-11-25 (same review):
      - Nothing noticed telemetry that stopped changing: the controller flew on the last
        position indefinitely. The flight logs hold 30 airborne repeats over 2 s, up to 13.2 s
        (`flight_20260709_104858`), while healthy airborne telemetry never repeats for more
        than 0.53 s (p99.9 over every log).
      - 2026-11-25: fixed, not yet flown. `DroneController.telemetry_changed_at`; a drone
        whose telemetry is unchanged for `STALE_TELEMETRY_S` (1.5 s) while armed is dropped
        and braked like a lost fix, and rejoins when it changes (`TELEM_STALE:<s>`,
        `TELEM_FRESH`). On the ground identical samples last much longer (up to 38 s), so a
        Start with drones still on the ground drops them at first; they keep their seeded
        altitude command and rejoin once airborne.
      - Bench: unit check of the change clock; `sitl_flight` freezes a drone's feed with
        the stick held. The fake fleet now jitters attitude like a real aircraft.
- [x] Seed every drone's altitude before ENABLE_VS on Start. Found 2026-11-25 by the new
      `sitl_limits` scenario (server command path):
      - The first Start of a session enabled VS while each drone's command still carried the
        constructor's throttle of 0.00, which in POSITION mode means "descend to the
        ground", until the first control tick. `enable_vs_all()` blocks ~200 ms per drone on
        the server path, so earlier drones flew "altitude 0" for up to N x 200 ms.
      - 2026-11-25: fixed, not yet flown: `set_velocity(0, 0, 0, target_alt)` for every drone
        before `enable_vs_all()` (the rotation probe already did this).

## Ground tests

- [x] Build a pre-flight bench test: one testbench Claude can run software through to check
      that it works before a flight, with no aircraft in the air. Run it after any major
      change to code that may affect flight (control loop, flocking, heading, failsafes,
      command/telemetry path, app). Start by pulling the existing self-checks
      (`python olfati_saber.py`, `swarm_plane.py`, `heading_demostitch.py`,
      `udp_joystick_receiver.py --selftest`, `dji_pose_selftest.py`, `clip_recorder.py`, …)
      and `swarm_flocking.py --dry-run` into one command with a pass/fail result. Then add
      the rule to `CLAUDE.md`/`AGENTS.md` so agents run it.
      - 2026-11-25: built. Run it with `.\dji-bench.ps1` or `python preflight_bench.py`; it is
        documented in CLAUDE.md/AGENTS.md ("Pre-flight bench"), which also states the rule.
        - **Default tier:** 28 checks in about 70 s, no hardware. They cover static and
          cross-component checks, every self-check, new unit checks, and three simulated
          flights of the real controller and GUI against a fake `ds_wrapper`.
        - **`--dry-run` was not used:** it needs the server and still transmits. The simulated
          flights replace it.
        - **Opt-in tiers:** `-Hardware` (read-only) and `-Android` (compiles both apps).
        - **Tested:**
          - The default tier passed in full (66 s) before the two fault steps below were
            added.
          - 9 planted static faults and 4 planted flight faults were all caught.
          - `-Android` passes.
          - `-Hardware` has only been run without a server (it fails fast and clearly).
        - **Red on purpose:** the simulated flight fails on the two Software items above
          (NaN telemetry, stale telemetry after a remap) until they are fixed.
          - 2026-11-25: both fixed; the simulated flight passes.
        - **Adversarial check, 2026-11-25.** 21 realistic faults were planted one at a time
          and run through the full default tier: it caught only 4 (M03, M06, M19, M20).
          - Why the rest got through: the flight never pressed the GUI Stop button, flew only
            due north into a 60 m-wide wall with the stick barely reaching it, and never used
            a polygon obstacle; the fake's `gimbal_yaw` equalled `heading` (and so did the
            unit fixture's); the operator's config (`Slow` 1.0, `MaxAlt` 100, 6 drones)
            hides `--slow`, the ceiling and the odd-N demostitch check; the Android app was
            only checked for command keywords; the identity, rotation-probe and
            obstacle-intrusion checks covered one geometry each.
          - Fixed in the bench: building footprint + rectangle pushes with a proven closest
            approach and intrusion checked in every phase; GUI Stop; identity-unresolvable
            and footprint arm gates; the demostitch fan; point-inwards; a map edit while
            swarming; the clip pose's bearing source; the geofence's soft push; fenced-out
            neighbours; GPS loss and a frozen feed with the stick held; an RC outage;
            joystick loss mid-manoeuvre; min-sep on a non-adjacent pair; two remaps;
            rotation-check refusal; new `sitl_limits` (`--slow`, `--max-alt`); unit checks
            for every telemetry field and the fence force; static pins for the app's `VS:`
            field order, DJI binding and lockout, and the GUI buttons; the image stream on a
            private section (no WARN while Unity runs); the pass stamp now covers the files
            outside `AOS server/` the bench reads and names WARN/SKIP passes.
          - It then found three real flight bugs, fixed (Software, above): dropped drones
            were not braked, a frozen feed was never noticed, and the first Start enabled VS
            with "altitude 0" queued.
          - The faults became `bench/mutants.py` (27 mutants: the 21 plus 6 aimed at the new
            protections). Re-run on the extended bench: **27 of 27 caught**, both baselines
            clean. Full default tier: 29 checks in about 2 min.
- [ ] Run `.\dji-bench.ps1 -Hardware` with the fleet powered on the ground (elevated
      terminal, DroneSwarmServer up, no controller running); it has never met real RCs.
- [ ] Test the interface (`swarm_gui.py`)

## Stitching

- [ ] Test PLANAR stitching with the nadir scenario
- [ ] Test PLANAR stitching with the facade scenario

## Obstacle avoidance

- [ ] Test obstacle avoidance
- [ ] Tune obstacle avoidance
      - 2026-11-25, from the extended bench (6 drones, full stick into a wall): only the
        front drones feel the obstacle and the stick velocity is the same for every drone,
        so the rear drones keep closing on the stopped front ones and the formation
        compresses until the min-separation failsafe stops the swarm. That failsafe trips
        late (5 Hz telemetry: at 1.70-1.75 m for the operator's 2.0 m setting) and the brake
        carries the pair to about 1.0 m. Consider damping the stick component when a drone's
        neighbours ahead are being repelled, or raising `MinSeparation` toward the 3 m
        default. The bench accepts this stop and notes it.
      - 2026-11-26: stick shields ported from the Unity sim, on by default, not yet flown.
        - **What:** each drone's copy of the stick loses the part heading into an obstacle or
          the geofence within 10 m (`--d-shield`), and the part closing on a neighbour faster
          than a 1.5 m/s² brake could shed before 4 m (`--neighbour-gap`,
          `--neighbour-decel`). They only remove stick. Cohesion and the β force are
          unchanged. Config keys `DShield`/`NeighbourGap`/`NeighbourDecel`; 0 m turns one
          off. The sim's `OlfatiSaber.cs` and `swarm_replica.py` are the reference.
        - **Tuned on** a kinematic replica of the control loop (5 Hz fixes, 0.3 s velocity
          lag), full stick into the bench's wall, footprint and geofence with 3/6/10 drones.
          Without shields, every push ended in a min-separation stop (closest pair
          0.96–1.65 m) except 3 drones at the footprint. With them (gap 4 m): no stop,
          closest pair 3.4–4.0 m, ~2.5 m off the obstacle. Open-sky
          flight is identical. Gap 3 m held pairs at ~2.8 m, too close to the script's
          3 m min-separation default, hence 4 m.
        - **Bench:** `sitl_flight` (real controller, 6 drones) now *requires* the pushes to
          end without a stop and pairs ≥ 2.5 m. Measured 3.85 m (building) and 3.78 m
          (wall), and the front drones must stop ≥ 2.0 m off the obstacle (2.7 m measured;
          1.5 m with the obstacle shield removed). New mutants N28/N29 remove each shield;
          both caught, M20 retargeted and still caught.
        - **Still open:**
          - A drone dead behind a narrow obstacle's flat face loses its stick and nothing
            turns it sideways, so the swarm can still stall (and then hit min-separation)
            on a pillar in its path. The sim solves that with "slide round buildings"
            (`SlideRoundObstacles`); not ported.
            - 2026-11-26: compact obstacles are now avoided as the sim's S10 ellipses, not
              yet flown (`--ellipse-max-excess` 5 m, `--ellipse-cap` 1.5; config keys
              `EllipseMaxExcess`/`EllipseCap`). The curved normal leaves a drone the
              sideways stick. Replica, 6 drones, 12 seeds: an 8×8 m building and two
              bars (6×15 m across the path, 10×6 m along it) were passed intact 12/12
              as ellipses, 0/12 as footprints.
              The port matches the sim's replica to 1 µm on 205 footprints.
            - Only obstacles whose ellipse stays within 5 m of the footprint get one. Our
              merged auto-map blocks are concave: at cap 1.5 the EPFL map's ellipses would
              reach a median 22 m (worst 76 m) past the walls and close streets, so 51 of
              its 55 obstacles keep their footprints. Long walls stay flat on purpose.
            - Start is refused inside an ellipse; the GUI draws the ellipses dashed.
            - Bench: `sitl_flight` flies west past a compact building, 2 m off-centre
              (every drone must get past it), and arms inside its ellipse (refused).
              Mutants N30/N31.
            - Still stalls: a drone exactly on an obstacle's axis (no side to slide to),
              and long flat faces. For those, port the sim's slide rules.
          - Fly it: watch `v_*_stick` against `v_*_des` in `swarm_debug.csv`, and whether
            10 m of shield makes the swarm feel sluggish near buildings.
- [ ] Find out how reliable swisstopo's mapping of trees and other tall objects is (position,
      outline, height, how up to date). Decides whether it can feed automated obstacle creation.
      - 2026-11-24 research notes (see `AOS server/OBSTACLE_DATA_SOURCES.md`, "Deferred"):
        - **The surface model:** swissSURFACE3D Raster is interpolated, not a per-cell
          maximum (only 21 % of cells are within 1 cm of the highest point). The Bern tile
          was flown leaf-off in March 2023, so deciduous crowns come out thin. It is
          re-flown in a six-year cycle, and EPFL's tile is from 2025.
        - **swisstopo's vegetation 3D tiles** (`ch.swisstopo.vegetation.3d`) carry
          per-tree positions. Their `SCALE` ≈ height (r = 0.88 against DSM − DTM, median
          −0.35 m).
        - **The new 2024+ LiDAR cycle** adds power-line and pole classes, but ships as COPC
          LAZ (needs a native decoder).
        - The obstacle map is scoped to buildings only. Its LiDAR "structure" safety net
          deliberately drops rough canopy.

## Scenarios

- [ ] Test the surround scenario (no inspection task)
- [ ] Test the inspection scenario

## Fleet expansion

- [ ] Set up the additional drones
- [ ] Register the additional drones
- [ ] Test 10 drones in flight

## Flight tests with the interface

- [ ] Fly with the current interface and 6 drones
- [ ] Fly the interface with 10 drones

## Other
