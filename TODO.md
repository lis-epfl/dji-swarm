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
- [ ] Run `.\dji-bench.ps1 -Hardware` with the fleet powered on the ground (elevated
      terminal, DroneSwarmServer up, no controller running); it has never met real RCs.
- [ ] Test the interface (`swarm_gui.py`)

## Stitching

- [ ] Test PLANAR stitching with the nadir scenario
- [ ] Test PLANAR stitching with the facade scenario

## Obstacle avoidance

- [ ] Test obstacle avoidance
- [ ] Tune obstacle avoidance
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
