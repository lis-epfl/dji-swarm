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

## Ground tests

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
