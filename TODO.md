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
      - 2026-11-26: the sim's docs, code and git history were compared with this repo
        (twice, the second time by an independent pass). Twelve sim changes were not here.
        Eight are now ported, none flown. Three wait for a decision (below). One (the sim's
        gain values) does not carry over as numbers.
      - **Ported, not yet flown** (each is off at 0; config keys in `flocking.config.psd1`):
        - **Obstacle force fixes** (`olfati_saber.py`). The fade-in of the force is the
          sim's unsquared one, always: the old squared one left the outer part of the field
          almost dead (0.07 m/s at 4 m, now 0.55; 1.84 m/s at 2.5 m, now 3.14; the same
          below 1 m). The force has its own damping gain (`C2Beta`, no longer `c_vm`) and
          an optional smooth ceiling (`MaxObs`).
        - **Close-range damper** (`CDamp`, `DDamp`): opposes the closing speed of two
          drones nearer than `DDamp`, equally on both.
        - **Hollow swarm core** (`CCore`, its gain): a virtual obstacle on the swarm's
          centroid pushes every drone onto the convex hull.
        - **Slide round buildings** (`SlideHeadOn`, new `swarm_slide.py`): only for
          obstacles avoided as ellipses. Footprints, rectangles and the geofence keep the
          plain shield, because the sim's S8 study lost 7x more drones sliding along flat
          faces. This is the "drone exactly on an obstacle's axis" case under Obstacle
          avoidance.
        - **Wall at the altitude limits** (`swarm_plane.py`): a climb stick held at
          `MaxAlt` used to flatten a vertical-plane wall against the ceiling (spread 9.16 m
          to 0.00 m). The wall now moves with the stick only as far as its top or bottom
          drone has room. Fixed at the floor too, which the sim leaves unfixed.
        - **A lone drone in `convexhull` heading** gets the yaw stick after 1 s alone in
          the flock (`LONE_HULL_AFTER_S`). It turns its nose to the command frame. The sim
          snaps the pilot's frame to the drone instead; here that would turn the direction
          a held stick is flying.
        - **Yaw stick**: 40 deg/s at full stick with expo 0.5 (half stick = 31 %), in both
          controllers and in every heading mode. The sim keeps its plane mode at 60 deg/s
          linear; here the clamp is 40 deg/s anyway, so full stick is unchanged.
        - **Look-direction gap fill** (`LookGapShift`, `heading_convexhull.py`): the two
          hull drones either side of the command frame's forward direction turn toward it.
          Off with the gimbal at or below -60 deg.
      - **The sum of a drone's command terms moved** from `swarm_flocking.run()` to the new
        `swarm_law.py`, so the closed-loop replica (`bench/law_replica.py`) flies the same
        code as the controller. With every new term off it gives the old sum exactly.
      - **The damping gains are not the sim's.** The sim reads velocity with no delay. Here
        a command shows in telemetry about 0.56 s after the control tick, then lags 0.25 s
        (15 flights, 59 drone-flights, 2026-07-05 to 08-14). A drone damping its own
        velocity goes unstable at a gain of about 1.4, and a pair at about 0.7. The sim
        flies 1.6 and 2.0.
      - **Defaults, chosen on `bench/law_replica.py`** (the real `swarm_law` in closed loop
        on a fleet model with the measured delay; 3, 6 and 10 drones; most cells 2-4 seeds,
        buildings 12):

        | Setting | Default | Sim | Why |
        | --- | --- | --- | --- |
        | `C2Beta` | 0.5 | 1.6 | By itself it first oscillates at 1.5-2.0. It cuts the swing of a drone pulled at a wall by 5 neighbours from 1.4 m to 0.2 m. |
        | `MaxObs` | 0 (none) | 4.57 | The smooth form lowers the push everywhere (6.2 to 4.3 m/s at 6). |
        | `CDamp` / `DDamp` | 0.4 / 8 m | 2.0 / 3 m | Within 3 m it does nothing. At 8 m the closest pair in a wall push rises 3.1 to 3.4 m (6 drones). The lattice first oscillates at 1.2. |
        | `CCore` | 0 (off) | 1.5 | Stable, and it puts all 10 drones on the hull (8.5 without). But drones on one ring stand 14 % closer. Try 1.5 for convexhull at 8 m spacing or more. |
        | `SlideHeadOn` | 0.8 | 0.8 | See below. |
        | `LookGapShift` | 15 deg | 15 deg | Not a stability question. |

        - **The slide has a measured cost.** In the replica the plain shield already got
          every drone round a compact building, on its axis too, because hover wander
          breaks the tie. Over 72 passes (6 drones, 8 m spacing) the slide saved 0.4 to
          2.3 s a building and brought the worst pair from 2.4 m to 1.0 m; with the
          damper at 0.4 / 8 m, to 1.8 m. Passes that would trip a 3.0 m min-separation:
          11 without the slide, 29 with it, 13 with it and the damper. Set `SlideHeadOn`
          to 0 if that trade is not wanted.
        - The core's numbers were measured before its fade was widened to `d_shield` and
          its ceiling lowered to 0.75 m/s; both make it gentler.
        - **Not modelled by the replica:** altitude and the wall, yaw, wind beyond hover
          wander, GPS bias, outages, `--slow`.
      - **Bench** (2026-11-27). Full default tier on the final files:
        `32 PASS, 0 WARN, 0 SKIP, 0 FAIL`, `BENCH PASSED` (about 3.5 min; `sitl_flight`
        is now 200 s of its 300 s limit).
        - New steps in the simulated flights: west dead on the compact building's axis, a
          drone alone in hull mode, the gap fill, flock membership with a fenced-out
          drone, the wall held against the ceiling (`sitl_limits`), and the law's terms in
          `swarm_debug.csv`. New unit checks for the yaw stick's curve. New default-tier
          check `law_replica`.
        - `bench/mutants.py` has 45 planted faults (14 new, N32-N45; 7 old ones moved to
          `swarm_law.py`). **45 of 45 caught** on 2026-11-26. A full run is now about 2 h.
          A sample of nine was run again on 2026-11-27 with `-v`: each was caught by the
          assertion made for it.
        - The `swarm_law.py` self-check had no scene with a non-zero obstacle force. It
          now has scenes beside the rectangle, the ellipse and the fence, and catches a
          dropped or flipped obstacle term and a dropped fence by itself.
        - N28 (obstacle stick shield removed) was missed at first: with the obstacle
          damping the drones stop more than 2.0 m out without the shield. The flight now
          checks the logged stick (the front drone keeps 16 %; the limit is 50 %).
        - The flight also passed with `-CCore 1.5`, and with every ported term off
          (`bench/sitl_scenarios.py flight --launcher-args=...`).
        - Not covered: flock membership with the slide off and the core on (the scenario
          gives a WARN in that configuration).
      - **Found by the simulated flight, to decide:** a drone that becomes alone in
        `convexhull` heading first turns its nose onto the command frame. Turns of 79 and
        84 deg at the 40 deg/s clamp were measured, with no stick input. The other choice
        is the sim's: snap the frame to the drone, which turns the direction of a held
        stick instead.
      - **Also seen there:** in the simulated flight a drone dead on a compact building's
        axis got past without the slide (cohesion and the obstacle force move it off the
        axis in seconds). This agrees with the replica. The slide's benefit is time, not a
        stall that it prevents.
      - **DECIDE: should these three be added?** They are in the sim's flown scene. None is
        ported.
        - **Adaptive spread** (sim S7/S9): one swarm-wide number scales the spacing, 0.85
          among buildings and 1 when a building is on the stick's line 40 m ahead or on
          open ground, with a 3 s filter. The sim gained about 8 % speed in streets. It
          would scale the operator's spread knob (the sim ignores its dial while it is
          on). Large change; its value on a campus is unclear. A held spread of 1.8 flew
          like it in the sim.
        - **Wrap Hold** (sim S11): keeps the full spread while a building's centre is
          inside the formation. Only meaningful with the adaptive spread.
        - **Route stragglers** (sim S7): turns a drone's pull toward neighbours hidden
          behind a building round that building. Off in every sim scene, and S7 measured
          more losses with it and the slide on. Recommendation: do not add.
      - **Not ported, and why:** the sim's gain values (`a` 0.8, `b` 2.6, `c_obs` 14,
        `d_obs` 3.5 m, `d_shield` 16 m, `r0_coh` 30). They are tuned for the sim's city and
        a loop that adds forces as accelerations with no delay.
      - **Other differences the comparison found, not changed:**
        - The sim limits the stick vector to magnitude 1. Here each axis is scaled, so a
          diagonal stick asks for 4.24 m/s.
        - The sim low-passes the summed swarm term (`SwarmAccelFilterCoefficient` 0.3).
        - The sim drops a drone that the hull closes over from the boundary in about
          0.24 s. Here the fixed 0.5 s timer applies (`heading_convexhull.py`).
        - Cohesion's `c` is 0 here and 0.258 in the sim, so a pair settles at
          d_ref + 2.58 m here (already noted in `d_ref_from_ax`).
- [x] `joystick_controller.py` enables virtual stick on the first joystick packet. Found
      2026-11-26 by the comparison with the sim; confirmed in the code, not on hardware.
      - Since 2026-07-06 `readController.py` sends `s1` as a latched toggle that is +1 or -1
        and starts at +1. The single-drone controller starts with `last_s1 = 0` and reads
        `s1 == 1` as a rising edge, so `.\dji-joystick.ps1` sends `ENABLE_VS` with no
        operator action. After that `s1` is never 0, so the stick cannot disable VS.
      - `swarm_flocking.py` is not affected (its switches are unwired).
      - The bench misses it: its fake joystick steps `s1` 0, 1, 0, which no real source sends.
      - Decide how the single-drone path should arm, then fix it and make the bench's fake
        joystick send what `readController.py` sends.
      - 2026-11-30: fixed, not yet flown. Decision (operator): no switch arming; the GUI's
        Start/Stop arm the single drone, as for the swarm.
        - `joystick_controller.py`: `s1` does nothing. `GuiArmListener` takes the GUI's
          `start`/`stop`/`toggle` on UDP :5098 (`--cmd-host`/`--cmd-port`). Start is refused
          without a fresh joystick packet (`meta.start_refused`, the GUI's chip and toast),
          and seeds the altitude command before `ENABLE_VS`. The feed publishes
          `meta.swarming` and `meta.joystick`, so the GUI's buttons and NO JOYSTICK chip work.
        - `dji-joystick.ps1` now opens the GUI pane too (`-HttpPort`).
        - Bench: the fake joystick sends `s1` +1 at start, then +-1. `sitl_joystick` checks
          Start refused with no joystick, that `s1` never arms, GUI Start (altitude 6 m kept),
          Stop and toggle. Mutants N46 (s1 arms again) and N47 (no joystick gate): both
          caught. Checked by hand: the real `swarm_gui.py`'s Start/Stop/toggle reach the
          listener. Full default tier on 2026-11-30: `32 PASS, 0 WARN, 0 SKIP, 0 FAIL in 201 s`, `BENCH PASSED`.
- [ ] `s2` is a float gimbal dial since 2026-07-06, and `joystick_controller.py` still reads
      it as an integer LAND switch (`int(s2) == 1`). LAND is unreachable in normal use, and
      fires if the dial ever reports exactly 1.0 (the rcjoy bridge clamps to 0.999 for this
      reason; `readController.py` had no clamp). Decide what `s2` should do here.
      - 2026-11-30, decision (operator): remove LAND from `s2` and land from the GUI, but
        NOT yet. Automatic landing needs more thought, and should be designed together with
        the automated takeoff and the initial positioning (see "Create synchronised
        takeoff"). Until then `s2` stays a LAND edge.
- [x] `response_monitor.py` divides each GPS displacement by the interval between ARRIVALS
      at the PC. The aircraft samples every 0.200 s but arrivals jitter (p5 0.08 s, p95
      0.31 s), which gives its velocity a +19 % bias and 65 % scatter. Dividing by 0.2 s
      gives 3-7 %. It affects the GUI's live rotation/gain read-out, not control.
      Found 2026-11-26 from the flight logs.
      - 2026-11-30: fixed. `sample_span(dt)` rounds the arrival interval to whole 0.2 s
        periods, with the step to two periods at 0.35 s (a late sample is much more common
        than a lost one; rounding at 0.30 s read the gain 5 % low under jitter). On all 88
        flight logs (8,000 one-second fits of healthy drones): median gain 1.11 -> 0.95,
        IQR 0.30 -> 0.21. The self-check now flies with arrival jitter.
- [x] `clip_replay.py --check-unity` and `unity_stitch_meta.py` are behind the sim: its DJI
      scene uses a third blend mode (Multiband = 2) since 2026-11-13 and wants the plane
      sweep on, so the check reports a mismatch against the committed scene. Replay only.
      - 2026-11-30: fixed, not yet tried against a running scene. The check knows Multiband
        and expects what `DJIScene.unity` has: Multiband, `planarPlaneSweep` and
        `planarPoseRefine` on (the sim: "turn both estimators on for real drones"). The
        "turn the sweep off" note now shows only while the standoff is typed by hand.
- [ ] Python 3.7.9 on this PC fails at random under load (about 1 % of runs of a
      self-check: an access violation, `SystemError: unknown opcode`, or an impossible
      `TypeError`; each run passes when repeated; Python 3.10 showed none in 250 runs).
      The sim repo documents an i9-13900K instability (`docs/cpu_instability_13900k.md`).
      The flight controller runs on this interpreter. Find the cause before a long flight
      session. Found 2026-11-26.
      - 2026-11-30: Python 3.10 crashes too. A pure-Python log evaluation (csv + arithmetic)
        crashed 7 times in about 183 runs with Python 3.10 (`Windows fatal exception:
        access violation` on a plain Python line, seen with `faulthandler`), and once
        with Python 3.7 ("unknown opcode"). An interpreter bug does not explain that; the CPU instability is more
        likely.
- [ ] `joystick_controller.py` has no joystick watchdog. If the joystick feed stops while
      VS is on, the loop skips its ticks and the send thread repeats the last velocity and
      yaw rate. `swarm_flocking.py` flies neutral sticks, then stops
      (`udp_joystick_receiver.JoystickWatchdog`). Use the same policy here, and add a
      joystick-loss step to `sitl_joystick`. Found 2026-11-30, in the code.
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
          - 2026-11-26: 45 mutants after the port from the sim (Software, "Update the
            flocking algorithm"), all caught; 32 checks in about 3.5 min. The scratch copy
            now includes untracked files, and `-v` lists the assertions that caught each.
- [ ] Run `.\dji-bench.ps1 -Hardware` with the fleet powered on the ground (elevated
      terminal, DroneSwarmServer up, no controller running); it has never met real RCs.
- [ ] Test the interface (`swarm_gui.py`)
- [ ] Test the RC Pro joystick with the swarm software before its first flight. Since
      2026-11-30 it is the only joystick: both launchers start `rcjoy bridge` and the Taranis
      (`readController.py`) is retired. Do part C of "Testing with the swarm software" in
      `rc-joystick/README.md` (arm gate, `JOYSTICK_LOST`, `JOYSTICK_LOST_STOP`), then one
      launch through `.\dji-flocking.ps1` with the drones on the ground. Before every
      session, check that LIS_CONTROLLER reads GAMEPAD FAST.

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
              - 2026-11-26: the slide is ported for ellipse obstacles (`swarm_slide.py`,
                `SlideHeadOn` 0.8), not yet flown. It covers the drone on the axis. Long
                flat faces still stop a drone flown square at them, on purpose (see
                Software, "Update the flocking algorithm").
          - Fly it: watch `v_*_stick` against `v_*_des` in `swarm_debug.csv`, and whether
            10 m of shield makes the swarm feel sluggish near buildings.
      - 2026-11-26: **the loop at a wall has little stability margin with the real delay.**
        Found on `bench/law_replica.py` (the measured 0.40 s dead time + 0.25 s lag; the
        replica used on 2026-11-25 had 0.3 s of lag only, so its numbers above are
        optimistic). Not fixed: these are tuning decisions.
        - **Open sky is stable**: no lattice oscillation at any size or spacing, and none
          at 3 times the loop gain.
        - **Full stick into a wall, 8 m spacing, 30 s:**

          | Case | Off the wall | Closest pair | Swing in the last 10 s |
          | --- | --- | --- | --- |
          | 6 drones | 2.9 m | 3.2 m | 0.6 m, dies out |
          | 6 drones, slow end of the model | 2.7 m | 3.0 m | 0.85-1.2 m |
          | 10 drones | 2.3 m | 2.8 m | 1.4 m |
          | 10 drones, slow end of the model | 1.7-1.9 m | 1.25-1.5 m | 2.4-3.1 m, sustained |

          The gain margin of the held row is about 1.5 with 6 drones and under 1.25 with
          10. None of the ported terms fixes it (with them: 10 drones, slow end, closest
          pair 1.4 to 2.9 m, still swinging 1.3-1.65 m).
        - **A retune that gives 6 drones a factor of two:** `-DShield 20 -DObs 8 -R0Obs 9`.
          Ten drones reach about 1.5 with it. Its cost: the front row stands 5.4 m off a
          wall instead of 3.6 m, and a pass round an 8 x 8 m building loses 8 s instead
          of 4 s. Checked at 8 m spacing only.
        - **Tight spacing does not work near obstacles:** at 4 m spacing the closest pair
          in a wall push is 2.2 m with 6 drones and 0.7-1.6 m with 10.
        - **Cohesion can pull a drone through a wall.** `R0` 150 makes every drone a
          neighbour of every other. One drone against 5 on the far side of a 3 m wall stops
          1.2-1.4 m off it; against 9, it goes through (always at 4 m spacing, 2-4 of 4
          runs at 8 m). The pull of nine neighbours (0.6-0.7 m/s each) exceeds the 6.2 m/s
          push. The sim's answer was a shorter cohesion range and a stiffer, capped field
          (its S6 gains), which do not carry over as numbers. Decide before flying 10
          drones among buildings.
        - **Min-separation reads short in cruise.** Telemetry samples of two drones are
          not simultaneous, so at 3 m/s a pair along the track read 2.78 m when it was
          4.02 m apart. Ten drones tripped the 3.0 m setting at 5-7 m spacing with true
          distances of 3.1-4.3 m.
        - **The dampers are blind below about 0.2 m/s of closing**, because telemetry
          `vx`/`vy` is truncated to 0.1 m/s. That is the speed of the squeeze at a wall.
          A range rate from successive positions would not have this dead band.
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
