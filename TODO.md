# TODO

Details for each item: [TODO_NOTES.md](TODO_NOTES.md). Finished items move to **Done**.

## Software

- [ ] Automate obstacle creation (built; test in GUI, then fly)
- [ ] Height-aware obstacle avoidance (after the obstacle map has flown)
- [ ] Check automated motor start
- [ ] Automated takeoff: all drones at once to a start formation, no collisions
- [ ] Automated landing: all drones at once, the reverse of takeoff
- [ ] Update the flocking algorithm to match `vr_swarm_simulation` (ported, not flown)
- [ ] Decide the lone-drone heading in `convexhull`
- [ ] Decide on adaptive spread, Wrap Hold and route stragglers
- [ ] Remove LAND from `s2` (with automated landing)
- [ ] Find the cause of random Python crashes (CPU suspected)
- [ ] Add a joystick watchdog to `joystick_controller.py`

## Ground tests

- [ ] Run `.\dji-bench.ps1 -Hardware` with the drones on the ground
- [ ] Test the interface (`swarm_gui.py`)
- [ ] Test the RC Pro joystick with the swarm software

## Stitching

- [ ] Test PLANAR stitching with the nadir scenario
- [ ] Test PLANAR stitching with the facade scenario

## Obstacle avoidance

- [ ] Test obstacle avoidance
- [ ] Tune obstacle avoidance (little margin at walls; decide before 10 drones)
- [ ] Check how reliable swisstopo's tree and tall-object data is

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

## Purchases

- [ ] More batteries
- [ ] More battery chargers
- [ ] USB-C chargers and cables
- [ ] Ethernet cables

## Other

## Done

- [x] Single-drone VS armed from the GUI, not `s1` (not flown)
- [x] Fix the velocity bias in `response_monitor.py`
- [x] Update `clip_replay.py --check-unity` for Multiband
- [x] Reject non-finite telemetry (not flown)
- [x] Clear stale telemetry on an identity remap (not flown)
- [x] Brake a drone that drops out of the swarm (not flown)
- [x] Detect a frozen telemetry feed (not flown)
- [x] Seed every drone's altitude before ENABLE_VS on Start (not flown)
- [x] Build a pre-flight bench test
