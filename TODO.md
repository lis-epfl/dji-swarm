# TODO

The project's task list, for the operator and for agents. Tick a box when a task is done
(`- [x]`), and add a dated note under it if the outcome is worth keeping (what was tested,
what failed, which commit). New tasks go in the section they fit, or under **Other**.

Agents: read this before starting work, and update it in the same change that completes or
advances a task. Don't delete finished items; tick them.

## Software

- [ ] Automate obstacle creation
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
