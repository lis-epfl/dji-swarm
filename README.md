# LIS_Swarm

LIS_Swarm controls a swarm of DJI Mini 3 Pro drones from one Windows PC. One operator flies all
the drones with one joystick. The PC calculates a velocity command for each drone 20 times each
second. Each drone sends live video and telemetry back to the PC.

The drones fly as a flock. The flocking law is Olfati-Saber cohesion with velocity consensus,
ported from the lab's Unity VR swarm simulator (`vr_swarm_simulation`). The swarm avoids virtual
obstacles and stays inside a geofence. A browser GUI shows the drones on a map and starts and
stops the swarm.

The control is direct DJI Virtual Stick (VS) control. The active path has no waypoint
navigation. LIS_Swarm is a rewrite of the waypoint-based
[AOS (Aerial Observation System)](https://github.com/JKU-ICG/AOS) app.

> **Status (2026-11-30):** flight tests to date used up to 6 drones. Many recent changes pass
> the pre-flight bench but are not flown yet. [TODO.md](TODO.md) is the list of open work.

## Features

- **Flocking:** one joystick flies the full swarm. A dial on the joystick sets the spacing
  between the drones.
- **Heading modes**, which you can change in the GUI during the flight:
  - `manual`: the stick turns one heading that all the drones share.
  - `convexhull`: the drones on the hull of the swarm face outward (or inward).
  - `demostitch`: the cameras fan out with overlap, for image stitching.
- **Vertical plane ("wall"):** the swarm changes into a vertical wall that faces the stick
  heading.
- **Obstacles and geofence:**
  - The GUI builds an obstacle map automatically from the Swiss cadastral survey and the
    swisstopo LiDAR data.
  - You can also draw rectangles, pick real buildings on the map and draw a geofence.
  - The stick cannot push a drone into an obstacle. Drones slide around compact buildings.
- **Failsafes:** see [Safety](#safety).
- **Diagnostics:**
  - A rotation check for each drone before Start.
  - A live monitor of how each drone executes its velocity commands.
  - An RF link scan and a live link quality for each drone.
  - Flight logs for each session.
- **Video:**
  - A live feed of the frames and camera poses into the Unity image stitcher.
  - Clip recording: one 1080p MP4 for each drone, with the camera pose of each frame.
  - Clip replay into the stitcher, with no drones.
- **Pre-flight bench:** one command runs static checks, unit checks and simulated flights of
  the real controller against a fake fleet.

## How it works

```
  Joystick RC Pro (LIS_CONTROLLER app)
        │ UDP :5070
        ▼
  rcjoy bridge ── UDP :5055 ──► swarm_flocking.py ◄── UDP :5098 ── swarm_gui.py ◄── browser
                                       │  ▲   └────── UDP :5099 ──────►    (map, Start/Stop)
                         MQTT :1883    │  │ ds_wrapper
                         VS: commands  │  │ (shared memory)
                                       │  DroneSwarmServer.exe
                                       │  ▲
                                       ▼  │ RTSP :8554 (video + telemetry)
                       Fleet RC Pro (LIS_Swarm app)
                                       │ DJI Virtual Stick, 20 Hz
                                       ▼
                                 DJI Mini 3 Pro          (one RC and one drone for each member)
```

1. The joystick is a spare DJI RC Pro that is never linked to a drone. Its LIS_CONTROLLER app
   streams the sticks, dials and buttons to the PC. `rcjoy bridge` changes them into joystick
   JSON on UDP :5055.
2. `swarm_flocking.py` reads the joystick and the telemetry, and calculates the command for
   each drone. It publishes the command directly to the MQTT broker on the drone's RC.
3. Each fleet RC runs the LIS_Swarm app. The app contains the MQTT broker. It sends each
   command to its drone through DJI Virtual Stick at 20 Hz.
4. Each RC streams the video over RTSP. The telemetry travels in the same RTSP session.
   `DroneSwarmServer.exe` decodes the video and the telemetry and puts them in shared memory.
   The Python scripts read them through the `ds_wrapper` module.
5. `swarm_gui.py` receives a telemetry snapshot from the controller at 5 Hz and shows the map.
   Its Start and Stop buttons go to the controller.

`DroneSwarmServer.exe` is necessary also when the commands do not go through it. Without it, the
controller has no position, heading or altitude for the drones.

`joystick_controller.py` (one drone) sends its commands through `DroneSwarmServer.exe`. This
path is slower (about 4.5 Hz). `swarm_flocking.py` uses it only as a fallback.

## Hardware

| Item | Quantity | Note |
| --- | --- | --- |
| DJI Mini 3 Pro | one for each swarm member | |
| DJI RC Pro with the LIS_Swarm app | one for each drone | Linked to its drone |
| DJI RC Pro with the LIS_CONTROLLER app | 1 | The joystick. Never link it to a drone |
| Ethernet switch and cables | 1 | Connects all the RCs and the PC |
| Windows x64 PC | 1 | An NVIDIA GPU decodes the H.265 video (`hevc_cuvid`) |

## Software requirements

PC:

- **Python 3.7**, no other version. The wrapper is `ds_wrapper.cp37-win_amd64.pyd`.
- Python packages: `numpy opencv-python matplotlib keyboard paho-mqtt`. `pygame` is necessary
  for `joystick_test.py` only.
- Windows Terminal (`wt.exe`). The launchers open their panes in it.
- Node.js (optional). One bench check uses it to parse the GUI's script.
- To build the C++ parts: Visual Studio 2022 Community (MFC and C++/CLI), CMake, the CUDA
  Toolkit, FFmpeg 7.0.1 with NVIDIA decode, the Npcap SDK and the Paho MQTT C library. The full
  procedure is in [AOS server/README.md](AOS%20server/README.md).

Android:

- Android Studio, or Gradle 8.11.x. `lis-swarm-app/` has no Gradle wrapper script.
- DJI Mobile SDK 5.3.0. Gradle gets it.

## Repository layout

| Path | Contents |
| --- | --- |
| [`AOS server/`](AOS%20server) | The PC side: the Python controllers, the GUI, the launchers and the bench |
| `AOS server/DroneSwarmServer/` | `DroneSwarmServer.exe` (C++/MFC): video and telemetry ingest, shared memory |
| `AOS server/DroneSwarm_Wrapper/` | `ds_wrapper` (C++/pybind11): the bridge between Python and the server |
| `AOS server/gui/` | The front end of the browser GUI (Leaflet) |
| `AOS server/bench/` | The pre-flight bench: checks, simulated flights, fake `ds_wrapper` |
| `AOS server/utils/` | The shared-memory layout for the image feed |
| [`lis-swarm-app/`](lis-swarm-app) | The Android app on each fleet RC (`com.lisswarm`) |
| [`rc-joystick/`](rc-joystick) | The joystick RC: Android app (`com.liscontroller`) and PC bridge (`rcjoy`) |
| [`CLAUDE.md`](CLAUDE.md) | The full developer reference: protocols, design decisions and gotchas |
| [`AGENTS.md`](AGENTS.md) | The same reference, for other coding agents |
| [`TODO.md`](TODO.md), [`TODO_NOTES.md`](TODO_NOTES.md) | The open work, and the notes for each item |

The main Python files in `AOS server/`:

| File | Function |
| --- | --- |
| `swarm_flocking.py` | The multi-drone flocking controller |
| `joystick_controller.py` | The single-drone joystick controller |
| `swarm_gui.py` | The browser GUI server (map, controls, obstacle editor) |
| `swarm_law.py`, `olfati_saber.py`, `swarm_slide.py` | The flocking law, obstacle avoidance and the slide around buildings |
| `heading_convexhull.py`, `heading_demostitch.py` | The heading modes |
| `swarm_plane.py` | The vertical-plane ("wall") mode |
| `mqtt_command_sender.py` | The direct MQTT command path and the link diagnostics |
| `automap.py`, `auto_obstacles.py`, `swiss_geodata.py`, `building_footprint.py` | The automatic obstacle map and the building lookup |
| `shapes_sync.py` | Reads and writes `shapes.json` (obstacles and geofence) |
| `clip_recorder.py`, `clip_replay.py`, `clip_scene_plane.py` | Clip recording, replay and the scene plane for stitching |
| `image_stream_feed.py`, `dji_camera_pose.py` | The live feed into the Unity stitcher, and the camera pose |
| `preflight_bench.py` | The pre-flight bench |

## Build

The C++ binaries, `DroneSwarmServer.exe` and `ds_wrapper.cp37-win_amd64.pyd`, are not in git.
Build them as [AOS server/README.md](AOS%20server/README.md) tells you. Put the two files
together in `AOS server/`.

To build the LIS_Swarm app and install it on a connected RC:

```powershell
cd lis-swarm-app
gradle :app:assembleDebug
gradle :app:installDebug
```

To build the LIS_CONTROLLER app, use the procedure in
[rc-joystick/README.md](rc-joystick/README.md). Then run
`rc-joystick\android\enable-gamepad.ps1` one time, on the joystick RC only. Never run it on a
fleet RC.

## Run a flight session

The operator starts everything with the PowerShell launchers in `AOS server/`:

| Launcher | Starts |
| --- | --- |
| `.\dji-flocking.ps1` | `swarm_flocking.py`, the joystick bridge and the GUI (the swarm) |
| `.\dji-joystick.ps1` | `joystick_controller.py`, the joystick bridge and the GUI (one drone) |
| `.\dji-gui.ps1` | The GUI only |
| `.\dji-bench.ps1` | The pre-flight bench |

If PowerShell blocks a script, run this command one time:

```powershell
Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
```

### Before the field day

1. Run `.\dji-bench.ps1` in `AOS server/`. It must print `BENCH PASSED`.
2. Run `.\dji-gui.ps1` with an internet connection.
3. Draw the geofence, or move the map over the site at zoom 17 or more.
4. Wait for *Data ready* in the Obstacles panel. The GUI keeps the data in `geodata_cache/`.
5. Optional: push **Build obstacle map**, check the draft, then push **Confirm**.

In the field, the GUI can then run with `-Offline`.

### In the field

Set up the RCs:

1. Connect all the RCs and the PC to the Ethernet switch.
2. On each fleet RC, force-stop DJI Fly (Settings → Apps → DJI Fly → Force stop).
3. Open the LIS_Swarm app. When the video shows, push **Start RTSP**.
4. On the joystick RC, force-stop DJI Fly. Open LIS_CONTROLLER.
5. Move a stick in a circle. The screen must show **GAMEPAD FAST**. If it shows SLOW, reboot
   the RC.

DJI Fly holds the link to the drone. If it runs, the apps cannot connect.

Start the PC side:

1. Start `AOS server\DroneSwarmServer.exe` as Administrator.
2. For each drone, enter the IP address of its RC in a drone slot. Then click **Connect**.
3. Optional, with the drones on the ground: run `.\dji-bench.ps1 -Hardware` in an elevated
   terminal.
4. Open an elevated PowerShell in `AOS server/`.
5. Run `.\dji-flocking.ps1`. It reads its settings from `flocking.config.psd1`.
6. Read the controller pane. It shows the identity probe and the RF link scan for each drone.

Fly:

1. Put all the drones on one flat area. Each drone measures its altitude from its own takeoff
   point.
2. Take off each drone with its own RC. Fly it to its start position. Do this one drone at a
   time.
3. Keep each pair of drones more than `MinSeparation` + 5 m apart. The rotation check refuses
   closer drones.
4. In the GUI, push **Rotation check**. Each drone in turn flies a short distance north, then
   east.
5. Make sure that each drone shows OK. Do not start the swarm with a drone that shows a
   different result.
6. Push **Start** in the GUI. Fly the swarm with the joystick.
7. Push **Stop** in the GUI to stop the swarm. The drones brake and Virtual Stick goes off.
8. Land each drone with its own RC.

For one drone, use `.\dji-joystick.ps1` in place of `.\dji-flocking.ps1`. Its GUI Start and Stop
also enable and disable Virtual Stick.

### Joystick controls (swarm, Mode 2)

| Control | Function |
| --- | --- |
| Right stick | Flies the swarm forward, back, left and right |
| Left stick, up and down | Climb and descent |
| Left stick, left and right | Turns the heading |
| Right dial | The spacing between the drones. It keeps its value when you release it |
| C2 | Puts the spacing back to its start value |

The joystick does not start or stop the swarm. Only the GUI does that. The gimbal pitch is a
slider in the GUI.

### Settings

`dji-flocking.ps1` reads its default settings from
[`AOS server/flocking.config.psd1`](AOS%20server/flocking.config.psd1). Each setting has a
comment that tells what it does. A launcher parameter overrides the file for one run:

```powershell
.\dji-flocking.ps1 -Drones 3 -Slow 0.3
```

The order of precedence is: launcher defaults, then `flocking.config.psd1`, then the launcher
parameters. `python swarm_flocking.py` does not read the config file.

Some settings are live in the GUI: the heading mode, the stitch offset, the gimbal, the
vertical plane, the obstacles and the geofence. The config only gives their start values.

## Safety

The controller stops or brakes the swarm in these conditions:

| Condition | Result |
| --- | --- |
| Two drones closer than `MinSeparation` (3D) | The swarm stops: zero velocity, brake, Virtual Stick off |
| A drone outside the geofence | That drone brakes, Virtual Stick goes off for it, and it leaves the flock until the next Stop and Start |
| No joystick data | Neutral sticks for about 3.5 s, then the swarm stops |
| No GPS fix, or telemetry frozen for 1.5 s | That drone brakes until its telemetry is good again |
| **Disable VS** pushed on a fleet RC | The PC cannot move that drone until **Enable VS** is pushed on the RC |

**Start** is refused in these conditions. The GUI shows the reason.

- There is no joystick data.
- The obstacle map in the GUI and in the controller are not the same, or `shapes.json` is
  corrupt.
- A drone is inside an obstacle.
- The identity probe cannot match each command channel to its drone.
- An obstacle map draft is open.

`--dry-run` is not a desk test. It still sends `VS:` commands and `ENABLE_VS` to the drones.
Use the pre-flight bench as the desk test.

## Pre-flight bench

Run the bench after each change that can affect flight:

```powershell
cd "AOS server"
.\dji-bench.ps1
```

The default tier takes about 3.5 min. It needs no hardware, no Administrator rights and no
network. It must print `BENCH PASSED`. It checks:

- the Python files, the launchers and `flocking.config.psd1`;
- the command strings against the Android app's parser;
- the GUI's routes and actions;
- the self-check of each module;
- the flocking law in closed loop, with the measured delays of the fleet;
- four simulated flights of the real controller against a fake fleet.

Other tiers:

| Command | Function |
| --- | --- |
| `.\dji-bench.ps1 -Hardware` | Read-only checks of the real fleet. The drones must be on the ground. Run it elevated, with no controller running |
| `.\dji-bench.ps1 -Android` | Builds both Android apps with Gradle |
| `python bench\mutants.py` | Puts 49 known faults into a scratch copy, one at a time. The bench must catch each one (about 2 h) |

## Recording and stitching

- Push **Record clip** in the GUI to record a clip. The clip goes into `AOS server/recordings/`.
- `python clip_replay.py --list` shows the recorded clips.
- `python clip_replay.py --clip <label> --loop` replays a clip into the Unity stitcher. It needs
  no drones and no `DroneSwarmServer.exe`.
- Do not run `clip_replay.py` and a live controller at the same time.

The scene plane, the camera pose and the stitcher settings are in [CLAUDE.md](CLAUDE.md).

## Important rules

- Use Python 3.7 only. Run the Python scripts from `AOS server/`.
- `DroneSwarmServer.exe` runs as Administrator. Run each script that uses `ds_wrapper` from an
  elevated terminal. The GUI and the joystick bridge do not need this.
- The launchers are the real entry points. When you change a script's CLI flags, change the
  launcher and `flocking.config.psd1` in the same change.
- Do not change the coordinate frame or the axis mapping in the Android app. The `VS:` pitch is
  north velocity and the roll is east velocity, in the world frame.
- AirLink settings stay on the drones and the RCs. An empty AirLink setting does not reset them.
- Never run `image_stream.py` with a live controller. It slows the controller's loops.

[CLAUDE.md](CLAUDE.md) gives the reason for each rule, and many more.

## More documentation

| Document | Subject |
| --- | --- |
| [CLAUDE.md](CLAUDE.md) | The full developer reference: data flow, protocols, gotchas, bench |
| [AOS server/README.md](AOS%20server/README.md) | Build the C++ server and wrapper |
| [AOS server/OBSTACLE_DATA_SOURCES.md](AOS%20server/OBSTACLE_DATA_SOURCES.md) | The data sources for the obstacle map, and why |
| [rc-joystick/README.md](rc-joystick/README.md) | The joystick RC: setup, status, test procedure |
| [rc-joystick/PROTOCOL.md](rc-joystick/PROTOCOL.md) | The wire protocol between the joystick RC and the PC |
| [rc-joystick/android/DEBUGGING.md](rc-joystick/android/DEBUGGING.md) | Crash and debug procedure for LIS_CONTROLLER |
| [TODO.md](TODO.md) | The open work |

## History

This repository started on 2026-06-24 as one repository for the PC side and the Android app.
The earlier history of `lis-swarm-app/` is in
[lis-epfl/lis-swarm-app](https://github.com/lis-epfl/lis-swarm-app). The code in
`lis-swarm-app/.../at/jku/icg/aos_dji_sdkv5/` comes from the AOS app without changes.
