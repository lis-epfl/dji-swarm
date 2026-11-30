"""
LIS_Swarm PC Joystick Controller
=================================
Uses the existing ds_wrapper (DroneSwarmServer shared memory bridge) to send
virtual stick commands to drones and receive image + telemetry data back.

The data path is:
  Python -> ds_wrapper.sendWayPointData() -> SharedMem -> DroneSwarmServer.exe
    -> MQTT -> Android App (SwarmActivity) -> DJI Virtual Stick API

Telemetry comes back via:
  Android App -> native setTelemetryData() -> RTSP/SharedMem -> DroneSwarmServer.exe
    -> SharedMem -> ds_wrapper.getImageAndTelemetryData()

Usage:
    python joystick_controller.py              # UDP joystick mode (default);
                                               # VS on/off = the GUI's Start/Stop
    python joystick_controller.py --slow       # slow test mode (30% speed)
    python joystick_controller.py --slow 0.5   # slow test mode at 50% speed
    python joystick_controller.py --cli        # fallback keyboard CLI

Joystick input comes from the RC Pro bridge (`rcjoy bridge --profile joystick`,
readController.py's JSON) over UDP :5055 (see udp_joystick_receiver.py). In UDP mode VS is enabled and
disabled ONLY by the browser GUI's Start/Stop buttons (swarm_gui.py forwards
them on UDP :5098, as for swarm_flocking.py); see GuiArmListener. The drone-side VS timer in SwarmActivity runs yaw in
angular-velocity (rate) mode and altitude in absolute-position mode; the UDP
loop keeps an absolute target heading (for the heading-hold) but emits a yaw
RATE, and integrates the vertical-rate stick into an absolute altitude target.

Commands sent via sendWayPointData():
    "VS:pitch:roll:yaw:throttle:gimbal_pitch:gimbal_yaw"
        pitch/roll = world N/E velocity m/s, yaw = yaw RATE deg/s,
        throttle = absolute altitude m, gimbal angles = absolute deg.
    "ENABLE_VS"  - Enable virtual stick mode
    "DISABLE_VS" - Disable virtual stick mode
    "TAKEOFF"    - Auto takeoff
    "LAND"       - Auto land

Telemetry format (from getImageAndTelemetryData, after image bytes):
    lat:lon:alt:heading:gimbal_pitch:gimbal_roll:gimbal_yaw:sat_count:
    drone_pitch:drone_roll:drone_yaw:vx:vy:vz:waypoint_done:value_check:vs_on_off
"""

import argparse
import json
import math
import queue
import socket
import time
import threading
from collections import deque
import ds_wrapper as w

from udp_joystick_receiver import JoystickReceiver
from flight_logger import FlightLogger
from swarm_telemetry_feed import (
    TelemetryFeedPublisher,
    DEFAULT_GUI_HOST,
    DEFAULT_GUI_PORT,
)


# The GUI's command channel (swarm_gui.py --cmd-port forwards Start/Stop here).
# The same port as swarm_flocking.py's, because the GUI has one target: only one
# of the two controllers runs at a time.
DEFAULT_CMD_HOST = "127.0.0.1"
DEFAULT_CMD_PORT = 5098

# Image data is 1920*1080*1.5 = 3,110,400 bytes (YUV), telemetry starts at offset 3,110,408
TELEMETRY_OFFSET = 3110408

# === UDP joystick mapping ===
# linear.x, linear.y, linear.z are unit-scaled stick deflections in [-1, 1]
# (apart from linear.z which is quadratic-scaled in readController.py).
# angular.x is centered around 1.0 with ±0.4 swing (see readController.py),
# i.e. it ranges roughly [0.6, 1.4] — used here for gimbal pitch.
# angular.z is a yaw-rate stick in [-1, 1].
MAX_PITCH_MPS    = 3.0     # forward velocity at full stick (m/s)
MAX_ROLL_MPS     = 3.0     # right velocity at full stick (m/s)
# Yaw stick: 40 deg/s at full stick (was 60), shaped by YAW_STICK_EXPO. Ported
# from the Unity sim (bodyYawRate / bodyYawExpo, 2026-11-04: the controller
# turned too fast). 40 is MAX_YAW_RATE_DEG_S, so full stick asks for exactly
# what the clamp lets through; the old 60 only pinned the target against its
# lead clamp. See yaw_stick_rate().
YAW_RATE_DEG_S   = 40.0    # yaw rate at full angular.z (deg/s) — stick feed-forward
# RC-style expo on the yaw stick: (1 - e)*x + e*x^3. It keeps 0 and +-1 fixed,
# so only partial stick feels it: at 0.5, half stick turns at 31% of the full
# rate. 0 = linear (the old response).
YAW_STICK_EXPO   = 0.5
VERT_RATE_MPS    = 2.0     # climb/descent rate at full linear.z (m/s) — integrated
MAX_ALT_M        = 30.0    # cap on the integrated altitude target
INITIAL_ALT_M    = 4.0     # seed altitude when VS mode starts (drones never target 0 m)
MIN_ALT_M        = 1.0     # floor for the integrated altitude target in VS mode
GIMBAL_PITCH_MIN = -90.0
GIMBAL_PITCH_MAX = 30.0
JOYSTICK_DEADZONE = 0.05

# EMA smoothing factor for direct-stick channels (pitch, roll, gimbal pitch).
# 0.0 = frozen, 1.0 = raw stick (no smoothing). At the ~50 Hz UDP loop rate,
# alpha=0.25 gives a time-constant of ~60 ms — kills jitter without feeling laggy.
STICK_SMOOTHING_ALPHA = 0.25

# Yaw heading-hold controller. The DJI VS yaw channel is now angular-velocity
# (rate) mode — see SwarmActivity.startVsSendLoop. We keep an absolute target
# heading and convert it into a smooth yaw RATE: stick feed-forward turns the
# drone while a P term servos the measured heading back onto the target. ANGLE
# mode (absolute heading straight to the FC) was the source of the old choppy,
# stepwise yaw. KP_YAW is the main tuning knob: too high + laggy telemetry
# oscillates, too low feels sluggish returning to heading. The loop response
# time-constant is ~1/KP_YAW seconds. Two structural guards keep the P loop
# well-behaved regardless of KP_YAW (see integrate_target_heading and
# heading_hold_rate): MAX_TARGET_LEAD_DEG and YAW_ERR_DEADBAND_DEG.
# 0.8 (was 1.5): closed-loop sims with the command+telemetry transport delay
# modelled at 0.15-0.5 s each way showed 1.5 sitting near the stability margin
# — after a turn the drone wagged for 4-12 s (the reported behaviour), while
# 0.8 settles in ~0.5-3 s with at most one small correction swing across the
# whole delay range. Raise it back only if the telemetry path gets faster.
KP_YAW             = 0.8     # heading error (deg) -> yaw rate (deg/s)
# Clamp on the commanded yaw rate. 40 (was 100): fresh telemetry arrives at
# only ~5 Hz (the 20 Hz fetch loop mostly re-reads the same sample), so at
# 100 °/s the aircraft turns 20°+ per heading update — the P loop is flying
# blind between samples. 40 °/s keeps it to <=8°/update. The 100 °/s clamp is
# also what made the 2026-07-04 cross-wired flight so violent: with the loop
# closed on the wrong aircraft the error never shrank and every mis-mapped
# drone spun at the full clamp.
MAX_YAW_RATE_DEG_S = 40.0    # clamp on the commanded yaw rate (deg/s)

# Anti-windup on the stick-integrated target heading: the target may lead the
# MEASURED heading by at most this many degrees (integrate_target_heading).
# Without it a sustained turn lets the target run 40°+ ahead of the aircraft
# (P-tracking lag = ff/KP_YAW, plus telemetry latency, plus any FC rate
# shortfall), so on stick release the drone keeps turning to burn off that
# debt, overshoots on stale telemetry, and wags for several seconds — and past
# 180° of lag the wrapped error flips sign and the turn reverses outright.
MAX_TARGET_LEAD_DEG = 25.0

# Heading errors inside this band contribute no P correction (subtracted, not
# hard-cut, so the response stays continuous). The compass heading jitters
# ~1-2°; chasing that noise keeps the nose twitching indefinitely after every
# turn instead of coming to a visible stop.
YAW_ERR_DEADBAND_DEG = 1.5

# Velocity scale applied by the --slow test flag when given with no value.
# The flag multiplies all commanded motion (pitch/roll velocity, yaw rate, climb
# rate) by this factor so the drone(s) can be flown and tuned at a safe, low
# speed without changing the shape of the behaviour. 1.0 = full speed.
SLOW_DEFAULT_SCALE = 0.3


def _deadzone(v, dz=JOYSTICK_DEADZONE):
    return 0.0 if abs(v) < dz else v


def yaw_stick_rate(stick, speed_scale=1.0, expo=None):
    """Yaw-rate feed-forward (deg/s) for a yaw-stick deflection in [-1, 1]
    (already dead-zoned): YAW_RATE_DEG_S at full stick, shaped by the expo
    curve (1 - e)*x + e*x^3 (the sim's bodyYawExpo). The curve is odd and
    monotonic and keeps 0 and +-1 fixed. The stick is clamped to [-1, 1]
    first, because the cubic would amplify an out-of-range value, and a
    non-finite stick gives 0. speed_scale is the --slow factor."""
    if expo is None:
        expo = YAW_STICK_EXPO
    if not math.isfinite(stick):
        return 0.0
    x = max(-1.0, min(1.0, stick))
    return ((1.0 - expo) * x + expo * x * x * x) * YAW_RATE_DEG_S * speed_scale


def _normalize_heading_180(h):
    """Wrap any heading into [-180, 180]."""
    return ((h + 180.0) % 360.0) - 180.0


def heading_hold_rate(target_heading, current_heading, ff_rate=0.0, p_scale=1.0):
    """Yaw RATE (deg/s) that drives current_heading toward target_heading.

    The DJI VS yaw channel is angular-velocity mode, so instead of sending an
    absolute heading we send a rate: ``ff_rate`` (stick feed-forward) plus a
    proportional correction on the wrapped heading error. During a sustained
    turn the error settles small (the FF carries the turn); when the stick is
    centred FF=0 and the P term smoothly holds/returns to target_heading.

    ``p_scale`` multiplies the P correction (callers pass the --slow
    speed_scale). Historically --slow only scaled the feed-forward, so a
    "20% speed" test flight still commanded full-clamp yaw the moment the
    heading error grew — pass the same scale here so slow flights are slow
    in yaw too.

    current_heading may be None (no telemetry/GPS yet) → feed-forward only.
    Errors within ±YAW_ERR_DEADBAND_DEG produce no correction (heading noise
    would otherwise keep the nose dithering around the setpoint forever).
    Result is clamped to ±MAX_YAW_RATE_DEG_S.
    """
    if current_heading is None:
        rate = ff_rate
    else:
        err = _normalize_heading_180(target_heading - current_heading)
        if abs(err) <= YAW_ERR_DEADBAND_DEG:
            err = 0.0
        elif err > 0:
            err -= YAW_ERR_DEADBAND_DEG
        else:
            err += YAW_ERR_DEADBAND_DEG
        rate = ff_rate + KP_YAW * err * p_scale
    return max(-MAX_YAW_RATE_DEG_S, min(MAX_YAW_RATE_DEG_S, rate))


def integrate_target_heading(target_yaw, ff_rate, dt, current_heading):
    """Advance the stick-integrated target heading by ff_rate*dt, with
    anti-windup: the result is clamped to within ±MAX_TARGET_LEAD_DEG of the
    measured heading.

    Naive integration (target += rate*dt) lets the setpoint run arbitrarily
    far ahead of the aircraft during a sustained turn. All that accumulated
    error is still owed when the stick is centred: the drone keeps turning
    long after release, then overshoots (its heading measurement is stale)
    and oscillates while the debt decays. Clamping the lead makes the
    setpoint track the aircraft, so at most MAX_TARGET_LEAD_DEG of catch-up
    remains on release.

    The clamp only acts while the stick is deflected (ff_rate != 0): windup
    can only accumulate while integrating, and skipping the clamp at centre
    stick preserves the hold's full authority — an external disturbance
    (wind, a bump) never drags the setpoint along with the drone.

    current_heading None (no telemetry/GPS yet) → integrate unclamped.
    """
    target_yaw = _normalize_heading_180(target_yaw + ff_rate * dt)
    if ff_rate != 0.0 and current_heading is not None:
        err = _normalize_heading_180(target_yaw - current_heading)
        if err > MAX_TARGET_LEAD_DEG:
            target_yaw = _normalize_heading_180(current_heading + MAX_TARGET_LEAD_DEG)
        elif err < -MAX_TARGET_LEAD_DEG:
            target_yaw = _normalize_heading_180(current_heading - MAX_TARGET_LEAD_DEG)
    return target_yaw


def parse_telemetry_unchecked(raw_data):
    """Parse the telemetry string as-is, non-finite values included.

    Only for diagnostics that want to SEE a garbled field (the bench's
    read-only hardware check). Anything that flies uses parse_telemetry()."""
    try:
        telemetry_str = bytearray(raw_data[TELEMETRY_OFFSET:]).decode().strip('\x00')
        parts = telemetry_str.split(':')
        if len(parts) >= 17:
            return {
                'lat': float(parts[0]),
                'lon': float(parts[1]),
                'alt': float(parts[2]),
                'heading': float(parts[3]),
                'gimbal_pitch': float(parts[4]),
                'gimbal_roll': float(parts[5]),
                'gimbal_yaw': float(parts[6]),
                'sat_count': int(parts[7]),
                'drone_pitch': float(parts[8]),
                'drone_roll': float(parts[9]),
                'drone_yaw': float(parts[10]),
                'vx': float(parts[11]),
                'vy': float(parts[12]),
                'vz': float(parts[13]),
                'waypoint_done': int(parts[14]),
                'value_check': float(parts[15]),
                'vs_enabled': float(parts[16]) > 0,
            }
    except Exception as e:
        print(f"Telemetry parse error: {e}")
    return None


def _finite(v):
    """True for a real, finite number (not NaN, not +-inf, not None)."""
    try:
        return math.isfinite(v)
    except TypeError:
        return False


def nonfinite_fields(t):
    """Names of the float fields of a parsed sample that are NaN or +-inf."""
    return [k for k, v in t.items()
            if isinstance(v, float) and not math.isfinite(v)]


# Rate limit for the non-finite warning: one line per drone and field set per
# this many seconds, so an aircraft streaming garbage cannot flood the console.
NONFINITE_WARN_S = 5.0
_nonfinite_warned = {}    # (drone_id, fields) -> [last_print_monotonic, suppressed]


def parse_telemetry(raw_data, drone_id=None):
    """Parse telemetry from the image+telemetry data array returned by ds_wrapper.

    Returns None for a malformed string AND for a sample with any non-finite
    field. Python's float() accepts "NaN"/"inf", and one NaN lat/lon poisons
    the swarm's shared reference point (every drone's position goes NaN),
    while a NaN heading yaws that drone at the rate clamp. Rejecting the whole
    sample makes DroneController.update_telemetry keep the last good one.
    88 flight logs on file carry no non-finite value in any field, so no
    aircraft relies on one being let through."""
    t = parse_telemetry_unchecked(raw_data)
    if t is None:
        return None
    bad = nonfinite_fields(t)
    if not bad:
        return t
    now = time.monotonic()
    # Keyed by the field set too, so a different fault is reported at once.
    rec = _nonfinite_warned.setdefault((drone_id, tuple(bad)), [None, 0])
    if rec[0] is None or now - rec[0] >= NONFINITE_WARN_S:
        extra = (f" ({rec[1]} more since the last report)" if rec[1] else "")
        who = f"drone {drone_id}" if drone_id is not None else "telemetry"
        print(f"[{who}] non-finite telemetry rejected "
              f"({', '.join(bad)}), keeping the last good sample{extra}",
              flush=True)
        rec[0], rec[1] = now, 0
    else:
        rec[1] += 1
    return None


class _RateMeter:
    """Sliding-window estimate of how often tick() is called, in Hz.

    tick() runs in the producer thread (the send or telemetry loop); hz() is read
    from the GUI-feed thread, hence the lock. The window auto-prunes, so a stalled
    or stopped loop decays toward 0 Hz rather than reporting a stale rate — which
    is exactly what makes this useful for spotting a blocking ds_wrapper call."""

    def __init__(self, window=2.0):
        self._window = window
        self._ts = deque()
        self._lock = threading.Lock()

    def tick(self):
        now = time.perf_counter()
        with self._lock:
            self._ts.append(now)
            cutoff = now - self._window
            while self._ts and self._ts[0] < cutoff:
                self._ts.popleft()

    def hz(self):
        now = time.perf_counter()
        with self._lock:
            cutoff = now - self._window
            while self._ts and self._ts[0] < cutoff:
                self._ts.popleft()
            n = len(self._ts)
            if n < 2:
                return 0.0
            span = self._ts[-1] - self._ts[0]
        return round((n - 1) / span, 1) if span > 0 else 0.0


class DroneController:
    """Controls a single drone via ds_wrapper."""

    def __init__(self, drone_id=1):
        """
        Args:
            drone_id: Drone number (1-based). On the direct-MQTT path this is
                the drone's canonical identity: index into the DroneIPs list
                (= RC/switch-port). On the legacy server path it is also the
                DroneSwarmServer slot.
        """
        self.drone_id = drone_id

        # DroneSwarmServer slot this drone's telemetry/video is fetched from.
        # Defaults to drone_id (slots entered in DroneIPs order). The identity
        # check (swarm_flocking.run_identity_check) rewrites it when the
        # server's slot order turns out not to match DroneIPs, so telemetry,
        # logs, the GUI and the flocking loop all keep referring to the same
        # physical aircraft the commands go to. Change it ONLY through
        # set_telemetry_slot(), which also drops the old slot's sample.
        self.telemetry_slot = drone_id
        # Bumped by every set_telemetry_slot(); a fetch that started under an
        # older generation is discarded (it came from the previous slot).
        # _slot_lock makes "check generation + store sample" atomic against a
        # remap from another thread.
        self._slot_gen = 0
        self._slot_lock = threading.Lock()

        # Current joystick state
        self.pitch = 0.0       # forward/back velocity m/s (-15 to 15)
        self.roll = 0.0        # left/right velocity m/s (-15 to 15)
        self.yaw = 0.0         # yaw RATE deg/s (±MAX_YAW_RATE_DEG_S)
        self.throttle = 0.0    # altitude meters (absolute)
        self.gimbal_pitch = -90.0
        self.gimbal_yaw = 0.0

        # Latest telemetry
        self.telemetry = {}
        # time.monotonic() of the last sample that DIFFERED from the one
        # before it (None until the first). Fetches run at 20 Hz but most
        # return a byte-identical repeat; a real airborne aircraft never
        # repeats for long (p99.9 0.53 s over every flight log), so a long
        # unchanged stretch means the feed is stuck, not that the drone is
        # still. swarm_flocking drops a drone whose telemetry is this stale.
        self.telemetry_changed_at = None

        # Optional FlightLogger (set by the launch script); None = no logging.
        self.logger = None

        # Measured loop rates (Hz): how fast commands actually go out and
        # telemetry actually comes back. Surfaced to the GUI.
        self._send_meter = _RateMeter()
        self._recv_meter = _RateMeter()

        # Optional frame consumers (ImageStreamPublisher, ClipRecorder), added
        # with add_frame_sink(): each is called from the telemetry thread as
        # sink(data, telem) with the raw wrapper array so the image bytes it
        # already carries aren't thrown away. A sink must copy immediately
        # (`data` aliases the wrapper's shared memory) and must not block.
        # Empty = telemetry-only (default). A TUPLE, replaced wholesale rather
        # than mutated, so the telemetry thread's lock-free read always sees a
        # complete list; the lock only serialises the cold add/remove path.
        self._frame_sinks = ()
        self._sink_lock = threading.Lock()

        # Optional MqttCommandSender (set by the launch script): when set,
        # commands publish straight to the RC's broker over its persistent
        # connection instead of via ds_wrapper -> DroneSwarmServer, whose
        # per-command MQTT reconnect cycle caps sends at ~4.5 Hz. None =
        # legacy wrapper path (default).
        self.command_sender = None

        # Background threads
        self._running = False
        self._send_thread = None
        self._telem_thread = None

    def send_command(self, command):
        """Send a raw command string to the drone.

        One-shot commands (ENABLE_VS/TAKEOFF/...) use QoS 1 on the direct
        MQTT path: queued while disconnected, guaranteed once connected.
        """
        if self.command_sender is not None:
            self.command_sender.send(self.drone_id, command, qos=1)
        else:
            w.sendWayPointData(command, self.drone_id)
        if self.logger:
            self.logger.log_drone_command(self.drone_id, "EVENT", cmd=command)

    def send_vs(self):
        """Send the current virtual stick state (QoS 0: latest-wins stream)."""
        cmd = (f"VS:{self.pitch:.2f}:{self.roll:.2f}:{self.yaw:.2f}:"
               f"{self.throttle:.2f}:{self.gimbal_pitch:.2f}:{self.gimbal_yaw:.2f}")
        if self.command_sender is not None:
            self.command_sender.send(self.drone_id, cmd, qos=0)
        else:
            w.sendWayPointData(cmd, self.drone_id)
        if self.logger:
            self.logger.log_drone_command(
                self.drone_id, "VS", self.pitch, self.roll, self.yaw,
                self.throttle, self.gimbal_pitch, self.gimbal_yaw, cmd)

    def enable_vs(self):
        self.send_command("ENABLE_VS")

    def disable_vs(self):
        self.send_command("DISABLE_VS")

    def takeoff(self):
        self.send_command("TAKEOFF")

    def land(self):
        self.send_command("LAND")

    def set_velocity(self, pitch, roll, yaw, throttle):
        """Set joystick values.
        pitch:    forward (+) / backward (-) m/s  (world north in GROUND mode)
        roll:     right (+) / left (-) m/s        (world east  in GROUND mode)
        yaw:      yaw RATE deg/s (DJI VS angular-velocity yaw mode; + = CW)
        throttle: target altitude in meters

        Non-finite input is refused: Python's max/min do not clamp NaN (they
        turned a NaN velocity into +15 m/s and a NaN yaw rate into the +40
        deg/s clamp). A non-finite velocity or yaw rate becomes 0 (hover / hold
        heading); a non-finite altitude keeps the previous one, because 0 here
        means "descend to the takeoff point".
        """
        bad = [name for name, v in (("pitch", pitch), ("roll", roll),
                                    ("yaw", yaw), ("throttle", throttle))
               if not _finite(v)]
        if bad:
            self._warn_nonfinite_cmd(bad)
        self.pitch = max(-15, min(15, pitch)) if _finite(pitch) else 0.0
        self.roll = max(-15, min(15, roll)) if _finite(roll) else 0.0
        self.yaw = (max(-MAX_YAW_RATE_DEG_S, min(MAX_YAW_RATE_DEG_S, yaw))
                    if _finite(yaw) else 0.0)
        if _finite(throttle):
            self.throttle = max(0, throttle)

    def set_gimbal(self, pitch, yaw=0):
        """Set gimbal angles in degrees. A non-finite angle keeps the previous
        one: "nan" in a VS: string makes the app drop the whole command."""
        if _finite(pitch):
            self.gimbal_pitch = pitch
        if _finite(yaw):
            self.gimbal_yaw = yaw

    def _warn_nonfinite_cmd(self, fields):
        now = time.monotonic()
        last = getattr(self, "_nonfinite_cmd_t", None)
        if last is None or now - last >= NONFINITE_WARN_S:
            self._nonfinite_cmd_t = now
            print(f"[drone {self.drone_id}] non-finite command refused "
                  f"({', '.join(fields)}): velocity/yaw -> 0, altitude held",
                  flush=True)

    def set_telemetry_slot(self, slot):
        """Point this drone at another DroneSwarmServer slot (identity remap).

        Clears the held sample, which came from the OLD slot: kept, it made two
        drones report the same aircraft for one fetch after a swap, and the
        min-separation failsafe stopped the swarm at 0.00 m on the first Start
        after an RC re-plug. A fetch already in flight from the old slot is
        discarded by update_telemetry()."""
        with self._slot_lock:
            if slot == self.telemetry_slot:
                return
            self.telemetry_slot = slot
            self._slot_gen += 1
            self.telemetry = {}

    def send_hz(self):
        """Measured rate (Hz) at which VS commands are actually being sent."""
        return self._send_meter.hz()

    def recv_hz(self):
        """Measured rate (Hz) at which telemetry is actually being read back."""
        return self._recv_meter.hz()

    def add_frame_sink(self, sink):
        """Register a frame consumer called as sink(data, telem) on this
        drone's telemetry thread. Several may be active at once (live stitcher
        feed + clip recorder); each gets its own call, so each must do its own
        copy of `data`."""
        if sink is None:
            return
        with self._sink_lock:
            self._frame_sinks = self._frame_sinks + (sink,)

    def remove_frame_sink(self, sink):
        """Unregister a previously added frame sink (identity match). Removal is
        not instantaneous — a sink already executing on the telemetry thread
        still finishes, so sinks must tolerate one late call after removal."""
        if sink is None:
            return
        with self._sink_lock:
            self._frame_sinks = tuple(s for s in self._frame_sinks if s is not sink)

    def get_image_and_telemetry(self):
        """Get raw image + telemetry data from the drone.
        Returns the full numpy array from ds_wrapper.
        Image: data[0:3110400] (YUV 1920x1080)
        Telemetry: data[3110408:] (colon-separated string)
        """
        return w.getImageAndTelemetryData(self.telemetry_slot)

    def update_telemetry(self):
        """Fetch and parse the latest telemetry.

        A sample that fails to parse or carries a non-finite field leaves the
        previous one in place. A fetch whose slot was remapped while it was in
        flight is discarded (returns None)."""
        gen = self._slot_gen
        data = self.get_image_and_telemetry()
        t = parse_telemetry(data, self.drone_id)
        if t:
            with self._slot_lock:
                if gen != self._slot_gen:
                    return None
                if t != self.telemetry:
                    self.telemetry_changed_at = time.monotonic()
                self.telemetry = t
            if self.logger:
                self.logger.log_telemetry(self.drone_id, t)
            # One try/except PER sink: frame publishing is non-critical, and a
            # failing sink must not break the telemetry loop or starve the
            # other sinks.
            for sink in self._frame_sinks:
                try:
                    sink(data, t)
                except Exception:
                    pass
        return t

    def start(self, send_rate_hz=20, telemetry_rate_hz=20):
        """Start background threads for sending commands and reading telemetry.

        Both loops use drift-compensated scheduling: each ds_wrapper call
        blocks on a server round-trip (a telemetry fetch waits ~30 ms for the
        next video packet), so a naive sleep(interval) after the call would
        cap the loop well below its target rate.
        """
        self._running = True

        def _paced_loop(interval, body, label):
            next_t = time.monotonic() + interval
            while self._running:
                try:
                    body()
                except Exception as e:
                    print(f"[drone {self.drone_id}] {label} error: {e}", flush=True)
                now = time.monotonic()
                if next_t > now:
                    time.sleep(next_t - now)
                    next_t += interval
                else:
                    # Fell behind (slow wrapper call); resync instead of
                    # bursting to catch up.
                    next_t = now + interval

        def _send_loop():
            def body():
                self.send_vs()
                self._send_meter.tick()
            _paced_loop(1.0 / send_rate_hz, body, "send_vs")

        def _telem_loop():
            def body():
                self.update_telemetry()
                self._recv_meter.tick()
            _paced_loop(1.0 / telemetry_rate_hz, body, "update_telemetry")

        self._send_thread = threading.Thread(target=_send_loop, daemon=True, name=f"VS_Send_{self.drone_id}")
        self._telem_thread = threading.Thread(target=_telem_loop, daemon=True, name=f"Telem_{self.drone_id}")
        self._send_thread.start()
        self._telem_thread.start()

    def stop(self):
        """Stop background threads and disable virtual stick."""
        self._running = False
        if self._send_thread:
            self._send_thread.join(timeout=2)
        if self._telem_thread:
            self._telem_thread.join(timeout=2)
        self.disable_vs()


class SwarmController:
    """Controls multiple drones as a swarm."""

    def __init__(self):
        self.drones = {}

    def add_drone(self, drone_id=1):
        ctrl = DroneController(drone_id)
        self.drones[drone_id] = ctrl
        return ctrl

    def attach_logger(self, logger):
        """Route command/telemetry logging for every drone to `logger`."""
        for d in self.drones.values():
            d.logger = logger

    def start_all(self, send_rate_hz=20, telemetry_rate_hz=20):
        for d in self.drones.values():
            d.start(send_rate_hz, telemetry_rate_hz)

    def stop_all(self):
        for d in self.drones.values():
            d.stop()

    def enable_vs_all(self):
        for d in self.drones.values():
            d.enable_vs()

    def disable_vs_all(self):
        for d in self.drones.values():
            d.disable_vs()

    def set_all_velocity(self, pitch, roll, yaw, throttle):
        for d in self.drones.values():
            d.set_velocity(pitch, roll, yaw, throttle)

    def get_all_telemetry(self):
        return {did: d.telemetry for did, d in self.drones.items()}


def interactive_mode(controller):
    """Simple interactive CLI for testing."""
    print("\n--- LIS_Swarm Joystick Controller ---")
    print("Commands:")
    print("  enable          - Enable virtual stick")
    print("  disable         - Disable virtual stick")
    print("  takeoff         - Auto takeoff")
    print("  land            - Auto land")
    print("  vs P R Y T      - Set velocity (pitch roll yaw-rate°/s throttle)")
    print("  gimbal P [Y]    - Set gimbal (pitch [yaw])")
    print("  telem           - Show latest telemetry")
    print("  stop            - Zero all velocities")
    print("  quit            - Exit")
    print()

    while True:
        try:
            cmd = input("> ").strip().split()
        except (EOFError, KeyboardInterrupt):
            break

        if not cmd:
            continue

        if controller.logger:
            controller.logger.log_user_command(None, source="cli", raw=" ".join(cmd))

        c = cmd[0].lower()

        if c == "quit":
            break
        elif c == "enable":
            controller.enable_vs()
            print("Sent ENABLE_VS")
        elif c == "disable":
            controller.disable_vs()
            print("Sent DISABLE_VS")
        elif c == "takeoff":
            controller.takeoff()
            print("Sent TAKEOFF")
        elif c == "land":
            controller.land()
            print("Sent LAND")
        elif c == "stop":
            controller.set_velocity(0, 0, 0, controller.throttle)
            print("Velocities zeroed (yaw rate 0, holding altitude)")
        elif c == "vs" and len(cmd) >= 5:
            p, r, y, t = float(cmd[1]), float(cmd[2]), float(cmd[3]), float(cmd[4])
            controller.set_velocity(p, r, y, t)
            print(f"Set VS: pitch={p} roll={r} yaw={y} throttle={t}")
        elif c == "gimbal" and len(cmd) >= 2:
            gp = float(cmd[1])
            gy = float(cmd[2]) if len(cmd) >= 3 else 0
            controller.set_gimbal(gp, gy)
            print(f"Set gimbal: pitch={gp} yaw={gy}")
        elif c == "telem":
            t = controller.telemetry
            if t:
                print(f"  Lat: {t.get('lat', 0):.6f}  Lon: {t.get('lon', 0):.6f}")
                print(f"  Alt: {t.get('alt', 0):.1f}m  Hdg: {t.get('heading', 0):.1f}")
                print(f"  Gimbal P: {t.get('gimbal_pitch', 0):.1f}  Y: {t.get('gimbal_yaw', 0):.1f}")
                print(f"  Sats: {t.get('sat_count', 0)}  VS: {'ON' if t.get('vs_enabled') else 'OFF'}")
                print(f"  Vel: x={t.get('vx', 0):.1f} y={t.get('vy', 0):.1f} z={t.get('vz', 0):.1f}")
            else:
                print("  No telemetry received yet")
        else:
            print("Unknown command. Type 'quit' to exit.")


class GuiArmListener(object):
    """The browser GUI's Start/Stop for the single-drone controller.

    swarm_gui.py forwards its buttons as JSON datagrams ({"action": "start",
    "stop" or "toggle", ...}) to UDP :5098. This thread only queues the
    action; udp_joystick_mode() applies it on its own thread, so every wrapper
    call stays on the control loop. Every other action (gimbal slider, heading
    mode, shapes hints, ...) belongs to swarm_flocking.py and is ignored.

    Why the GUI and not the joystick's s1 switch: since 2026-07-06 s1 is a
    LATCHED toggle (+1/-1, starting at +1; the rcjoy bridge flips it with C1,
    which is also the Unity panorama toggle). Read as a push button it sent
    ENABLE_VS on the first packet with no operator action, and could never
    disable VS again. swarm_flocking.py dropped switch arming for a similar
    reason (a phantom edge on 2026-07-09).
    """

    ACTIONS = ("start", "stop", "toggle")

    def __init__(self, host=DEFAULT_CMD_HOST, port=DEFAULT_CMD_PORT):
        self.host = host
        self.port = int(port)
        self._q = queue.Queue()
        self._sock = None
        self._running = False

    def start(self):
        """Bind and start the thread. False (and a warning) if the port is
        taken, e.g. by a swarm_flocking.py that is still running."""
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.bind((self.host, self.port))
        except OSError as e:
            sock.close()
            print(f"WARNING: GUI command port {self.host}:{self.port} is not "
                  f"free ({e}) - the GUI's Start/Stop will NOT reach this "
                  f"controller, so VS cannot be enabled. Is another "
                  f"controller running?")
            return False
        sock.settimeout(0.5)
        self._sock = sock
        self._running = True
        threading.Thread(target=self._loop, daemon=True,
                         name="GuiArmListener").start()
        print(f"GUI command listener on {self.host}:{self.port} "
              f"(Start = ENABLE_VS, Stop = DISABLE_VS)")
        return True

    def _loop(self):
        while self._running:
            try:
                data, _ = self._sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                msg = json.loads(data.decode("utf-8"))
                action = str(msg.get("action") or "").lower()
            except (ValueError, AttributeError, UnicodeDecodeError):
                continue
            if action in self.ACTIONS:
                self._q.put(action)

    def poll(self):
        """Every action queued since the last call, oldest first."""
        out = []
        while True:
            try:
                out.append(self._q.get_nowait())
            except queue.Empty:
                return out

    def stop(self):
        self._running = False
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass


def udp_joystick_mode(controller, receiver, speed_scale=1.0, arm=None,
                      ui=None):
    """Drive the drone from UDP joystick data sent by the RC Pro bridge.

    Stick → drone mapping:
      linear.x  -> pitch  (forward velocity, m/s)
      linear.y  -> roll   (right velocity, m/s)
      linear.z  -> climb  (integrated into target altitude, m)
      angular.z -> yaw    (integrated into target heading, deg)
      angular.x -> gimbal pitch (axis is centered around 1.0)
      switch s1 -> nothing (a latched toggle since 2026-07-06; see
                   GuiArmListener)
      switch s2 -> LAND                            (rising edge)

    VS is enabled and disabled by the GUI's Start/Stop (`arm`, a
    GuiArmListener). Start is refused without a fresh joystick packet, as in
    swarm_flocking.py. `ui` is a dict this loop keeps current for the GUI
    feed: "swarming" (VS on), "joystick" (a fresh packet), "start_refused".

    speed_scale (--slow) uniformly multiplies the commanded velocity, yaw rate
    and climb rate so the drone moves slowly for testing/tuning. 1.0 = full speed.
    """
    if ui is None:
        ui = {}
    print("\n--- UDP Joystick Mode ---")
    print("Listening for the RC Pro bridge (rcjoy bridge --profile joystick) on :5055")
    print("  GUI Start: enable VS    GUI Stop: disable VS    s2: LAND    "
          "Ctrl+C: stop and disable VS")
    if arm is None:
        print("  WARNING: no GUI command listener - VS cannot be enabled")
    if speed_scale != 1.0:
        print(f"  SLOW TEST MODE: all velocities/rates scaled to {speed_scale:.0%}")
    print()

    target_yaw = 0.0
    target_alt = INITIAL_ALT_M
    smooth_pitch = 0.0
    smooth_roll  = 0.0
    smooth_gimbal_pitch = GIMBAL_PITCH_MIN
    last_s2 = 0
    last_t = time.time()
    vs_local = False
    last_print = 0.0

    while True:
        now = time.time()
        dt = now - last_t
        last_t = now

        state = receiver.get_state()
        ui["joystick"] = state is not None

        # GUI Start/Stop. Handled before the no-joystick branch so that Stop
        # always works, also with the joystick gone.
        for action in (arm.poll() if arm is not None else ()):
            if action == "toggle":
                action = "stop" if vs_local else "start"
            if action == "stop":
                if vs_local:
                    controller.set_velocity(0.0, 0.0, 0.0, target_alt)
                    controller.disable_vs()
                    vs_local = False
                    print("[gui] STOP: DISABLE_VS")
            elif not vs_local:
                if state is None:
                    why = ("no joystick input: start the joystick bridge, "
                           "then press Start again")
                    ui["start_refused"] = {"reason": why,
                                           "event": "NO_JOYSTICK",
                                           "t": time.time()}
                    print(f"[gui] START refused: {why}")
                    continue
                # Snapshot the current heading/alt so the drone doesn't snap
                # to (north, ground), and seed the command with that altitude
                # BEFORE ENABLE_VS: the constructor's throttle is 0.00, which
                # in POSITION mode means "descend to the ground".
                t = controller.telemetry
                if t:
                    target_yaw = _normalize_heading_180(t.get('heading', 0.0))
                    target_alt = max(t.get('alt', INITIAL_ALT_M), INITIAL_ALT_M)
                else:
                    target_alt = INITIAL_ALT_M
                smooth_pitch = smooth_roll = 0.0
                controller.set_velocity(0.0, 0.0, 0.0, target_alt)
                controller.enable_vs()
                vs_local = True
                ui.pop("start_refused", None)
                print(f"[gui] START: ENABLE_VS  start heading={target_yaw:+.1f}°  alt={target_alt:.1f} m")
        ui["swarming"] = vs_local

        if state is None:
            # No fresh joystick data: hold last command, don't keep integrating
            time.sleep(0.05)
            continue

        # s2: emergency LAND on rising edge
        if state.s2 == 1 and last_s2 == 0:
            controller.land()
            print("[s2] LAND")
        last_s2 = state.s2

        # Stick mapping
        lin_x = _deadzone(state.linear_x)
        lin_y = _deadzone(state.linear_y)
        lin_z = _deadzone(state.linear_z)
        ang_z = _deadzone(state.angular_z)

        raw_pitch = lin_x * MAX_PITCH_MPS
        raw_roll  = lin_y * MAX_ROLL_MPS
        smooth_pitch = STICK_SMOOTHING_ALPHA * raw_pitch + (1.0 - STICK_SMOOTHING_ALPHA) * smooth_pitch
        smooth_roll  = STICK_SMOOTHING_ALPHA * raw_roll  + (1.0 - STICK_SMOOTHING_ALPHA) * smooth_roll
        # Yaw: integrate the stick into an absolute heading target (the hold
        # setpoint), then command a smooth yaw RATE toward it — stick feed-forward
        # leads the turn, the P term holds heading when the stick is centred.
        ff_yaw_rate = yaw_stick_rate(ang_z, speed_scale)
        cur_heading = controller.telemetry.get('heading') if controller.telemetry else None
        target_yaw = integrate_target_heading(target_yaw, ff_yaw_rate, dt, cur_heading)
        cmd_yaw_rate = heading_hold_rate(target_yaw, cur_heading, ff_yaw_rate,
                                         p_scale=speed_scale)
        target_alt = max(MIN_ALT_M, min(MAX_ALT_M, target_alt + lin_z * VERT_RATE_MPS * speed_scale * dt))

        # Gimbal pitch from angular.x (centered 1.0, swing ±0.4 → [0.6, 1.4])
        ax = max(0.6, min(1.4, state.angular_x))
        raw_gimbal_pitch = GIMBAL_PITCH_MIN + ((ax - 0.6) / 0.8) * (GIMBAL_PITCH_MAX - GIMBAL_PITCH_MIN)
        smooth_gimbal_pitch = STICK_SMOOTHING_ALPHA * raw_gimbal_pitch + (1.0 - STICK_SMOOTHING_ALPHA) * smooth_gimbal_pitch

        # --slow scales the translation command (yaw/climb already scaled above).
        cmd_pitch = smooth_pitch * speed_scale
        cmd_roll  = smooth_roll * speed_scale
        controller.set_velocity(cmd_pitch, cmd_roll, cmd_yaw_rate, target_alt)
        controller.set_gimbal(smooth_gimbal_pitch, 0)

        if now - last_print > 1.0:
            print(f"  P={cmd_pitch:+5.2f}m/s  R={cmd_roll:+5.2f}m/s  "
                  f"Y={target_yaw:+6.1f}°→{cmd_yaw_rate:+5.1f}°/s  "
                  f"Alt={target_alt:5.1f}m  Gim={smooth_gimbal_pitch:+5.1f}°  "
                  f"VS={'ON' if vs_local else 'off'}")
            last_print = now

        time.sleep(0.02)  # ~50 Hz local loop; DroneController's send_thread relays at its own rate


def main():
    ap = argparse.ArgumentParser(description="LIS_Swarm joystick controller")
    ap.add_argument("--drone", type=int, default=1, help="Drone ID (default 1)")
    ap.add_argument("--port",  type=int, default=5055, help="UDP port for joystick (default 5055)")
    ap.add_argument("--cli",   action="store_true", help="Use keyboard CLI instead of UDP joystick")
    ap.add_argument("--slow", nargs="?", const=SLOW_DEFAULT_SCALE, type=float, default=1.0,
                    metavar="SCALE",
                    help="Test mode: scale all commanded velocities and yaw/climb "
                         f"rates for slow, controlled tuning. Bare --slow uses "
                         f"{SLOW_DEFAULT_SCALE}; pass a value (e.g. --slow 0.5) to "
                         "override. Default 1.0 (full speed).")
    ap.add_argument("--no-gui", action="store_true",
                    help="Do not push telemetry to the browser GUI (swarm_gui.py)")
    ap.add_argument("--gui-host", default=DEFAULT_GUI_HOST,
                    help=f"GUI telemetry UDP host (default {DEFAULT_GUI_HOST})")
    ap.add_argument("--gui-port", type=int, default=DEFAULT_GUI_PORT,
                    help=f"GUI telemetry UDP port (default {DEFAULT_GUI_PORT})")
    ap.add_argument("--cmd-host", default=DEFAULT_CMD_HOST,
                    help=f"UDP host for the GUI's Start/Stop (default {DEFAULT_CMD_HOST})")
    ap.add_argument("--cmd-port", type=int, default=DEFAULT_CMD_PORT,
                    help=f"UDP port for the GUI's Start/Stop (default "
                         f"{DEFAULT_CMD_PORT}; swarm_gui.py --cmd-port must match)")
    ap.add_argument("--no-log", action="store_true",
                    help="Disable background flight-data logging to flight_logs/")
    ap.add_argument("--log-dir", default="flight_logs",
                    help="Directory for flight-log session folders (default flight_logs)")
    args = ap.parse_args()

    if args.slow <= 0:
        ap.error("--slow SCALE must be > 0")

    print("LIS_Swarm Joystick Controller")
    print("Using ds_wrapper via DroneSwarmServer")
    if args.slow != 1.0:
        print(f"SLOW TEST MODE: velocities/rates scaled to {args.slow:.0%}")
    print()

    decode = w.isHWDecoderEnabled()
    print(f"HW Decoder: {'enabled' if decode == 1 else 'disabled (SW)'}")

    logger = None
    if not args.no_log:
        logger = FlightLogger(base_dir=args.log_dir, meta={
            "script": "joystick_controller",
            "drone": args.drone, "port": args.port, "cli": args.cli,
            "slow": args.slow,
        })
        print(f"Flight logging -> {logger.session_dir} (disable with --no-log)")

    drone = DroneController(drone_id=args.drone)
    drone.logger = logger
    drone.start(send_rate_hz=20, telemetry_rate_hz=20)
    print(f"Background threads started (drone {args.drone}, 20Hz commands, 20Hz telemetry)")

    receiver = None
    if not args.cli:
        receiver = JoystickReceiver(port=args.port, logger=logger)
        receiver.start()
        print(f"UDP joystick receiver listening on :{args.port}")

    # The GUI's Start/Stop (UDP mode only; --cli has its own enable/disable).
    # Listening does not depend on --no-gui: the feed only reports the state.
    arm = None
    ui = {"swarming": False}
    if not args.cli:
        arm = GuiArmListener(args.cmd_host, args.cmd_port)
        if not arm.start():
            arm = None

    gui_feed = None
    if not args.no_gui:
        gui_feed = TelemetryFeedPublisher(
            source=lambda: {drone.drone_id: drone.telemetry},
            stats_source=lambda: {drone.drone_id: {
                "send_hz": drone.send_hz(), "recv_hz": drone.recv_hz()}},
            meta_source=(None if args.cli else lambda: dict(ui)),
            host=args.gui_host, port=args.gui_port)
        gui_feed.start()
        print(f"GUI telemetry feed -> {args.gui_host}:{args.gui_port} "
              f"(open swarm_gui.py; disable with --no-gui)")

    try:
        if args.cli:
            interactive_mode(drone)
        else:
            udp_joystick_mode(drone, receiver, speed_scale=args.slow,
                              arm=arm, ui=ui)
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        if gui_feed is not None:
            gui_feed.stop()
        if receiver is not None:
            receiver.stop()
        if arm is not None:
            arm.stop()
        drone.stop()
        if logger is not None:
            logger.close()
        print("Stopped.")


if __name__ == "__main__":
    main()
