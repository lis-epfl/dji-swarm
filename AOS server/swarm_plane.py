"""
Vertical-plane swarming for the flocking swarm
==============================================
Port of the Unity sim's vertical-plane swarm mode (vr_swarm_simulation
Assets/Scripts/swarm/SwarmPlaneController.cs, commit 2fccac01) to the real
drones: a binary toggle that swaps the plane the Olfati-Saber law is
constrained to, from horizontal to a VERTICAL WALL, so the swarm re-forms as a
billboard of drones instead of a ring. Nothing is teleported — the drones fly
into the wall under the same cohesion law that holds the horizontal formation
together.

How the 2D law is reused UNCHANGED
----------------------------------
The Olfati-Saber cohesion potential is isotropic, so it does not care which
orthonormal basis its 2D coordinates are expressed in. In vertical mode we
project every drone into the wall's own axes and call the existing, untouched
`OlfatiSaber.GetSwarmAcceleration` on those coordinates. With psi = the plane
azimuth (compass deg) and NEU coordinates x = (north, east, alt):

    n  = ( cos psi,  sin psi, 0)     wall normal (horizontal)
    e1 = (-sin psi,  cos psi, 0)     along-wall  (horizontal)
    e2 = (       0,        0, 1)     up

    a1 = x . e1 = -north*sin psi + east*cos psi      in-plane, along-wall
    a2 = alt                                         in-plane, vertical
    a0 = x . n  =  north*cos psi + east*sin psi      out-of-plane offset

    (f1, f2) = OlfatiSaber.GetSwarmAcceleration((a1, a2), (w1, w2), nbrs, d_ref)

    v_north = -f1*sin psi + plane_term*cos psi
    v_east  =  f1*cos psi + plane_term*sin psi
    v_up    =  f2

`plane_term = clamp(gain * (a0_target - a0_self), +-MAX_PLANE_MPS)` is the
restoring pull onto the plane (the C# `planeCorrection`), and a0_target is
`n . centroid` — the C# no-anchor fallback. Centroid-pinning is deliberate: the
sim pins the plane to a pilot-flown anchor drone whose swarm force is zeroed,
and there is no per-drone pilot here. A centroid target is also zero-sum, so
the wall cannot drift sideways on its own.

The vertical channel is an ALTITUDE SETPOINT, not a velocity
-----------------------------------------------------------
DJI VS runs `VerticalControlMode.POSITION`: the `VS:` throttle field is an
absolute altitude in metres, and there is no vertical-velocity channel without
changing the Android app. So `v_up` is integrated into a per-drone altitude
setpoint, which is exactly the handover the sim does (VelocityControl's
`verticalSwarmAuthority` setpoint integrator) and is dimensionally exact here
because this repo already treats the O-S output as an m/s velocity correction:

    climb      = the stick, limited to the room the wall has (below)
    alt_ref    = clamp(alt_ref + climb * speed_scale * dt, min_alt, max_alt)
    alt_cmd_i += (clamp(v_up_i, +-MAX_VERT_MPS) + climb) * speed_scale * dt
    alt_cmd_i  = clamp(alt_cmd_i, max(min_alt, alt_ref - leash),
                                  min(max_alt, alt_ref + leash))

`alt_ref` is the swarm's centroid altitude captured on entry and then moved by
the climb stick, so the operator keeps authority over the whole wall while no
single drone can wander more than `leash` from it.

The stick moves the wall as a RIGID BODY: one `climb` for the reference and
for every setpoint, and only as far as the wall has room. Stick up, the room
is max_alt minus the HIGHEST setpoint; stick down, it is the LOWEST setpoint
minus min_alt. So the wall stops when its first drone reaches the limit, with
its shape intact, and `alt_ref` stops short of the limit by that drone's
offset. A stick that is added to every setpoint and then clamped away at the
limit cancels v_up there, and the wall goes flat against the ceiling (or the
floor); see `SwarmPlane._limit_stick`.

This is the first per-drone vertical control in the repo. With plane mode OFF
none of it runs: the caller keeps its single shared `target_alt` and its plain
(north, east) call, so the horizontal path is bit-identical to before.

Deviations from the sim, and why
--------------------------------
  - ENTRY STAGGER. At the instant of the flip every drone is at the same
    altitude, so in the wall's own axes the swarm is a horizontal LINE — a
    saddle configuration this fleet is already known to get stuck in. The sim
    gets away with it (fast, noisy drones); real ones may never unfold. So
    `enter()` seeds alternating +-0.5*d_ref vertical offsets by along-wall rank
    to break the symmetry.
  - EXIT RAMP. Handing straight back to a shared `target_alt` would step every
    drone's setpoint by metres at once and let the flight controller fly it at
    whatever rate it likes. `exit_ramp()` converges the per-drone setpoints onto
    their mean at MAX_VERT_MPS first; the caller hands back when it reports done.
  - AZIMUTH FROM THE STICK, not from a drone's compass. The sim low-passes an
    anchor aircraft's heading. Telemetry heading here is only ~4-5 Hz and this
    fleet has a logged incident (2026-07-05) of aircraft executing velocity
    commands rotated 90-180 deg from suspected FC compass error — that sensor
    must not be in the formation-geometry loop. psi = the caller's
    stick-integrated `target_yaw`, which is PC-owned and authoritative. With
    heading mode `manual` every drone then holds psi, which reproduces the sim's
    yaw lock (all noses along the wall normal) for free.
  - PLANE GAIN IS CLAMPED AND IN PHYSICAL UNITS. The C# `c_plane` is not divided
    by ScaleFactor while cohesion is, so its default 1.0 turns a 10 m offset into
    10 m/s of demand — instant saturation against MAX_CMD_MPS = 6. Here the gain
    is m/s per metre of offset and the term is clamped to MAX_PLANE_MPS, which is
    also what keeps obstacle/geofence avoidance (unprojected, horizontal, and
    therefore partly opposed to the restoring pull) the stronger authority.

Known hazards this module does NOT solve (caller's job)
-------------------------------------------------------
  - Two drones separated ONLY along the normal project to the same in-plane
    point: the cohesion force vanishes (zero-length relative vector) while the
    plane term pulls both onto the plane, i.e. toward each other. The caller's
    minimum-separation failsafe must be 3D, and it must be 3D anyway or a
    forming wall trips it instantly (drones 8 m apart vertically are ~0 m apart
    horizontally).
  - Rotor downwash. A 90 deg wall puts drones directly above one another; the sim
    models none of it.
  - Telemetry `alt` is takeoff-relative per aircraft, so the true vertical gap
    between two drones is (alt_i - alt_j) + (ground_i - ground_j). Launch from
    one flat pad. `alt_spread()` measures the observable part of this so the
    caller can gate entry on it.

Pure Python, no ds_wrapper import — testable on any Python
(python swarm_plane.py runs a self-check).
"""

import math

# Restoring pull onto the plane: m/s of horizontal command per metre of
# out-of-plane offset. DEFAULT seeds meta["plane_gain"] via --plane-gain;
# MIN/MAX bound both the CLI value and the GUI's live edits (swarm_gui.py
# validates against these same constants).
DEFAULT_PLANE_GAIN = 0.25
PLANE_GAIN_MIN = 0.02
PLANE_GAIN_MAX = 1.0

# Hard cap on the restoring term (m/s). Well under MAX_CMD_MPS (6.0) and under
# the obstacle/geofence term's authority, so avoidance always wins the argument
# when a repulsion pushes a drone out of the plane.
MAX_PLANE_MPS = 1.5

# Cap on the commanded climb/descent rate of one drone's altitude setpoint
# (m/s). The flight controller closes the position loop at its own rate; this
# bounds how fast we can ask it to.
MAX_VERT_MPS = 1.0

# How far a drone's altitude setpoint may sit from the wall's reference altitude
# (m). Bounds the wall's vertical extent and stops a runaway climb/descent.
# The sim uses 30 m; smaller here because our altitude band is 1-30 m total.
DEFAULT_PLANE_LEASH_M = 12.0

# Entry gate: all drones have been commanded the SAME shared altitude while
# horizontal, so the spread of their REPORTED altitudes is a direct measure of
# takeoff-frame bias plus tracking error. Above this (m), a wall built in
# altitude space would be skewed and 3D separation wrong by the same amount, so
# the caller refuses to enter plane mode.
ALT_SPREAD_GATE_M = 3.0

# Downwash advisory (m): a pair closer than this HORIZONTALLY with a nonzero
# altitude difference has the upper drone's prop wash over the lower one. The
# caller warns, it never stops the swarm.
DOWNWASH_RADIUS_M = 2.0

# Entry stagger as a fraction of the physical spacing target.
_STAGGER_FRAC = 0.5

# Altitude finite-difference low-pass (s) for the in-plane vertical velocity.
# Telemetry vz is ~1-2 Hz and documented as near-useless, so the vertical
# component of the velocity-consensus term is derived from reported altitude.
_ALT_RATE_FILTER_S = 0.5


def plane_basis(azimuth_deg):
    """Return (n, e1) for the vertical plane facing `azimuth_deg`.

    Each is a (north, east) unit 2-vector; the third basis vector e2 is world
    up = (0, 0, 1) and is implicit everywhere below. `n` is the wall normal
    (the compass direction it faces), `e1` the along-wall horizontal axis.
    """
    psi = math.radians(azimuth_deg)
    sin_p, cos_p = math.sin(psi), math.cos(psi)
    return (cos_p, sin_p), (-sin_p, cos_p)


def alt_spread(alts):
    """max - min over `alts` (m); 0.0 for fewer than two samples."""
    vals = [a for a in alts if a is not None]
    if len(vals) < 2:
        return 0.0
    return max(vals) - min(vals)


class SwarmPlane:
    """Per-swarm stateful vertical-plane controller.

    Lifecycle mirrors the heading modes: construct once, `enter()` on the
    rising edge of (plane mode AND swarming), `update()` once per control tick
    while active, `exit_ramp()` on the falling edge, then keep calling
    `update()` until `ramping` clears before handing the vertical channel back
    to the caller's shared altitude target.
    """

    def __init__(self, gain=DEFAULT_PLANE_GAIN, leash_m=DEFAULT_PLANE_LEASH_M,
                 min_alt=1.0, max_alt=30.0):
        self.gain = gain
        self.leash_m = leash_m
        self.min_alt = min_alt
        self.max_alt = max_alt

        self.active = False
        self.ramping = False        # exit ramp in progress (vertical still ours)
        self.azimuth_deg = 0.0      # psi, published for the GUI
        self.alt_ref = None         # wall reference altitude (leash centre)
        self.alt_cmd = {}           # drone_id -> commanded altitude (m)
        self.offsets = {}           # drone_id -> out-of-plane offset a0 (m)
        self._alt_rate = {}         # drone_id -> filtered d(alt)/dt (m/s)
        self._last_alt = {}         # drone_id -> previous reported alt (m)

    # ---- lifecycle ----

    def reset(self):
        """Drop all state. Call when the mode is (re-)armed so a stale wall
        reference or filter state cannot carry over."""
        self.active = False
        self.ramping = False
        self.alt_ref = None
        self.alt_cmd = {}
        self.offsets = {}
        self._alt_rate = {}
        self._last_alt = {}

    def enter(self, positions_ne, alts, azimuth_deg, d_ref_m):
        """Build the wall. Seeds the reference altitude and per-drone setpoints.

        Args:
            positions_ne: {drone_id: (north_m, east_m)} — drones with a fix.
            alts:         {drone_id: alt_m} reported altitudes.
            azimuth_deg:  initial plane azimuth (compass deg) = target_yaw.
            d_ref_m:      PHYSICAL spacing target (m), for the entry stagger.

        Returns the seeded {drone_id: alt_cmd_m}. The caller should gate on
        `alt_spread(alts) <= ALT_SPREAD_GATE_M` before calling this.
        """
        self.reset()
        self.active = True
        self.azimuth_deg = azimuth_deg
        _, e1 = plane_basis(azimuth_deg)

        have = [did for did in positions_ne if alts.get(did) is not None]
        if not have:
            # Nothing to anchor on; enter inert and let update() seed lazily.
            return {}
        self.alt_ref = sum(alts[did] for did in have) / len(have)

        # Entry stagger: rank along the wall and alternate the vertical offset.
        # A wall seeded flat is a horizontal line in its own axes — a saddle the
        # cohesion law has no gradient to leave. Alternating +-0.5*d_ref gives
        # it one.
        stagger = _STAGGER_FRAC * d_ref_m
        ranked = sorted(have, key=lambda d: (positions_ne[d][0] * e1[0]
                                             + positions_ne[d][1] * e1[1]))
        for rank, did in enumerate(ranked):
            offset = stagger * (0.5 if rank % 2 == 0 else -0.5)
            self.alt_cmd[did] = self._bound_alt(self.alt_ref + offset)
            self._last_alt[did] = alts[did]
            self._alt_rate[did] = 0.0
        return dict(self.alt_cmd)

    def exit_ramp(self):
        """Leave plane mode. The per-drone setpoints converge onto their mean at
        MAX_VERT_MPS over the following ticks; `ramping` stays True until they
        agree, and the caller must keep using our altitudes until then."""
        self.active = False
        self.ramping = bool(self.alt_cmd)
        if self.ramping:
            self.alt_ref = (sum(self.alt_cmd.values()) / len(self.alt_cmd))

    # ---- per-tick ----

    def update(self, olfati, positions_ne, alts, vels_ne, azimuth_deg,
               d_ref, stick_climb_mps, dt, speed_scale=1.0, exclude=()):
        """Advance one tick.

        Args:
            olfati:          the shared OlfatiSaber instance (used unmodified;
                             we only hand it in-plane 2D coordinates).
            positions_ne:    {drone_id: (north_m, east_m)}.
            alts:            {drone_id: alt_m} reported altitudes.
            vels_ne:         {drone_id: (vn, ve)} m/s world frame.
            azimuth_deg:     plane azimuth (compass deg) = the caller's
                             stick-integrated target_yaw. Read live, so the yaw
                             stick re-aims the wall.
            d_ref:           spacing target in SCALED units (as the 2D path).
            stick_climb_mps: operator climb command (m/s). Moves the whole
                             wall as a rigid body (the reference and every
                             setpoint by the same amount), and only as far as
                             its highest setpoint has room below max_alt or
                             its lowest above min_alt.
            dt:              seconds since the previous call.
            speed_scale:     --slow scale, applied to the vertical channel (the
                             caller applies it to the horizontal command).
            exclude:         drone ids that must not act as neighbours
                             (geofence-breached hoverers).

        Returns {drone_id: (v_north, v_east, alt_cmd_m, v_up)} for every drone
        in positions_ne with a reported altitude. v_north/v_east are the swarm
        correction only — the caller still adds the stick velocity, the obstacle
        term, and its own clamp/scale, exactly as on the horizontal path.
        """
        if self.ramping and not self.active:
            return self._ramp_tick(dt, speed_scale)

        self.azimuth_deg = azimuth_deg
        n_hat, e1 = plane_basis(azimuth_deg)
        excl = set(exclude)

        have = [did for did in sorted(positions_ne)
                if alts.get(did) is not None and did not in excl]
        if not have:
            return {}

        # In-plane coordinates and the out-of-plane offset.
        coords = {}
        for did in have:
            nn, ee = positions_ne[did]
            a1 = nn * e1[0] + ee * e1[1]
            a0 = nn * n_hat[0] + ee * n_hat[1]
            coords[did] = (a1, alts[did], a0)
        self.offsets = {did: coords[did][2] for did in have}

        # Wall reference altitude: seeded on entry, then moved by the stick. The
        # leash is measured against it, so the operator raises/lowers the whole
        # wall rather than fighting the leash.
        if self.alt_ref is None:
            self.alt_ref = sum(alts[did] for did in have) / len(have)

        # The setpoint each drone starts this tick from. A drone that joined
        # late (GPS reacquired) has none yet and starts where it is.
        start_alt = {}
        for did in have:
            alt = self.alt_cmd.get(did)
            start_alt[did] = alts[did] if alt is None else alt

        # The stick moves the wall as a rigid body: ONE climb rate for the
        # reference and for every setpoint, limited to the room the wall has
        # (_limit_stick). The reference's own band clamp stays as a backstop:
        # no setpoint gets more stick than the reference took (_advance_ref).
        wall_climb_mps = self._advance_ref(
            self._limit_stick(stick_climb_mps, speed_scale, dt,
                              start_alt.values()),
            speed_scale, dt)

        # Plane offset target: the swarm's centroid projected onto the normal.
        # Zero-sum, so the wall cannot drift along its own normal.
        a0_target = sum(coords[did][2] for did in have) / len(have)

        # In-plane velocities. Along-wall from telemetry; vertical from a
        # filtered altitude finite difference (telemetry vz is ~1-2 Hz).
        planar_vel = {}
        for did in have:
            vn, ve = vels_ne.get(did, (0.0, 0.0))
            w1 = vn * e1[0] + ve * e1[1]
            planar_vel[did] = (w1, self._alt_rate_of(did, alts[did], dt))

        out = {}
        for did in have:
            a1, a2, a0 = coords[did]
            neighbours = [((coords[j][0], coords[j][1]), planar_vel[j])
                          for j in have if j != did]
            f1, f2 = olfati.GetSwarmAcceleration(
                (a1, a2), planar_vel[did], neighbours, d_ref=d_ref)

            # Restoring pull onto the plane, along the (horizontal) normal.
            plane_term = _clamp(self.gain * (a0_target - a0),
                                -MAX_PLANE_MPS, MAX_PLANE_MPS)

            # Map the in-plane along-wall force and the normal-direction
            # restoring term back into world north/east.
            v_n = f1 * e1[0] + plane_term * n_hat[0]
            v_e = f1 * e1[1] + plane_term * n_hat[1]

            v_up = _clamp(f2, -MAX_VERT_MPS, MAX_VERT_MPS)
            # v_up is this drone's own; wall_climb_mps is the same for all and
            # fits in the wall's room, so what the clamp below takes off at a
            # limit is a drone's own v_up, not the stick.
            alt = start_alt[did] + (v_up + wall_climb_mps) * speed_scale * dt
            alt = self._bound_alt(alt, leashed=True)
            self.alt_cmd[did] = alt

            out[did] = (v_n, v_e, alt, v_up)

        # Drop state for drones that left the snapshot, so a rejoin starts clean.
        for did in list(self.alt_cmd):
            if did not in have:
                self.alt_cmd.pop(did, None)
                self._alt_rate.pop(did, None)
                self._last_alt.pop(did, None)
        return out

    def _ramp_tick(self, dt, speed_scale):
        """Exit ramp: converge the per-drone setpoints onto their mean at
        MAX_VERT_MPS. Horizontal correction is zero — the plane is gone, the
        caller's normal 2D path is already producing the horizontal command."""
        step = MAX_VERT_MPS * max(speed_scale, 1e-3) * dt
        target = self.alt_ref if self.alt_ref is not None else 0.0
        done = True
        out = {}
        for did, alt in list(self.alt_cmd.items()):
            err = target - alt
            if abs(err) <= step:
                alt = target
            else:
                alt += step if err > 0 else -step
                done = False
            alt = self._bound_alt(alt)
            self.alt_cmd[did] = alt
            out[did] = (0.0, 0.0, alt, 0.0)
        if done:
            self.ramping = False
        return out

    # ---- helpers ----

    def _limit_stick(self, stick_climb_mps, speed_scale, dt, setpoints):
        """The climb stick (m/s), limited to the room the wall has this tick.

        The wall moves with the stick as a rigid body, so it may move only as
        far as its extreme setpoint has room:
          - stick up:   room = max_alt - the HIGHEST of `setpoints`;
          - stick down: room = the LOWEST of `setpoints` - min_alt.
        Returns the stick itself (the same float, so a climb or descent away
        from the limits is unchanged to the bit) when its step fits in the
        room, else the rate that uses up exactly the room; 0.0 when there is
        none. The room is never negative: a setpoint outside the band does
        not turn the stick round.

        Only the limit the stick points AT is looked at. A drone that sits on
        the ceiling does not limit a down stick, and the reverse.

        `setpoints` are the setpoints this tick starts from, of the drones
        this tick commands:
          - a drone in `exclude` (geofence-breached) is not commanded here and
            is NOT counted, also on the tick it is first excluded, when its
            old setpoint is still stored;
          - a late joiner IS counted, at the reported altitude its setpoint
            starts from: it gets the same stick as the rest, so it needs the
            same room. If it joins outside the band, the stick toward that
            limit is held at 0 for as long as its (clamped) setpoint stays on
            the limit, as for any other drone there.

        Why (sim commit 518f532e, VelocityControl's height loop): a stick that
        is added to every setpoint and then clamped away at the ceiling
        cancels the swarm's own v_up there. Full stick is 2 m/s
        (joystick_controller.VERT_RATE_MPS) and v_up is capped at
        MAX_VERT_MPS = 1 m/s, so the sum never goes negative, no drone can
        move down, and every setpoint ratchets up to the ceiling: the wall
        goes flat against it.

        Differences from the sim, all deliberate:
          - The sim drops the stick once the wall's REFERENCE altitude is
            pinned at the ceiling. The reference is the wall's centre, so the
            stick then stays on for the last half-wall of climb while the
            upper drones are already clamped, and the wall is squeezed for
            that long (measured here, 5 drones: 7.79 m between drones down to
            4.24 m at the floor, beside the 3 m min-separation failsafe).
            With the room rule nothing is ever clamped off the stick, so
            there is no squeeze.
          - The sim found that gating each drone's OWN stick on its OWN
            setpoint is worse than no gate: v_up moves the setpoint a tick's
            worth off the cap, that dip turns the stick back on for that
            drone, and the others still get the full stick. Here the dip
            gives room to the WHOLE wall, which moves up by exactly that room
            and no more. The wall's shape changes only by v_up.
          - The floor is handled like the ceiling. The sim still goes flat
            against its MinHeight floor.
        """
        step = stick_climb_mps * speed_scale * dt
        if step > 0.0:
            room = self.max_alt - max(setpoints)
            if step <= room:
                return stick_climb_mps
            return max(room, 0.0) / (speed_scale * dt)
        if step < 0.0:
            room = min(setpoints) - self.min_alt
            if -step <= room:
                return stick_climb_mps
            return -max(room, 0.0) / (speed_scale * dt)
        return stick_climb_mps      # no step this tick (stick 0, or dt 0)

    def _advance_ref(self, stick_climb_mps, speed_scale, dt):
        """Move the wall's reference altitude with the (room-limited) climb
        stick for one tick and return the climb rate (m/s, before
        `speed_scale`, like the stick) the reference actually took.

        This is the backstop behind _limit_stick. The reference keeps its own
        band clamp, and no setpoint gets more stick than the reference took:
          - reference free:   the stick, exactly (the same float);
          - reference pinned: 0.0, at max_alt with the stick up or at min_alt
                              with it down;
          - the tick it arrives: the part of the stick that fitted.
        With the room rule the reference normally stops short of the band
        (by its highest / lowest drone's offset), so this bites only when the
        reference is not inside the wall, for example a reference seeded
        outside the band.
        """
        prev = self.alt_ref
        want = prev + stick_climb_mps * speed_scale * dt
        self.alt_ref = self._bound_alt(want)
        if self.alt_ref == want:
            return stick_climb_mps
        # Clamped. Count only movement in the stick's direction and no more
        # than the stick asked for: a reference found outside the band (it is
        # seeded from the reported altitudes, unbounded) snaps back into it,
        # and that snap is not a climb command.
        step_s = speed_scale * dt
        if stick_climb_mps == 0.0 or step_s <= 0.0:
            return 0.0
        took = (self.alt_ref - prev) / step_s
        if stick_climb_mps > 0.0:
            return _clamp(took, 0.0, stick_climb_mps)
        return _clamp(took, stick_climb_mps, 0.0)

    def _bound_alt(self, alt, leashed=False):
        lo, hi = self.min_alt, self.max_alt
        if leashed and self.alt_ref is not None:
            lo = max(lo, self.alt_ref - self.leash_m)
            hi = min(hi, self.alt_ref + self.leash_m)
        if lo > hi:          # leash pushed outside the band: band wins
            lo = hi = min(max(self.alt_ref or lo, self.min_alt), self.max_alt)
        return _clamp(alt, lo, hi)

    def _alt_rate_of(self, did, alt, dt):
        prev = self._last_alt.get(did)
        self._last_alt[did] = alt
        if prev is None or dt <= 0.0:
            return self._alt_rate.setdefault(did, 0.0)
        raw = (alt - prev) / dt
        cur = self._alt_rate.get(did, 0.0)
        alpha = 1.0 - math.exp(-dt / _ALT_RATE_FILTER_S)
        cur += alpha * (raw - cur)
        self._alt_rate[did] = cur
        return cur

    def status(self):
        """Snapshot for meta/the GUI (plain JSON-able types)."""
        return {
            "on": self.active,
            "ramping": self.ramping,
            "az": round(self.azimuth_deg, 1),
            "gain": round(self.gain, 3),
            "leash": round(self.leash_m, 1),
            "alt_ref": None if self.alt_ref is None else round(self.alt_ref, 2),
            "offsets": {str(d): round(v, 2) for d, v in self.offsets.items()},
            "alt_cmd": {str(d): round(v, 2) for d, v in self.alt_cmd.items()},
        }


def _clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def separation_3d(pos_a, alt_a, pos_b, alt_b):
    """True 3D separation (m) between two drones.

    math.hypot takes exactly two args on Python 3.7 (the wrapper pins 3.7), so
    this is spelled out rather than hypot(dn, de, dalt).
    """
    dn = pos_a[0] - pos_b[0]
    de = pos_a[1] - pos_b[1]
    du = (alt_a or 0.0) - (alt_b or 0.0)
    return math.sqrt(dn * dn + de * de + du * du)


if __name__ == "__main__":
    # Self-check (no hardware, any Python): basis, projection round-trip, the
    # restoring term, wall unfolding from a staggered start, leash/band clamps,
    # the wall flown into the ceiling and the floor (no squeeze, stick reversal,
    # who is counted in the room), the exit ramp, and 3D separation.
    from olfati_saber import OlfatiSaber

    # --- basis: orthonormal at several azimuths, and matches the doc formulas
    for az in (0.0, 37.0, 90.0, 180.0, -125.0):
        n_hat, e1 = plane_basis(az)
        assert abs(n_hat[0] ** 2 + n_hat[1] ** 2 - 1.0) < 1e-12
        assert abs(e1[0] ** 2 + e1[1] ** 2 - 1.0) < 1e-12
        assert abs(n_hat[0] * e1[0] + n_hat[1] * e1[1]) < 1e-12
    n_hat, e1 = plane_basis(0.0)          # facing north
    assert abs(n_hat[0] - 1.0) < 1e-12 and abs(n_hat[1]) < 1e-12
    assert abs(e1[0]) < 1e-12 and abs(e1[1] - 1.0) < 1e-12
    n_hat, e1 = plane_basis(90.0)         # facing east
    assert abs(n_hat[0]) < 1e-12 and abs(n_hat[1] - 1.0) < 1e-12
    assert abs(e1[0] + 1.0) < 1e-12 and abs(e1[1]) < 1e-12

    olfati = OlfatiSaber(scale=10.0)
    D_REF_M = 8.0
    d_ref = D_REF_M / olfati.scale
    DT = 0.05

    # --- entry: stagger breaks the flat (saddle) start
    pos = {1: (0.0, -8.0), 2: (0.0, 0.0), 3: (0.0, 8.0)}
    alts = {1: 10.0, 2: 10.0, 3: 10.0}
    plane = SwarmPlane(min_alt=1.0, max_alt=30.0)
    seeded = plane.enter(pos, alts, 0.0, D_REF_M)   # wall faces north
    assert len(seeded) == 3
    assert abs(plane.alt_ref - 10.0) < 1e-9
    assert alt_spread(seeded.values()) > 1.0, seeded   # not flat any more
    assert alt_spread(alts.values()) < 1e-9            # gate would have passed

    # --- a drone off the plane is pulled back ALONG THE NORMAL only.
    # Wall faces north, so the normal is north: an offset drone gets a north
    # correction and (being alone on that axis) no along-wall one.
    solo = SwarmPlane()
    solo.enter({1: (0.0, 0.0), 2: (0.0, 0.0)}, {1: 10.0, 2: 10.0}, 0.0, D_REF_M)
    out = solo.update(olfati, {1: (6.0, 0.0), 2: (-6.0, 0.0)},
                      {1: 10.0, 2: 10.0}, {1: (0.0, 0.0), 2: (0.0, 0.0)},
                      0.0, d_ref, 0.0, DT)
    assert out[1][0] < -0.1, out[1]     # north of the plane -> pushed south
    assert out[2][0] > 0.1, out[2]      # south of it -> pushed north
    assert abs(out[1][1]) < 1e-9 and abs(out[2][1]) < 1e-9   # no east term
    assert abs(out[1][0] + out[2][0]) < 1e-9                 # zero-sum
    # Same geometry with the wall facing east puts the whole correction on east.
    out = solo.update(olfati, {1: (0.0, 6.0), 2: (0.0, -6.0)},
                      {1: 10.0, 2: 10.0}, {1: (0.0, 0.0), 2: (0.0, 0.0)},
                      90.0, d_ref, 0.0, DT)
    assert abs(out[1][0]) < 1e-9 and out[1][1] < -0.1, out[1]
    # Restoring term is clamped.
    out = solo.update(olfati, {1: (500.0, 0.0), 2: (-500.0, 0.0)},
                      {1: 10.0, 2: 10.0}, {1: (0.0, 0.0), 2: (0.0, 0.0)},
                      0.0, d_ref, 0.0, DT)
    assert abs(out[1][0]) <= MAX_PLANE_MPS + 1e-9, out[1]

    # --- the wall unfolds: settle the 3-drone swarm and check it ends up
    # spread VERTICALLY (in-plane) and flat against the normal.
    plane = SwarmPlane(min_alt=1.0, max_alt=30.0)
    plane.enter(pos, alts, 0.0, D_REF_M)
    cur_pos = dict(pos)
    cur_alt = dict(plane.alt_cmd)
    for _ in range(4000):
        res = plane.update(olfati, cur_pos, cur_alt,
                           {d: (0.0, 0.0) for d in cur_pos},
                           0.0, d_ref, 0.0, DT)
        # Kinematic drones: horizontal follows the command, altitude tracks the
        # setpoint immediately (the real FC lags; this is a math check).
        for did, (v_n, v_e, alt_c, _v_up) in res.items():
            nn, ee = cur_pos[did]
            cur_pos[did] = (nn + v_n * DT, ee + v_e * DT)
            cur_alt[did] = alt_c
    assert alt_spread(cur_alt.values()) > 4.0, cur_alt      # a real wall
    assert max(abs(v) for v in plane.offsets.values()) < 0.5, plane.offsets
    # Spacing settled near the target (in-plane, so 3D too — offsets are ~0).
    ids = sorted(cur_pos)
    dists = [separation_3d(cur_pos[a], cur_alt[a], cur_pos[b], cur_alt[b])
             for i, a in enumerate(ids) for b in ids[i + 1:]]
    assert min(dists) > 3.0, dists
    # Every drone stayed inside the band and the leash.
    for did, a in cur_alt.items():
        assert 1.0 <= a <= 30.0, (did, a)
        assert abs(a - plane.alt_ref) <= DEFAULT_PLANE_LEASH_M + 1e-6, (did, a)

    # --- stick climb moves the whole wall, leash rides along
    before = plane.alt_ref
    for _ in range(40):     # 2 s at +1 m/s
        plane.update(olfati, cur_pos, cur_alt,
                     {d: (0.0, 0.0) for d in cur_pos}, 0.0, d_ref, 1.0, DT)
        cur_alt = dict(plane.alt_cmd)
    assert plane.alt_ref > before + 1.5, (before, plane.alt_ref)

    # --- ceiling/floor win over the leash
    tight = SwarmPlane(min_alt=1.0, max_alt=6.0)
    tight.enter({1: (0.0, 0.0)}, {1: 5.0}, 0.0, D_REF_M)
    for _ in range(200):
        tight.update(olfati, {1: (0.0, 0.0)}, {1: 5.0}, {1: (0.0, 0.0)},
                     0.0, d_ref, 5.0, DT)   # slam the climb stick
    assert tight.alt_cmd[1] <= 6.0 + 1e-9, tight.alt_cmd

    # --- the wall at the altitude limits (sim commit 518f532e; here the wall
    # moves with the stick as a rigid body, see SwarmPlane._limit_stick)
    # Same kinematic harness as above: horizontal follows the command, altitude
    # tracks the setpoint at once.
    def fly(wall, w_pos, w_alt, stick, ticks, scale=1.0, on_tick=None):
        for _ in range(ticks):
            before_cmd = dict(wall.alt_cmd)
            before_ref = wall.alt_ref
            res = wall.update(olfati, w_pos, w_alt,
                              {d: (0.0, 0.0) for d in w_pos},
                              0.0, d_ref, stick, DT, speed_scale=scale)
            for did, (v_n, v_e, alt_c, _v_up) in res.items():
                nn, ee = w_pos[did]
                w_pos[did] = (nn + v_n * DT, ee + v_e * DT)
                w_alt[did] = alt_c
            if on_tick is not None:
                on_tick(before_cmd, before_ref, res)

    def settled_wall(start_alt, min_alt, max_alt, n=3):
        wall = SwarmPlane(min_alt=min_alt, max_alt=max_alt)
        w_pos = {i + 1: (0.0, 8.0 * (i - 1)) for i in range(n)}
        wall.enter(w_pos, {d: start_alt for d in w_pos}, 0.0, D_REF_M)
        w_alt = dict(wall.alt_cmd)
        fly(wall, w_pos, w_alt, 0.0, 4000)
        return wall, w_pos, w_alt

    def min_sep(w_pos, w_alt):
        dids = sorted(w_pos)
        return min(separation_3d(w_pos[i], w_alt[i], w_pos[j], w_alt[j])
                   for k, i in enumerate(dids) for j in dids[k + 1:])

    FULL_STICK_MPS = 2.0     # joystick_controller.VERT_RATE_MPS at full stick
    HOLD_TICKS = 1200        # 60 s, the sim's bench arm
    # The 5-drone wall still creeps by about a centimetre after its 200 s of
    # settling; anything the stick did to the wall would be far above this.
    NO_SQUEEZE_M = 0.05

    # Full stick held for 60 s into the ceiling, and into the floor, with 3
    # and with 5 drones. The wall must arrive on the limit and keep its shape
    # all the way: no squeeze, not even on the way. (Raw stick in every
    # setpoint: spread 0.00 m in all four. Stick dropped when the REFERENCE
    # is pinned: the 5-drone wall's closest pair goes from 7.79 m to 6.47 m at
    # the ceiling and to 4.24 m at the floor on the way.)
    for n in (3, 5):
        for name, start_alt, lo, hi, stick in (
                ("ceiling 20 m", 10.0, 1.0, 20.0, FULL_STICK_MPS),
                ("floor 1 m", 12.0, 1.0, 30.0, -FULL_STICK_MPS)):
            wall, w_pos, w_alt = settled_wall(start_alt, lo, hi, n)
            spread_free = alt_spread(w_alt.values())
            sep_free = min_sep(w_pos, w_alt)
            assert spread_free > 4.0, w_alt
            worst = [spread_free, sep_free]

            def watch(_cmd, _ref, _res, w_pos=w_pos, w_alt=w_alt, worst=worst):
                worst[0] = min(worst[0], alt_spread(w_alt.values()))
                worst[1] = min(worst[1], min_sep(w_pos, w_alt))
            fly(wall, w_pos, w_alt, stick, HOLD_TICKS, on_tick=watch)

            # Arrived: the extreme setpoint is on the limit, and the reference
            # stopped short of it by that drone's offset.
            if stick > 0.0:
                assert abs(max(w_alt.values()) - hi) < 1e-9, w_alt
                assert wall.alt_ref < hi - 1.0, wall.alt_ref
            else:
                assert abs(min(w_alt.values()) - lo) < 1e-9, w_alt
                assert wall.alt_ref > lo + 1.0, wall.alt_ref
            assert worst[0] > spread_free - NO_SQUEEZE_M, (worst, spread_free)
            assert worst[1] > sep_free - NO_SQUEEZE_M, (worst, sep_free)
            print("  %d drones, %s, %+.0f m/s for 60 s: spread %.2f m free, "
                  "lowest %.2f m; closest pair %.2f m free, lowest %.2f m"
                  % (n, name, stick, spread_free, worst[0], sep_free,
                     worst[1]))

            # Reversal off the limit: the wall moves on the FIRST tick, by the
            # full stick, drone on the limit included. Nothing wound up.
            moved = []

            def reversed_ok(before_cmd, before_ref, res, stick=-stick,
                            wall=wall, moved=moved):
                assert wall.alt_ref == before_ref + stick * 1.0 * DT
                for did, (_n, _e, alt_c, v_up) in res.items():
                    want = before_cmd[did] + (v_up + stick) * 1.0 * DT
                    assert alt_c == want, (did, alt_c, want)
                    moved.append(did)
            fly(wall, w_pos, w_alt, -stick, 1, on_tick=reversed_ok)
            assert len(moved) == n, moved

    # The exit ramp from a wall that sits on a limit is what it always was:
    # onto the mean, at MAX_VERT_MPS, and the stick does nothing to it.
    fly(wall, w_pos, w_alt, -FULL_STICK_MPS, 200)       # back onto the floor
    assert abs(min(w_alt.values()) - 1.0) < 1e-9, w_alt
    wall.exit_ramp()
    mean_alt = sum(wall.alt_cmd.values()) / len(wall.alt_cmd)
    assert wall.ramping and wall.alt_ref == mean_alt
    ramp_ticks = [0]

    def ramp_ok(before_cmd, _ref, res):
        for did, (v_n, v_e, alt_c, _v) in res.items():
            assert v_n == 0.0 and v_e == 0.0
            assert abs(alt_c - before_cmd[did]) <= MAX_VERT_MPS * DT + 1e-9
            assert abs(alt_c - mean_alt) <= abs(before_cmd[did] - mean_alt)
        ramp_ticks[0] += 1
    while wall.ramping and ramp_ticks[0] < 2000:
        fly(wall, w_pos, w_alt, FULL_STICK_MPS, 1, on_tick=ramp_ok)
    assert not wall.ramping and ramp_ticks[0] > 20, ramp_ticks
    assert all(a == mean_alt for a in wall.alt_cmd.values()), wall.alt_cmd

    # A wall the lattice has to re-form UNDER the ceiling, with the stick still
    # held: squeezed to 30 % against the cap, it must open again. The stick
    # must not hold the drones on the cap (that is the flat wall).
    wall, w_pos, w_alt = settled_wall(10.0, 1.0, 20.0)
    spread_free = alt_spread(w_alt.values())
    top = max(w_alt.values())
    for did in w_alt:
        w_alt[did] = 20.0 - 0.3 * (top - w_alt[did])
        wall.alt_cmd[did] = w_alt[did]
    spread_squeezed = alt_spread(w_alt.values())
    assert spread_squeezed < 0.31 * spread_free
    fly(wall, w_pos, w_alt, FULL_STICK_MPS, HOLD_TICKS)
    spread_open = alt_spread(w_alt.values())
    assert abs(max(w_alt.values()) - 20.0) < 1e-9, w_alt
    assert spread_open > 0.9 * spread_free, (spread_open, spread_free)
    print("  wall squeezed to %.2f m under the ceiling, stick held up 60 s: "
          "opens to %.2f m (free %.2f m)"
          % (spread_squeezed, spread_open, spread_free))

    # Who is counted in the room. One tick each, on a wall whose setpoints are
    # set by hand: drone 3 sits on the 20 m ceiling.

    def staged(cmds, who=pos):
        wall = SwarmPlane(min_alt=1.0, max_alt=20.0)
        wall.enter(who, {d: 10.0 for d in who}, 0.0, D_REF_M)
        wall.alt_cmd = dict(cmds)
        assert wall.alt_ref == 10.0
        return wall

    def one_tick(wall, where, cmds, stick, **kw):
        return wall.update(olfati, where, cmds, {d: (0.0, 0.0) for d in where},
                           0.0, d_ref, stick, DT, **kw)

    cmds = {1: 10.0, 2: 12.0, 3: 20.0}
    # Stick up: no room, so the stick moves nobody, and v_up still acts.
    wall = staged(cmds)
    res = one_tick(wall, pos, cmds, FULL_STICK_MPS)
    assert wall.alt_ref == 10.0
    for did in cmds:
        want = min(20.0, cmds[did] + (res[did][3] + 0.0) * 1.0 * DT)
        assert res[did][2] == want, (did, res[did], want)
    assert any(res[did][3] != 0.0 for did in cmds), res       # lattice alive
    # Stick down: the drone on the CEILING does not limit it.
    wall = staged(cmds)
    res = one_tick(wall, pos, cmds, -FULL_STICK_MPS)
    assert wall.alt_ref == 10.0 - FULL_STICK_MPS * DT
    for did in cmds:
        want = cmds[did] + (res[did][3] - FULL_STICK_MPS) * 1.0 * DT
        assert res[did][2] == want, (did, res[did], want)
    # Drone 3 excluded (geofence): it is not commanded and NOT counted, on the
    # very tick its old setpoint is still stored. The others get the stick.
    wall = staged(cmds)
    res = one_tick(wall, pos, cmds, FULL_STICK_MPS, exclude=(3,))
    assert set(res) == {1, 2} and wall.alt_ref == 10.0 + FULL_STICK_MPS * DT
    for did in (1, 2):
        want = cmds[did] + (res[did][3] + FULL_STICK_MPS) * 1.0 * DT
        assert res[did][2] == want, (did, res[did], want)
    # A late joiner (drone 9, no setpoint yet) IS counted, at the altitude it
    # reports: 0.02 m under the ceiling leaves 0.02 m of the 0.10 m step for
    # everybody.
    two = {1: pos[1], 2: pos[2]}
    with_9 = {1: pos[1], 2: pos[2], 9: (0.0, 16.0)}
    wall = staged({1: 10.0, 2: 12.0}, who=two)
    alts_9 = {1: 10.0, 2: 12.0, 9: 19.98}
    res = one_tick(wall, with_9, alts_9, FULL_STICK_MPS)
    assert abs(wall.alt_ref - 10.02) < 1e-9, wall.alt_ref
    for did in alts_9:
        want = min(20.0, alts_9[did] + res[did][3] * DT + 0.02)
        assert abs(res[did][2] - want) < 1e-9, (did, res[did], want)
    # It joins ABOVE the band: no room at all, and its setpoint starts on the
    # ceiling. Stick down is free.
    alts_9 = {1: 10.0, 2: 12.0, 9: 23.0}
    wall = staged({1: 10.0, 2: 12.0}, who=two)
    res = one_tick(wall, with_9, alts_9, FULL_STICK_MPS)
    assert wall.alt_ref == 10.0 and res[9][2] == 20.0, (wall.alt_ref, res[9])
    for did in (1, 2):
        want = alts_9[did] + (res[did][3] + 0.0) * 1.0 * DT
        assert res[did][2] == want, (did, res[did], want)
    wall = staged({1: 10.0, 2: 12.0}, who=two)
    res = one_tick(wall, with_9, alts_9, -FULL_STICK_MPS)
    assert wall.alt_ref == 10.0 - FULL_STICK_MPS * DT
    # It joins far BELOW the wall: an up stick has all its room.
    alts_9 = {1: 10.0, 2: 12.0, 9: 3.0}
    wall = staged({1: 10.0, 2: 12.0}, who=two)
    res = one_tick(wall, with_9, alts_9, FULL_STICK_MPS)
    assert wall.alt_ref == 10.0 + FULL_STICK_MPS * DT
    for did in alts_9:
        want = alts_9[did] + (res[did][3] + FULL_STICK_MPS) * 1.0 * DT
        assert res[did][2] == want, (did, res[did], want)

    # Away from the limits nothing changed, to the bit: every setpoint is the
    # old expression `prev + (v_up + stick) * speed_scale * dt`, and the
    # reference is `prev + stick * speed_scale * dt`.
    wall, w_pos, w_alt = settled_wall(15.0, 1.0, 30.0)
    checked = [0]
    for stick, scale, ticks in ((FULL_STICK_MPS, 1.0, 40), (-1.3, 1.0, 60),
                                (0.7, 0.3, 50), (-FULL_STICK_MPS, 0.3, 50),
                                (0.0, 1.0, 20)):
        def same_as_before(before_cmd, before_ref, res,
                           stick=stick, scale=scale):
            assert wall.alt_ref == before_ref + stick * scale * DT
            for did, (_n, _e, alt_c, v_up) in res.items():
                want = before_cmd[did] + (v_up + stick) * scale * DT
                assert alt_c == want, (did, alt_c, want)
                assert 1.0 < alt_c < 30.0                       # no band clamp
                assert abs(alt_c - wall.alt_ref) < wall.leash_m  # nor the leash
                checked[0] += 1
        fly(wall, w_pos, w_alt, stick, ticks, scale=scale,
            on_tick=same_as_before)
    assert checked[0] == 3 * 220, checked[0]

    # The room rule on its own, in stick units (m/s before --slow).
    edge = SwarmPlane(min_alt=1.0, max_alt=20.0)
    lim = edge._limit_stick
    assert lim(FULL_STICK_MPS, 1.0, DT, [10.0, 19.5]) == FULL_STICK_MPS
    assert abs(lim(FULL_STICK_MPS, 1.0, DT, [10.0, 19.97]) - 0.6) < 1e-9
    assert lim(FULL_STICK_MPS, 1.0, DT, [10.0, 20.0]) == 0.0
    assert lim(FULL_STICK_MPS, 1.0, DT, [10.0, 23.0]) == 0.0   # never negative
    assert lim(-FULL_STICK_MPS, 1.0, DT, [10.0, 20.0]) == -FULL_STICK_MPS
    assert abs(lim(-FULL_STICK_MPS, 1.0, DT, [1.04, 20.0]) + 0.8) < 1e-9
    assert lim(-FULL_STICK_MPS, 1.0, DT, [1.0, 12.0]) == 0.0
    assert lim(-FULL_STICK_MPS, 1.0, DT, [0.2, 12.0]) == 0.0
    assert lim(FULL_STICK_MPS, 1.0, DT, [1.0, 12.0]) == FULL_STICK_MPS
    assert lim(0.0, 1.0, DT, [20.0]) == 0.0
    assert lim(FULL_STICK_MPS, 1.0, 0.0, [20.0]) == FULL_STICK_MPS   # dt = 0
    # With room to spare the stick comes back as the SAME float, not as one
    # worked back from the step: step / (scale * dt) is not always the stick,
    # and the last bit matters for "unchanged away from the limits".
    probes = [(0.01 * k + 0.003, sc) for k in range(1, 200)
              for sc in (1.0, 0.3, 0.77)]
    assert any((x * sc * DT) / (sc * DT) != x for x, sc in probes)
    for x, sc in probes:
        assert lim(x, sc, DT, [10.0]) == x, (x, sc)
        assert lim(-x, sc, DT, [10.0]) == -x, (x, sc)
    # At --slow 0.5 the 0.03 m of room is 1.2 of the 2 m/s stick, and a
    # setpoint given that rate moves the same 0.03 m.
    took = lim(FULL_STICK_MPS, 0.5, DT, [19.97])
    assert abs(took - 1.2) < 1e-9 and abs(took * 0.5 * DT - 0.03) < 1e-12

    # The backstop: the reference keeps its own band clamp, and no setpoint
    # gets more stick than the reference took. Partial on the tick the
    # reference arrives, then 0, and the full stick again the moment it points
    # away from the limit.
    edge.alt_ref = 19.97
    took = edge._advance_ref(FULL_STICK_MPS, 1.0, DT)
    assert edge.alt_ref == 20.0 and abs(took - 0.6) < 1e-9, took
    assert edge._advance_ref(FULL_STICK_MPS, 1.0, DT) == 0.0
    assert edge._advance_ref(0.0, 1.0, DT) == 0.0
    assert edge._advance_ref(-FULL_STICK_MPS, 1.0, DT) == -FULL_STICK_MPS
    assert edge.alt_ref == 20.0 - FULL_STICK_MPS * DT
    edge.alt_ref = 1.04
    took = edge._advance_ref(-FULL_STICK_MPS, 1.0, DT)
    assert edge.alt_ref == 1.0 and abs(took + 0.8) < 1e-9, took
    assert edge._advance_ref(-FULL_STICK_MPS, 1.0, DT) == 0.0
    assert edge._advance_ref(FULL_STICK_MPS, 1.0, DT) == FULL_STICK_MPS
    # A reference seeded outside the band snaps into it; the snap is not stick.
    for stick, want in ((0.0, 0.0), (FULL_STICK_MPS, 0.0),
                        (-FULL_STICK_MPS, -FULL_STICK_MPS)):
        edge.alt_ref = 35.0
        assert edge._advance_ref(stick, 1.0, DT) == want, (stick, want)
        assert edge.alt_ref == 20.0
    edge.alt_ref = 19.0
    assert edge._advance_ref(FULL_STICK_MPS, 1.0, 0.0) == FULL_STICK_MPS
    assert edge.alt_ref == 19.0                 # dt = 0: nothing moves
    # In update(): the wall has 6 m of room, but its reference is pinned on
    # the ceiling (it is not inside the wall), so the stick moves nobody.
    cmds = {1: 10.0, 2: 12.0, 3: 14.0}
    wall = staged(cmds)
    wall.alt_ref = 20.0
    res = one_tick(wall, pos, cmds, FULL_STICK_MPS)
    assert wall.alt_ref == 20.0
    for did in cmds:
        want = cmds[did] + (res[did][3] + 0.0) * 1.0 * DT
        assert res[did][2] == want, (did, res[did], want)

    # --- exit ramp: rate-limited convergence onto the mean, then done
    plane.exit_ramp()
    assert plane.ramping and not plane.active
    target = plane.alt_ref
    spread0 = alt_spread(plane.alt_cmd.values())
    assert spread0 > 1.0, spread0
    prev = dict(plane.alt_cmd)
    ticks = 0
    while plane.ramping and ticks < 2000:
        res = plane.update(olfati, cur_pos, cur_alt,
                           {d: (0.0, 0.0) for d in cur_pos},
                           0.0, d_ref, 0.0, DT)
        for did, (v_n, v_e, alt_c, _v) in res.items():
            assert v_n == 0.0 and v_e == 0.0          # plane is gone
            assert abs(alt_c - prev[did]) <= MAX_VERT_MPS * DT + 1e-9
            prev[did] = alt_c
        ticks += 1
    assert not plane.ramping and ticks > 1, ticks
    assert alt_spread(plane.alt_cmd.values()) < 1e-6
    assert abs(list(plane.alt_cmd.values())[0] - target) < 1e-6

    # --- late joiner starts from its own altitude, not someone else's setpoint
    plane = SwarmPlane()
    plane.enter({1: (0.0, 0.0)}, {1: 10.0}, 0.0, D_REF_M)
    res = plane.update(olfati, {1: (0.0, 0.0), 9: (0.0, 8.0)},
                       {1: 10.0, 9: 17.0}, {1: (0.0, 0.0), 9: (0.0, 0.0)},
                       0.0, d_ref, 0.0, DT)
    assert abs(res[9][2] - 17.0) < 0.2, res[9]
    # A drone that leaves the snapshot loses its state.
    plane.update(olfati, {1: (0.0, 0.0)}, {1: 10.0}, {1: (0.0, 0.0)},
                 0.0, d_ref, 0.0, DT)
    assert 9 not in plane.alt_cmd

    # --- excluded (geofenced) drones are neither commanded nor neighbours
    plane = SwarmPlane()
    plane.enter(pos, alts, 0.0, D_REF_M)
    res = plane.update(olfati, pos, alts, {d: (0.0, 0.0) for d in pos},
                       0.0, d_ref, 0.0, DT, exclude=(3,))
    assert set(res) == {1, 2}, set(res)

    # --- 3D separation: stacked drones are NOT zero apart
    assert abs(separation_3d((0.0, 0.0), 10.0, (0.0, 0.0), 18.0) - 8.0) < 1e-9
    assert abs(separation_3d((3.0, 4.0), 5.0, (0.0, 0.0), 5.0) - 5.0) < 1e-9

    # --- alt_spread / gate helper
    assert abs(alt_spread([4.0, 9.5, 6.0]) - 5.5) < 1e-9
    assert alt_spread([7.0]) == 0.0 and alt_spread([]) == 0.0
    assert alt_spread([3.0, None, 4.5]) == 1.5

    print("swarm_plane self-check OK")
