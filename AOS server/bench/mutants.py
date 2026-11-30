"""
Does the bench still catch what it should? Planted faults (mutation check)
=========================================================================
    python bench/mutants.py              # every mutant (~2 h)
    python bench/mutants.py --only M01,N24
    python bench/mutants.py --only N32 -v   # with the assertions that failed
    python bench/mutants.py --list

Each mutant is one realistic fault in the flight code, the app or the bench's
inputs (a wrong field index, a dropped term, a missing failsafe step). For
each, the tracked files of this working tree are copied to a scratch folder,
the fault is applied there, and the checks expected to catch it run through
preflight_bench.py --only. A mutant the bench does not fail on is MISSED: a
fault of that kind would reach the field. The real tree is never modified.

Run it after changing the bench (a check that got weaker shows up here) or
after a refactor that moves a mutant's target text (it then reports STALE:
update the mutant, it is not a pass). Opt-in, not part of any tier: most
mutants need the ~3.5 min simulated flight. It started on 2026-11-25 as an
adversarial review of the new bench, which caught 4 of the first 21; see
TODO_NOTES.md (Build a pre-flight bench test).

Exit code: 0 when every mutant was caught, 1 otherwise, 2 on setup errors.
"""

import argparse
import glob
import os
import shutil
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
AOS = os.path.dirname(HERE)
REPO = os.path.dirname(AOS)
SIM_REPO = os.path.join(os.path.dirname(REPO), "vr_swarm_simulation")

SF = "AOS server/swarm_flocking.py"
JC = "AOS server/joystick_controller.py"
OS_ = "AOS server/olfati_saber.py"
# The sum of each drone's command terms (stick shields or slide, cohesion,
# obstacle force, damper, core, clamp, --slow). It was inline in
# swarm_flocking.run() until 2026-11-26.
LAW = "AOS server/swarm_law.py"
SP = "AOS server/swarm_plane.py"
APP = "lis-swarm-app/app/src/main/java/com/lisswarm/SwarmActivity.java"

# name: (what it breaks, checks expected to catch it, [(file, old, new)])
MUTANTS = {
    "M01": ("GUI Stop ignored by the controller", ["sitl_flight"], [(SF,
        '                swarming.clear()\n                print("[gui] STOP swarming")',
        '                print("[gui] STOP swarming")')]),
    "M02": ("min-separation only checks drones with adjacent ids",
            ["sitl_flight"], [(SF,
        "            tripped = None\n            for i, a in enumerate(ids_):\n                for b in ids_[i+1:]:",
        "            tripped = None\n            for i, a in enumerate(ids_):\n                for b in ids_[i+1:i+2]:")]),
    "M03": ("velocities rotated world->body before VS: (double rotation)",
            ["sitl_flight"], [(SF,
        "                    ctrl.set_velocity(v_n_total, v_e_total, cmd_yaw_rate, alt_cmd)",
        "                    _h = math.radians(hdg); ctrl.set_velocity(v_n_total*math.cos(_h)+v_e_total*math.sin(_h), -v_n_total*math.sin(_h)+v_e_total*math.cos(_h), cmd_yaw_rate, alt_cmd)")]),
    "M04": ("obstacle force's east term dropped", ["sitl_flight"], [(LAW,
        "v_e = st_e + c_e + o_e + d_e + k_e", "v_e = st_e + c_e + d_e + k_e")]),
    "M05": ("demostitch fan ignored (every drone flies the shared heading)",
            ["sitl_flight"], [(SF,
        "drone_target = stitch_targets.get(did, target_yaw)",
        "drone_target = target_yaw")]),
    "M06": ("joystick lost: the last stick is flown, not neutral",
            ["joystick_watchdog", "sitl_flight"],
        [("AOS server/udp_joystick_receiver.py",
          "        return (replace(self.last_js, linear_x=0.0, linear_y=0.0,\n                        linear_z=0.0, angular_z=0.0),",
          "        return (self.last_js,")]),
    "M07": ("altitude target no longer clamped to --max-alt", ["sitl_limits"],
            [(SF, "target_alt = max(MIN_ALT_M, min(max_alt,",
              "target_alt = max(MIN_ALT_M, min(1e9,")]),
    "M08": ("--slow no longer scales the velocity command", ["sitl_limits"],
            [(LAW, '"v_n": v_n * speed_scale, "v_e": v_e * speed_scale,',
              '"v_n": v_n, "v_e": v_e,')]),
    "M09": ("a fenced-out drone stays a flocking neighbour", ["sitl_flight"],
            [(SF, "if j != did and j not in removed]", "if j != did]")]),
    "M10": ("Start arms although the identity probe failed", ["sitl_flight"],
            [(SF, "                if not run_identity_check(swarm, cmd_sender, logger):\n                    refuse_start(",
              "                if not (run_identity_check(swarm, cmd_sender, logger) or True):\n                    refuse_start(")]),
    "M11": ("heading parsed from the gimbal_yaw field", ["unit", "sitl_flight"],
            [(JC, "'heading': float(parts[3]),", "'heading': float(parts[6]),")]),
    "M12": ("camera pose bearing taken from gimbal_yaw", ["sitl_flight"],
            [(SF, "pose_solver = CameraPoseSolver()",
              "pose_solver = CameraPoseSolver(yaw_source='gimbal')")]),
    "M13": ("geofence soft repulsion dropped from GetObstacleForce", ["unit"],
            [(OS_, "            fr = self._fence_frame(pos_ne, fence_ne)",
              "            fr = None")]),
    "M14": ("rotation check runs with drones too close", ["sitl_rotation"],
            [(SF, "                if dist < need:\n                    return self._refuse(",
              "                if False:\n                    return self._refuse(")]),
    "M15": ("app: DJI N/E axis transpose reverted", ["protocol"],
            [(APP, "param.setPitch(vsRoll);", "param.setPitch(vsPitch);"),
             (APP, "param.setRoll(vsPitch);", "param.setRoll(vsRoll);")]),
    "M16": ("app: RC lockout lets ENABLE_VS through", ["protocol"],
            [(APP, 'if (pcLockout && (command.startsWith("VS:") || command.equals("ENABLE_VS")',
              'if (pcLockout && (command.startsWith("VS:")')]),
    "M17": ("app: VS: yaw and altitude fields swapped", ["protocol"],
            [(APP, "vsYaw = Double.parseDouble(parts[2]);",
              "vsYaw = Double.parseDouble(parts[3]);"),
             (APP, "vsThrottle = Double.parseDouble(parts[3]);",
              "vsThrottle = Double.parseDouble(parts[2]);")]),
    "M18": ("GUI Stop button posts 'toggle'", ["gui"],
            [("AOS server/gui/index.html", "postCommand({ action: 'stop' })",
              "postCommand({ action: 'toggle' })")]),
    "M19": ("launcher's omit-when-default literal no longer the default",
            ["launchers"], [("AOS server/dji-flocking.ps1",
                             "if ($MinSeparation -ne 3.0)",
                             "if ($MinSeparation -ne 2.0)")]),
    "M20": ("obstacle force's north term sign flipped (walls attract)",
            ["sitl_flight"], [(LAW, "v_n = st_n + c_n + o_n + d_n + k_n",
                               "v_n = st_n + c_n - o_n + d_n + k_n")]),
    "M21": ("building footprints (polygon obstacles) ignored",
            ["sitl_flight"], [(SF,
        '            elif ob.get("vertices"):', "            elif False:")]),
    "N22": ("a frozen telemetry feed is never noticed", ["sitl_flight"],
            [(SF, "STALE_TELEMETRY_S = 1.5", "STALE_TELEMETRY_S = 1e9")]),
    "N23": ("a drone dropped from the swarm keeps its last command",
            ["sitl_flight"], [(SF, "drone.set_velocity(0.0, 0.0, 0.0, hold)",
                               "pass")]),
    "N24": ("Start enables VS before seeding each drone's altitude",
            ["sitl_limits"], [(SF,
        "drone.set_velocity(0.0, 0.0, 0.0, target_alt)", "pass")]),
    "N25": ("link diagnostics not resubscribed after an RC reconnect",
            ["sitl_flight"], [("AOS server/mqtt_command_sender.py",
                               "client.subscribe(DIAG_TOPIC, qos=0)", "pass")]),
    "N26": ("point-inwards toggle ignored", ["sitl_flight"],
            [(SF, "if pin != heading_ctrl.point_inwards:", "if False:")]),
    "N27": ("the controller stops passing the geofence to the avoidance force",
            ["sitl_flight"], [(LAW,
        "pos, vel, rects_ne, fence_ne, polys_ne, ells_ne)",
        "pos, vel, rects_ne, None, polys_ne, ells_ne)")]),
    "N28": ("the obstacle stick shield is skipped (full stick into walls)",
            # Two paths since the slide: slide_command() shields for the
            # ellipses and calls remove_inward for the rest. The same fault
            # is the raw stick on both.
            ["sitl_flight"], [
        (LAW, '        if t["slide_on"]:\n            st_n, st_e = slide_command(',
         '        if False:\n            st_n, st_e = slide_command('),
        (LAW, "st_n, st_e = remove_inward(v_n_des, v_e_des, frames)",
         "st_n, st_e = v_n_des, v_e_des")]),
    "N29": ("the neighbour stick shield never engages",
            ["sitl_flight"], [(LAW,
        "if (horizontal and s.nbr_gap > 0 and s.nbr_decel > 0",
        "if (False and s.nbr_gap > 0 and s.nbr_decel > 0")]),
    "N30": ("obstacles never avoided as their ellipse (flat faces stall)",
            ["sitl_flight"], [(SF,
        "ell = avoidance_ellipse(ob, ell_cap, ell_excess)", "ell = None")]),
    "N31": ("the inside-obstacle Start gate ignores avoidance ellipses",
            ["sitl_flight"], [(SF,
        "ell = avoidance_ellipse(ob, ellipse_cap, ellipse_max_excess_m)",
        "ell = None")]),
    # 2026-11-26: the composed law (swarm_law.py), the slide, the lone hull
    # drone, the look-direction gap fill, the wall at the ceiling, the yaw
    # stick's curve.
    "N32": ("the slide round ellipses is never applied (dead on the axis a "
            "drone stalls)", ["sitl_flight"], [(LAW,
        '"core_r": core_r, "slide_on": slide_on, "aimed": aimed,',
        '"core_r": core_r, "slide_on": False, "aimed": aimed,')]),
    "N33": ("convex-hull mode: a drone alone in the flock does not get the "
            "yaw stick", ["sitl_flight"], [(SF,
        "                    if did == lone_hull:",
        "                    if False:")]),
    "N34": ("the look direction is never passed to the hull heading rule "
            "(no gap fill)", ["sitl_flight"], [(SF,
        "if did not in removed}, dt, look_deg=look,",
        "if did not in removed}, dt, look_deg=None,")]),
    "N35": ("the wall takes the raw climb stick (no headroom limit: flat "
            "against the ceiling)", ["sitl_limits"], [(SP,
        "alt = start_alt[did] + (v_up + wall_climb_mps) * speed_scale * dt",
        "alt = start_alt[did] + (v_up + stick_climb_mps) * speed_scale * dt")]),
    "N36": ("--c2-beta never reaches the obstacle force", ["sitl_flight"],
            [(SF, "                              c2_beta=args.c2_beta, max_obs=args.max_obs)",
              "                              max_obs=args.max_obs)")]),
    "N37": ("--c-damp never reaches the swarm law", ["sitl_flight"],
            [(SF, "        c_damp=args.c_damp, d_damp_m=args.d_damp,",
              "        d_damp_m=args.d_damp,")]),
    "N38": ("the close-range damper's sign flipped in the command sum",
            ["swarm_law"],
            [(LAW, "v_n = st_n + c_n + o_n + d_n + k_n",
              "v_n = st_n + c_n + o_n - d_n + k_n"),
             (LAW, "v_e = st_e + c_e + o_e + d_e + k_e",
              "v_e = st_e + c_e + o_e - d_e + k_e")]),
    "N39": ("the hollow core's sign flipped in the command sum",
            ["swarm_law"],
            [(LAW, "v_n = st_n + c_n + o_n + d_n + k_n",
              "v_n = st_n + c_n + o_n + d_n - k_n"),
             (LAW, "v_e = st_e + c_e + o_e + d_e + k_e",
              "v_e = st_e + c_e + o_e + d_e - k_e")]),
    "N40": ("a fenced-out drone is a member of the swarm law's flock "
            "(centroid, slide split, core)", ["sitl_flight"], [(SF,
        "{j: (snap[j][0], snap[j][1]) for j in snap if j not in removed},",
        "{j: (snap[j][0], snap[j][1]) for j in snap},")]),
    "N41": ("the yaw stick's expo curve removed (linear response)", ["unit"],
            [(JC, "return ((1.0 - expo) * x + expo * x * x * x) * YAW_RATE_DEG_S * speed_scale",
              "return x * YAW_RATE_DEG_S * speed_scale")]),
    "N42": ("the obstacle proximity never reaches the flight log",
            ["sitl_flight"], [(LAW,
        '"core_n": k_n, "core_e": k_e, "prox": prox,',
        '"core_n": k_n, "core_e": k_e, "prox": 0.0,')]),
    "N43": ("the gap fill stays on with the cameras pointing down",
            ["sitl_flight"], [(SF,
        "if look_gap_shift > 0 and gp_now > LOOK_GAP_NADIR_PITCH_DEG:",
        "if look_gap_shift > 0:")]),
    "N44": ("the hollow core runs although --c-core is 0", ["sitl_flight"],
            [(SF, "hollow_core=args.c_core > 0, c_core=args.c_core,",
              "hollow_core=True, c_core=1.5,")]),
    "N45": ("the yaw stick's full-stick rate changed (60 deg/s, above the "
            "clamp)", ["unit"],
            [(JC, "YAW_RATE_DEG_S   = 40.0 ", "YAW_RATE_DEG_S   = 60.0 ")]),
    # 2026-11-30: joystick_controller.py arms only from the GUI's Start.
    "N46": ("the joystick's s1 arms VS again (the latched +1 of the first "
            "packet enables VS with no operator action)", ["sitl_joystick"],
            [(JC, '        ui["joystick"] = state is not None\n',
              '        ui["joystick"] = state is not None\n'
              '        if state is not None and state.s1 == 1 and not vs_local:\n'
              '            controller.enable_vs()\n'
              '            vs_local = True\n')]),
    "N47": ("the single-drone Start ignores the no-joystick gate",
            ["sitl_joystick"],
            [(JC, "                if state is None:\n"
                  "                    why = (\"no joystick input",
              "                if False:\n"
              "                    why = (\"no joystick input")]),
    # 2026-11-30: the RC Pro bridge is the only joystick; the Taranis is retired.
    "N48": ("dji-flocking.ps1 starts the retired Taranis readController.py",
            ["launchers"], [("AOS server/dji-flocking.ps1",
                             '$CtrlCmd  = "python -m rcjoy bridge --profile flocking"',
                             '$CtrlCmd  = "python readController.py"')]),
    "N49": ("dji-joystick.ps1 starts the bridge with the flocking profile "
            "(angular.x = the spacing dial, not the gimbal)", ["launchers"],
            [("AOS server/dji-joystick.ps1",
              '$CtrlCmd = "python -m rcjoy bridge --profile joystick"',
              '$CtrlCmd = "python -m rcjoy bridge --profile flocking"')]),
}

FIELD_BINARIES = ("ds_wrapper.cp37-win_amd64.pyd", "DroneSwarmServer.exe",
                  "python37.dll")


def copy_tree(dest):
    """The files of this working tree: the tracked ones (uncommitted edits
    included) and new ones that git does not ignore (the flight code imports
    a module before anyone has added it)."""
    out = subprocess.run(
        ["git", "-C", REPO, "ls-files", "-z", "--cached", "--others",
         "--exclude-standard", "AOS server",
         "lis-swarm-app/app/src/main/java", "rc-joystick/pc"],
        stdout=subprocess.PIPE, check=True).stdout.decode("utf-8")
    for rel in filter(None, out.split("\0")):
        src = os.path.join(REPO, rel)
        if not os.path.isfile(src):
            continue                    # deleted in the working tree
        dst = os.path.join(dest, rel)
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        shutil.copy2(src, dst)
    for fn in FIELD_BINARIES:
        if os.path.isfile(os.path.join(AOS, fn)):
            shutil.copy2(os.path.join(AOS, fn),
                         os.path.join(dest, "AOS server", fn))


def _read(path):
    with open(path, encoding="utf-8", newline="") as f:
        return f.read()


def apply(root, edits):
    """Apply every edit, or none: returns an error string when a target is
    not found exactly once (the source moved on; the mutant is STALE)."""
    staged = {}
    for rel, old, new in edits:
        path = os.path.join(root, rel)
        src = staged.get(path) or _read(path)
        if "\r\n" in src:
            old, new = old.replace("\n", "\r\n"), new.replace("\n", "\r\n")
        n = src.count(old)
        if n != 1:
            return "%s: target found %d times: %r" % (rel, n, old[:60])
        staged[path] = src.replace(old, new)
    for path, src in staged.items():
        with open(path, "w", encoding="utf-8", newline="") as f:
            f.write(src)
    return None


def restore(root, edits):
    for rel, _, _ in edits:
        shutil.copy2(os.path.join(REPO, rel), os.path.join(root, rel))


def run_bench(root, checks, sim_repo):
    t0 = time.time()
    p = subprocess.run(
        [sys.executable, "preflight_bench.py", "--only", ",".join(checks),
         "--sim-repo", sim_repo],
        cwd=os.path.join(root, "AOS server"), stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT)
    lines = p.stdout.decode("utf-8", "replace").splitlines()
    fails = [l.strip() for l in lines if "FAIL " in l and "s  " in l]
    return p.returncode, time.time() - t0, fails, _fail_lines(root, checks)


def _fail_lines(root, checks, most=6):
    """The individual failed assertions of the run that just ended, from the
    checks' own logs (the bench's table only shows the first of each)."""
    runs = sorted(d for d in glob.glob(os.path.join(
        root, "AOS server", "bench_logs", "*")) if os.path.isdir(d))
    out = []
    for check in checks if runs else ():
        try:
            with open(os.path.join(runs[-1], check + ".log"),
                      encoding="utf-8", errors="replace") as f:
                hits = [l.strip() for l in f if l.startswith("  FAIL:")
                        or l.startswith("AssertionError")]
        except OSError:
            continue
        out += ["%s: %s" % (check, h[:230]) for h in hits[:most]]
        if len(hits) > most:
            out.append("%s: ... %d more" % (check, len(hits) - most))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("--only", default="", help="comma list of mutant names")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--sim-repo", default=SIM_REPO)
    ap.add_argument("--keep-copy", action="store_true",
                    help="leave the scratch copy in place")
    ap.add_argument("-v", "--verbose", action="store_true",
                    help="list each mutant's failed assertions (which line "
                         "of which check caught it)")
    a = ap.parse_args()
    if a.list:
        for name, (what, checks, _) in MUTANTS.items():
            print("%-4s %-28s %s" % (name, ",".join(checks), what))
        return 0
    names = [n.strip() for n in a.only.split(",") if n.strip()] or list(MUTANTS)
    unknown = [n for n in names if n not in MUTANTS]
    if unknown:
        print("unknown mutant(s): %s (see --list)" % ", ".join(unknown))
        return 2
    if sys.version_info[:2] != (3, 7):
        print("run it with the flight Python (3.7)")
        return 2

    root = tempfile.mkdtemp(prefix="bench_mutants_")
    print("copying the working tree to %s" % root, flush=True)
    copy_tree(root)
    results = []
    try:
        checks = sorted({c for n in names for c in MUTANTS[n][1]})
        print("baseline: %s" % ",".join(checks), flush=True)
        code, secs, fails, _ = run_bench(root, checks, a.sim_repo)
        if code != 0:
            print("baseline FAILED in %.0f s - fix the bench first; a mutant "
                  "is only meaningful against a passing baseline:" % secs)
            for f in fails:
                print("  " + f)
            return 2
        print("baseline passed (%.0f s)\n" % secs, flush=True)
        for name in names:
            what, checks, edits = MUTANTS[name]
            err = apply(root, edits)
            if err:
                results.append((name, "STALE", what, err))
                print("STALE   %s %s: %s" % (name, what, err), flush=True)
                continue
            try:
                code, secs, fails, detail = run_bench(root, checks,
                                                      a.sim_repo)
            finally:
                restore(root, edits)
            verdict = "CAUGHT" if code != 0 else "MISSED"
            why = fails[0] if fails else ""
            results.append((name, verdict, what, why))
            print("%-7s %s %s (%.0f s)%s" % (
                verdict, name, what, secs,
                ("\n          " + why[:200]) if why else ""), flush=True)
            if a.verbose:
                for line in detail:
                    print("            " + line, flush=True)
    finally:
        if not a.keep_copy:
            shutil.rmtree(root, ignore_errors=True)
    caught = sum(1 for r in results if r[1] == "CAUGHT")
    print("\n%d of %d mutants caught" % (caught, len(results)))
    for name, verdict, what, _ in results:
        if verdict != "CAUGHT":
            print("  %s %s: %s" % (verdict, name, what))
    return 0 if caught == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())
