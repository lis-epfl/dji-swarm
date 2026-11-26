"""
Does the bench still catch what it should? Planted faults (mutation check)
=========================================================================
    python bench/mutants.py              # every mutant (~45 min)
    python bench/mutants.py --only M01,N24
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
mutants need the ~2 min simulated flight. It started on 2026-11-25 as an
adversarial review of the new bench, which caught 4 of the first 21; see
TODO.md (Ground tests).

Exit code: 0 when every mutant was caught, 1 otherwise, 2 on setup errors.
"""

import argparse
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
    "M04": ("obstacle force's east term dropped", ["sitl_flight"], [(SF,
        "v_e_total = v_e_des + v_e_corr + o_e", "v_e_total = v_e_des + v_e_corr")]),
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
            [(SF, "                v_n_total *= speed_scale\n                v_e_total *= speed_scale",
              "                pass")]),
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
            [(OS_, "fn, fe = self.fence_force(pos_ne, vel_ne, fence_ne)",
              "fn, fe = 0.0, 0.0")]),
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
            ["sitl_flight"], [(SF, "v_n_total = v_n_stick + v_n_corr + o_n",
                               "v_n_total = v_n_stick + v_n_corr - o_n")]),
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
            ["sitl_flight"], [(SF,
        "self_pos, self_vel, rects_ne, fence_ne, polys_ne,",
        "self_pos, self_vel, rects_ne, None, polys_ne,")]),
    "N28": ("the obstacle stick shield is skipped (full stick into walls)",
            ["sitl_flight"], [(SF,
        "v_n_stick, v_e_stick = remove_inward(v_n_des, v_e_des, frames)",
        "v_n_stick, v_e_stick = v_n_des, v_e_des")]),
    "N29": ("the neighbour stick shield never engages",
            ["sitl_flight"], [(SF, "nbr_on = (nbr_gap > 0 and",
                               "nbr_on = (False and")]),
    "N30": ("obstacles never avoided as their ellipse (flat faces stall)",
            ["sitl_flight"], [(SF,
        "ell = avoidance_ellipse(ob, ell_cap, ell_excess)", "ell = None")]),
    "N31": ("the inside-obstacle Start gate ignores avoidance ellipses",
            ["sitl_flight"], [(SF,
        "ell = avoidance_ellipse(ob, ellipse_cap, ellipse_max_excess_m)",
        "ell = None")]),
}

FIELD_BINARIES = ("ds_wrapper.cp37-win_amd64.pyd", "DroneSwarmServer.exe",
                  "python37.dll")


def copy_tree(dest):
    """The tracked files of this working tree (uncommitted edits included)."""
    out = subprocess.run(
        ["git", "-C", REPO, "ls-files", "-z", "AOS server",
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
    return p.returncode, time.time() - t0, fails


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("--only", default="", help="comma list of mutant names")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--sim-repo", default=SIM_REPO)
    ap.add_argument("--keep-copy", action="store_true",
                    help="leave the scratch copy in place")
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
        code, secs, fails = run_bench(root, checks, a.sim_repo)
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
                code, secs, fails = run_bench(root, checks, a.sim_repo)
            finally:
                restore(root, edits)
            verdict = "CAUGHT" if code != 0 else "MISSED"
            why = fails[0] if fails else ""
            results.append((name, verdict, what, why))
            print("%-7s %s %s (%.0f s)%s" % (
                verdict, name, what, secs,
                ("\n          " + why[:200]) if why else ""), flush=True)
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
