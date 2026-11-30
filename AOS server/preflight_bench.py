"""
Pre-flight bench test: one command, pass or fail, before anything flies
=======================================================================
    python preflight_bench.py              # default tier: no hardware, ~1.5 min
    python preflight_bench.py --hardware   # + read-only checks against a running
                                           #   DroneSwarmServer and the RCs
                                           #   (drones on the ground, motors off)
    python preflight_bench.py --android    # + compile both Android apps (slow)
    python preflight_bench.py --only sitl_flight,unit   # a subset (glob ok)
    python preflight_bench.py --list       # what runs, and what each check covers
    python preflight_bench.py --stamp-status   # one line: has it passed on this code?

Operators normally run .\\dji-bench.ps1, which calls this.

What the default tier runs (all in parallel, each in its own process with a
timeout, so a hang is a FAIL and never a stuck bench):
- environment, compile-under-3.7, imports, PowerShell parsing;
- launcher <-> script sync, run on the operator's real flocking.config.psd1;
- Python <-> Android command protocol, GUI page <-> GUI server <-> controller;
- the Unity wire layout (sim repo next to this one);
- every module self-check, plus bench/unit_checks.py for code without one;
- three simulated flights (bench/sitl_scenarios.py): the REAL controller and
  GUI against a simulated fleet (bench/fake_ds_wrapper.py), flown through the
  GUI the way the operator flies it, with failsafes triggered on purpose.

Nothing in the default tier can reach hardware: the simulated flights run
the scripts with a stub ds_wrapper, keep every socket on loopback (a
tripwire refuses anything else), and use their own ports and scratch files.

A full default-tier pass records the code it passed on in
bench_logs/last_pass.json; dji-flocking.ps1 prints a warning when you launch
code the bench has not passed on. Logs: bench_logs/<time>/ (newest 10 kept).

Exit code: 0 when nothing FAILed (WARN and SKIP are listed but pass).
"""

import argparse
import concurrent.futures
import fnmatch
import glob
import hashlib
import json
import os
import shutil
import subprocess
import sys
import threading
import time
from collections import namedtuple
from datetime import datetime

AOS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(AOS)
LOG_ROOT = os.path.join(AOS, "bench_logs")
STAMP = os.path.join(LOG_ROOT, "last_pass.json")
KEEP_RUNS = 10

PASS, FAIL, SKIP, WARN = 0, 1, 77, 78
CREATE_NO_WINDOW = 0x08000000

Check = namedtuple("Check", "name tier timeout argv cwd desc")

PY = sys.executable
BENCH = os.path.join(AOS, "bench")


def _static(what, desc, timeout=90):
    return Check(what, "default", timeout,
                 [PY, os.path.join(BENCH, "static_checks.py"), what], AOS, desc)


def _selfcheck(name, script, args=(), desc="", timeout=120, cwd=None):
    return Check(name, "default", timeout,
                 [PY, os.path.join(AOS, script)] + list(args), cwd or AOS,
                 desc or "%s self-check" % script)


def registry():
    rc_pc = os.path.join(REPO, "rc-joystick", "pc")
    return [
        # Simulated flights first: they are the longest.
        Check("sitl_flight", "default", 300,
              [PY, os.path.join(BENCH, "sitl_scenarios.py"), "flight",
               "--run-dir", "{scratch}"], AOS,
              "simulated flight of the operator's config: gates, obstacles "
              "(rect + footprint), heading modes, plane, clip pose, fence, "
              "GPS loss, frozen feed, RC outage, joystick loss, min-sep, "
              "GUI Stop, remap, shutdown"),
        Check("sitl_rotation", "default", 180,
              [PY, os.path.join(BENCH, "sitl_scenarios.py"), "rotation",
               "--run-dir", "{scratch}"], AOS,
              "Rotation check on the server path: refused when too close, "
              "then OK / ROTATED / SWAPPED"),
        Check("sitl_limits", "default", 150,
              [PY, os.path.join(BENCH, "sitl_scenarios.py"), "limits",
               "--run-dir", "{scratch}"], AOS,
              "--slow and the --max-alt ceiling (bench-owned settings) on the "
              "server command path"),
        Check("sitl_joystick", "default", 120,
              [PY, os.path.join(BENCH, "sitl_scenarios.py"), "joystick",
               "--run-dir", "{scratch}"], AOS,
              "joystick_controller.py: GUI Start/Stop, s1 inert, stick, LAND edge, shutdown"),
        _selfcheck("rcjoy", "-m", [], "rc-joystick PC bridge self-test",
                   timeout=120, cwd=rc_pc)._replace(
            argv=[PY, "-m", "rcjoy", "selftest"]),
        _static("env", "interpreter, libraries, field binaries"),
        _static("compile", "every .py compiles under Python 3.7"),
        _static("imports", "every flight-path module imports"),
        _static("ps1", "PowerShell scripts parse; no non-ASCII literals"),
        _static("launchers", "launchers + flocking.config.psd1 vs script "
                "flags, defaults and bounds", timeout=150),
        _static("protocol", "Python commands vs SwarmActivity; topics, "
                "diag prefixes, AIRLINK keys"),
        _static("gui", "GUI page script parses; its routes/actions are "
                "handled end to end"),
        Check("wire", "default", 120,
              [PY, os.path.join(BENCH, "static_checks.py"), "wire",
               "--sim-repo", "{sim_repo}"], AOS,
              "Unity wire layout (sim repo's check_wire_layout.py)"),
        Check("unit", "default", 120,
              [PY, os.path.join(BENCH, "unit_checks.py")], AOS,
              "unit checks for joystick_controller, swarm_flocking, control "
              "laws, wire helpers"),
        Check("law_replica", "default", 240,
              [PY, os.path.join(BENCH, "law_replica.py")], AOS,
              "swarm_law in closed loop on the measured fleet model: hover, "
              "cruise, wall/footprint/fence push, cohesion pull, ellipse "
              "pass, slide identity, gain margin, damper"),
        _selfcheck("olfati_saber", "olfati_saber.py"),
        _selfcheck("swarm_law", "swarm_law.py"),
        _selfcheck("swarm_slide", "swarm_slide.py"),
        _selfcheck("swarm_plane", "swarm_plane.py"),
        _selfcheck("heading_convexhull", "heading_convexhull.py"),
        _selfcheck("heading_demostitch", "heading_demostitch.py"),
        _selfcheck("response_monitor", "response_monitor.py"),
        _selfcheck("joystick_watchdog", "udp_joystick_receiver.py",
                   ["--selftest"], "joystick-loss watchdog policy"),
        _selfcheck("camera_pose", "dji_pose_selftest.py"),
        _selfcheck("clip_recorder", "clip_recorder.py", timeout=180),
        _selfcheck("clip_scene_plane", "clip_scene_plane.py"),
        _selfcheck("building_footprint", "building_footprint.py"),
        _selfcheck("swiss_geodata", "swiss_geodata.py"),
        _selfcheck("auto_obstacles", "auto_obstacles.py", ["selftest"],
                   timeout=180),
        _selfcheck("shapes_sync", "shapes_sync.py"),
        _selfcheck("unity_stitch_meta", "unity_stitch_meta.py"),
        # Writes flight_logs/ relative to the working directory: run it in
        # its scratch folder so the real flight_logs/ gets no fake session.
        _selfcheck("flight_logger", "flight_logger.py", cwd="{scratch}"),
        Check("hardware", "hardware", 240,
              [PY, os.path.join(BENCH, "hardware_checks.py"), "--drones",
               "{drones}"], AOS,
              "READ-ONLY: wrapper, telemetry, video, RC brokers, link scan, "
              "identity (drones on the ground)"),
        Check("android", "android", 1800,
              [PY, os.path.join(BENCH, "android_build.py")], REPO,
              "compile lis-swarm-app and rc-joystick/android"),
    ]


# ------------------------------------------------------------ the stamp

SIM_REPO = os.path.join(os.path.dirname(REPO), "vr_swarm_simulation")


def _source_files():
    """Everything the default tier reads: a change to any of it means the
    bench has not passed on this code. That includes files outside AOS
    server/ that a check parses (the app's Java, DroneSwarmServer's topic, the
    sim repo's wire-layout sources), not only what flies."""
    stitch = os.path.join(SIM_REPO, "Assets", "Scripts", "ImageStitching")
    pats = [os.path.join(AOS, "*.py"), os.path.join(AOS, "utils", "*.py"),
            os.path.join(AOS, "bench", "*.py"), os.path.join(AOS, "*.ps1"),
            os.path.join(AOS, "flocking.config.psd1"),
            os.path.join(AOS, "gui", "*"),
            os.path.join(REPO, "lis-swarm-app", "app", "src", "main", "java",
                         "**", "*.java"),
            os.path.join(REPO, "rc-joystick", "pc", "rcjoy", "*.py"),
            os.path.join(AOS, "DroneSwarmServer", "**", "Dialog1Dlg.cpp"),
            os.path.join(stitch, "PyUniSharingFast.cs"),
            os.path.join(stitch, "StitcherThreading.py"),
            os.path.join(stitch, "tools", "check_wire_layout.py"),
            os.path.join(stitch, "tools", "planar_feed_bench.py"),
            os.path.join(SIM_REPO, "Assets", "Scripts", "dji",
                         "ImageSharing.cs")]
    files = set()
    for p in pats:
        files.update(f for f in glob.glob(p, recursive=True)
                     if os.path.isfile(f))
    return sorted(files)


def source_hash():
    h = hashlib.sha256()
    for f in _source_files():
        h.update(os.path.relpath(f, REPO).replace("\\", "/").encode())
        with open(f, "rb") as fh:
            h.update(hashlib.sha256(fh.read()).digest())
    return h.hexdigest()[:16]


def git_head():
    try:
        out = subprocess.run(["git", "-C", REPO, "rev-parse", "--short",
                              "HEAD"], stdout=subprocess.PIPE,
                             stderr=subprocess.DEVNULL, timeout=10,
                             creationflags=CREATE_NO_WINDOW)
        return out.stdout.decode().strip() or None
    except Exception:
        return None


def stamp_status():
    try:
        with open(STAMP, encoding="utf-8") as f:
            st = json.load(f)
    except (OSError, ValueError):
        print("pre-flight bench has never passed on this PC - run "
              ".\\dji-bench.ps1 before flying")
        return 1
    if st.get("hash") == source_hash():
        warns = st.get("warns") or []
        print("pre-flight bench passed on this code (%s)%s"
              % (st.get("time", "?"), (" with WARN/SKIP on %s - read them "
                                        "in bench_logs\%s"
                                        % (", ".join(warns), st.get("run", "?")))
                                       if warns else ""))
        return 0
    print("pre-flight bench has NOT passed on this code (last pass %s, %s) - "
          "run .\\dji-bench.ps1 before flying"
          % (st.get("time", "?"), st.get("git") or "unknown commit"))
    return 1


# --------------------------------------------------------------- running

Result = namedtuple("Result", "check status seconds reason log")

STATUS = {PASS: "PASS", FAIL: "FAIL", SKIP: "SKIP", WARN: "WARN"}


def _kill_tree(pid):
    subprocess.run(["taskkill", "/PID", str(pid), "/T", "/F"],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                   creationflags=CREATE_NO_WINDOW)


def _reason(log_path):
    try:
        with open(log_path, encoding="utf-8", errors="replace") as f:
            lines = [l.rstrip() for l in f if l.strip()]
    except OSError:
        return ""
    for l in reversed(lines):
        if l.startswith("RESULT:"):
            return l[len("RESULT:"):].strip()
    return lines[-1][:200] if lines else ""


def run_check(chk, run_dir, subst, stop_event):
    scratch = os.path.join(run_dir, chk.name)
    tmp = os.path.join(run_dir, "tmp", chk.name)
    os.makedirs(scratch, exist_ok=True)
    os.makedirs(tmp, exist_ok=True)
    fill = dict(subst, scratch=scratch)
    argv = [a.format(**fill) if "{" in a else a for a in chk.argv]
    cwd = chk.cwd.format(**fill) if "{" in chk.cwd else chk.cwd
    log = os.path.join(run_dir, chk.name + ".log")
    env = dict(os.environ)
    # TMPDIR too: Python's tempfile reads it first, and Git Bash sets it.
    env.update({"PYTHONIOENCODING": "utf-8", "PYTHONUNBUFFERED": "1",
                "TEMP": tmp, "TMP": tmp, "TMPDIR": tmp,
                "BENCH_SCRATCH": scratch})
    env.pop("PYTHONOPTIMIZE", None)
    t0 = time.time()
    with open(log, "wb") as out:
        out.write(("$ %s\n(cwd %s)\n\n" % (" ".join(argv), cwd)).encode())
        out.flush()
        try:
            p = subprocess.Popen(argv, cwd=cwd, env=env,
                                 stdin=subprocess.DEVNULL, stdout=out,
                                 stderr=subprocess.STDOUT,
                                 creationflags=CREATE_NO_WINDOW)
        except OSError as e:
            return Result(chk, FAIL, 0.0, "could not start: %s" % e, log)
        while True:
            try:
                code = p.wait(0.5)
                break
            except subprocess.TimeoutExpired:
                if stop_event.is_set():
                    _kill_tree(p.pid)
                    p.wait(10)
                    return Result(chk, FAIL, time.time() - t0,
                                  "interrupted", log)
                if time.time() - t0 > chk.timeout:
                    _kill_tree(p.pid)
                    p.wait(10)
                    out.write(("\n[bench] TIMEOUT after %d s - killed\n"
                               % chk.timeout).encode())
                    return Result(chk, FAIL, time.time() - t0,
                                  "TIMEOUT after %d s (hung?) - last: %s"
                                  % (chk.timeout, _reason(log)), log)
    status = code if code in (PASS, SKIP, WARN) else FAIL
    reason = _reason(log)
    if status == FAIL and code != FAIL:
        reason = "exit code %s: %s" % (code, reason)
    return Result(chk, status, time.time() - t0, reason, log)


def prune(keep=KEEP_RUNS):
    runs = sorted(d for d in glob.glob(os.path.join(LOG_ROOT, "2*"))
                  if os.path.isdir(d))
    for d in runs[:-keep]:
        shutil.rmtree(d, ignore_errors=True)


def tail(path, n=30):
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            return [l.rstrip("\n") for l in f.readlines()[-n:]]
    except OSError:
        return []


def config_drones():
    try:
        import re
        with open(os.path.join(AOS, "flocking.config.psd1"),
                  encoding="utf-8") as f:
            m = re.search(r"^\s*Drones\s*=\s*(\d+)", f.read(), re.M)
        return int(m.group(1)) if m else 3
    except OSError:
        return 3


def main():
    ap = argparse.ArgumentParser(
        description="Pre-flight bench test (see the module docstring).")
    ap.add_argument("--hardware", action="store_true",
                    help="also run the READ-ONLY hardware checks (needs "
                         "DroneSwarmServer running as admin, RCs on, drones "
                         "on the ground; nothing is armed or moved)")
    ap.add_argument("--android", action="store_true",
                    help="also compile both Android apps (slow; may download "
                         "dependencies)")
    ap.add_argument("--only", default="", help="comma list of check names "
                    "or globs to run (no pass stamp is written)")
    ap.add_argument("--skip", default="", help="comma list of checks to skip "
                    "(no pass stamp is written)")
    ap.add_argument("--drones", type=int, default=None,
                    help="fleet size for the hardware tier (default: "
                         "flocking.config.psd1 Drones)")
    ap.add_argument("--sim-repo", default=os.path.join(
        os.path.dirname(REPO), "vr_swarm_simulation"),
        help="vr_swarm_simulation checkout (for the wire-layout check)")
    ap.add_argument("--jobs", type=int, default=min(8, os.cpu_count() or 4))
    ap.add_argument("--keep", action="store_true",
                    help="keep the scratch data of passing checks too")
    ap.add_argument("--list", action="store_true", help="list the checks")
    ap.add_argument("--stamp-status", action="store_true",
                    help="print whether the bench passed on this code")
    a = ap.parse_args()

    if a.stamp_status:
        return stamp_status()

    checks = registry()
    tiers = {"default"} | ({"hardware"} if a.hardware else set()) | \
            ({"android"} if a.android else set())
    if a.list:
        for c in checks:
            print("%-20s %-9s %s" % (c.name, c.tier, c.desc))
        return 0

    # Refuse runs whose results would mean nothing.
    if sys.version_info[:2] != (3, 7):
        print("preflight_bench: run it with the flight Python (3.7, the one "
              "ds_wrapper.cp37 loads into), not %d.%d" % sys.version_info[:2])
        return 2
    if sys.flags.optimize or os.environ.get("PYTHONOPTIMIZE"):
        print("preflight_bench: refusing to run under -O / PYTHONOPTIMIZE: "
              "every assert in the self-checks would be skipped")
        return 2

    sel = [c for c in checks if c.tier in tiers]
    only = [p.strip() for p in a.only.split(",") if p.strip()]
    skip = [p.strip() for p in a.skip.split(",") if p.strip()]
    if only:
        sel = [c for c in checks if any(fnmatch.fnmatch(c.name, p)
                                        for p in only)]
    if skip:
        sel = [c for c in sel if not any(fnmatch.fnmatch(c.name, p)
                                         for p in skip)]
    if not sel:
        print("preflight_bench: no checks selected (see --list)")
        return 2
    full = not only and not skip

    run_dir = os.path.join(LOG_ROOT, datetime.now().strftime("%Y%m%d_%H%M%S"))
    os.makedirs(run_dir, exist_ok=True)
    subst = {"sim_repo": a.sim_repo,
             "drones": str(a.drones or config_drones())}
    print("Pre-flight bench: %d checks (%s), logs in %s"
          % (len(sel), "+".join(sorted(tiers)) if not only else "selection",
             os.path.relpath(run_dir, AOS)))
    if "hardware" in tiers:
        print("  hardware tier: READ-ONLY - drones on the ground, motors off")
    print()

    t0 = time.time()
    results = []
    lock = threading.Lock()
    stop = threading.Event()

    def report(r):
        with lock:
            results.append(r)
            print("[%5.1fs] %s  %-20s %6.1fs  %s"
                  % (time.time() - t0, STATUS[r.status], r.check.name,
                     r.seconds, r.reason[:150]), flush=True)

    try:
        with concurrent.futures.ThreadPoolExecutor(max_workers=a.jobs) as ex:
            futs = [ex.submit(run_check, c, run_dir, subst, stop) for c in sel]
            for f in concurrent.futures.as_completed(futs):
                report(f.result())
    except KeyboardInterrupt:
        stop.set()
        print("\ninterrupted - stopping the running checks")
        return 130

    order = {c.name: i for i, c in enumerate(sel)}
    results.sort(key=lambda r: order[r.check.name])
    fails = [r for r in results if r.status == FAIL]
    warns = [r for r in results if r.status == WARN]
    skips = [r for r in results if r.status == SKIP]

    for r in fails:
        print("\n==== FAIL %s (%s)" % (r.check.name, os.path.relpath(r.log, AOS)))
        for line in tail(r.log):
            print("  | " + line)

    with open(os.path.join(run_dir, "summary.json"), "w",
              encoding="utf-8") as f:
        json.dump({"time": datetime.now().isoformat(timespec="seconds"),
                   "git": git_head(), "hash": source_hash(),
                   "tiers": sorted(tiers), "full": full,
                   "seconds": round(time.time() - t0, 1),
                   "results": [{"name": r.check.name,
                                "status": STATUS[r.status],
                                "seconds": round(r.seconds, 1),
                                "reason": r.reason} for r in results]},
                  f, indent=1)

    if not a.keep:
        for r in results:
            if r.status != FAIL:
                shutil.rmtree(os.path.join(run_dir, r.check.name),
                              ignore_errors=True)
                shutil.rmtree(os.path.join(run_dir, "tmp", r.check.name),
                              ignore_errors=True)

    print()
    print("%d PASS, %d WARN, %d SKIP, %d FAIL in %.0f s"
          % (len(results) - len(fails) - len(warns) - len(skips), len(warns),
             len(skips), len(fails), time.time() - t0))
    for r in warns + skips:
        print("  %s %s: %s" % (STATUS[r.status], r.check.name, r.reason[:200]))
    if fails:
        print("BENCH FAILED - do not fly this code. Logs: %s" % run_dir)
    else:
        print("BENCH PASSED. Logs: %s" % run_dir)
        if full:
            with open(STAMP, "w", encoding="utf-8") as f:
                json.dump({"time": datetime.now().strftime("%Y-%m-%d %H:%M"),
                           "hash": source_hash(), "git": git_head(),
                           "warns": [r.check.name for r in warns + skips],
                           "run": os.path.basename(run_dir)}, f, indent=1)
    prune()
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
