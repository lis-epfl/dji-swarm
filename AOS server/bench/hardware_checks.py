"""
READ-ONLY hardware checks for the pre-flight bench (preflight_bench.py --hardware)
================================================================================
Run with DroneSwarmServer.exe up (elevated) and every drone connected in it,
the RCs on and running LIS_Swarm, drones ON THE GROUND with motors off, and
NO controller running (a second process polling the wrapper starves the
first). The terminal must be elevated too.

It never moves anything. The only messages it can send are LINKDIAG (a
read-only radio scan request) and the inert IDCHECK marker the identity probe
already sends on every swarming Start; a guard raises on anything else.

Checks, per server slot / RC:
- the wrapper answers (a hang here means the server window was not found);
- telemetry parses, is fresh, finite, has a GPS fix and satellites, VS is
  off; video frames are arriving;
- the RCs DroneSwarmServer streams from are found, each RC's broker accepts
  a connection, LINK: diagnostics arrive, the link scan answers, link
  quality is reasonable;
- the identity probe maps every server slot to exactly one RC.
"""

import argparse
import ctypes
import hashlib
import math
import os
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
AOS = os.path.dirname(HERE)
sys.path.insert(0, AOS)

from bench.common import (  # noqa: E402
    CREATE_NO_WINDOW, Report, launcher_args, split_command)

SAMPLE_S = 10.0
ALLOWED_RC = ("LINKDIAG",)
ALLOWED_SERVER = ("IDCHECK:",)


def is_admin():
    try:
        return bool(ctypes.windll.shell32.IsUserAnAdmin())
    except Exception:
        return False


def processes(pattern):
    """Command lines of running processes matching a regex."""
    ps = ("Get-CimInstance Win32_Process | Where-Object { $_.CommandLine "
          "-match '%s' -and $_.ProcessId -ne %d -and $_.ParentProcessId -ne "
          "%d } | ForEach-Object { \"$($_.ProcessId) $($_.CommandLine)\" }"
          % (pattern, os.getpid(), os.getpid()))
    r = subprocess.run(["powershell", "-NoProfile", "-Command", ps],
                       stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                       timeout=30, creationflags=CREATE_NO_WINDOW)
    return [l for l in r.stdout.decode("utf-8", "replace").splitlines()
            if l.strip() and "hardware_checks.py" not in l
            and "preflight_bench.py" not in l]


def server_running():
    r = subprocess.run(["tasklist", "/FI", "IMAGENAME eq DroneSwarmServer.exe",
                        "/NH"], stdout=subprocess.PIPE, timeout=30,
                       creationflags=CREATE_NO_WINDOW)
    return b"DroneSwarmServer.exe" in r.stdout


def command_path():
    """('auto'|'server'|'explicit', [ips]) from the operator's launch line."""
    try:
        _, args = split_command(launcher_args("dji-flocking.ps1")["flocking"])
    except Exception:
        return "auto", []
    if "--drone-ips" not in args:
        return "auto", []
    val = args[args.index("--drone-ips") + 1]
    if val.lower() in ("server", "legacy"):
        return "server", []
    return "explicit", [ip.strip() for ip in val.split(",") if ip.strip()]


def sample_slot(w, jc, slot, out):
    t_end = time.time() + SAMPLE_S
    rec = {"calls": 0, "parsed": 0, "strings": set(), "fixes": set(),
           "images": set(), "last": None, "bad": [], "error": None}
    while time.time() < t_end:
        try:
            data = w.getImageAndTelemetryData(slot)
        except Exception as e:
            rec["error"] = repr(e)
            break
        rec["calls"] += 1
        raw = bytes(data[jc.TELEMETRY_OFFSET:])
        rec["strings"].add(raw)
        rec["images"].add(hashlib.md5(bytes(data[:jc.TELEMETRY_OFFSET:997]))
                          .hexdigest())
        # Unchecked: the flight parser rejects non-finite samples outright,
        # and this check exists to report them.
        t = jc.parse_telemetry_unchecked(data)
        if t:
            rec["parsed"] += 1
            rec["last"] = t
            rec["fixes"].add((t["lat"], t["lon"]))
            for k, v in t.items():
                if isinstance(v, float) and not math.isfinite(v):
                    rec["bad"].append(k)
        time.sleep(0.05)
    out[slot] = rec


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--drones", type=int, default=3)
    a = ap.parse_args()
    n = max(1, min(a.drones, 10))
    rep = Report("hardware")

    rep.phase("prerequisites")
    rep.check(is_admin(), "this terminal is not elevated (DroneSwarmServer "
              "runs as Administrator; the wrapper cannot reach it otherwise)")
    rep.check(server_running(), "DroneSwarmServer.exe is not running")
    busy = processes(r"swarm_flocking\.py|joystick_controller\.py|"
                     r"image_stream\.py|receive_test\.py|test_telem\.py")
    rep.check(not busy, "a controller is running (%s) - stop it first: two "
              "processes polling the wrapper starve each other"
              % (busy[0][:120] if busy else ""))
    if rep.fails:
        return rep.finish("")

    rep.phase("wrapper")
    # In a child first: without the server the call spins forever in C and
    # cannot be interrupted, so only a separate process can time it out.
    p = subprocess.Popen([sys.executable, "-c", "import ds_wrapper as w; "
                          "print('HWD', w.isHWDecoderEnabled())"], cwd=AOS,
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         creationflags=CREATE_NO_WINDOW)
    try:
        out, _ = p.communicate(timeout=8)
    except subprocess.TimeoutExpired:
        p.kill()
        rep.fail("the wrapper call hung for 8 s: the server window was not "
                 "found (is DroneSwarmServer running, and both it and this "
                 "terminal elevated?)")
        return rep.finish("")
    if not rep.check(b"HWD" in out, "ds_wrapper failed to load: %s"
                     % out.decode("utf-8", "replace").strip()[-200:]):
        return rep.finish("")
    rep.note(out.decode().strip())

    import ds_wrapper as w
    import joystick_controller as jc
    import swarm_flocking as sf
    from mqtt_command_sender import MqttCommandSender

    # Guard: nothing but the inert identity marker through the server path.
    real_send = w.sendWayPointData

    def guarded_send(data, slot):
        if not str(data).startswith(ALLOWED_SERVER):
            raise RuntimeError("bench guard: refused to send %r" % (data,))
        return real_send(data, slot)
    w.sendWayPointData = guarded_send

    rep.phase("telemetry and video (%d s)" % SAMPLE_S)
    recs = {}
    threads = [threading.Thread(target=sample_slot, args=(w, jc, s, recs))
               for s in range(1, n + 1)]
    for t in threads:
        t.start()
    for t in threads:
        t.join(SAMPLE_S + 30)
    for slot in range(1, n + 1):
        r = recs.get(slot)
        if r is None:
            rep.fail("slot %d: telemetry fetch hung" % slot)
            continue
        if r["error"]:
            rep.fail("slot %d: fetch raised %s" % (slot, r["error"]))
            continue
        if not rep.check(r["parsed"], "slot %d: no telemetry (is the drone "
                         "connected in DroneSwarmServer?)" % slot):
            continue
        t = r["last"]
        fresh = len(r["strings"]) / SAMPLE_S
        gps = len(r["fixes"]) / SAMPLE_S
        fps = len(r["images"]) / SAMPLE_S
        rep.note("slot %d: %d sats, fix %.6f,%.6f, alt %.1f m, hdg %.0f, "
                 "VS %s, fresh %.1f Hz, GPS %.1f Hz, video ~%.0f fps"
                 % (slot, t["sat_count"], t["lat"], t["lon"], t["alt"],
                    t["heading"], "ON" if t["vs_enabled"] else "off", fresh,
                    gps, fps))
        rep.check(not r["bad"], "slot %d: non-finite telemetry in %s - the "
                  "controller cannot fly on it" % (slot, sorted(set(r["bad"]))))
        if t["lat"] == 0 and t["lon"] == 0:
            rep.warn("slot %d: no GPS position yet (0,0)" % slot)
        elif t["sat_count"] < sf.MIN_SAT_COUNT:
            rep.warn("slot %d: only %d satellites; the flock ignores drones "
                     "under %d" % (slot, t["sat_count"], sf.MIN_SAT_COUNT))
        if t["vs_enabled"]:
            rep.warn("slot %d: virtual stick is ON before Start" % slot)
        if fresh < 2.0:
            rep.warn("slot %d: telemetry refreshes at only %.1f Hz"
                     % (slot, fresh))
        if fps < 5.0:
            rep.warn("slot %d: video looks frozen (~%.0f distinct frames/s)"
                     % (slot, fps))

    mode, ips = command_path()
    rep.phase("RC links (%s command path)" % mode)
    if mode == "server":
        rep.note("DroneIPs = server: no direct RC links to check")
        return rep.finish("%d slot(s) streaming; server command path" % n)
    if mode == "auto":
        ips = sf.discover_rc_ips()
        rep.note("DroneSwarmServer streams from: %s" % (", ".join(ips) or "none"))
    if not rep.check(len(ips) >= n, "only %d RC(s) found for %d drones"
                     % (len(ips), n)):
        return rep.finish("")

    class GuardedSender(MqttCommandSender):
        def send(self, drone_id, command, qos=0):
            if not str(command).startswith(ALLOWED_RC):
                raise RuntimeError("bench guard: refused to send %r"
                                   % (command,))
            return MqttCommandSender.send(self, drone_id, command, qos)

    sender = GuardedSender({i + 1: ip for i, ip in enumerate(ips)})
    try:
        deadline = time.time() + 5.0
        while time.time() < deadline and not all(
                sender.connected(i + 1) for i in range(len(ips))):
            time.sleep(0.1)
        for i, ip in enumerate(ips):
            rep.check(sender.connected(i + 1), "RC %s: broker on :1883 did not "
                      "accept a connection (LIS_Swarm not running?)" % ip)
        time.sleep(2.5)                     # LINK: arrives at 1 Hz
        for i, ip in enumerate(ips):
            link = sender.link_of(i + 1)
            if link is None:
                rep.warn("RC %s: no LINK: diagnostics (APK too old?)" % ip)
            elif link.get("sq") is not None and link["sq"] < 40:
                rep.warn("RC %s: poor link quality %s/100" % (ip, link["sq"]))
        sender.clear_scans()
        for i in range(len(ips)):
            sender.request_scan(i + 1)
        deadline = time.time() + sf.LINK_SCAN_TIMEOUT_S + 1.0
        while time.time() < deadline and not all(
                sender.scan_of(i + 1) for i in range(len(ips))):
            time.sleep(0.1)
        for i, ip in enumerate(ips):
            scan = sender.scan_of(i + 1)
            if scan:
                rep.note("RC %s: %s" % (ip, scan))
            else:
                rep.warn("RC %s: no answer to the link scan" % ip)

        rep.phase("identity")
        received, problems = sf._probe_slot_receivers(
            list(range(1, n + 1)), sender)
        for p in problems:
            rep.fail("identity: " + p)
        for slot, rid in sorted(received.items()):
            rep.note("server slot %d -> RC %s" % (slot, sender.ip_of(rid)))
        if mode == "explicit" and not problems:
            crossed = [(s, r) for s, r in received.items() if s != r]
            if crossed:
                rep.warn("server slots are not in DroneIPs order %s; the "
                         "controller will remap telemetry at startup"
                         % crossed)
    finally:
        sender.stop()
    return rep.finish("%d slot(s) streaming; %d RC broker(s), link scan and "
                      "identity probe OK" % (n, len(ips)))


if __name__ == "__main__":
    sys.exit(main())
