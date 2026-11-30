"""
Static and cross-component checks for the pre-flight bench
==========================================================
    python bench/static_checks.py env|compile|imports|ps1|launchers|protocol|gui|wire

env        the interpreter and libraries the flight runs on, and the binaries
           a field launch needs next to the scripts
compile    every Python file compiles under THIS interpreter (3.7 rejects
           newer syntax that would otherwise only fail in the field)
imports    every flight-path module imports (ds_wrapper through the stub)
ps1        every PowerShell script parses, and string literals in files
           without a BOM are ASCII (PowerShell 5.1 reads those as ANSI)
launchers  each launcher's real command line (via -PrintArgs, so with the
           operator's flocking.config.psd1) parses and passes the script's own
           validation; the "omit when equal to the default" literals and the
           duplicated bounds match the scripts; no unknown config keys; each
           joystick pane is `python -m rcjoy bridge` (the RC Pro) with the
           right profile, sending to the controller's port
protocol   Python <-> Android: every command Python sends is one
           SwarmActivity handles, AIRLINK: keys, VS: field count, diagnostic
           prefixes and topics, LINKSCAN fields; the server's MQTT topic
gui        the GUI page's inline script parses (node --check) and every
           route/action it uses is handled by swarm_gui.py, and every action
           swarm_gui.py forwards is handled by swarm_flocking.py
wire       the Unity wire-layout check from the sim repo (vr_swarm_simulation)

Exit codes and the RESULT line follow bench/common.py.
"""

import ast
import glob
import io
import json
import os
import re
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
AOS = os.path.dirname(HERE)
sys.path.insert(0, AOS)

from bench.common import (  # noqa: E402
    CREATE_NO_WINDOW, REPO, SKIP, Report, launcher_args, split_command)

SKIP_DIRS = {"__pycache__", "DroneSwarm_Wrapper", "DroneSwarmServer",
             "geodata_cache", "flight_logs", "recordings", "saved_streams",
             "bench_logs", "build", "x64", "packages", "thirdparty",
             "DroneSwarmServer.exe.WebView2", ".git", "node_modules"}

# Modules on the flight path or behind the GUI. Hardware test scripts are
# deliberately absent: several (altitude_test.py, ...) fly on import.
FLIGHT_MODULES = [
    "joystick_controller", "swarm_flocking", "udp_joystick_receiver",
    "flight_logger", "swarm_telemetry_feed", "heading_convexhull",
    "heading_demostitch", "swarm_plane", "olfati_saber", "shapes_sync",
    "image_stream_feed", "clip_recorder", "dji_camera_pose",
    "clip_scene_plane", "mqtt_command_sender", "response_monitor",
    "swarm_gui", "automap", "building_footprint", "swiss_geodata",
    "auto_obstacles", "unity_stitch_meta", "clip_replay",
    "migrate_clip_poses", "utils.imageSharingUtil",
]

SIM_REPO_DEFAULT = os.path.join(os.path.dirname(REPO), "vr_swarm_simulation")


def read(path):
    with open(path, encoding="utf-8", errors="replace") as f:
        return f.read()


def py_files(root):
    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = [d for d in dirnames if d not in SKIP_DIRS
                       and not d.startswith(".")]
        for fn in filenames:
            if fn.endswith(".py"):
                yield os.path.join(dirpath, fn)


def install_stub():
    from bench import fake_ds_wrapper as stub
    if "ds_wrapper" in sys.modules and sys.modules["ds_wrapper"] is not stub:
        raise SystemExit("the real ds_wrapper is already loaded")
    sys.modules["ds_wrapper"] = stub
    return stub


# ---------------------------------------------------------------- env

def check_env(rep):
    v = sys.version_info
    rep.check(v[:2] == (3, 7), "Python %d.%d — the wrapper is built for 3.7 "
              "(ds_wrapper.cp37-win_amd64.pyd)" % v[:2])
    rep.check(sys.maxsize > 2 ** 32, "32-bit Python; the wrapper is win_amd64")
    rep.check(not sys.flags.optimize, "running with -O: asserts are skipped")
    try:
        import numpy
        rep.note("numpy %s" % numpy.__version__)
    except ImportError as e:
        rep.fail("numpy missing: %s" % e)
    try:
        import cv2
        rep.note("opencv %s" % cv2.__version__)
        tmp = os.path.join(tempfile.mkdtemp(prefix="bench_cv2_"), "t.mp4")
        vw = cv2.VideoWriter(tmp, cv2.VideoWriter_fourcc(*"mp4v"), 20.0,
                             (1920, 1080))
        ok = vw.isOpened()
        vw.release()
        rep.check(ok, "cv2 cannot open a 1920x1080 mp4v writer: the Record "
                  "clip button would record nothing")
    except ImportError as e:
        rep.fail("opencv missing: %s" % e)
    try:
        import paho.mqtt.client as mqtt
        rep.check(hasattr(mqtt, "CallbackAPIVersion"), "paho-mqtt is older "
                  "than 2.0; mqtt_command_sender.py needs the 2.x API")
    except ImportError as e:
        rep.fail("paho-mqtt missing: %s" % e)
    for mod in ("matplotlib",):
        try:
            __import__(mod)
        except ImportError as e:
            rep.warn("%s missing (%s)" % (mod, e))
    for fn in ("ds_wrapper.cp37-win_amd64.pyd", "DroneSwarmServer.exe",
               "python37.dll"):
        if not os.path.isfile(os.path.join(AOS, fn)):
            rep.warn("%s is missing from AOS server/ — a field launch needs "
                     "it (rebuild per AOS server/README.md)" % fn)
    cert = os.path.join(AOS, "certs", "swisssign_gold_ca_g2.pem")
    rep.check(os.path.isfile(cert), "bundled certificate %s missing" % cert)
    return "Python %d.%d.%d with numpy, OpenCV (mp4v), paho 2.x" % v[:3]


# ------------------------------------------------------------ compile

def check_compile(rep):
    roots = [AOS, os.path.join(REPO, "rc-joystick", "pc")]
    n = 0
    for root in roots:
        for path in py_files(root):
            n += 1
            try:
                compile(read(path), path, "exec", dont_inherit=True)
            except SyntaxError as e:
                rep.fail("%s:%s: %s (Python %d.%d)"
                         % (os.path.relpath(path, REPO), e.lineno, e.msg,
                            *sys.version_info[:2]))
    return "%d Python files compile under %d.%d" % ((n,) + sys.version_info[:2])


# ------------------------------------------------------------ imports

def check_imports(rep):
    install_stub()
    import importlib
    for mod in FLIGHT_MODULES:
        try:
            with _quiet():
                importlib.import_module(mod)
        except Exception as e:
            rep.fail("import %s failed: %r" % (mod, e))
    rep.check(not getattr(sys.modules.get("ds_wrapper"), "_fleet", True),
              "an import configured the fake fleet (something called the "
              "wrapper at import time)")
    return "%d flight-path modules import" % len(FLIGHT_MODULES)


class _quiet(object):
    def __enter__(self):
        self._out = sys.stdout
        sys.stdout = io.StringIO()

    def __exit__(self, *a):
        sys.stdout = self._out


# ---------------------------------------------------------------- ps1

PS_PARSE = r"""
$ErrorActionPreference = 'Stop'
foreach ($p in $args) {
  $tok = $null; $err = $null
  [void][System.Management.Automation.Language.Parser]::ParseFile($p, [ref]$tok, [ref]$err)
  foreach ($e in $err) { "ERR`t$p`t$($e.Extent.StartLineNumber)`t$($e.Message)" }
  $bytes = [System.IO.File]::ReadAllBytes($p)
  $bom = $bytes.Length -ge 3 -and $bytes[0] -eq 0xEF -and $bytes[1] -eq 0xBB -and $bytes[2] -eq 0xBF
  if (-not $bom) {
    foreach ($t in $tok) {
      if ($t.Kind -in 'StringLiteral','StringExpandable','HereStringLiteral','HereStringExpandable','Generic') {
        if ($t.Text -match '[^\x00-\x7F]') { "ASCII`t$p`t$($t.Extent.StartLineNumber)`t$($t.Text.Substring(0, [Math]::Min(40, $t.Text.Length)))" }
      }
    }
  }
}
"""


def check_ps1(rep):
    files = sorted(glob.glob(os.path.join(AOS, "*.ps1")) +
                   glob.glob(os.path.join(REPO, "rc-joystick", "**", "*.ps1"),
                             recursive=True))
    tmp = os.path.join(tempfile.mkdtemp(prefix="bench_ps_"), "parse.ps1")
    with open(tmp, "w", encoding="utf-8-sig") as f:
        f.write(PS_PARSE)
    r = subprocess.run(["powershell", "-NoProfile", "-ExecutionPolicy",
                        "Bypass", "-File", tmp] + files,
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                       timeout=60, creationflags=CREATE_NO_WINDOW)
    out = r.stdout.decode("utf-8", "replace")
    for line in out.splitlines():
        parts = line.split("\t")
        if parts[0] == "ERR" and len(parts) >= 4:
            rep.fail("%s:%s: %s" % (os.path.relpath(parts[1], REPO), parts[2],
                                    parts[3]))
        elif parts[0] == "ASCII" and len(parts) >= 4:
            rep.fail("%s:%s: non-ASCII in a string literal of a file with no "
                     "BOM (PowerShell 5.1 misreads it): %s"
                     % (os.path.relpath(parts[1], REPO), parts[2], parts[3]))
    rep.check(r.returncode == 0, "PowerShell parser run failed: %s"
              % out.strip()[-300:])
    return "%d PowerShell scripts parse" % len(files)


# ---------------------------------------------------------- launchers

class _Parsed(Exception):
    def __init__(self, parser, ns=None):
        self.parser = parser
        self.ns = ns


def capture_parser(module):
    """The script's ArgumentParser, captured by running its main() up to
    parse_args (no side effects happen before that in any of them)."""
    import argparse
    import importlib
    install_stub()
    mod = importlib.import_module(module)
    real = argparse.ArgumentParser.parse_args

    def fake(self, args=None, namespace=None):
        raise _Parsed(self)
    argparse.ArgumentParser.parse_args = fake
    old_argv = sys.argv
    sys.argv = [module + ".py"]
    try:
        with _quiet():
            mod.main()
    except _Parsed as p:
        return p.parser
    finally:
        argparse.ArgumentParser.parse_args = real
        sys.argv = old_argv
    raise RuntimeError("%s.main() never called parse_args" % module)


def validate_argv(module, argv):
    """Run module.main() with argv through its own validation. Every
    controller calls the wrapper right after validating, and the inert stub
    raises there, which means "validation passed". Returns an error string
    or None."""
    import importlib
    install_stub()
    mod = importlib.import_module(module)
    old_argv = sys.argv
    sys.argv = [module + ".py"] + list(argv)
    err = io.StringIO()
    old_err, old_out = sys.stderr, sys.stdout
    sys.stderr, sys.stdout = err, io.StringIO()
    try:
        mod.main()
        return "main() returned without reaching the wrapper"
    except SystemExit as e:
        return "exits %s: %s" % (e.code, err.getvalue().strip().splitlines()[-1]
                                 if err.getvalue().strip() else "")
    except RuntimeError as e:
        if "no simulated fleet configured" in str(e):
            return None
        return "raised %r" % (e,)
    except Exception as e:
        return "raised %r" % (e,)
    finally:
        sys.argv = old_argv
        sys.stderr, sys.stdout = old_err, old_out


def parser_defaults(parser):
    return {opt: act.default for act in parser._actions
            for opt in act.option_strings}


# Launcher validation that duplicates a script constant: variable -> where
# the script keeps the same bound.
BOUNDS = {
    "GimbalPitch": ("swarm_flocking.py", "GIMBAL_PITCH_MIN", "GIMBAL_PITCH_MAX"),
    "StitchOffset": ("heading_demostitch.py", "OFFSET_MIN_DEG", "OFFSET_MAX_DEG"),
    "PlaneGain": ("swarm_plane.py", "PLANE_GAIN_MIN", "PLANE_GAIN_MAX"),
    "RecordMaxSeconds": ("clip_recorder.py", "MAX_SECONDS_MIN",
                         "MAX_SECONDS_MAX"),
}


def check_launchers(rep):
    from bench.common import source_constant
    parsers = {}
    for module in ("swarm_flocking", "joystick_controller", "swarm_gui"):
        try:
            parsers[module] = capture_parser(module)
        except Exception as e:
            rep.fail("could not read %s's flags: %r" % (module, e))
    plan = [("dji-flocking.ps1", "flocking", "swarm_flocking.py"),
            ("dji-flocking.ps1", "gui", "swarm_gui.py"),
            ("dji-gui.ps1", "gui", "swarm_gui.py"),
            ("dji-joystick.ps1", "joystick", "joystick_controller.py"),
            # The GUI is how joystick_controller.py arms VS (Start/Stop).
            ("dji-joystick.ps1", "gui", "swarm_gui.py")]
    printed = {}
    for launcher, key, want in plan:
        if launcher not in printed:
            try:
                printed[launcher] = launcher_args(launcher)
            except Exception as e:
                rep.fail("%s -PrintArgs: %s" % (launcher, e))
                printed[launcher] = {}
        line = printed[launcher].get(key)
        if not line:
            if launcher in printed and printed[launcher]:
                rep.fail("%s -PrintArgs has no %r command" % (launcher, key))
            continue
        try:
            script, args = split_command(line)
        except ValueError as e:
            rep.fail("%s: %s" % (launcher, e))
            continue
        rep.check(script == want, "%s runs %s, expected %s"
                  % (launcher, script, want))
        module = want[:-3]
        parser = parsers.get(module)
        if parser is None:
            continue
        try:
            with _quiet():
                old = sys.stderr
                sys.stderr = io.StringIO()
                try:
                    parser.parse_args(args)
                finally:
                    sys.stderr = old
        except SystemExit:
            rep.fail("%s passes flags %s does not accept: %s"
                     % (launcher, want, line))
            continue
        if module != "swarm_gui":
            why = validate_argv(module, args)
            rep.check(why is None, "%s's command line fails %s's own "
                      "validation (%s): %s" % (launcher, want, why, line))

    # Literals the flocking launcher compares against to omit a flag.
    src = read(os.path.join(AOS, "dji-flocking.ps1"))
    defaults = parser_defaults(parsers.get("swarm_flocking")) \
        if "swarm_flocking" in parsers else {}
    pat = re.compile(r"""if\s*\(\s*\$(\w+)\s+-ne\s+(-?[\d.]+|'[^']*')\s*\)\s*\{[^}]*?"\s*(--[\w-]+)""")
    found = 0
    for var, lit, flag in pat.findall(src):
        found += 1
        if flag not in defaults:
            rep.fail("dji-flocking.ps1 forwards %s, which swarm_flocking.py "
                     "does not have" % flag)
            continue
        want = defaults[flag]
        got = lit.strip("'") if lit.startswith("'") else float(lit)
        if isinstance(want, (int, float)) and not isinstance(want, bool):
            same = abs(float(want) - float(got)) < 1e-9
        else:
            same = str(want) == str(got)
        rep.check(same, "dji-flocking.ps1 omits %s when $%s is %s, but "
                  "swarm_flocking.py's default is %r: a configured %s would be "
                  "silently dropped" % (flag, var, lit, want, lit))
    rep.check(found >= 10, "found only %d 'omit when default' lines in "
              "dji-flocking.ps1 — has the launcher's format changed?" % found)

    # Duplicated validation bounds.
    for var, lo_s, hi_s in re.findall(
            r"if\s*\(\s*\$(\w+)\s+-lt\s+(-?[\d.]+)\s+-or\s+\$\1\s+-gt\s+(-?[\d.]+)\s*\)",
            src):
        if var not in BOUNDS:
            continue
        fname, lo_name, hi_name = BOUNDS[var]
        lo, hi = source_constant(fname, lo_name), source_constant(fname, hi_name)
        rep.check(abs(float(lo_s) - lo) < 1e-9 and abs(float(hi_s) - hi) < 1e-9,
                  "dji-flocking.ps1 bounds %s to [%s, %s] but %s says [%s, %s]"
                  % (var, lo_s, hi_s, fname, lo, hi))

    # Config keys the launcher would silently ignore.
    block = re.search(r"\$settings\s*=\s*@\{(.*?)\n\}", src, re.S)
    known = set(re.findall(r"(\w+)\s*=", block.group(1))) if block else set()
    rep.check(known, "could not find the $settings block in dji-flocking.ps1")
    cfg_path = os.path.join(AOS, "flocking.config.psd1")
    r = subprocess.run(["powershell", "-NoProfile", "-Command",
                        "(Import-PowerShellDataFile -Path '%s').Keys | "
                        "ConvertTo-Json -Compress" % cfg_path],
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                       timeout=60, creationflags=CREATE_NO_WINDOW)
    try:
        keys = json.loads(r.stdout.decode("utf-8", "replace") or "[]")
        keys = [keys] if isinstance(keys, str) else keys
    except ValueError:
        keys = []
        rep.fail("flocking.config.psd1 does not load: %s"
                 % r.stdout.decode("utf-8", "replace").strip()[-200:])
    for k in keys:
        rep.check(k in known, "flocking.config.psd1 key %r is unknown to "
                  "dji-flocking.ps1 and is silently ignored (typo?)" % k)

    # The joystick pane: the RC Pro bridge (rc-joystick/pc), never the retired
    # Taranis readController.py. Its profile decides what angular.x carries
    # (flocking: spacing; joystick: the gimbal), and its output must reach the
    # port the controller listens on.
    for launcher, profile, ctl_key in (
            ("dji-flocking.ps1", "flocking", "flocking"),
            ("dji-joystick.ps1", "joystick", "joystick")):
        check_bridge_pane(rep, launcher, printed.get(launcher) or {},
                          profile, ctl_key, parsers)
    return ("launcher command lines (with flocking.config.psd1) pass the "
            "scripts' flags and validation; %d default literals, %d config "
            "keys checked; both joystick panes run rcjoy bridge" % (found, len(keys)))


RCJOY_PC = os.path.join(REPO, "rc-joystick", "pc")


def check_bridge_pane(rep, launcher, printed, profile, ctl_key, parsers):
    """The launcher's "controller" pane must be `python -m rcjoy bridge` in
    rc-joystick/pc, with `profile`, sending to the port the `ctl_key`
    command's controller listens on."""
    line = printed.get("controller")
    if not printed:
        return                      # -PrintArgs already failed above
    if not line:
        rep.fail("%s -PrintArgs has no 'controller' (joystick) command" % launcher)
        return
    try:
        tool, args = split_command(line)
    except ValueError as e:
        rep.fail("%s controller pane: %s" % (launcher, e))
        return
    if not (tool == "-m" and args[:2] == ["rcjoy", "bridge"]):
        rep.fail("%s's joystick pane runs %r, expected 'python -m rcjoy bridge "
                 "...' (the RC Pro joystick; the Taranis is retired)" % (launcher, line))
        return
    cdir = printed.get("controller_dir") or ""
    rep.check(os.path.normcase(os.path.abspath(cdir)) ==
              os.path.normcase(os.path.abspath(RCJOY_PC)),
              "%s starts the bridge in %r, expected %s (where `-m rcjoy` resolves)"
              % (launcher, cdir, RCJOY_PC))
    if RCJOY_PC not in sys.path:
        sys.path.insert(0, RCJOY_PC)
    from rcjoy.__main__ import _args as rcjoy_args
    from rcjoy.bridge import parse_out
    try:
        with _quiet():
            old = sys.stderr
            sys.stderr = io.StringIO()
            try:
                ns = rcjoy_args(args[1:])
            finally:
                sys.stderr = old
    except SystemExit:
        rep.fail("%s passes flags rcjoy bridge does not accept: %s" % (launcher, line))
        return
    rep.check(ns.profile == profile, "%s runs the bridge with --profile %s, "
              "expected %s: angular.x would carry the wrong dial"
              % (launcher, ns.profile, profile))
    outs = [parse_out(o) for o in (ns.out or ["127.0.0.1:5055"])]
    port = 5055
    ctl_line = printed.get(ctl_key)
    module = {"flocking": "swarm_flocking", "joystick": "joystick_controller"}[ctl_key]
    if ctl_line and module in parsers:
        try:
            with _quiet():
                port = parsers[module].parse_args(split_command(ctl_line)[1]).port
        except SystemExit:
            pass                    # reported by the flag check above
    rep.check(any(h in ("127.0.0.1", "localhost") and p == port for h, p in outs),
              "%s's bridge sends to %s, but the controller listens on :%d"
              % (launcher, ns.out, port))


# ----------------------------------------------------------- protocol

def _call_name(node):
    f = node.func
    return f.attr if isinstance(f, ast.Attribute) else getattr(f, "id", None)


def _leading_literal(node):
    """The literal text a command expression starts with, if any."""
    if isinstance(node, ast.Str):
        return node.s
    if isinstance(node, ast.JoinedStr):
        out = ""
        for v in node.values:
            if isinstance(v, ast.Str):
                out += v.s
            else:
                break
        return out or None
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        return _leading_literal(node.left)
    if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
            and node.func.attr == "format"):
        return _leading_literal(node.func.value)
    return None


def python_commands():
    """{keyword: [where]} for every command string Python sends."""
    sends = {"send_command": 0, "sendWayPointData": 0, "send": 1}
    out = {}
    for fn in ("joystick_controller.py", "swarm_flocking.py",
               "mqtt_command_sender.py"):
        path = os.path.join(AOS, fn)
        tree = ast.parse(read(path), path)
        assigns = {}
        for node in ast.walk(tree):
            if isinstance(node, ast.Assign) and len(node.targets) == 1 and \
                    isinstance(node.targets[0], ast.Name):
                lit = _leading_literal(node.value)
                if lit:
                    assigns.setdefault(node.targets[0].id, []).append(lit)
        for node in ast.walk(tree):
            if not isinstance(node, ast.Call):
                continue
            name = _call_name(node)
            if name not in sends or len(node.args) <= sends[name]:
                continue
            arg = node.args[sends[name]]
            lits = []
            lit = _leading_literal(arg)
            if lit:
                lits = [lit]
            elif isinstance(arg, ast.Name) and arg.id in assigns:
                lits = assigns[arg.id]
            for lit in lits:
                kw = lit.split(":", 1)[0] + (":" if ":" in lit else "")
                out.setdefault(kw, []).append("%s:%d" % (fn, node.lineno))
        # request_scan() sends LINKDIAG through send(); counted via "send".
    return out


def vs_field_count():
    tree = ast.parse(read(os.path.join(AOS, "joystick_controller.py")))
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef) and node.name == "send_vs":
            for sub in ast.walk(node):
                if isinstance(sub, ast.JoinedStr) and \
                        _leading_literal(sub) == "VS:":
                    return sum(1 for v in sub.values
                               if isinstance(v, ast.FormattedValue))
    return None


def check_protocol(rep):
    java_dir = os.path.join(REPO, "lis-swarm-app", "app", "src", "main", "java")
    swarm = glob.glob(os.path.join(java_dir, "**", "SwarmActivity.java"),
                      recursive=True)
    embedded = glob.glob(os.path.join(java_dir, "**", "MQTTEmbedded.java"),
                         recursive=True)
    if not swarm:
        rep.fail("SwarmActivity.java not found under %s" % java_dir)
        return ""
    js = read(swarm[0])
    m = re.search(r"void onCommandReceived\(.*?\n    \}\n", js, re.S)
    body = m.group(0) if m else ""
    rep.check(body, "could not find SwarmActivity.onCommandReceived")
    equals = set(re.findall(r'command\.equals\("([^"]+)"\)', body))
    starts = set(re.findall(r'command\.startsWith\("([^"]+)"\)', body))
    consts = dict(re.findall(
        r'static final String (\w+)\s*=\s*"([^"]*)"', js))
    for name in re.findall(r"command\.startsWith\((\w+_PREFIX)\)", body):
        if name in consts:
            starts.add(consts[name])

    py = python_commands()
    rep.check(py, "found no command strings in the Python sources")
    inert = {"IDCHECK:"}         # deliberately ignored by the app
    for kw, where in sorted(py.items()):
        if kw in inert:
            continue
        handled = (kw in equals) or (kw.endswith(":") and kw in starts) or \
                  any(kw.startswith(s) for s in starts if s.endswith(":"))
        rep.check(handled, "Python sends %r (%s) but "
                  "SwarmActivity.onCommandReceived does not handle it"
                  % (kw, where[0]))

    # VS: field count.
    n = vs_field_count()
    mins = [int(x) for x in re.findall(r"parts\.length\s*>=\s*(\d+)", body)]
    if rep.check(n and mins, "could not read the VS: field counts"):
        rep.check(min(mins) <= n <= max(mins),
                  "Python's VS: has %d fields, the app reads %d..%d"
                  % (n, min(mins), max(mins)))

    # AIRLINK: field names.
    am = re.search(r"void applyAirlinkSettings\(.*?\n    \}\n", js, re.S)
    jkeys = set(re.findall(r'key\.equals\("(\w+)"\)', am.group(0) if am else ""))
    sf = read(os.path.join(AOS, "swarm_flocking.py"))
    pkeys = set(re.findall(r'fields\.(?:append|insert)\(\s*(?:0,\s*)?"(\w+)=', sf))
    rep.check(pkeys, "found no AIRLINK: fields in swarm_flocking.py")
    for k in sorted(pkeys - jkeys):
        rep.fail("swarm_flocking.py sends AIRLINK field %r; the app knows %s"
                 % (k, sorted(jkeys)))

    # Diagnostic prefixes, topics, LINKSCAN fields.
    mq = read(os.path.join(AOS, "mqtt_command_sender.py"))
    for pfx in ("LINK:", "LINKSCAN:", "AIRLINKRES:"):
        rep.check(pfx in consts.values(), "the app has no %r diagnostic "
                  "prefix" % pfx)
        rep.check('payload.startswith("%s")' % pfx in mq,
                  "mqtt_command_sender.py does not parse %r" % pfx)
    py_diag = re.search(r'^DIAG_TOPIC\s*=\s*"([^"]+)"', mq, re.M)
    py_cmd = re.search(r'^COMMAND_TOPIC\s*=\s*"([^"]+)"', mq, re.M)
    if embedded:
        ej = read(embedded[0])
        jd = re.search(r'DIAG_TOPIC\s*=\s*"([^"]+)"', ej)
        rep.check(jd and py_diag and jd.group(1) == py_diag.group(1),
                  "diagnostic topic differs: app %s, PC %s"
                  % (jd and jd.group(1), py_diag and py_diag.group(1)))
    else:
        rep.fail("MQTTEmbedded.java not found")
    dlg = glob.glob(os.path.join(AOS, "DroneSwarmServer", "**",
                                 "Dialog1Dlg.cpp"), recursive=True)
    if dlg:
        top = re.search(r'#define\s+TOPIC\s+"([^"]+)"', read(dlg[0]))
        rep.check(top and py_cmd and top.group(1) == py_cmd.group(1),
                  "DroneSwarmServer publishes on %r but the identity probe "
                  "listens on %r" % (top and top.group(1),
                                     py_cmd and py_cmd.group(1)))
    scan_fields = set(re.findall(r'readScanField\([^)]*"(\w+)"', js))
    scan_fields |= set(re.findall(r":(\w+)=%d", js))
    for k in ("band", "bw"):
        rep.check(k in scan_fields, "LINKSCAN has no %r field (swarm_flocking "
                  "checks AIRLINK results against it)" % k)
    link_fmt = re.search(r'LINK_STATUS_PREFIX \+ "((?:%d:?)+)"', js)
    rep.check(link_fmt and link_fmt.group(1).count("%d") >= 3,
              "the app's LINK: line no longer carries 3 values")
    _check_app_vs_binding(rep, js, body)
    return ("%d Python command keywords handled by SwarmActivity; VS: %s "
            "fields, their order, the DJI binding and the lockout pinned; "
            "AIRLINK keys, diag prefixes and topics agree" % (len(py), n))


def _strip_java_comments(src):
    src = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    return re.sub(r"//[^\n]*", "", src)


def _check_app_vs_binding(rep, js, body):
    """How the app turns a VS: string into a DJI command. Nothing on the PC
    side (the fake fleet parses VS: as the protocol says) can see a mistake
    here, and every one of these has flown wrong before or would fly wrong
    silently, so they are pinned. See CLAUDE.md, coordinate-frame gotcha."""
    code = _strip_java_comments(body)
    got = {v: int(i) for v, i in re.findall(
        r"(\w+)\s*=\s*Double\.parseDouble\(\s*parts\[(\d)\]\s*\)", code)}
    want = {"vsPitch": 0, "vsRoll": 1, "vsYaw": 2, "vsThrottle": 3,
            "cmdGimbalPitch": 4, "cmdGimbalYaw": 5}
    for var, idx in sorted(want.items(), key=lambda kv: kv[1]):
        rep.check(got.get(var) == idx, "the app reads VS: field %d into %s, "
                  "but into %r now (protocol: north:east:yaw-rate:altitude:"
                  "gimbal-pitch:gimbal-yaw)" % (
                      idx, var, [v for v, i in got.items() if i == idx]))
    m = re.search(r"void startVsSendLoop\(\).*?\n    \}\n", js, re.S)
    loop = _strip_java_comments(m.group(0)) if m else ""
    rep.check(loop, "could not find SwarmActivity.startVsSendLoop")
    for call, why in (
            ("setRollPitchCoordinateSystem(FlightCoordinateSystem.GROUND)",
             "pitch/roll are world N/E, never body axes"),
            ("setRollPitchControlMode(RollPitchControlMode.VELOCITY)",
             "pitch/roll are velocities"),
            ("setYawControlMode(YawControlMode.ANGULAR_VELOCITY)",
             "yaw is a RATE (the PC runs heading-hold)"),
            ("setVerticalControlMode(VerticalControlMode.POSITION)",
             "throttle is an absolute altitude"),
            ("setPitch(vsRoll)", "DJI pitch drives EAST on this airframe: it "
             "must get the protocol's east field (2026-07-05 axis swap)"),
            ("setRoll(vsPitch)", "DJI roll drives NORTH: it must get the "
             "protocol's north field (2026-07-05 axis swap)"),
            ("setYaw(vsYaw)", "yaw rate"),
            ("setVerticalThrottle(vsThrottle)", "altitude")):
        rep.check(re.search(r"param\.\s*" + re.escape(call).replace(
            r"\(", r"\(\s*").replace(r"\)", r"\s*\)"), loop),
            "startVsSendLoop no longer calls param.%s (%s)" % (call, why))
    m = re.search(r"if\s*\(\s*pcLockout\s*&&\s*\((.*?)\)\s*\)\s*\{", code,
                  re.S)
    cond = m.group(1) if m else ""
    rep.check(cond, "could not find the RC lockout gate in onCommandReceived")
    for cmd in ("VS:", "ENABLE_VS", "TAKEOFF", "LAND"):
        rep.check('"%s"' % cmd in cond, "the RC's Disable VS lockout no "
                  "longer drops %s from the PC" % cmd)
    rep.check('"DISABLE_VS"' not in cond, "the RC lockout drops DISABLE_VS: "
              "GUI Stop and the failsafes could not disarm a latched drone")


# ---------------------------------------------------------------- gui

# What each safety-relevant GUI button must post. The bench's simulated
# flight drives the HTTP routes directly, so a button wired to the wrong
# action would otherwise pass every check.
GUI_BUTTONS = {
    "btn-start": ("start", True),          # (action, carries shapes_sha)
    "btn-stop": ("stop", False),
    "btn-rotcheck": ("rotation_check", False),
}


def _check_gui_buttons(rep, html):
    for bid, (action, sha) in sorted(GUI_BUTTONS.items()):
        m = re.search(r"getElementById\(\s*['\"]%s['\"]\s*\)\s*\."
                      r"addEventListener\(\s*['\"]click['\"]" % re.escape(bid),
                      html)
        if not rep.check(m, "gui/index.html: no click handler on #%s" % bid):
            continue
        nxt = html.find("getElementById(", m.end())
        handler = html[m.end():nxt if nxt > 0 else m.end() + 800]
        acts = re.findall(r"action:\s*['\"](\w+)['\"]", handler)
        rep.check(acts == [action], "gui/index.html: #%s posts %s, expected "
                  "only %r" % (bid, acts, action))
        if sha:
            rep.check("shapes_sha" in handler, "gui/index.html: #%s no "
                      "longer sends the rendered map's shapes_sha" % bid)


def check_gui(rep):
    html = read(os.path.join(AOS, "gui", "index.html"))
    scripts = re.findall(r"<script(?![^>]*\bsrc=)[^>]*>(.*?)</script>", html,
                         re.S)
    rep.check(scripts, "no inline <script> in gui/index.html")
    node = _which("node")
    js_note = ""
    if node:
        tmp = tempfile.mkdtemp(prefix="bench_js_")
        for i, s in enumerate(scripts):
            p = os.path.join(tmp, "inline%d.js" % i)
            with open(p, "w", encoding="utf-8") as f:
                f.write(s)
            r = subprocess.run([node, "--check", p], stdout=subprocess.PIPE,
                               stderr=subprocess.STDOUT, timeout=60,
                               creationflags=CREATE_NO_WINDOW)
            if r.returncode != 0:
                out = r.stdout.decode("utf-8", "replace").strip()
                rep.fail("gui/index.html inline script %d does not parse: %s"
                         % (i, " | ".join(out.splitlines()[:4])))
        js_note = "inline script parses (node); "
    else:
        rep.warn("node not found: the GUI's JavaScript was not syntax-checked")

    gui = read(os.path.join(AOS, "swarm_gui.py"))
    automap = read(os.path.join(AOS, "automap.py"))
    flock = read(os.path.join(AOS, "swarm_flocking.py"))

    def actions_in(src):
        acts = set(re.findall(r'action == "(\w+)"', src))
        for group in re.findall(r"action in \(([^)]*)\)", src):
            acts |= set(re.findall(r'"(\w+)"', group))
        return acts

    def frozenset_named(src, name):
        m = re.search(name + r"\s*=\s*frozenset\(\((.*?)\)\)", src, re.S)
        return set(re.findall(r'"(\w+)"', m.group(1))) if m else set()

    gui_actions = actions_in(gui) | frozenset_named(gui, "SHAPE_EDIT_ACTIONS")
    page_actions = set()
    for expr in re.findall(r"action:\s*([^,}\n]+)", html):
        page_actions |= set(re.findall(r"['\"](\w+)['\"]", expr))
    rep.check(page_actions, "found no actions in gui/index.html")
    _check_gui_buttons(rep, html)
    for a in sorted(page_actions - gui_actions):
        rep.fail("the GUI page posts action %r, which swarm_gui.py rejects "
                 "(400)" % a)

    routes = set(re.findall(r"(?:fetch|postJson)\(\s*['\"`](/[\w/]*)", html))
    served = set(re.findall(r'path [!=]= "(/[\w/]*)"', gui)) | {"/", "/index.html"}
    am_routes = set(re.findall(r'path == "(/automap/\w+)"', automap))
    for r_ in sorted(routes):
        ok = r_ in served or r_ in am_routes
        rep.check(ok, "the GUI page calls %s, which swarm_gui.py/automap.py "
                  "does not serve" % r_)

    # Everything swarm_gui forwards over UDP must be understood by the
    # controller (unknown actions are dropped silently there). Map edits are
    # applied by the GUI itself and only a reload_shapes hint goes out, so
    # the forwarded set is the /command handler's own branches.
    flock_actions = actions_in(flock) | frozenset_named(flock, "SHAPE_ACTIONS")
    m = re.search(r'if action == "start":(.*?)"bad action"', gui, re.S)
    rep.check(m, "could not find swarm_gui.py's /command action branches")
    forwarded = (actions_in('action == "start"' + m.group(1)) if m else set())
    forwarded = (forwarded - frozenset_named(gui, "SHAPE_EDIT_ACTIONS")) |         {"reload_shapes"}
    for a in sorted(forwarded - flock_actions):
        rep.fail("swarm_gui.py forwards %r, which swarm_flocking.py's "
                 "command_listener ignores" % a)
    return ("%s%d page actions, %d routes, %d forwarded actions all "
            "handled; Start/Stop/Rotation buttons post the right action"
            % (js_note, len(page_actions), len(routes), len(forwarded)))


def _which(name):
    for d in os.environ.get("PATH", "").split(os.pathsep):
        for ext in ("", ".exe", ".cmd"):
            p = os.path.join(d.strip('"'), name + ext)
            if os.path.isfile(p):
                return p
    for p in (r"C:\Program Files\nodejs\node.exe",):
        if os.path.isfile(p):
            return p
    return None


# --------------------------------------------------------------- wire

def check_wire(rep, sim_repo):
    stitch = os.path.join(sim_repo, "Assets", "Scripts", "ImageStitching")
    tool = os.path.join(stitch, "tools", "check_wire_layout.py")
    if not os.path.isfile(tool):
        print("RESULT: sim repo not found at %s (pass --sim-repo); the Unity "
              "wire layout was not checked" % sim_repo)
        return None
    # The tool passes silently when a file it should parse is missing.
    for rel in ("PyUniSharingFast.cs", "StitcherThreading.py",
                os.path.join("tools", "planar_feed_bench.py")):
        rep.check(os.path.isfile(os.path.join(stitch, rel)),
                  "check_wire_layout input missing: %s" % rel)
    rep.check(os.path.isfile(os.path.join(sim_repo, "Assets", "Scripts", "dji",
                                          "ImageSharing.cs")),
              "check_wire_layout input missing: Assets/Scripts/dji/ImageSharing.cs")
    want = os.path.join(os.path.dirname(sim_repo), "DJI_Swarm", "AOS server",
                        "utils", "imageSharingUtil.py")
    rep.check(os.path.normcase(os.path.abspath(want)) ==
              os.path.normcase(os.path.join(AOS, "utils", "imageSharingUtil.py")),
              "check_wire_layout looks for DJI_Swarm next to the sim repo "
              "(%s), not at this checkout" % want)
    r = subprocess.run([sys.executable, tool], cwd=stitch,
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                       timeout=120, creationflags=CREATE_NO_WINDOW)
    out = r.stdout.decode("utf-8", "replace")
    sys.stdout.write(out)
    rep.check(r.returncode == 0, "check_wire_layout.py failed: %s"
              % " | ".join(l for l in out.splitlines() if l.strip())[-300:])
    rep.check("skipped" not in out.lower(), "check_wire_layout.py skipped "
              "part of its check")
    return "Unity wire layout consistent with this checkout"


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=("env", "compile", "imports", "ps1",
                                     "launchers", "protocol", "gui", "wire"))
    ap.add_argument("--sim-repo", default=SIM_REPO_DEFAULT)
    a = ap.parse_args()
    rep = Report(a.what)
    try:
        if a.what == "wire":
            summary = check_wire(rep, a.sim_repo)
            if summary is None:
                return SKIP
        else:
            summary = globals()["check_" + a.what](rep)
    except Exception as e:
        import traceback
        traceback.print_exc()
        rep.fail("check crashed: %r" % (e,))
        summary = ""
    return rep.finish(summary)


if __name__ == "__main__":
    sys.exit(main())
