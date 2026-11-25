"""Shared helpers for the pre-flight bench (stdlib only, Python 3.7).

Every bench check is a separate process that ends with one ``RESULT: ...``
line and one of these exit codes, which preflight_bench.py turns into the
PASS / FAIL / WARN / SKIP column.
"""

import json
import os
import re
import socket
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request

PASS, FAIL, SKIP, WARN = 0, 1, 77, 78

HERE = os.path.dirname(os.path.abspath(__file__))
AOS = os.path.dirname(HERE)
REPO = os.path.dirname(AOS)

CREATE_NO_WINDOW = 0x08000000


class Report(object):
    """Collects findings for one check and turns them into an exit code."""

    def __init__(self, name):
        self.name = name
        self.fails = []
        self.warns = []
        self.notes = []
        self.where = ""
        self.n_checks = 0

    def phase(self, where):
        self.where = where
        print("--- %s" % where, flush=True)

    def _tag(self, msg):
        return "[%s] %s" % (self.where, msg) if self.where else msg

    def check(self, cond, msg):
        self.n_checks += 1
        if not cond:
            self.fails.append(self._tag(msg))
            print("  FAIL: " + self._tag(msg), flush=True)
        return bool(cond)

    def fail(self, msg):
        return self.check(False, msg)

    def warn(self, msg):
        self.warns.append(self._tag(msg))
        print("  WARN: " + self._tag(msg), flush=True)

    def note(self, msg):
        self.notes.append(msg)
        print("  " + msg, flush=True)

    def finish(self, ok_summary):
        if self.fails:
            head = self.fails[0]
            more = " (+%d more)" % (len(self.fails) - 1) if len(self.fails) > 1 else ""
            print("RESULT: %s%s" % (head, more), flush=True)
            return FAIL
        if self.warns:
            print("RESULT: %s; WARN: %s" % (ok_summary, self.warns[0]), flush=True)
            return WARN
        print("RESULT: " + ok_summary, flush=True)
        return PASS


def source_constant(filename, name):
    """A module-level literal (e.g. MAX_CMD_MPS) read from a script's SOURCE.
    swarm_flocking.py and joystick_controller.py import ds_wrapper at module
    level, so the bench never imports them into a process that could load the
    real wrapper."""
    import ast
    path = filename if os.path.isabs(filename) else os.path.join(AOS, filename)
    with open(path, encoding="utf-8") as f:
        tree = ast.parse(f.read(), path)
    for node in tree.body:
        if isinstance(node, ast.Assign):
            for t in node.targets:
                if isinstance(t, ast.Name) and t.id == name:
                    return ast.literal_eval(node.value)
    raise KeyError("%s not found in %s" % (name, filename))


def free_port(kind=socket.SOCK_DGRAM, host="127.0.0.1"):
    s = socket.socket(socket.AF_INET, kind)
    try:
        s.bind((host, 0))
        return s.getsockname()[1]
    finally:
        s.close()


def free_ports(n):
    """n distinct ports free for both UDP and TCP on 127.0.0.1."""
    out = []
    while len(out) < n:
        p = free_port(socket.SOCK_DGRAM)
        t = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            t.bind(("127.0.0.1", p))
        except OSError:
            continue
        finally:
            t.close()
        if p not in out:
            out.append(p)
    return out


def child_env(extra=None):
    env = dict(os.environ)
    env["PYTHONIOENCODING"] = "utf-8"
    env["PYTHONUNBUFFERED"] = "1"
    env.pop("PYTHONOPTIMIZE", None)
    if extra:
        env.update(extra)
    return env


class Proc(object):
    """A child process whose combined output is logged to a file and kept in
    memory, so a scenario can wait for a line and scan it afterwards."""

    def __init__(self, name, argv, log_path, cwd=AOS, env=None):
        self.name = name
        self.lines = []
        self._lock = threading.Lock()
        self._log = open(log_path, "w", encoding="utf-8", errors="replace")
        self.p = subprocess.Popen(
            argv, cwd=cwd, env=env or child_env(), stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            creationflags=CREATE_NO_WINDOW)
        self._t = threading.Thread(target=self._pump, daemon=True)
        self._t.start()

    def _pump(self):
        for raw in iter(self.p.stdout.readline, b""):
            line = raw.decode("utf-8", "replace").rstrip("\r\n")
            with self._lock:
                self.lines.append((time.time(), line))
            self._log.write(line + "\n")
            self._log.flush()
        self._log.close()

    def mark(self):
        with self._lock:
            return len(self.lines)

    def text(self, since=0):
        with self._lock:
            return [l for _, l in self.lines[since:]]

    def find(self, pattern, since=0):
        rx = re.compile(pattern)
        return [l for l in self.text(since) if rx.search(l)]

    def wait_for(self, pattern, timeout, since=0):
        rx = re.compile(pattern)
        deadline = time.time() + timeout
        while time.time() < deadline:
            for l in self.text(since):
                if rx.search(l):
                    return l
            if self.p.poll() is not None:
                time.sleep(0.2)          # let the pump drain
                for l in self.text(since):
                    if rx.search(l):
                        return l
                return None
            time.sleep(0.05)
        return None

    def alive(self):
        return self.p.poll() is None

    def wait(self, timeout):
        try:
            return self.p.wait(timeout)
        except subprocess.TimeoutExpired:
            return None

    def kill(self):
        if self.p.poll() is None:
            self.p.kill()
            self.p.wait(5)
        self._t.join(2)

    def tail(self, n=30):
        return self.text()[-n:]


def udp_send(port, data, host="127.0.0.1"):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.sendto(data if isinstance(data, bytes) else data.encode("utf-8"),
                 (host, port))
    finally:
        s.close()


def http_json(method, url, body=None, timeout=5.0):
    """(status, decoded JSON or None). Never raises on HTTP errors."""
    data = None if body is None else json.dumps(body).encode("utf-8")
    req = urllib.request.Request(url, data=data, method=method,
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            raw = r.read()
            status = r.status
    except urllib.error.HTTPError as e:
        raw, status = e.read(), e.code
    except (urllib.error.URLError, OSError):
        return None, None
    try:
        return status, json.loads(raw.decode("utf-8"))
    except ValueError:
        return status, None


def wait_until(pred, timeout, step=0.1):
    """Poll pred() until it returns something truthy; that value, or None."""
    deadline = time.time() + timeout
    while True:
        try:
            v = pred()
        except Exception:
            v = None
        if v:
            return v
        if time.time() >= deadline:
            return None
        time.sleep(step)


def launcher_args(launcher="dji-flocking.ps1", extra=()):
    """Run a launcher with -PrintArgs and return its {name: command line}
    dict (raises RuntimeError with the launcher's output on failure)."""
    path = os.path.join(AOS, launcher)
    cmd = ["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File",
           path, "-PrintArgs"] + list(extra)
    r = subprocess.run(cmd, cwd=AOS, stdout=subprocess.PIPE,
                       stderr=subprocess.STDOUT, timeout=60,
                       creationflags=CREATE_NO_WINDOW)
    out = r.stdout.decode("utf-8", "replace")
    for line in out.splitlines():
        if line.startswith("PRINTARGS_JSON:"):
            return json.loads(line[len("PRINTARGS_JSON:"):])
    raise RuntimeError("%s -PrintArgs printed no PRINTARGS_JSON line "
                       "(exit %s):\n%s" % (launcher, r.returncode, out.strip()))


def split_command(cmdline):
    """Tokenise a launcher's 'python script.py --flag value ...' line the way
    PowerShell's -Command string will: whitespace separates, single quotes
    group literally, and a backslash is just a character (Windows paths).
    Returns (script, args)."""
    toks, cur, quoted, have = [], [], False, False
    for ch in cmdline:
        if quoted:
            if ch == "'":
                quoted = False
            else:
                cur.append(ch)
        elif ch == "'":
            quoted, have = True, True
        elif ch.isspace():
            if cur or have:
                toks.append("".join(cur))
            cur, have = [], False
        else:
            cur.append(ch)
    if quoted:
        raise ValueError("unbalanced quote in %r" % cmdline)
    if cur or have:
        toks.append("".join(cur))
    if len(toks) < 2 or toks[0].lower() not in ("python", "python.exe"):
        raise ValueError("not a 'python script.py ...' line: %r" % cmdline)
    return toks[1], toks[2:]


def feed_map_exists(name="DroneFeedSharedMemory"):
    """True when a named section with this name exists (opened read-only,
    never created). Used to keep the bench off a live stitcher feed."""
    import ctypes
    from ctypes import wintypes
    k32 = ctypes.WinDLL("kernel32", use_last_error=True)
    k32.OpenFileMappingW.argtypes = (wintypes.DWORD, wintypes.BOOL,
                                     wintypes.LPCWSTR)
    k32.OpenFileMappingW.restype = wintypes.HANDLE
    k32.CloseHandle.argtypes = (wintypes.HANDLE,)
    h = k32.OpenFileMappingW(0x0004, False, name)
    if h:
        k32.CloseHandle(h)
        return True
    return False


def read_feed_headers(n_drones, name="DroneFeedSharedMemory"):
    """{drone_id: (droneId field, heading, capture_time)} read through a
    read-only view of the feed section, or None if it does not exist."""
    import ctypes
    import struct
    from ctypes import wintypes
    sys.path.insert(0, AOS)
    from utils import imageSharingUtil as isu
    k32 = ctypes.WinDLL("kernel32", use_last_error=True)
    k32.OpenFileMappingW.argtypes = (wintypes.DWORD, wintypes.BOOL,
                                     wintypes.LPCWSTR)
    k32.OpenFileMappingW.restype = wintypes.HANDLE
    k32.MapViewOfFile.argtypes = (wintypes.HANDLE, wintypes.DWORD,
                                  wintypes.DWORD, wintypes.DWORD,
                                  ctypes.c_size_t)
    k32.MapViewOfFile.restype = ctypes.c_void_p
    k32.UnmapViewOfFile.argtypes = (ctypes.c_void_p,)
    k32.CloseHandle.argtypes = (wintypes.HANDLE,)
    h = k32.OpenFileMappingW(0x0004, False, name)
    if not h:
        return None
    size = isu.FEED_BLOCK_STRIDE * n_drones
    view = k32.MapViewOfFile(h, 0x0004, 0, 0, size)
    try:
        if not view:
            return None
        out = {}
        for did in range(1, n_drones + 1):
            off = (did - 1) * isu.FEED_BLOCK_STRIDE
            raw = ctypes.string_at(view + off, isu.BLOCK_HEADER_BYTES)
            drone_id = struct.unpack_from("<i", raw, 4)[0]
            heading = struct.unpack_from("<f", raw, 8)[0]
            ctime = struct.unpack_from("<f", raw, isu.BLOCK_CAPTURE_TIME_OFFSET)[0]
            out[did] = (drone_id, heading, ctime)
        return out
    finally:
        if view:
            k32.UnmapViewOfFile(view)
        k32.CloseHandle(h)
