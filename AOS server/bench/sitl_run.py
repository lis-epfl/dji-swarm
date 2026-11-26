"""
Run a real controller script against the bench's simulated hardware
===================================================================
    python bench/sitl_run.py swarm_flocking --fleet FLEET.json --stop-port P -- <script args>
    python bench/sitl_run.py joystick_controller --fleet FLEET.json --stop-port P -- <args>
    python bench/sitl_run.py swarm_gui --stop-port P -- <args>

What it does before handing over to the unmodified script (runpy, as
``__main__``):
- puts bench/fake_ds_wrapper.py into ``sys.modules["ds_wrapper"]`` so the
  real .pyd (and DroneSwarmServer, and the aircraft) can never be reached;
- arms a network tripwire: any connect/sendto/DNS lookup to a non-loopback
  address raises and prints ``[bench] TRIPWIRE``;
- with --mqtt-port P, redirects TCP connects to 127.x.x.x:1883 (the RC
  brokers mqtt_command_sender dials) to 127.x.x.x:P, where the fake brokers
  listen, because a local broker service may own port 1883;
- disables the console 'q' key (msvcrt), so stray keystrokes cannot stop a
  scenario;
- listens on 127.0.0.1:<stop-port> for "stop", which raises
  KeyboardInterrupt in the main thread: the script's own Ctrl-C path, so its
  ``finally`` (final DISABLE_VS, log close) runs exactly as in the field;
- enforces a hard deadline (--max-s);
- with --feed-map NAME, points image_stream_feed at a private shared-memory
  section instead of DroneFeedSharedMemory, so the image-stream path is
  exercised even while Unity holds the real one, and Unity never sees the
  bench's frames.

swarm_flocking is refused unless its command path stays on the bench:
``--drone-ips server`` or an explicit list of loopback (127.x) addresses.
Auto-discovery would look for a real DroneSwarmServer's RC connections.
"""

import _thread
import argparse
import ipaddress
import json
import os
import runpy
import socket
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
AOS = os.path.dirname(HERE)

TARGETS = ("swarm_flocking", "joystick_controller", "swarm_gui")
NEEDS_WRAPPER = ("swarm_flocking", "joystick_controller")

_violations = []


def _is_loopback(host):
    if host is None:
        return True
    if isinstance(host, bytes):
        host = host.decode("ascii", "replace")
    host = str(host).strip("[]")
    if host.lower() == "localhost":
        return True
    try:
        return ipaddress.ip_address(host).is_loopback
    except ValueError:
        return False


def _trip(what, host):
    msg = "[bench] TRIPWIRE: blocked %s to %r (the bench never leaves this PC)" % (
        what, host)
    _violations.append(msg)
    try:
        sys.stderr.write(msg + "\n")
        sys.stderr.flush()
    except Exception:
        pass
    raise ConnectionRefusedError(msg)


def install_tripwire(mqtt_port=None):
    real_connect = socket.socket.connect
    real_connect_ex = socket.socket.connect_ex
    real_sendto = socket.socket.sendto
    real_gai = socket.getaddrinfo

    def _host(addr):
        return addr[0] if isinstance(addr, tuple) and addr else addr

    def _redirect(addr):
        if (mqtt_port and isinstance(addr, tuple) and len(addr) >= 2
                and addr[1] == 1883 and str(addr[0]).startswith("127.")):
            return (addr[0], mqtt_port) + tuple(addr[2:])
        return addr

    def connect(self, addr):
        if self.family in (socket.AF_INET, socket.AF_INET6) and \
                not _is_loopback(_host(addr)):
            _trip("connect", _host(addr))
        return real_connect(self, _redirect(addr))

    def connect_ex(self, addr):
        if self.family in (socket.AF_INET, socket.AF_INET6) and \
                not _is_loopback(_host(addr)):
            _trip("connect", _host(addr))
        return real_connect_ex(self, _redirect(addr))

    def sendto(self, data, *args):
        addr = args[-1] if args else None
        if not _is_loopback(_host(addr)):
            _trip("sendto", _host(addr))
        return real_sendto(self, data, *args)

    def getaddrinfo(host, *args, **kwargs):
        if not _is_loopback(host):
            _trip("DNS lookup", host)
        return real_gai(host, *args, **kwargs)

    socket.socket.connect = connect
    socket.socket.connect_ex = connect_ex
    socket.socket.sendto = sendto
    socket.getaddrinfo = getaddrinfo


def _check_flocking_args(args):
    """The command path must stay on loopback, or the bench could reach the
    real RCs. Returns an error string, or None."""
    if "--drone-ips" not in args:
        return ("refusing to run swarm_flocking without --drone-ips: its "
                "default auto-discovers the RCs of a real DroneSwarmServer")
    i = args.index("--drone-ips")
    if i + 1 >= len(args):
        return "refusing --drone-ips with no value (auto-discovery finds real RCs)"
    val = args[i + 1].strip()
    if val.lower() in ("server", "legacy"):
        return None
    if val.lower() in ("", "auto"):
        return "refusing --drone-ips %r (auto-discovery finds real RCs)" % val
    bad = [ip for ip in val.split(",") if ip.strip() and not _is_loopback(ip.strip())]
    if bad:
        return "refusing non-loopback --drone-ips %s" % ",".join(bad)
    return None


def _stop_listener(port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", port))
    while True:
        try:
            data, addr = sock.recvfrom(1024)
        except ConnectionResetError:
            continue            # Windows: an earlier reply's peer had gone
        if data.strip() == b"stop":
            print("[bench] stop requested — sending Ctrl-C to the script",
                  flush=True)
            _thread.interrupt_main()
            try:
                sock.sendto(b"ok", addr)
            except OSError:
                pass


def _deadline(seconds):
    time.sleep(seconds)
    print("[bench] DEADLINE: %.0f s reached — interrupting the script"
          % seconds, flush=True)
    _thread.interrupt_main()
    time.sleep(10.0)
    print("[bench] DEADLINE: the script did not exit — killing it", flush=True)
    os._exit(124)


def main():
    if "--" not in sys.argv:
        print("usage: sitl_run.py TARGET [options] -- <script args>")
        return 2
    split = sys.argv.index("--")
    ap = argparse.ArgumentParser()
    ap.add_argument("target", choices=TARGETS)
    ap.add_argument("--fleet", help="JSON fleet config for the fake wrapper")
    ap.add_argument("--stop-port", type=int)
    ap.add_argument("--max-s", type=float, default=300.0)
    ap.add_argument("--mqtt-port", type=int,
                    help="where the fake RC brokers listen (see above)")
    ap.add_argument("--feed-map",
                    help="private name for the image-stream section")
    opts = ap.parse_args(sys.argv[1:split])
    script_args = sys.argv[split + 1:]

    if opts.target == "swarm_flocking":
        why = _check_flocking_args(script_args)
        if why:
            print("[bench] " + why, flush=True)
            return 2

    sys.path.insert(0, AOS)
    install_tripwire(opts.mqtt_port)

    import msvcrt
    msvcrt.kbhit = lambda: False
    msvcrt.getch = lambda: b""

    if opts.target in NEEDS_WRAPPER:
        if not opts.fleet:
            print("[bench] --fleet is required for %s" % opts.target)
            return 2
        from bench import fake_ds_wrapper as stub
        with open(opts.fleet, encoding="utf-8") as f:
            cfg = json.load(f)
        if "ds_wrapper" in sys.modules and sys.modules["ds_wrapper"] is not stub:
            print("[bench] the real ds_wrapper is already loaded — refusing")
            return 2
        sys.modules["ds_wrapper"] = stub
        fleet = stub.configure(cfg)
        fleet.stop_cb = _thread.interrupt_main

    if opts.feed_map:
        import image_stream_feed
        image_stream_feed.BLOCK_MAP_NAME = opts.feed_map
    if opts.stop_port:
        threading.Thread(target=_stop_listener, args=(opts.stop_port,),
                         daemon=True, name="BenchStop").start()
    threading.Thread(target=_deadline, args=(opts.max_s,), daemon=True,
                     name="BenchDeadline").start()

    script = os.path.join(AOS, opts.target + ".py")
    sys.argv = [script] + script_args
    os.chdir(AOS)
    code = 0
    try:
        runpy.run_path(script, run_name="__main__")
    except SystemExit as e:
        code = e.code if isinstance(e.code, int) else (0 if e.code is None else 1)
    except KeyboardInterrupt:
        # Arrived outside the script's own try/finally (during startup).
        print("[bench] KeyboardInterrupt outside the script's handler — it "
              "was still starting up", flush=True)
        code = 130
    finally:
        if opts.target in NEEDS_WRAPPER:
            # The real module must never have been loaded behind our back.
            if not getattr(sys.modules.get("ds_wrapper"), "BENCH_STUB", False):
                print("[bench] ds_wrapper in sys.modules is NOT the stub",
                      flush=True)
                code = code or 3
            stub.fleet().dump()
    if _violations:
        print("[bench] %d network tripwire hit(s)" % len(_violations),
              flush=True)
        code = code or 4
    print("[bench] sitl_run: %s exited with code %s" % (opts.target, code),
          flush=True)
    return code


if __name__ == "__main__":
    sys.exit(main())
