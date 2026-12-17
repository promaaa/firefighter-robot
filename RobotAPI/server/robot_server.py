#!/usr/bin/env python3
"""Robot server: owns the motors and keeps the robot standing. Vision programs talk to it through asmr_robot.Robot.

One connection = one call: a JSON line in, a JSON line out. If the caller disappears during move(), the move ends and
the robot stands. SIGTERM / Ctrl-C switch the motors OFF before the server exits; a closed terminal (SIGHUP) does not.
"""
import argparse
import json
import os
import signal
import socket
import sys
import threading

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from robot_core import Robot, can_bridge, load_json  # noqa: E402

DEFAULT_SOCKET = "/tmp/asmr_robot.sock"


def serve_one(robot, conn):
    with conn:
        try:
            conn.settimeout(5)
            buf = b""
            while not buf.endswith(b"\n"):
                chunk = conn.recv(4096)
                if not chunk or len(buf) > 65536:
                    return
                buf += chunk
            req = json.loads(buf)
            cmd = req.pop("cmd", None)
            conn.setblocking(False)

            def aborted():
                try:
                    return conn.recv(1, socket.MSG_PEEK) == b""
                except (BlockingIOError, InterruptedError):
                    return False
                except OSError:
                    return True
            res = robot.call(cmd, req, aborted)
            if cmd != "state":
                can_bridge.log(f"{cmd} {req or ''} -> {res!r}")
            conn.settimeout(5)
            conn.sendall(json.dumps(res.to_dict()).encode() + b"\n")
        except (OSError, ValueError, AttributeError) as e:
            can_bridge.log(f"caller gone or bad request: {type(e).__name__}: {e}")


def listen(address):
    if address.startswith("tcp://"):                # tests on a PC
        host, port = address[6:].rsplit(":", 1)
        srv = socket.socket()
        srv.bind((host, int(port)))
    else:
        srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        if os.path.exists(address):
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as probe:
                try:
                    probe.connect(address)
                except OSError:
                    os.unlink(address)              # left over from a server that died
                else:
                    raise SystemExit(f"a robot server is already running at {address}")
        srv.bind(address)
        os.chmod(address, 0o600)
    srv.listen(8)
    srv.settimeout(0.3)
    return srv


def serve(robot, srv, stop):
    while not stop.is_set():
        try:
            conn, _ = srv.accept()
        except socket.timeout:
            continue
        threading.Thread(target=serve_one, args=(robot, conn), daemon=True, name="call").start()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--address", default=DEFAULT_SOCKET)
    ap.add_argument("--config", help="use this file instead of config/robot.json")
    ap.add_argument("--sim", metavar="DIR", help="used by sim/walk_sim.py: simulated robot instead of the hardware")
    a = ap.parse_args()
    srv = listen(a.address)
    stop = threading.Event()
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: stop.set())
    if hasattr(signal, "SIGHUP"):
        signal.signal(signal.SIGHUP, signal.SIG_IGN)
    robot = Robot(load_json(a.config) if a.config else None)
    if a.sim:
        robot.use_simulator(a.sim)
    can_bridge.log(f"robot server ready at {a.address}")
    try:
        serve(robot, srv, stop)
    finally:
        robot.shutdown()
        srv.close()
        if not a.address.startswith("tcp://"):
            os.unlink(a.address)


if __name__ == "__main__":
    main()
