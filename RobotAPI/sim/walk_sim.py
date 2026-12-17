#!/usr/bin/env python3
"""Walking robot in MuJoCo for the real robot server (Linux or WSL).

    python3 sim/walk_sim.py            then, in another terminal, use the robot exactly as the real one:
    python3 -m asmr_robot boot         (or boot(), see README)

The server, the CAN code, the safety stops and the policies are the ones of the real robot. Only the hardware is
replaced: two serial ports that behave like the CANable adapters, 12 drivers, an IMU, a floor and a harness.
The harness works by itself: the robot hangs with straight legs, is lowered after stand_up(), is let go at
start_balance(), and is hung up again 2 s after the motors went off.

Not the same as the real robot: motors and floor are ideal, nothing breaks, the zero is exact. Distances and angles
of the real robot differ.
"""
import argparse
import json
import math
import os
import random
import shutil
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import mujoco
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent
MODELS = ("source/robot_models/data/robots/asmr2026/asmr2026_humanoid_v1/mjcf/scene.xml",       # firefighter-robot
          "MotorTestGUI/assets/asmr2026-humanoid-v1/mjcf/scene.xml")                             # SOBANG_MotorTest
HEARTBEAT, SET_STATE, GET_ENCODER, SET_INPUT_POS, GET_VBUS, CLEAR_ERRORS = 1, 7, 9, 0xC, 0x17, 0x18
IDLE, CLOSED_LOOP = 1, 8
TURNS = 15.0 / (2.0 * math.pi)  # motor turns per joint rad
DT = 0.0005
HANG = 0.08                     # m; low and fast, so that the feet are down before start_balance() returns
LOWER_SPEED = 0.4               # m/s


def find_model():
    for base in (ROOT.parent, ROOT.parent.parent):
        for m in MODELS:
            if (base / m).exists():
                return base / m
    raise SystemExit("robot model not found: give it with --model .../mjcf/scene.xml")


class Port(threading.Thread):
    """A pseudo serial port that speaks the CANable (slcan) protocol."""

    def __init__(self, link, on_frame):
        super().__init__(daemon=True)
        import tty
        self.fd, slave = os.openpty()
        tty.setraw(slave)
        self.slave = slave              # kept open, so the port survives a server restart
        os.symlink(os.ttyname(slave), link)
        self.on_frame, self.lock, self.open = on_frame, threading.Lock(), False

    def send(self, can_id, data):
        if self.open:
            with self.lock:
                os.write(self.fd, b"t%03X%d%s\r" % (can_id, len(data), data.hex().upper().encode()))

    def run(self):
        buf = b""
        while True:
            buf += os.read(self.fd, 4096)
            *lines, buf = buf.split(b"\r")
            for s in lines:
                if s[:1] in (b"O", b"C"):
                    self.open = s[:1] == b"O"
                elif s[:1] in (b"t", b"r") and self.open:
                    remote = s[:1] == b"r"
                    self.on_frame(self, int(s[1:4], 16), remote, b"" if remote else bytes.fromhex(s[5:].decode()))


class Axis:
    def __init__(self, joint, model, rng):
        self.node, self.sign, self.name = joint["node"], joint["sign"], joint["name"]
        j, a = model.joint(self.name), model.actuator(self.name).id
        self.q, self.v, self.a = int(j.qposadr[0]), int(j.dofadr[0]), a
        self.kp, self.kd = float(model.actuator_gainprm[a, 0]), -float(model.actuator_biasprm[a, 2])
        self.lo, self.hi = (float(x) for x in j.range)
        self.base = rng.random()        # encoder reading at 0 deg, different at every start
        self.state, self.error, self.target, self.dead = IDLE, 0, 0.0, False

    def turns(self, q):
        return self.base + self.sign * q * TURNS


class World:
    def __init__(self, model_path, folder, cfg, payload_kg=0.0, seed=None):
        rng = random.Random(seed)
        spec = mujoco.MjSpec.from_file(str(model_path))
        if payload_kg:
            b = spec.body("base").add_body(name="payload", pos=[0.0, 0.0, 0.8838])
            b.mass, b.inertia, b.explicitinertial = payload_kg, [payload_kg / 600.0] * 3, True
        # The MJCF has older drive gains and masses. The policy file has the measured ones of the real robot.
        with open(ROOT / "server" / "runtime" / "policies" / cfg["walk_policy"] / "policy.yaml", encoding="utf-8") as f:
            pol = yaml.safe_load(f)
        for name, kg in pol["sim_body_masses"].items():
            body = spec.body(name)
            body.fullinertia = np.asarray(body.fullinertia) * kg / body.mass
            body.mass = kg
        self.m = spec.compile()
        for i, name in enumerate(pol["joints"]):
            a, v = self.m.actuator(name).id, self.m.joint(name).dofadr[0]
            self.m.actuator_gainprm[a, 0] = pol["joint_kp"][i]
            self.m.actuator_biasprm[a, 1:3] = -pol["joint_kp"][i], -pol["joint_kd"][i]
            self.m.dof_frictionloss[v] = pol["joint_friction"]["coulomb"][i]
            self.m.dof_damping[v] = pol["joint_friction"]["viscous"][i]
            motor = "armature_5010" if "ankle" in name else "armature_6512"
            self.m.dof_armature[v] = sum(pol["sim_real_robot"][motor]) / 2
        self.m.opt.timestep = DT
        self.d = mujoco.MjData(self.m)
        self.axes = {j["node"]: Axis(j, self.m, rng) for j in cfg["joints"]}
        self.m.actuator_ctrllimited[:] = 0
        self.base = self.m.body("base").id
        self.weight = float(self.m.body_subtreemass[self.base]) * 9.81
        self.imu_rot = None
        self.harness, self.hold_z, self.off_since, self.off_at = "hang", HANG, 0.0, None
        self.server_state, self.falls, self.paused = "", 0, False
        self.push = None                # (end time, force vector): tests
        self.battery = 24.5
        self.rng = np.random.default_rng(seed)
        self.hand = {n: math.radians(rng.uniform(-4, 4)) for n in self.axes}      # nobody holds the legs exactly
        for n, ax in self.axes.items():
            self.d.qpos[ax.q] = self.hand[n]
            ax.base -= math.floor(ax.turns(self.hand[n]))       # like the drivers: 0 to 1 turn after power-on
        self.d.qpos[2] = HANG
        mujoco.mj_forward(self.m, self.d)
        (folder / "zero.json").write_text(json.dumps(
            {"joints": {ax.name: ax.base % 1.0 for ax in self.axes.values()}}))
        self.snapshot()
        self.ports = [Port(folder / f"can{i}", self.on_frame) for i in (0, 1)]
        self.port_of = {ax.node: self.ports[1 if "_right_" in ax.name else 0] for ax in self.axes.values()}

    # ---- drivers
    def snapshot(self):
        d = self.d
        self.pos = {n: ax.turns(d.qpos[ax.q]) for n, ax in self.axes.items()}
        self.vel = {n: ax.sign * d.qvel[ax.v] * TURNS for n, ax in self.axes.items()}
        s = np.empty(4)                 # base orientation and body rates in the base frame
        s[:] = d.qpos[3:7]
        self.quat, self.gyro = s, d.qvel[3:6].copy()

    def on_frame(self, port, can_id, remote, data):
        n, cmd = can_id >> 5, can_id & 31
        ax = self.axes.get(n)
        if ax is None or self.port_of[n] is not port or ax.dead:
            return
        if remote:
            if cmd == GET_ENCODER:
                port.send(can_id, struct.pack("<ff", self.pos[n] + random.gauss(0, 2e-4), self.vel[n]))
            elif cmd == GET_VBUS:
                port.send(can_id, struct.pack("<ff", self.battery, 0.0))
        elif cmd == SET_STATE:
            want = struct.unpack_from("<I", data)[0]
            if want == CLOSED_LOOP and not ax.error and ax.state != CLOSED_LOOP:
                ax.target, ax.state = self.pos[n], CLOSED_LOOP
            elif want == IDLE:
                ax.state = IDLE
        elif cmd == SET_INPUT_POS:
            ax.target = struct.unpack_from("<f", data)[0]
        elif cmd == CLEAR_ERRORS:
            ax.error = 0

    def heartbeats(self):
        for n, ax in self.axes.items():
            if not ax.dead:
                self.port_of[n].send(n << 5 | HEARTBEAT, struct.pack("<IB3x", ax.error, ax.state))

    # ---- physics
    def floor_force(self):
        f, total = np.zeros(6), 0.0
        for i in range(self.d.ncon):
            mujoco.mj_contactForce(self.m, self.d, i, f)
            total += f[0]
        return total

    def step(self):
        m, d = self.m, self.d
        motors = any(ax.state == CLOSED_LOOP for ax in self.axes.values())
        for n, ax in self.axes.items():
            if ax.error:
                ax.state = IDLE
            if ax.state == CLOSED_LOOP:
                m.actuator_gainprm[ax.a, 0], m.actuator_biasprm[ax.a, 1:3] = ax.kp, (-ax.kp, -ax.kd)
                d.ctrl[ax.a] = (ax.target - ax.base) / (ax.sign * TURNS)
            elif self.harness == "hang" and not motors:         # a person holds the legs straight
                m.actuator_gainprm[ax.a, 0], m.actuator_biasprm[ax.a, 1:3] = 40.0, (-40.0, -4.0)
                d.ctrl[ax.a] = self.hand[n]
            else:
                m.actuator_gainprm[ax.a, 0], m.actuator_biasprm[ax.a, 1:3] = 0.0, (0.0, 0.0)
        # harness
        now = d.time
        if self.harness == "hang" and self.server_state in ("standing", "balancing", "moving"):
            self.harness = "lower"
        if self.harness == "lower" and self.server_state in ("balancing", "moving") and self.on_floor:
            self.harness = "free"
        if motors:
            self.off_at = None
        elif self.harness != "hang":
            self.off_at = self.off_at or now
            if now - self.off_at > 2.0:
                self.harness, self.hold_z = "hang", HANG
                yaw = math.atan2(2 * (d.qpos[3] * d.qpos[6] + d.qpos[4] * d.qpos[5]),
                                 1 - 2 * (d.qpos[5] ** 2 + d.qpos[6] ** 2))
                d.qpos[2], d.qpos[3:7], d.qvel[:] = HANG, [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)], 0.0
        d.xfrc_applied[self.base, :3] = self.push[1] if self.push and now < self.push[0] else 0.0
        held = self.harness != "free" and not (self.harness == "lower" and not motors)
        if held:
            pose = d.qpos[:7].copy()
        mujoco.mj_step(m, d, 2)
        if held:
            if self.harness == "lower" and not self.on_floor:
                self.hold_z -= LOWER_SPEED * 2 * DT
                self.on_floor = self.floor_force() > 0.5 * self.weight
            elif self.harness == "hang":
                self.on_floor = False
            pose[2] = self.hold_z
            d.qpos[:7], d.qvel[:6] = pose, 0.0
        self.snapshot()

    on_floor = False

    def tilt(self):
        return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (self.d.qpos[4] ** 2 + self.d.qpos[5] ** 2)))))

    def truth(self):
        d = self.d
        w, x, y, z = d.qpos[3:7]
        return {"t": d.time, "x": d.qpos[0], "y": d.qpos[1], "z": d.qpos[2],
                "yaw_deg": math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))), "tilt_deg": self.tilt(),
                "harness": self.harness, "on_floor": bool(self.on_floor), "late_ms": round(self.late * 1000, 1),
                "motors_on": sum(ax.state == CLOSED_LOOP for ax in self.axes.values())}

    late = 0.0

    def command(self, d):
        """Test commands: {"dead": node}, {"alive": node}, {"error": node}, {"battery": V}, {"push": [fx, fy, s]}."""
        if "dead" in d:
            self.axes[d["dead"]].dead = True
        if "alive" in d:                # power back: idle, and the turn count starts again
            ax = self.axes[d["alive"]]
            ax.dead, ax.state, ax.error = False, IDLE, 0
            ax.base -= math.floor(ax.turns(self.d.qpos[ax.q]))
        if "error" in d:
            self.axes[d["error"]].error = 0x2
        if "battery" in d:
            self.battery = float(d["battery"])
        if "push" in d:
            fx, fy, s = d["push"]
            self.push = (self.d.time + s, np.array([fx, fy, 0.0]))


def serve(world, path):
    """Side channel: 'imu' streams IMU samples (fake_imu.py), 'truth' gives the true pose, JSON = test command."""
    srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    if os.path.exists(path):
        os.unlink(path)
    srv.bind(path)
    srv.listen(8)

    def one(c):
        with c:
            try:
                line = c.makefile().readline().strip()
                if line == "imu":
                    nxt = time.monotonic()
                    while True:
                        q, w = world.quat, world.gyro + world.rng.normal(0, 0.01, 3)
                        c.sendall(json.dumps({"t": time.time(), "state": "ok", "q": [float(v) for v in q],
                                              "w": [float(v) for v in w]}, separators=(",", ":")).encode() + b"\n")
                        nxt += 0.005
                        time.sleep(max(0.0, nxt - time.monotonic()))
                if line != "truth":
                    world.command(json.loads(line))
                c.sendall(json.dumps(world.truth()).encode() + b"\n")
            except (OSError, ValueError, KeyError):
                pass
    while True:
        threading.Thread(target=one, args=(srv.accept()[0],), daemon=True).start()


def watch_server(world, address):
    sys.path.insert(0, str(ROOT))
    from asmr_robot import Robot
    robot, ready = Robot(address), False
    while True:
        r = robot.state()
        world.server_state = r.state
        if not ready and r.code != "SERVER_UNREACHABLE":
            ready = True
            print("walking robot ready (simulation). Use it from another terminal, Ctrl-C here ends it.", flush=True)
        time.sleep(0.05)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", help="MuJoCo scene.xml of the robot (default: found in the repository)")
    ap.add_argument("--address", default="/tmp/asmr_robot.sock", help="socket of the robot server")
    ap.add_argument("--config", default=str(ROOT / "config" / "robot.json"))
    ap.add_argument("--payload", type=float, default=0.0, help="extra kg on top of the torso")
    ap.add_argument("--view", action="store_true", help="show the robot in a window")
    ap.add_argument("--seed", type=int)
    ap.add_argument("--quiet", action="store_true", help="do not show the server log")
    a = ap.parse_args()
    if not hasattr(os, "openpty") or not sys.platform.startswith("linux"):
        raise SystemExit("walk_sim.py needs Linux (on Windows: WSL). Robot(sim=True) works everywhere.")
    folder = Path(tempfile.mkdtemp(prefix="asmr_sim_"))
    with open(a.config, encoding="utf-8") as f:
        cfg = json.load(f)
    world = World(a.model or find_model(), folder, cfg, a.payload, a.seed)
    for p in world.ports:
        p.start()
    threading.Thread(target=serve, args=(world, a.address + ".sim"), daemon=True).start()
    log = open(folder / "server.log", "w") if a.quiet else None
    server = subprocess.Popen([sys.executable, "-u", str(ROOT / "server" / "robot_server.py"), "--address", a.address,
                               "--config", a.config, "--sim", str(folder)], stdout=log, stderr=log,
                              env={**os.environ, "ASMR_SIM_SOCKET": a.address + ".sim"})
    threading.Thread(target=watch_server, args=(world, a.address), daemon=True).start()
    halt = threading.Event()
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: halt.set())
    viewer = None
    if a.view:
        import mujoco.viewer
        viewer = mujoco.viewer.launch_passive(world.m, world.d)
    start, steps, next_hb, next_view = time.monotonic(), 0, 0.0, 0.0
    try:
        while not halt.is_set() and server.poll() is None and (viewer is None or viewer.is_running()):
            now = time.monotonic() - start
            behind = now - steps * 2 * DT
            world.late = max(behind, world.late * 0.999)
            if behind > 0.2:            # the computer was busy or asleep: do not catch up
                steps = int(now / (2 * DT))
            elif behind < 0:
                time.sleep(min(-behind, 0.001))
                continue
            world.step()
            steps += 1
            if now >= next_hb:
                next_hb = now + 0.1
                world.heartbeats()
            if viewer is not None and now >= next_view:
                next_view = now + 0.03
                viewer.sync()
    finally:
        server.terminate()
        server.wait(10)
        if viewer is not None:
            viewer.close()
        shutil.rmtree(folder, ignore_errors=True)
        os.unlink(a.address + ".sim")


if __name__ == "__main__":
    main()
