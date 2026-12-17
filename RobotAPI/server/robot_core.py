"""Robot core: the API calls on top of the tested MotorTestGUI runtime (server/runtime, unmodified copies).

The runtime does the CAN, the IMU, the 50 Hz policy loop, the torque clamp and the safety stops (tilt 30 deg, joint
tracking error 30 deg for 0.5 s, driver error, lost heartbeat/encoder/IMU). This file adds what the GUI did before:
checks, the 24 degree alignment, the battery stop, timed moves. In the GUI bridge a silent client means "motors off
after 3 s"; here the server itself is the operator, so a client that dies only ends its own move and the robot stands.
"""
import argparse
import json
import math
import os
import re
import struct
import sys
import threading
import time
from datetime import datetime

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
RUNTIME = os.path.join(HERE, "runtime")
for _p in (RUNTIME, ROOT):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import can_bridge  # noqa: E402
import walk_policy  # noqa: E402
from asmr_robot.limits import check_move  # noqa: E402
from asmr_robot.result import Result  # noqa: E402

GET_ENCODER, GET_VBUS, CLEAR_ERRORS = 0x009, 0x017, 0x018
CLOSED_LOOP = 8
TURN_DEG = 24.0                 # one motor turn at the joint (gear ratio 15)
HB_LOST_S = 0.5                 # heartbeat is 10 Hz; longer silence = driver lost, its turn count is no longer trusted
KEEP_LOGS = 20                  # policy runs kept in logs/
LONG_RUN_S = 1800               # the runtime keeps its log in memory while the motors are on (about 0.4 GB per hour)
AXIS_ERRORS = {
    0x1: "INVALID_STATE", 0x2: "DC_BUS_UNDER_VOLTAGE", 0x4: "DC_BUS_OVER_VOLTAGE", 0x8: "CURRENT_MEASUREMENT_TIMEOUT",
    0x10: "BRAKE_RESISTOR_DISARMED", 0x20: "MOTOR_DISARMED", 0x40: "MOTOR_FAILED", 0x100: "ENCODER_FAILED",
    0x200: "CONTROLLER_FAILED", 0x800: "WATCHDOG_TIMER_EXPIRED", 0x4000: "ESTOP_REQUESTED", 0x40000: "OVER_TEMP"}


def short(name):
    """leg_left_hip_pitch_joint -> left hip pitch"""
    return name.replace("leg_", "", 1).replace("_joint", "").replace("_", " ")


def axis_error_text(code):
    names = [n for bit, n in AXIS_ERRORS.items() if code & bit]
    return " | ".join(names) if names else f"0x{code:X}"


def english(reason):
    """The runtime reports stop reasons partly in Korean: turn them into English."""
    s = re.sub(r"axis_error 0x([0-9A-Fa-f]+)", lambda m: axis_error_text(int(m.group(1), 16)), str(reason))
    s = re.sub(r"leg_[a-z_]+_joint", lambda m: short(m.group(0)), s)
    for pat, rep in ((r"heartbeat 끊김", "driver lost (no heartbeat)"),
                     (r"상태 (\d+) \(위치 제어 아님\)", r"not in position control (state \1)"),
                     (r"엔코더 응답 (\d+)주기 연속 없음", r"no encoder answer for \1 cycles"),
                     (r"엔코더 응답 없음", "no encoder answer"),
                     (r"IMU 값 끊김", "IMU data lost"),
                     (r"추종 오차 (\d+)°가 ([\d.]+) s 이어짐 \(.*?\)", r"tracking error \1 deg for \2 s"),
                     (r"오류: ", "error: ")):
        s = re.sub(pat, rep, s)
    return s


def load_json(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


class ApiBridge(can_bridge.Bridge):
    """The GUI bridge without a GUI: CAN, IMU process, policy run, idle_all()."""

    def __init__(self, devices, bitrate, nodes, on_policy):
        super().__init__(devices, bitrate, can_bridge.WATCHDOG_S)
        self.nodes = set(nodes)
        self.on_policy = on_policy
        self.bus_of = {}                # node -> bus it answers on
        self.enc = {}                   # node -> (time, motor turns, motor turns/s)
        self.vbus = {}                  # node -> (time, V)

    def quiet_s(self):
        return 0.0                      # the commands come from this process; see Robot.move()

    def policy_report(self, d):
        self.on_policy(self, d)

    def on_frame(self, bus, can_id, flags, dlc, data):
        if not flags and can_id >> 5 in self.nodes:
            node, cmd, now = can_id >> 5, can_id & 0x1F, time.monotonic()
            self.bus_of[node] = bus
            if cmd == GET_ENCODER and dlc >= 8:
                self.enc[node] = (now, *struct.unpack_from("<ff", data, 0))
            elif cmd == GET_VBUS and dlc >= 4:
                self.vbus[node] = (now, struct.unpack_from("<f", data, 0)[0])
        super().on_frame(bus, can_id, flags, dlc, data)

    def ask(self, node, cmd):
        """Request a value; the answer comes through on_frame()."""
        bus = self.bus_of.get(node)
        if bus is not None:
            try:
                self.devices[bus].send((node << 5) | cmd, can_bridge.F_RTR, 8, b"\x00" * 8)
            except OSError:
                pass


class Robot:
    """One call at a time changes the robot; kill(), stop() and state() always work."""

    def __init__(self, config=None, zero=None, open_devices=None, log_dir=None):
        self.cfg = config or load_json(os.path.join(ROOT, "config", "robot.json"))
        self._zero = zero                       # {joint name: encoder reading at 0 deg}; None = config/zero.json
        self._open_devices = open_devices or self._open_canables
        walk_policy.LOG_DIR = log_dir or os.path.join(ROOT, "logs")
        self.joints = self.cfg["joints"]        # policy order: name, node, sign
        self.nodes = [j["node"] for j in self.joints]
        self.node_name = {j["node"]: short(j["name"]) for j in self.joints}
        self.simulated = False
        self.br = None
        self.healthy = False                    # connect() has succeeded on this CAN connection
        self.turns_k = None                     # whole motor turns per node, set by align_zero()
        self.lost_align = []                    # drivers that disappeared after align_zero()
        self.op = threading.Lock()
        self.kill_seq = 0
        self.stop_ev = threading.Event()
        self.moving = False
        self.last_stop = ""                     # why the motors went off last time
        self.run_t0 = 0.0
        self.yaw, self._yaw_last = 0.0, None
        self.halt = threading.Event()
        threading.Thread(target=self._monitor, daemon=True, name="monitor").start()

    def use_simulator(self, folder):
        """sim/walk_sim.py: its two serial ports, its zero values, its IMU. Everything else stays as on the robot."""
        self.cfg["slcan"] = ",".join(os.path.join(folder, p) for p in ("can0", "can1"))
        self._zero = load_json(os.path.join(folder, "zero.json"))["joints"]
        self.simulated = True
        can_bridge.IMU_READER = os.path.join(ROOT, "sim", "fake_imu.py")
        walk_policy.LOG_DIR = os.path.join(folder, "logs")

    # ------------------------------------------------------------ state
    @property
    def run(self):
        """The policy run while the motors are on, else None."""
        br = self.br
        p = br.policy if br is not None else None
        return p if p is not None and p.active else None

    @property
    def s(self):
        r = self.run
        if r is not None:
            if r.phase == "walk":
                return "moving" if self.moving else "balancing"
            return "standing" if r.phase == "hold" else "rising"
        if self.br is None or not self.healthy:
            return "offline"
        return "aligned" if self.turns_k is not None else "connected"

    def ok(self, **data):
        return Result(True, state=self.s, **data)

    def no(self, code, reason, **data):
        return Result(False, code, reason, self.s, **data)

    def _lean(self):
        """Body tilt in degrees, None without IMU data."""
        br = self.br
        imu = br.policy_imu if br is not None else None
        if imu is None or imu.age() > 0.3:
            return None
        import real_walk
        return float(real_walk.tilt_deg(real_walk.projected_gravity(imu.quaternion)))

    def _battery(self):
        br, now = self.br, time.monotonic()
        v = [x for t, x in list(br.vbus.values()) if now - t < 3.0] if br is not None else []
        return round(min(v), 2) if v else None

    def _names(self, nodes):
        return ", ".join(f"{self.node_name[n]} (node {n})" for n in nodes)

    def _problem(self):
        """First thing that is wrong right now as (code, reason), or None."""
        br, now = self.br, time.monotonic()
        bad = [e for e in br.dev_err if e]
        if bad:
            return "CAN_FAILED", f"CAN adapter lost: {'; '.join(bad)}"
        gone = [n for n in self.nodes if n not in br.hb or now - br.hb[n][0] > HB_LOST_S]
        if gone:
            return "DRIVER_MISSING", (f"{len(gone)} of {len(self.nodes)} motor drivers do not answer: "
                                      f"{self._names(gone)}")
        err = [f"{self._names([n])} {axis_error_text(br.hb[n][1])}" for n in self.nodes if br.hb[n][1]]
        if err:
            return "DRIVER_ERROR", (f"driver error: {', '.join(err)}. Find the cause, then call clear_errors() "
                                    "and connect()")
        if br.policy_imu is None or br.policy_imu.age() > 0.3:
            return "IMU_FAILED", "no data from the IMU"
        v = self._battery()
        if v is not None and v < self.cfg["battery_stop_v"]:
            return "LOW_BATTERY", f"battery {v:.1f} V is below {self.cfg['battery_stop_v']:g} V"
        return None

    def state(self):
        problem = self._problem() if self.br is not None else None
        problems = [problem[1]] if problem else []
        if self.lost_align and self.turns_k is None:
            problems.append("lost or restarted since align_zero(): " + self._names(self.lost_align))
        r, tilt = self.run, self._lean()
        if r is not None and time.monotonic() - self.run_t0 > LONG_RUN_S:
            problems.append("motors on for more than 30 min: kill() and stand up again soon (memory)")
        return self.ok(battery_v=self._battery(), tilt_deg=None if tilt is None else round(tilt, 1),
                       yaw_deg=round(self.yaw, 1), aligned=self.turns_k is not None, problems=problems,
                       last_stop=self.last_stop,
                       motors_on_s=round(time.monotonic() - self.run_t0, 1) if r is not None else 0.0,
                       loop_period_ms=round(r.io.last_period_ms, 1) if r is not None else None, simulated=self.simulated)

    # ------------------------------------------------------------ background: battery, lost drivers, yaw
    def _monitor(self):
        t_vbus = 0.0
        while not self.halt.wait(0.01):
            br = self.br
            if br is None:
                continue
            now = time.monotonic()
            try:
                self._track_yaw(br)
                k = self.turns_k
                if k is not None:
                    lost = [n for n in k if n not in br.hb or now - br.hb[n][0] > HB_LOST_S]
                    if lost:                    # a driver that restarts counts its motor turns from new
                        self.lost_align, self.turns_k = lost, None
                if now - t_vbus > 0.5:
                    t_vbus = now
                    for n in list(br.bus_of):
                        br.ask(n, GET_VBUS)
                v = self._battery()
                if v is not None and v < self.cfg["battery_stop_v"] and self.run is not None:
                    br.stop_policy(f"battery {v:.1f} V is below {self.cfg['battery_stop_v']:g} V")
            except Exception as e:  # noqa: BLE001 - the monitor must go on
                can_bridge.log(f"monitor: {type(e).__name__}: {e}")

    def _track_yaw(self, br):
        imu = br.policy_imu
        if imu is None or imu.age() > 0.3:
            self._yaw_last = None
            return
        w, x, y, z = (float(c) for c in imu.quaternion)
        yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
        if self._yaw_last is not None:
            self.yaw += (yaw - self._yaw_last + 180.0) % 360.0 - 180.0
        self._yaw_last = yaw

    def _on_policy(self, br, d):
        if d.get("type") == "stopped":
            self.last_stop = english(d.get("reason"))
            br.idle_all("run ended")            # the loop has sent IDLE already; make sure
        if d.get("type") in ("stopped", "error"):
            can_bridge.log(f"policy run: {d}")

    # ------------------------------------------------------------ boot
    def _open_canables(self):
        return can_bridge.open_devices(argparse.Namespace(socketcan=self.cfg.get("socketcan", ""), pycan="",
                                                          slcan=self.cfg.get("slcan", "auto"), bitrate=self.cfg["bitrate"]))

    def _close(self):
        br, self.br = self.br, None
        self.healthy, self.turns_k = False, None
        if br is not None:
            br.imu.stop()
            br.close()
            time.sleep(0.3)                     # let the receive threads leave the devices

    @staticmethod
    def _until(cond, timeout, tick=lambda: None):
        end = time.monotonic() + timeout
        while not cond():
            if time.monotonic() > end:
                return False
            tick()
            time.sleep(0.02)
        return True

    def connect(self):
        miss = walk_policy.missing_deps()
        if miss:
            return self.no("SETUP", f"Python packages missing on this computer: {', '.join(miss)}")
        try:
            self._load_zero()
            for n in (self.cfg["walk_policy"], self.cfg["turn_policy"]):
                walk_policy.policy_dir(n)
        except (OSError, ValueError) as e:
            return self.no("SETUP", f"configuration: {e}")
        if self.run is not None:                # already standing: only look
            p = self._problem()
            return self.no(*p) if p else self.ok(battery_v=self._battery())
        if self.br is not None and any(self.br.dev_err):
            self._close()                       # an adapter was unplugged: open it again
        if self.br is None:
            try:
                devs = self._open_devices()
            except Exception as e:  # noqa: BLE001 - adapter and OS errors differ
                return self.no("CAN_FAILED", f"cannot open the CAN adapters ({e}). Is MotorTestGUI connected?")
            if not devs:
                return self.no("CAN_FAILED", "no CANable adapter found on USB")
            self.br = ApiBridge(devs, self.cfg["bitrate"], self.nodes, self._on_policy)
            for i in range(len(devs)):
                threading.Thread(target=self.br.dev_loop, args=(i,), daemon=True, name=f"can{i}").start()
        br = self.br
        self.healthy = False
        self._until(lambda: all(n in br.hb and time.monotonic() - br.hb[n][0] < HB_LOST_S for n in self.nodes), 2.0)
        p = self._problem()
        if p and p[0] not in ("IMU_FAILED", "LOW_BATTERY"):
            return self.no(*p)
        on = [n for n in self.nodes if br.hb[n][2] == CLOSED_LOOP]
        if on:
            return self.no("MOTORS_ON", f"motors are already on: {self._names(on)}. Hold the robot, call kill(), "
                                        "then connect() again")
        silent = self._read_encoders()
        if silent:
            return self.no("ENCODER_MISSING", f"no encoder answer: {self._names(silent)}")
        if br.policy_imu is None or br.policy_imu.age() > 0.3:
            try:
                br.imu.start(self.cfg["imu"])
            except Exception as e:  # noqa: BLE001
                return self.no("IMU_FAILED", f"IMU does not start: {e}")
            self._until(lambda: br.policy_imu is not None and br.policy_imu.age() < 0.1, 10.0)
        self._until(lambda: len(br.vbus) == len(self.nodes), 1.5)
        p = self._problem()
        if p:
            return self.no(*p)
        if self._battery() is None:
            return self.no("DRIVER_MISSING", "the drivers do not report the battery voltage")
        self.healthy = True
        return self.ok(battery_v=self._battery())

    def disconnect(self):
        if self.run is not None:
            return self.no("WRONG_STATE", "the motors are on: call kill() first")
        self._close()
        return self.ok()

    def clear_errors(self):
        br = self.br
        if br is None:
            return self.no("WRONG_STATE", "not connected: call connect() first")
        if self.run is not None:
            return self.no("WRONG_STATE", "the motors are on: call kill() first")
        for n, bus in list(br.bus_of.items()):
            br.devices[bus].send((n << 5) | CLEAR_ERRORS, 0, 8, b"\x00" * 8)
        time.sleep(0.4)
        left = [n for n in self.nodes if n in br.hb and br.hb[n][1]]
        if left:
            return self.no("DRIVER_ERROR", f"errors remain: {self._names(left)}")
        return self.ok()

    def _load_zero(self):
        if self._zero is not None:
            return self._zero
        path = os.path.join(ROOT, "config", "zero.json")
        if not os.path.exists(path):
            raise ValueError('config/zero.json is missing: see "Setup on the Radxa" in README.md')
        z = load_json(path)["joints"]
        bad = [j["name"] for j in self.joints if not isinstance(z.get(j["name"]), (int, float))]
        if bad:
            raise ValueError(f"config/zero.json has no value for {', '.join(bad)}")
        return z

    def _read_encoders(self, timeout=1.0):
        """Fresh encoder values of all joints; returns the nodes that did not answer."""
        br, t0 = self.br, time.monotonic()

        def missing():
            return [n for n in self.nodes if br.enc.get(n, (-1.0,))[0] < t0]
        self._until(lambda: not missing(), timeout, lambda: [br.ask(n, GET_ENCODER) for n in missing()])
        return missing()

    def _ready(self, *states):
        """None if the robot is in one of the states and healthy, else the failure."""
        s = self.s
        if s not in states:
            if s == "offline":
                return self.no("WRONG_STATE", "not connected: call connect() first")
            if s == "connected" and "aligned" in states:
                lost = f" (lost or restarted: {self._names(self.lost_align)})" if self.lost_align else ""
                return self.no("NOT_ALIGNED", "call align_zero() first, needed after every driver power-on" + lost)
            why = f". The motors went off: {self.last_stop}" if self.last_stop and self.run is None else ""
            return self.no("WRONG_STATE", f"not possible in state '{s}' (needs: {', '.join(states)}){why}")
        p = self._problem()
        return self.no(*p) if p else None

    def align_zero(self):
        bad = self._ready("connected", "aligned")
        if bad is not None:
            return bad
        zero, br, speeds = self._load_zero(), self.br, dict.fromkeys(self.nodes, 0.0)
        for _ in range(10):                     # about 0.3 s: the legs must be held still
            silent = self._read_encoders()
            if silent:
                return self.no("ENCODER_MISSING", f"no encoder answer: {self._names(silent)}")
            for n in self.nodes:
                speeds[n] = max(speeds[n], abs(br.enc[n][2]) * TURN_DEG)
            time.sleep(0.03)
        fast = [n for n, v in speeds.items() if v > 20.0]
        if fast:
            return self.no("JOINTS_MOVING", f"hold the legs still: {self._names(fast)}")
        k, angles = {}, {}
        for j in self.joints:
            n, p, z = j["node"], br.enc[j["node"]][1], zero[j["name"]]
            k[n] = round(z - p)                                     # nearest whole turn to the zero pose
            angles[n] = j["sign"] * (p + k[n] - z) * TURN_DEG
        limit = self.cfg["align_max_deg"]
        far = [n for n, a in angles.items() if abs(a) > limit]
        # A knee bends one way only (4.4 deg the other way at most in the real logs). Read as bent backwards, it is
        # really bent 24 deg further the normal way: the one wrong alignment that can be recognised.
        back = [j["node"] for j in self.joints if j.get("bends") and angles[j["node"]] * j["bends"] < -6.0]
        far += [n for n in back if n not in far]
        worst = max(angles, key=lambda n: abs(angles[n]))
        data = {"max_angle_deg": round(abs(angles[worst]), 1), "max_angle_joint": self.node_name[worst],
                "angles_deg": {self.node_name[n]: round(a, 1) for n, a in angles.items()}}
        if far:
            self.turns_k = None
            return self.no("ALIGN_RANGE", f"not straight enough (limit {limit:g} deg), so the motor turn is not certain: "
                           + ", ".join(f"{self._names([n])} {angles[n]:+.1f} deg"
                                       + (" (knee is bent)" if n in back else "") for n in far)
                           + ". Straighten the legs and call align_zero() again", **data)
        self.turns_k, self.lost_align = k, []
        return self.ok(**data)

    def stand_up(self):
        seq = self.kill_seq
        bad = self._ready("aligned")
        if bad is not None:
            return bad
        br, k, zero = self.br, self.turns_k, self._load_zero()
        if k is None:
            return self.no("NOT_ALIGNED", "a driver was lost: call align_zero() again")
        self._trim_logs()
        opts = {"policy": self.cfg["walk_policy"], "turn_policy": self.cfg["turn_policy"],
                "joints": [{"name": j["name"], "node": j["node"], "bus": br.bus_of[j["node"]], "sign": j["sign"],
                            "zero_turns": zero[j["name"]] - k[j["node"]]} for j in self.joints],
                "tilt_limit_deg": self.cfg["tilt_stop_deg"], "command": [0.0, 0.0, 0.0],
                "log_name": "api_" + datetime.now().strftime("%Y%m%d_%H%M%S")}
        run = walk_policy.PolicyRun(br, opts, br.policy_report)
        if run.stand_policy != "turn":
            return self.no("SETUP", f"{self.cfg['turn_policy']} is not a stand-and-turn policy")
        with br.policy_lock:
            if seq != self.kill_seq:            # kill() came while preparing
                return self.no("KILLED", "kill() was called")
            self.last_stop, self.run_t0 = "", time.monotonic()
            br.policy = run
            run.start()
        if not self._until(lambda: run.phase == "hold" or not run.active, 25.0):
            self.kill()
            return self.no("INTERNAL", "standing pose not reached in time; motors off")
        return self.ok() if run.active else self._ended(seq)

    @staticmethod
    def _trim_logs():
        try:
            files = sorted(f for f in os.listdir(walk_policy.LOG_DIR) if f.startswith("api_") and f.endswith(".npz"))
            for f in files[:-2 * KEEP_LOGS]:
                os.remove(os.path.join(walk_policy.LOG_DIR, f))
        except OSError:
            pass

    def _ended(self, seq, **data):
        """The motors went off during a call."""
        if seq != self.kill_seq:
            return self.no("KILLED", "kill() was called", **data)
        self._until(lambda: self.last_stop, 1.0)
        return self.no("SAFETY_STOP", f"the robot switched its motors off: {self.last_stop or 'unknown reason'}", **data)

    def start_balance(self):
        seq = self.kill_seq
        bad = self._ready("standing")
        if bad is not None:
            return bad
        run, tilt, limit = self.run, self._lean(), self.cfg["start_tilt_max_deg"]
        if run is None:
            return self._ended(seq)
        if tilt is None or tilt > limit:
            return self.no("NOT_UPRIGHT", f"the body leans {tilt or 0:.0f} deg (limit {limit:g}): hold it upright")
        run.command = [0.0, 0.0, 0.0]
        run.floor_ev.set()
        self._until(lambda: run.phase == "walk" or not run.active, 2.0)
        settled = self._settle(run)
        if not run.active:
            return self._ended(seq)
        return self.ok(tilt_deg=round(tilt, 1), settled=settled)

    # ------------------------------------------------------------ motion
    def _settle(self, run, aborted=lambda: False):
        """Wait until the robot is still: joints < 40 deg/s and body < 15 deg/s for 0.3 s (5 s at most).

        On the real logs of 12-10 to 12-16, 59 of 61 stops reached this (median 0.9 s, 90 % within 1.8 s)."""
        end, since = time.monotonic() + 5.0, None
        while run.active and time.monotonic() < end and not aborted():
            joint = max(abs(v) for v in run.io.last_tps) * TURN_DEG
            body = math.sqrt(sum(float(w) ** 2 for w in self.br.policy_imu.angular_velocity))
            now = time.monotonic()
            if joint >= 40.0 or body >= 15.0:
                since = None
            elif since is None:
                since = now
            elif now - since >= 0.3:
                return True
            time.sleep(0.01)
        return False

    def move(self, action, duration, speed=None, aborted=lambda: False):
        duration, speed, command = check_move(action, duration, speed)
        seq = self.kill_seq
        bad = self._ready("balancing")
        if bad is not None:
            return bad
        run = self.run
        if run is None:
            return self._ended(seq)
        yaw0, tilt_max, t0 = self.yaw, 0.0, time.monotonic()
        self.moving = True
        try:
            run.command = list(command)
            while run.active and not self.stop_ev.is_set() and not aborted():
                left = t0 + duration - time.monotonic()
                if left <= 0:
                    break
                tilt_max = max(tilt_max, self._lean() or 0.0)
                time.sleep(min(left, 0.01))
        finally:
            run.command = [0.0, 0.0, 0.0]       # whatever happens: stand
            elapsed = time.monotonic() - t0
            try:
                settled = self._settle(run, aborted)
            finally:
                self.moving = False
        data = {"yaw_deg": round(self.yaw - yaw0, 1), "elapsed_s": round(elapsed, 2), "settled": settled,
                "max_tilt_deg": round(tilt_max, 1)}
        if not run.active:
            return self._ended(seq, **data)
        if self.stop_ev.is_set():
            return self.no("STOPPED", "stop() was called", **data)
        return self.ok(**data)

    def stop(self):
        self.stop_ev.set()
        self._until(lambda: not self.moving, 8.0)
        return self.ok()

    def kill(self):
        self.kill_seq += 1                      # first: a stand_up() that is being prepared must not start
        br = self.br
        if br is None:
            return self.no("WRONG_STATE", "the server has no CAN connection, so it cannot switch motors off. "
                                          "Use the emergency stop")
        unheard = [n for n in self.nodes if n not in br.bus_of]      # never heard: try both buses anyway
        for seen in br.seen:
            seen.update(unheard)
        with br.policy_lock:
            if br.policy is not None and br.policy.active:
                br.policy.stop("kill()")
        left = self.nodes
        for _ in range(5):
            t = time.monotonic()
            br.idle_all("kill()")
            self._until(lambda: all(n in br.hb and br.hb[n][0] > t + 0.02 for n in self.nodes), 0.35)
            left = [n for n in self.nodes if n not in br.hb or br.hb[n][0] <= t + 0.02 or br.hb[n][2] == CLOSED_LOOP]
            if not left:
                break
        if br.policy is not None:
            br.policy.done.wait(3.0)            # the log is written
        if left:
            return self.no("KILL_UNCONFIRMED", f"no confirmation that the motor is off: {self._names(left)}. "
                                               "Use the emergency stop")
        return self.ok()

    def shutdown(self):
        """Server exit: motors off, everything closed."""
        if self.br is not None:
            if self.run is not None or self.op.locked():
                self.kill()
            self._close()
        self.halt.set()

    # ------------------------------------------------------------ entry for the server
    CALLS = ("connect", "disconnect", "clear_errors", "align_zero", "stand_up", "start_balance")

    def call(self, cmd, args, aborted=lambda: False):
        try:
            if cmd in ("state", "stop", "kill"):
                return getattr(self, cmd)()
            if cmd != "move" and cmd not in self.CALLS:
                return self.no("BAD_REQUEST", f"unknown call {cmd!r}")
            if not self.op.acquire(blocking=False):
                return self.no("BUSY", "another call is still running")
            try:
                self.stop_ev.clear()
                if cmd == "move":
                    return self.move(args.get("action"), args.get("duration"), args.get("speed"), aborted)
                return getattr(self, cmd)()
            finally:
                self.op.release()
        except Exception as e:  # noqa: BLE001 - the server must survive; the robot keeps standing
            can_bridge.log(f"{cmd}: {type(e).__name__}: {e}")
            return self.no("BAD_REQUEST" if cmd == "move" and isinstance(e, ValueError) else "INTERNAL",
                           english(f"{type(e).__name__}: {e}"))
