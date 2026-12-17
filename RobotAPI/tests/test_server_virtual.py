"""Real server + real client against MotorTestGUI's virtual robot (12 ODrive nodes on virtual CAN, MuJoCo joints).

    cd RobotAPI && python tests/test_server_virtual.py          (PC with the MotorTestGUI environment)

The virtual body is fixed in the air: this tests the API, the states and the stops, not the walking."""
import json
import math
import os
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
GUI = ROOT.parent / "MotorTestGUI"
sys.path[:0] = [str(ROOT / "server"), str(ROOT), str(GUI)]
if not (GUI / "motorgui" / "virtual_robot.py").exists():
    sys.exit("needs MotorTestGUI next to RobotAPI")

import robot_core  # noqa: E402
import robot_server  # noqa: E402
from asmr_robot import Robot  # noqa: E402
from robot_core import can_bridge  # noqa: E402
from motorgui.config import RobotConfig  # noqa: E402
from motorgui.virtual_robot import VirtualRobot  # noqa: E402

CHANNELS = ["api_a", "api_b"]


class FakeImu:
    """Replaces the imu_reader.py process; the test sets tilt and yaw rate."""
    tilt = 0.0          # deg, forward
    rate = 0.0          # deg/s, yaw
    silent = False

    def __init__(self, send, on_line):
        self.on_line, self.halt = on_line, threading.Event()

    def start(self, opts):
        threading.Thread(target=self._loop, daemon=True).start()

    def stop(self):
        self.halt.set()

    def _loop(self):
        yaw, last = 0.0, time.perf_counter()
        while not self.halt.wait(0.004):
            now = time.perf_counter()
            yaw, last = yaw + math.radians(FakeImu.rate) * (now - last), now
            if FakeImu.silent:
                continue
            cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
            cp, sp = math.cos(math.radians(FakeImu.tilt) / 2), math.sin(math.radians(FakeImu.tilt) / 2)
            q = [cy * cp, -sy * sp, cy * sp, sy * cp]       # yaw, then pitch
            self.on_line(json.dumps({"t": now, "state": "ok", "q": q, "w": [0, 0, math.radians(FakeImu.rate)]},
                                    separators=(",", ":")).encode())


class HeldRobot(VirtualRobot):
    """While the motors are off a person holds the legs at `pose` (deg per node, default straight)."""
    pose = {}

    def _step_physics(self):
        for n, ax in self.axes.items():
            q, qd = self.data.qpos[ax.info.qadr], self.data.qvel[ax.info.dadr]
            self.hand_torque[n] = 0.0 if ax.state == 8 else 60.0 * (math.radians(self.pose.get(n, 0.0)) - q) - 3.0 * qd
        super()._step_physics()


def open_virtual():
    return [can_bridge.PyCan("virtual", ch, 500000) for ch in CHANNELS]


class ServerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        can_bridge.ImuProc = FakeImu
        cfg = RobotConfig.load()
        cls.vr = HeldRobot(CHANNELS, cfg=cfg, mjcf_path=str(cfg.mjcf_path()), seed=3)
        cls.vr.start()
        cls.names = {j.node: j.name for j in cfg.joints}
        cls.tmp = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
        cls.core = robot_core.Robot(zero={cls.names[n]: ax.base % 1.0 for n, ax in cls.vr.axes.items()},
                                    open_devices=open_virtual, log_dir=cls.tmp.name)
        cls.srv = robot_server.listen("tcp://127.0.0.1:0")
        cls.address = f"tcp://127.0.0.1:{cls.srv.getsockname()[1]}"
        cls.stop = threading.Event()
        threading.Thread(target=robot_server.serve, args=(cls.core, cls.srv, cls.stop), daemon=True).start()

    @classmethod
    def tearDownClass(cls):
        cls.stop.set()
        cls.core.shutdown()
        cls.vr.stop()
        cls.tmp.cleanup()

    def setUp(self):
        FakeImu.tilt, FakeImu.rate, FakeImu.silent = 0.0, 0.0, False
        for ax in self.vr.axes.values():                        # one failed test must not fail the next
            ax.error, ax.state = 0, 1
        self.vr.pose = {}
        time.sleep(1.0)
        self.r = Robot(self.address)

    def tearDown(self):
        self.r.kill()
        FakeImu.tilt, FakeImu.rate, FakeImu.silent = 0.0, 0.0, False
        self.core.cfg["battery_stop_v"] = 21.5
        self.r.disconnect()

    # ---- helpers
    def motors(self):
        return {ax.state for ax in self.vr.axes.values()}

    def good(self, r, state=None):
        self.assertTrue(r, r)
        if state:
            self.assertEqual(r.state, state)
        return r

    def bad(self, r, code):
        self.assertFalse(r, r)
        self.assertEqual(r.code, code, r)
        self.assertNotRegex(r.reason, "[가-힣]")          # everything the vision team sees is English
        return r

    def boot(self):
        self.good(self.r.connect(), "connected")
        self.good(self.r.align_zero(), "aligned")
        self.good(self.r.stand_up(), "standing")
        self.good(self.r.start_balance(), "balancing")

    def wait(self, cond, timeout=3.0):
        end = time.monotonic() + timeout
        while not cond():
            if time.monotonic() > end:
                return False
            time.sleep(0.01)
        return True

    # ---- normal use
    def test_boot_and_moves(self):
        self.bad(self.r.move("forward", 1.0), "WRONG_STATE")
        self.bad(self.r.stand_up(), "WRONG_STATE")
        self.good(self.r.connect(), "connected")
        self.bad(self.r.stand_up(), "NOT_ALIGNED")
        a = self.good(self.r.align_zero(), "aligned")
        for ax in self.vr.axes.values():                        # angles agree with the simulated joints
            q = math.degrees(self.vr.data.qpos[ax.info.qadr])
            self.assertAlmostEqual(a.angles_deg[robot_core.short(ax.j.name)], q, delta=1.5)
        self.assertEqual(self.motors(), {1})
        self.good(self.r.stand_up(), "standing")
        self.assertEqual(self.motors(), {8})
        pose = self.core.run.real_walk.RealWalkPolicy(self.core.run.policy_dir).standing_pose
        for j, want in zip(self.core.joints, pose):
            q = float(self.vr.data.qpos[self.vr.axes[j["node"]].info.qadr])
            self.assertAlmostEqual(math.degrees(q), math.degrees(want), delta=4, msg=j["name"])
        self.bad(self.r.move("forward", 1.0), "WRONG_STATE")
        self.good(self.r.start_balance(), "balancing")

        seen = []
        watch = threading.Event()

        def sample():
            while not watch.is_set():
                seen.append((time.monotonic(), tuple(self.core.run.command), self.core.run.mode()))
                time.sleep(0.005)
        for action, speed, want, mode in (("forward", None, (0.2, 0, 0), "walk"), ("turn_left", None, (0, 0, 0.3), "turn"),
                                          ("turn_right", 0.5, (0, 0, -0.5), "turn")):
            seen.clear()
            watch.clear()
            th = threading.Thread(target=sample)
            th.start()
            t0 = time.monotonic()
            res = self.good(self.r.move(action, 1.25, speed), "balancing")
            took = time.monotonic() - t0
            watch.set()
            th.join()
            on = [t for t, c, _ in seen if c == tuple(float(x) for x in want)]
            self.assertAlmostEqual(on[-1] - on[0], 1.25, delta=0.08)
            self.assertEqual({c for _, c, _ in seen}, {tuple(map(float, want)), (0.0, 0.0, 0.0)})
            self.assertIn(mode, {m for _, _, m in seen})
            self.assertEqual(seen[-1][1], (0.0, 0.0, 0.0))
            self.assertGreaterEqual(took, 1.5)                   # waited for the robot to be still
            if action != "turn_right":                           # in the air the turn policy goes on stepping here
                self.assertTrue(res.settled)
        FakeImu.rate = 14.0
        res = self.good(self.r.move("turn_left", 1.0))
        self.assertGreater(res.yaw_deg, 12)
        FakeImu.rate = 0.0
        st = self.good(self.r.state(), "balancing")
        self.assertEqual((st.problems, st.aligned), ([], True))
        self.assertAlmostEqual(st.battery_v, 24.0, delta=0.3)
        self.good(self.r.connect(), "balancing")                 # a second program may connect while it stands
        self.good(self.r.kill(), "aligned")
        self.assertEqual(self.motors(), {1})
        self.good(self.r.stand_up(), "standing")                 # after kill: no new alignment needed

    def test_arguments(self):
        for args in (("jump", 1), ("forward", 0), ("forward", -1), ("forward", 11), ("forward", float("nan")),
                     ("forward", "2"), ("forward", 1, 0.5), ("turn_left", 1, -0.3), ("turn_left", 1, 0.1),
                     ("forward", True), ("forward", None)):
            with self.assertRaises(ValueError, msg=args):
                self.r.move(*args)
        self.bad(self.core.call("move", {"action": "jump", "duration": 1}), "BAD_REQUEST")
        self.bad(self.core.call("format_disk", {}), "BAD_REQUEST")

    # ---- the vision program dies
    def test_vision_process_killed(self):
        self.boot()
        code = (f"import sys; sys.path.insert(0, {str(ROOT)!r}); from asmr_robot import Robot; "
                f"print('go', flush=True); Robot({self.address!r}).move('forward', 10)")
        p = subprocess.Popen([sys.executable, "-c", code], stdout=subprocess.PIPE)
        p.stdout.readline()
        self.assertTrue(self.wait(lambda: self.core.run.command[0] == 0.2))
        time.sleep(0.5)
        if os.name == "nt":                                     # the venv python starts the real one as a child
            subprocess.run(["taskkill", "/T", "/F", "/PID", str(p.pid)], capture_output=True)
        else:
            p.kill()
        t0 = time.monotonic()
        self.assertTrue(self.wait(lambda: self.core.run.command == [0.0, 0.0, 0.0], 1.0))
        self.assertLess(time.monotonic() - t0, 0.5)
        time.sleep(4.0)                                         # longer than the 3 s of the GUI bridge
        self.assertEqual(self.motors(), {8})
        self.good(Robot(self.address).move("turn_left", 0.5), "balancing")      # a new program goes on
        p.stdout.close()

    # ---- stop, kill, busy
    def test_stop_and_busy(self):
        self.boot()
        out = []
        th = threading.Thread(target=lambda: out.append(self.r.move("forward", 8)))
        th.start()
        self.assertTrue(self.wait(lambda: self.core.moving))
        self.bad(Robot(self.address).move("turn_left", 1), "BUSY")
        self.assertEqual(self.r.state().state, "moving")
        time.sleep(0.5)
        self.good(self.r.stop(), "balancing")
        th.join(3)
        self.assertLess(self.bad(out[0], "STOPPED").elapsed_s, 2.0)
        self.assertEqual(self.motors(), {8})
        self.good(self.r.stop(), "balancing")                   # nothing to stop: fine
        self.good(self.r.move("forward", 1))                  # and it does not cancel the next move

    def test_kill_during_move_and_stand_up(self):
        self.boot()
        out = []
        th = threading.Thread(target=lambda: out.append(self.r.move("forward", 8)))
        th.start()
        self.assertTrue(self.wait(lambda: self.core.moving))
        t0 = time.monotonic()
        threading.Thread(target=self.r.kill).start()
        self.assertTrue(self.wait(lambda: self.motors() == {1}, 1.0))
        self.assertLess(time.monotonic() - t0, 0.3)
        th.join(3)
        self.bad(out[0], "KILLED")
        self.assertTrue(self.wait(lambda: not self.core.op.locked()))
        th = threading.Thread(target=lambda: out.append(self.r.stand_up()))
        th.start()
        time.sleep(0.02)                                        # while it is being prepared or just started
        self.r.kill()
        th.join(10)
        self.bad(out[1], "KILLED")
        time.sleep(0.5)
        self.assertEqual(self.motors(), {1})

    # ---- faults
    def drop(self, node):
        ax = self.vr.axes.pop(node)
        self.addCleanup(self.vr.axes.__setitem__, node, ax)
        return ax

    def test_missing_driver(self):
        ax = self.drop(5)
        self.assertIn("left hip pitch (node 5)", self.bad(self.r.connect(), "DRIVER_MISSING").reason)
        self.bad(self.r.align_zero(), "WRONG_STATE")
        self.vr.axes[5] = ax
        self.good(self.r.connect(), "connected")

    def test_driver_lost_needs_new_alignment(self):
        self.good(self.r.connect())
        self.good(self.r.align_zero(), "aligned")
        ax = self.drop(8)
        time.sleep(1.0)
        self.bad(self.r.stand_up(), "NOT_ALIGNED")
        self.assertIn("node 8", " ".join(self.r.state().problems))
        ax.base += 1                                            # a restarted driver counts from another turn
        self.vr.axes[8] = ax
        self.assertTrue(self.wait(lambda: self.core.br.hb[8][0] > time.monotonic() - 0.2))
        self.assertIn("node 8", self.bad(self.r.stand_up(), "NOT_ALIGNED").reason)
        a = self.good(self.r.align_zero(), "aligned")
        self.assertLess(a.max_angle_deg, 10)

    def test_driver_error_during_move(self):
        self.boot()
        threading.Timer(0.6, lambda: (setattr(self.vr.axes[5], "error", 0x2), setattr(self.vr.axes[5], "state", 1))).start()
        r = self.bad(self.r.move("forward", 5), "SAFETY_STOP")
        self.assertIn("left hip pitch (node 5) DC_BUS_UNDER_VOLTAGE", r.reason)
        self.assertLess(r.elapsed_s, 1.5)
        self.assertTrue(self.wait(lambda: self.motors() == {1}))
        self.bad(self.r.move("forward", 1), "WRONG_STATE")
        self.bad(self.r.connect(), "DRIVER_ERROR")
        self.good(self.r.clear_errors())
        self.good(self.r.connect(), "aligned")
        self.good(self.r.stand_up(), "standing")

    def test_tilt_stop(self):
        self.boot()
        threading.Timer(0.5, setattr, (FakeImu, "tilt", 33.0)).start()
        self.assertIn("tilt", self.bad(self.r.move("turn_right", 5), "SAFETY_STOP").reason)
        self.assertTrue(self.wait(lambda: self.motors() == {1}))

    def test_leaning_start_and_imu_loss(self):
        self.good(self.r.connect())
        self.good(self.r.align_zero())
        self.good(self.r.stand_up())
        FakeImu.tilt = 20.0
        time.sleep(0.1)
        self.bad(self.r.start_balance(), "NOT_UPRIGHT")
        self.assertEqual(self.motors(), {8})
        FakeImu.tilt = 2.0
        time.sleep(0.1)
        self.good(self.r.start_balance())
        threading.Timer(0.5, setattr, (FakeImu, "silent", True)).start()
        self.assertIn("IMU", self.bad(self.r.move("forward", 5), "SAFETY_STOP").reason)

    def test_low_battery(self):
        self.boot()
        threading.Timer(0.5, self.core.cfg.__setitem__, ("battery_stop_v", 25.0)).start()
        self.assertIn("battery", self.bad(self.r.move("forward", 5), "SAFETY_STOP").reason)
        self.assertTrue(self.wait(lambda: self.motors() == {1}))
        self.bad(self.r.stand_up(), "LOW_BATTERY")

    def test_align_rejects(self):
        self.good(self.r.connect())
        ax, name = self.vr.axes[7], self.names[7]
        z = self.core._zero[name]
        self.addCleanup(self.core._zero.__setitem__, name, z)
        q = math.degrees(self.vr.data.qpos[ax.info.qadr])
        self.core._zero[name] = z + (11.0 + q) / 24.0           # reads as 11 deg away from straight
        self.assertIn("left knee pitch", self.bad(self.r.align_zero(), "ALIGN_RANGE").reason)
        self.bad(self.r.stand_up(), "NOT_ALIGNED")

    def test_bent_knee_is_recognised(self):
        self.good(self.r.connect())
        for node, deg in ((7, -16.0), (8, 16.0)):               # reads as 8 deg backwards
            self.vr.pose = {node: deg}
            time.sleep(1.0)
            self.assertIn("knee is bent", self.bad(self.r.align_zero(), "ALIGN_RANGE").reason)
        self.vr.pose = {7: -8.0, 8: 8.0, 5: 5.0}
        time.sleep(1.0)
        self.assertAlmostEqual(self.good(self.r.align_zero()).angles_deg["left knee pitch"], -8.0, delta=2)

    def test_motors_already_on(self):
        ax = self.vr.axes[3]
        ax.input_pos = ax.motor_pos(self.vr.data.qpos[ax.info.qadr])
        ax.state = 8
        self.bad(self.r.connect(), "MOTORS_ON")
        self.good(self.r.kill())
        self.good(self.r.connect(), "connected")

    def test_no_server(self):
        self.bad(Robot("tcp://127.0.0.1:9").connect(), "SERVER_UNREACHABLE")


if __name__ == "__main__":
    unittest.main(verbosity=2)
