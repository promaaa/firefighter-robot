"""The real server, CAN code and policies with a walking MuJoCo robot (sim/walk_sim.py). Linux or WSL, real time.

    python tests/test_walk_sim.py                      about 8 minutes
    SOAK_MIN=10 python tests/test_walk_sim.py Walk.test_soak        random moves for 10 minutes
    TURN_POLICY=real_clamp12_stopturn8b python tests/test_walk_sim.py     another turning policy
"""
import json
import math
import os
import random
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT), str(ROOT / "sim"), str(ROOT / "examples")]
from asmr_robot import MIN_DURATION, Robot  # noqa: E402
from detect_and_move import plan  # noqa: E402
from fake_camera import FakeCamera, ask  # noqa: E402

TMP = Path(tempfile.mkdtemp(prefix="asmr_test_"))
ADDRESS = str(TMP / "robot.sock")
R = Robot(ADDRESS)


def truth():
    return ask(address=ADDRESS)


def turned(a, b):
    return (b["yaw_deg"] - a["yaw_deg"] + 180) % 360 - 180


def walked(a, b):
    """Metres forward and left, seen from pose a."""
    dx, dy, y = b["x"] - a["x"], b["y"] - a["y"], math.radians(a["yaw_deg"])
    return dx * math.cos(y) + dy * math.sin(y), -dx * math.sin(y) + dy * math.cos(y)


class Walk(unittest.TestCase):
    def setUp(self):
        cfg = json.loads((ROOT / "config" / "robot.json").read_text(encoding="utf-8"))
        cfg["turn_policy"] = os.environ.get("TURN_POLICY", cfg["turn_policy"])
        (TMP / "robot.json").write_text(json.dumps(cfg))
        self.log = open(TMP / f"{self._testMethodName}.log", "w+")
        self.seed = int(os.environ.get("SEED", "1"))
        self.sim = subprocess.Popen([sys.executable, str(ROOT / "sim" / "walk_sim.py"), "--address", ADDRESS, "--config",
                                     str(TMP / "robot.json"), "--seed", str(self.seed)], stdout=self.log, stderr=self.log)
        random.seed(self.seed)
        end = time.monotonic() + 20
        while R.state().code == "SERVER_UNREACHABLE" and time.monotonic() < end:
            time.sleep(0.2)

    def tearDown(self):
        self.sim.send_signal(signal.SIGTERM)
        self.sim.wait(20)
        self.log.close()

    def good(self, r, code="OK"):
        self.assertEqual(r.code, code, f"{r.reason} {r.data}")
        return r

    def on_floor(self):
        end = time.monotonic() + 15
        while not truth()["on_floor"] and time.monotonic() < end:
            time.sleep(0.1)
        time.sleep(0.5)

    def boot(self):
        for step in (R.connect, R.align_zero, R.stand_up):
            self.good(step())
        self.on_floor()
        self.good(R.start_balance())

    def test_stand_still(self):
        self.boot()
        a = truth()
        time.sleep(30)
        b = truth()
        print(f"\n30 s standing: {math.dist((a['x'], a['y']), (b['x'], b['y'])) * 100:.1f} cm, {turned(a, b):+.1f} deg")
        self.assertEqual(R.state().state, "balancing")
        self.assertEqual(b["harness"], "free")
        self.assertLess(math.dist((a["x"], a["y"]), (b["x"], b["y"])), 0.1)

    def test_moves(self):
        """Every action at its lowest, default and highest speed, short and long."""
        self.boot()
        print()
        for action, speeds in (("forward", (0.15, 0.2, 0.3)), ("turn_left", (0.2, 0.3, 0.6)), ("turn_right", (0.2, 0.3, 0.6))):
            for speed in speeds:
                for seconds in (MIN_DURATION[action], 3.0):
                    a = truth()
                    t = time.monotonic()
                    r = self.good(R.move(action, seconds, speed))
                    took, b = time.monotonic() - t, truth()
                    fwd, left = walked(a, b)
                    print(f"{action:10s} {speed:.2f} {seconds:.1f} s: {fwd:+.2f} m forward, {left:+.2f} m left, {turned(a, b):+6.1f} deg "
                          f"(yaw_deg {r.yaw_deg:+6.1f}), returned after {took:.1f} s, settled {r.settled}")
                    self.assertAlmostEqual(r.yaw_deg, turned(a, b), delta=2.5)
                    self.assertAlmostEqual(r.elapsed_s, seconds, delta=0.15)
                    self.assertTrue(r.settled)
                    if action == "forward":
                        self.assertGreater(fwd, 0.01 if seconds < 3 else 0.4 * speed * seconds)
                    if action != "forward" and seconds == 3.0 and speed > 0.2:
                        self.assertGreater(turned(a, b) * (1 if action == "turn_left" else -1), 10)

    def test_stop_during_move(self):
        self.boot()
        got = []
        t = threading.Thread(target=lambda: got.append(R.move("forward", 8)))
        t.start()
        time.sleep(1.5)
        self.good(R.move("turn_left", 1), "BUSY")
        self.good(R.stop())
        t.join(10)
        self.good(got[0], "STOPPED")
        a = truth()
        time.sleep(3)
        self.assertLess(math.hypot(*walked(a, truth())), 0.1)
        self.good(R.move("forward", 1))

    def test_vision_program_dies(self):
        """kill -9 and Ctrl-C of a separate vision process during a move: the robot stops and stands."""
        self.boot()
        for sig in (signal.SIGKILL, signal.SIGINT):
            p = subprocess.Popen([sys.executable, "-c", f"import sys; sys.path.insert(0, {str(ROOT)!r})\n"
                                  f"from asmr_robot import Robot; Robot({ADDRESS!r}).move('forward', 10)"],
                                 stderr=subprocess.DEVNULL)
            time.sleep(2.5)
            self.assertEqual(R.state().state, "moving")
            p.send_signal(sig)
            p.wait()
            time.sleep(3)
            a = truth()
            time.sleep(5)
            self.assertEqual(R.state().state, "balancing")
            self.assertLess(math.hypot(*walked(a, truth())), 0.1)
            self.assertEqual(truth()["motors_on"], 12)
            self.good(R.move("turn_right", 1))      # the next program continues

    def test_kill_and_again(self):
        self.boot()
        got = []
        t = threading.Thread(target=lambda: got.append(R.move("forward", 8)))
        t.start()
        time.sleep(1.5)
        t0 = time.monotonic()
        self.good(R.kill())
        print(f"\nkill: {(time.monotonic() - t0) * 1000:.0f} ms")
        self.assertEqual(truth()["motors_on"], 0)
        t.join(10)
        self.good(got[0], "KILLED")
        self.good(R.move("forward", 1), "WRONG_STATE")
        time.sleep(4)                               # back in the harness
        self.good(R.stand_up())                     # no new align_zero needed
        self.on_floor()
        self.good(R.start_balance())
        self.good(R.move("forward", 1))

    def fault(self, command, word):
        self.boot()
        threading.Timer(1.0, ask, (command, ADDRESS)).start()
        r = self.good(R.move("forward", 5), "SAFETY_STOP")
        print(f"\n{command} -> {r.reason}")
        self.assertIn(word, r.reason)
        time.sleep(0.3)
        self.assertLessEqual(truth()["motors_on"], 1)   # a dead driver cannot answer

    def test_driver_error(self):
        self.fault({"error": 7}, "left knee")

    def test_driver_dead(self):
        self.fault({"dead": 8}, "right knee")

    def test_battery(self):
        self.fault({"battery": 21.0}, "battery")

    def test_fall(self):
        self.fault({"push": [400, 0, 0.3]}, "tilt")

    def test_vision_loop(self):
        """Detect - move - detect with a camera, with the plan() of the example, to targets all around."""
        self.boot()
        print()
        for forward, left in ((1.5, 0.0), (1.0, 1.0), (1.0, -1.0), (-1.0, 0.5), (0.2, -1.5)):
            cam, moves = FakeCamera(forward, left, ADDRESS, noise_deg=2, noise_m=0.05), 0
            t = time.monotonic()
            while True:
                angle, distance = cam.look()
                step = plan(angle, distance)
                if step is None:
                    break
                moves += 1
                self.assertLess(moves, 40, "target not reached")
                self.good(R.move(*step))
            print(f"target {forward:+.1f} m forward {left:+.1f} m left: {moves} moves, {time.monotonic() - t:.0f} s, "
                  f"ends {distance:.2f} m in front of it")

    def test_soak(self):
        """Random moves without a pause."""
        self.boot()
        end, n, wrong, worst = time.monotonic() + 60 * float(os.environ.get("SOAK_MIN", "2")), 0, 0, 0.0
        while time.monotonic() < end:
            action = random.choice(("forward", "turn_left", "turn_right"))
            speed = random.uniform(0.15, 0.3) if action == "forward" else random.uniform(0.2, 0.6)
            seconds = random.uniform(MIN_DURATION[action], 4)
            a = truth()
            r = self.good(R.move(action, seconds, speed))
            n += 1
            worst = max(worst, r.max_tilt_deg)
            wrong += action != "forward" and r.yaw_deg * (1 if action == "turn_left" else -1) < 0
            self.assertAlmostEqual(r.yaw_deg, turned(a, truth()), delta=3)
        s = R.state()
        print(f"\n{n} random moves, no stop. Largest tilt {worst:.1f} deg, {wrong} turns ended the wrong way, loop {s.loop_period_ms} ms")


if __name__ == "__main__":
    print("logs:", TMP)
    unittest.main(verbosity=2)
