"""Robot(sim=True): same rules as the server. Standard library only: python3 tests/test_sim.py"""
import sys
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from asmr_robot import Robot  # noqa: E402


class SimTest(unittest.TestCase):
    def boot(self, **kw):
        r = Robot(sim=True, sim_speedup=20, **kw)
        for call in (r.connect, r.align_zero, r.stand_up, r.start_balance):
            self.assertTrue(call())
        return r

    def test_order(self):
        r = Robot(sim=True, sim_speedup=20)
        self.assertEqual(r.align_zero().code, "WRONG_STATE")
        self.assertEqual(r.move("forward", 1).code, "WRONG_STATE")
        self.assertTrue(r.connect())
        self.assertEqual(r.stand_up().code, "NOT_ALIGNED")
        self.assertTrue(r.align_zero())
        self.assertEqual(r.start_balance().code, "WRONG_STATE")
        self.assertTrue(r.stand_up())
        self.assertTrue(r.start_balance())
        self.assertFalse(r.disconnect())
        self.assertGreater(r.move("turn_left", 3).yaw_deg, 0)
        self.assertLess(r.move("turn_right", 3).yaw_deg, 0)
        self.assertEqual(r.state().state, "balancing")
        self.assertTrue(r.kill())
        self.assertEqual(r.state().state, "aligned")

    def test_arguments(self):
        r = self.boot()
        for args in (("back", 1), ("forward", 0.9), ("forward", 1, 0.1), ("forward", 1, 1.0), ("turn_left", 1, -0.3)):
            with self.assertRaises(ValueError):
                r.move(*args)

    def test_failure_and_kill(self):
        r = self.boot(sim_fail_on_move=2)
        self.assertTrue(r.move("forward", 1))
        self.assertEqual(r.move("forward", 1).code, "SAFETY_STOP")
        self.assertEqual(r.move("forward", 1).code, "WRONG_STATE")
        for name, code in (("stop", "STOPPED"), ("kill", "KILLED")):
            r, out = self.boot(), []
            th = threading.Thread(target=lambda: out.append(r.move("forward", 10)))
            th.start()
            time.sleep(0.1)
            self.assertTrue(getattr(r, name)())
            th.join(2)
            self.assertEqual(out[0].code, code)


if __name__ == "__main__":
    unittest.main()
