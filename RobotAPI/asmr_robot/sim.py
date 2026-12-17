"""Simulated robot for Robot(sim=True): same calls and rules, no physics.

Turn angles are made up with about the spread measured on the real robot, so a program that trusts
"speed x duration" fails here too."""
import random
import threading
import time

from .limits import check_move
from .result import Result


class SimRobot:
    def __init__(self, speedup=1.0, fail_on_move=None, seed=None):
        self.speedup = float(speedup)
        self.fail_on_move = fail_on_move        # the N-th move ends in a safety stop
        self.rng = random.Random(seed)
        self.s = "offline"
        self.yaw = 0.0
        self.moves = 0
        self.aligned = False
        self._op = threading.Lock()
        self._stop_ev = threading.Event()
        self._kill_ev = threading.Event()

    def call(self, cmd, **args):
        if cmd == "move":                                     # argument errors first, like the real client
            check_move(args["action"], args["duration"], args.get("speed"))
        if cmd in ("state", "kill", "stop"):
            return getattr(self, "_" + cmd)()
        if not self._op.acquire(blocking=False):
            return self._no("BUSY", "another call is still running")
        try:
            self._kill_ev.clear()
            self._stop_ev.clear()
            return getattr(self, "_" + cmd)(**args)
        finally:
            self._op.release()

    # ---- helpers
    def _ok(self, **data):
        return Result(True, state=self.s, **data)

    def _no(self, code, reason, **data):
        return Result(False, code, reason, self.s, **data)

    def _wait(self, seconds, event=None):
        """False if killed (or event set) before the time is over."""
        end = time.monotonic() + seconds / self.speedup
        while time.monotonic() < end:
            if self._kill_ev.is_set() or (event is not None and event.is_set()):
                return False
            time.sleep(0.005)
        return not self._kill_ev.is_set()

    def _need(self, *states):
        if self.s in states:
            return None
        if self.s == "offline":
            return self._no("WRONG_STATE", "not connected: call connect() first")
        if self.s == "connected" and "aligned" in states:
            return self._no("NOT_ALIGNED", "call align_zero() first (needed after every driver power-on)")
        return self._no("WRONG_STATE", f"not possible in state '{self.s}' (needs: {', '.join(states)})")

    # ---- calls
    def _connect(self):
        if self.s == "offline":
            self._wait(3.0)
            self.s = "connected"
        return self._ok(battery_v=24.6)

    def _clear_errors(self):
        bad = self._need("connected", "aligned")
        return self._ok() if bad is None else bad

    def _align_zero(self):
        bad = self._need("connected", "aligned")
        if bad is not None:
            return bad
        self._wait(0.3)
        self.s, self.aligned = "aligned", True
        return self._ok(max_angle_deg=round(self.rng.uniform(1, 5), 1))

    def _stand_up(self):
        bad = self._need("aligned")
        if bad is not None:
            return bad
        self.s = "rising"
        if not self._wait(4.5):
            return self._no("KILLED", "kill() was called")
        self.s = "standing"
        return self._ok()

    def _start_balance(self):
        bad = self._need("standing")
        if bad is not None:
            return bad
        self.s = "balancing"
        if not self._wait(1.0):
            return self._no("KILLED", "kill() was called")
        return self._ok(tilt_deg=2.0)

    def _move(self, action, duration, speed=None):
        bad = self._need("balancing")
        if bad is not None:
            return bad
        duration, speed, (vx, _, wz) = check_move(action, duration, speed)
        self.moves += 1
        fail = self.fail_on_move is not None and self.moves == self.fail_on_move
        self.s = "moving"
        t0 = time.monotonic()
        done = self._wait(duration * (0.5 if fail else 1.0), self._stop_ev)
        elapsed = (time.monotonic() - t0) * self.speedup
        if self._kill_ev.is_set():
            return self._no("KILLED", "kill() was called")
        if wz:
            yaw = 57.29578 * wz * elapsed * self.rng.uniform(0.6, 1.2) + self.rng.uniform(-8, 8)
        else:
            yaw = self.rng.uniform(-2.5, 2.5) * elapsed
        self.yaw += yaw
        data = {"yaw_deg": round(yaw, 1), "elapsed_s": round(elapsed, 2), "settled": not fail, "max_tilt_deg": 12.0}
        if fail:
            self.s = "aligned"
            return self._no("SAFETY_STOP", "simulated safety stop: tilt 30.4 deg", **data)
        self._wait(0.9)
        if self._kill_ev.is_set():
            return self._no("KILLED", "kill() was called", **data)
        self.s = "balancing"
        return self._ok(**data) if done else self._no("STOPPED", "stop() was called", **data)

    def _stop(self):
        self._stop_ev.set()
        if self._op.acquire(timeout=10):        # until the move has ended
            self._op.release()
        return self._ok()

    def _kill(self):
        self._kill_ev.set()
        with self._op:
            if self.s != "offline":
                self.s = "aligned" if self.aligned else "connected"
        return self._ok()

    def _state(self):
        return self._ok(battery_v=24.6, tilt_deg=2.0, yaw_deg=round(self.yaw, 1), aligned=self.aligned, problems=[],
                        simulated=True)

    def _disconnect(self):
        if self.s not in ("offline", "connected", "aligned"):
            return self._no("WRONG_STATE", "the motors are on: call kill() first")
        self.s, self.aligned = "offline", False
        return self._ok()
