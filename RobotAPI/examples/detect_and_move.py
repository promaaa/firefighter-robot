#!/usr/bin/env python3
"""Detect - move (stops by itself) - detect again. Replace look() with your detector.

    python3 examples/detect_and_move.py --sim         without a robot
    python3 examples/detect_and_move.py --walk-sim    with sim/walk_sim.py, already balancing
    python3 examples/detect_and_move.py               real robot, already balancing (python3 -m asmr_robot boot)
"""
import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from asmr_robot import MIN_DURATION, Robot  # noqa: E402

TURN_SPEED = 0.3        # rad/s
MAX_STEP = 3.0          # s; short moves, then look again


class FakeTarget:
    """Stands in for the camera: a target at some direction (deg, + = left) and distance (m)."""

    def __init__(self):
        self.angle, self.distance = random.choice((-1, 1)) * random.uniform(30, 70), 1.5

    def look(self):
        return self.angle, self.distance

    def moved(self, action, r):
        self.angle -= r.yaw_deg
        if action == "forward":
            self.distance -= 0.2 * r.elapsed_s * math.cos(math.radians(self.angle))


def plan(angle, distance):
    """One small step towards the target, or None when it is reached."""
    if abs(angle) > 15:
        seconds = math.radians(abs(angle)) / TURN_SPEED
        action = "turn_left" if angle > 0 else "turn_right"
        return action, max(MIN_DURATION[action], min(MAX_STEP, seconds))
    if distance > 0.4:
        return "forward", max(MIN_DURATION["forward"], min(MAX_STEP, (distance - 0.3) / 0.2))
    return None


def main():
    robot = Robot(sim="--sim" in sys.argv)
    if "--sim" in sys.argv:
        for boot in (robot.connect, robot.align_zero, robot.stand_up, robot.start_balance):
            boot()
    r = robot.state()
    if r.state != "balancing":
        sys.exit(f"the robot is not ready (state {r.state}) {r.reason}. Run: python3 -m asmr_robot boot")

    target = FakeTarget()
    if "--walk-sim" in sys.argv:
        sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "sim"))
        from fake_camera import FakeCamera
        target = FakeCamera(forward=1.0, left=1.0)
    for _ in range(30):
        angle, distance = target.look()                 # 1. detect (the robot is standing still)
        step = plan(angle, distance)
        if step is None:
            print("target reached")
            return
        action, seconds = step
        print(f"target {angle:+.0f} deg, {distance:.2f} m -> {action} {seconds:.1f} s")
        r = robot.move(action, seconds)                 # 2. move; returns when the robot stands still again
        if not r:                                       # 3. always check: the motors may be off now
            sys.exit(f"move failed: {r.code}: {r.reason}")
        if isinstance(target, FakeTarget):
            target.moved(action, r)
    print("target not reached in 30 steps")


if __name__ == "__main__":
    main()
