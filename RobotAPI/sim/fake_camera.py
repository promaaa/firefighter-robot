"""A camera for walk_sim.py: where is a target, seen from the simulated robot? Standard library only.

    cam = FakeCamera(1.5, 0.5)              target 1.5 m in front of and 0.5 m to the left of the robot (now)
    angle, distance = cam.look()            deg (+ = left) and m; None when outside the field of view
"""
import json
import math
import os
import random
import socket


def ask(line="truth", address=None):
    """True pose of the simulated robot (x, y, yaw_deg, tilt_deg, ...). A dict is a test command, see walk_sim.py."""
    path = (address or os.environ.get("ASMR_ROBOT_ADDRESS") or "/tmp/asmr_robot.sock") + ".sim"
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
        s.settimeout(5)
        s.connect(path)
        s.sendall((line if isinstance(line, str) else json.dumps(line)).encode() + b"\n")
        return json.loads(s.makefile().readline())


class FakeCamera:
    def __init__(self, forward, left, address=None, fov_deg=360.0, noise_deg=0.0, noise_m=0.0):
        self.address, self.fov, self.noise = address, fov_deg, (noise_deg, noise_m)
        p = ask(address=address)
        yaw = math.radians(p["yaw_deg"])
        self.x = p["x"] + forward * math.cos(yaw) - left * math.sin(yaw)
        self.y = p["y"] + forward * math.sin(yaw) + left * math.cos(yaw)

    def look(self):
        p = ask(address=self.address)
        dx, dy = self.x - p["x"], self.y - p["y"]
        angle = math.degrees(math.atan2(dy, dx)) - p["yaw_deg"]
        angle = (angle + 180.0) % 360.0 - 180.0
        if abs(angle) > self.fov / 2:
            return None
        return angle + random.gauss(0, self.noise[0]), math.hypot(dx, dy) + random.gauss(0, self.noise[1])
