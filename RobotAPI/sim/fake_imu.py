"""Replaces runtime/imu_reader.py when the server runs with --sim: passes on the IMU samples of walk_sim.py."""
import os
import socket
import sys

s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
s.connect(os.environ["ASMR_SIM_SOCKET"])
s.sendall(b"imu\n")
for line in s.makefile("rb"):
    sys.stdout.buffer.write(line)
    sys.stdout.buffer.flush()
