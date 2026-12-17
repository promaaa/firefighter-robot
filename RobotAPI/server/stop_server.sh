#!/bin/bash
# Stop the robot server. WARNING: the motors are switched off, so hold the robot.
pkill -TERM -u "$(id -u)" -f "server/robot_server.py" && echo "robot server stopping, motors off" || echo "no robot server is running"
