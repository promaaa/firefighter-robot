#!/bin/bash
# Start the robot server in the background (it survives a closed terminal). Log: logs/server.log
cd "$(dirname "$0")/.." || exit 1
mkdir -p logs
# The system Python: the packages are installed for it, not for an active virtual environment.
PY=/usr/bin/python3
PYTHONUNBUFFERED=1 nohup "$PY" server/robot_server.py "$@" >> logs/server.log 2>&1 < /dev/null &
pid=$!
sleep 1.5
if kill -0 "$pid" 2>/dev/null; then echo "robot server started (pid $pid)"; else tail -n 5 logs/server.log; exit 1; fi
