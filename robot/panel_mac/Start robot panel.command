#!/bin/bash
# Robot test panel from a Mac: copies robot/panel.py and the files it needs to the robot board, starts it there,
# and opens it in Safari. Double-click this file in the Finder.
# Press Ctrl+C in this window to stop the panel. The pump switches off when the panel stops.
# Then the records (robot/logs on the board) come back to logs/ next to this script.
# If you close the window instead, the panel stops too, and the records come back at the next start.
# Files come from files/ next to this script (a copy on the Mac), else from the repository around it.
cd "$(dirname "$0")" || exit 1
if [ -d files ]; then SRC=files; else SRC=../..; fi
FILES="robot/panel.py robot/panel.html robot/pump.py robot/robot_config.py robot/config.toml robot/camera_node.py
aim/controller.py aim/ballistics.py aim/geometry.py aim/detection.py
vision/detector.py vision/camera_b0201.json vision/models/fire_yolo11n_416x320_int8.rknn vision/models/fire_yolo11n_416x320.onnx
vision/models/cam416_fire_yolo11n_416x320_int8.rknn"
FILES=$(cd "$SRC" && for f in $FILES; do [ -e "$f" ] && echo "$f"; done)  # the extra models are only in files/

BOARD=$(cat .board 2>/dev/null || echo radxa@10.76.170.2)
echo "Robot board: $BOARD"
echo "Press Enter to use it, or type another address (Ethernet cable: 10.76.170.2, RISE Wi-Fi: 192.168.0.30):"
read -r NEW
[ -n "$NEW" ] && BOARD=$NEW
case "$BOARD" in *@*) ;; *) BOARD="radxa@$BOARD" ;; esac
echo "$BOARD" > .board
HOST=${BOARD#*@}
SSH="ssh -o ControlMaster=auto -o ControlPath=/tmp/robot-panel-%r@%h -o ControlPersist=300 -o ConnectTimeout=8 -o StrictHostKeyChecking=accept-new"

echo "Connecting to $BOARD. If it asks for a password, the password is radxa."
if ! $SSH "$BOARD" true; then
  echo "I cannot reach $BOARD. Check that the board is on, and that the Ethernet cable is in (or that the board is on the same Wi-Fi as this Mac)."
  read -r -p "Press Enter to close."
  exit 1
fi

# the board has no clock battery: give it the Mac time, so that the records have the right time
$SSH "$BOARD" "echo radxa | sudo -S -p '' date -u -s @$(date +%s) >/dev/null" || echo "I could not set the board clock. Record times can be wrong."

echo "Copying the panel files to the board..."
if ! (cd "$SRC" && COPYFILE_DISABLE=1 tar czf - $FILES) | $SSH "$BOARD" 'mkdir -p ~/robot-panel && tar xzf - -C ~/robot-panel'; then
  echo "The copy failed."
  read -r -p "Press Enter to close."
  exit 1
fi

# Open Safari as soon as the panel answers.
( for i in $(seq 1 180); do
    if curl -s -o /dev/null -m 1 "http://$HOST:8080/state"; then open "http://$HOST:8080"; exit 0; fi
    sleep 1
  done ) &

# a closed window (SIGHUP): stop the panel on the board before this script ends
trap '$SSH "$BOARD" "fuser -k -TERM 8080/tcp" >/dev/null 2>&1; exit 1' HUP
echo "Starting the panel. The first start can take one minute (Python packages)."
echo "To stop the panel, press Ctrl+C in this window."
$SSH -o ServerAliveInterval=5 -o ServerAliveCountMax=3 -t "$BOARD" '
  # a panel left running after a lost Wi-Fi holds the camera and the pin: stop it (its pump goes off)
  fuser -k -TERM 8080/tcp 2>/dev/null && sleep 2
  for c in /dev/gpiochip*; do
    if [ ! -w "$c" ]; then
      echo "The pump pin needs access. If sudo asks for a password, type radxa."
      sudo chmod a+rw /dev/gpiochip*
      break
    fi
  done
  # the board uses the NPU, so no onnxruntime. Use the packages already on the board when they are all there.
  export PATH=$HOME/.local/bin:$PATH
  PKG="--with numpy==2.5.3 --with pillow==13.0.0 --with gpiod==2.6.0 --with rknn-toolkit-lite2==2.5.0"
  uv run -q --offline --no-project --python 3.12 $PKG python -c "" 2>/dev/null && OFFLINE=--offline
  cd ~/robot-panel && exec uv run -q $OFFLINE --no-project --python 3.12 $PKG python robot/panel.py'

# make sure that the panel stops, also when the connection ended without a stop signal (its pump goes off)
$SSH "$BOARD" 'fuser -k -TERM 8080/tcp >/dev/null 2>&1; sleep 1' 2>/dev/null
echo
echo "The panel has stopped. The pump is off."
echo "Copying the records from the board to: $(pwd)/logs"
mkdir -p logs
if $SSH "$BOARD" 'cd ~/robot-panel/robot && tar czf - logs' | tar xzf - -C . 2>/dev/null; then
  ls -d logs/trials-* 2>/dev/null | tail -3
  open logs
else
  echo "The copy failed. The records stay on the board in ~/robot-panel/robot/logs."
fi
read -r -p "Press Enter to close this window."
