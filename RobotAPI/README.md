# ASMR Robot API

Python API to walk the ASMR biped from a vision program. 한국어: [README.ko.md](README.ko.md)

```python
from asmr_robot import Robot

robot = Robot()
r = robot.move("turn_left", 1.5)     # turn for 1.5 s, stop, wait until the robot is still
if not r:
    print(r.code, r.reason)
```

The intended loop is **detect → `move()` → detect again**. `move()` always stops by itself, so a normal program never needs `stop()`.

> **Status (2026-12-17)**
>
> | What | Status |
> |---|---|
> | Boot, walking, turning, stopping, safety stops, vision loop | tested in simulation, with the real server and policies |
> | `connect`, `align_zero`, `stand_up` (2 minutes, hanging in the harness), `kill` | measured on board |
> | `start_balance` and `move` on the floor | **not tested on the real robot yet** |
>
> Do the [first test](#first-test-on-the-real-robot) before using it in a demo.

## How it works

Everything runs on the Radxa, in two separate programs:

```
your vision program ──(asmr_robot)──> robot server ──> 12 motor drivers, IMU
```

The **robot server** owns the motors and runs the walking policy at 50 Hz. Your program only sends it calls. If your program ends, crashes or is stopped with Ctrl-C, the robot stops walking and **stays standing**. A new program can continue right away.

## Try it without a robot

Works on any computer with Python 3.9 or newer. Nothing to install.

```bash
cd RobotAPI
python3 examples/detect_and_move.py --sim
```

In your own program, use `Robot(sim=True)`. The calls, rules and waiting times are the same, but the motion is made up. `Robot(sim=True, sim_speedup=10)` runs 10 times faster. `Robot(sim=True, sim_fail_on_move=3)` makes the third move fail, so you can test your error handling.

## Walking simulation

`sim/walk_sim.py` is a MuJoCo robot that really walks, falls and drifts. It runs the same server, policies and safety stops as the real robot, so you can develop the complete demo with it. It needs Linux; on Windows use WSL (Ubuntu). It runs in real time.

**Terminal 1**, in the main folder of the `firefighter-robot` repository:

```bash
uv sync --extra sim --extra dev
uv run --extra sim --extra dev python RobotAPI/sim/walk_sim.py
```

Add `--view` to see the robot in a window. Wait for the line `walking robot ready`.

**Terminal 2**, also in the main folder:

```bash
cd RobotAPI
python3 -m asmr_robot boot
python3 examples/detect_and_move.py --walk-sim
```

In `boot`, press Enter at every step. The simulated harness does the work of the people: it holds the legs, lowers the robot and lets it go. After a fall or `kill()` it lifts the robot again within 2 s, and you continue at `stand_up`.

Your program connects with the normal `Robot()`, exactly as on the Radxa. `sim/fake_camera.py` replaces the detector: it gives the direction and distance of a target you place, with adjustable noise and field of view.

```python
import sys
sys.path.insert(0, "sim")                        # when started in the RobotAPI folder
from fake_camera import FakeCamera

camera = FakeCamera(forward=1.5, left=0.5, fov_deg=80, noise_deg=2, noise_m=0.05)
seen = camera.look()                             # (angle in deg, + = left; distance in m), or None if outside the view
```

**What it does not show:** the simulated motors and floor are ideal, the joint zeros are exact and nothing breaks. The real robot turns less regularly, especially to the left (see [below](#a-complete-vision-loop)). A program that works in the simulation is ready for a test on the real robot, not proven on it.

## Setup on the Radxa (once)

You need access to the Radxa from your laptop. Connect the laptop to the same Wi-Fi as the robot. The address is `rock-3c.local` and the user is `radxa`. Ask the robot owner for the password.

1. **Add the zero values.** Get `zero.json` from the robot owner and put it at `RobotAPI/config/zero.json` on your laptop. It is not in Git.

   > ⚠ Do not create it from `legs/calibration.json` in the team repository. The left ankle (2026-12-15) and the right ankle (2026-12-17) were repaired and calibrated again, and that file does not have the new values yet. Using it makes the ankle angles wrong, the left one badly.

2. **Copy the folder to the Radxa.** On the laptop, go to the folder that contains `RobotAPI` and run:

   ```bash
   scp -r RobotAPI radxa@rock-3c.local:~/
   ```

3. **Log in to the Radxa** and let Python find the library from any folder:

   ```bash
   ssh radxa@rock-3c.local
   echo 'export PYTHONPATH="$HOME/RobotAPI:$PYTHONPATH"' >> ~/.bashrc
   source ~/.bashrc
   ```

4. **Check the installation.** This does not move any motor. The last line must be `ALL OK`.

   ```bash
   cd ~/RobotAPI
   /usr/bin/python3 server/runtime/walk_policy.py
   ls config/zero.json
   ```

The server uses the system Python (`/usr/bin/python3`) with `numpy`, `onnxruntime`, `PyYAML` and `smbus2`, which are already installed for user `radxa`. **Install your vision packages in a virtual environment.** `pip install --user` can change the versions the server uses and stop it from starting. `asmr_robot` can still be imported inside a virtual environment. `python3 -m venv` does not work on the Radxa; use `uv`, which is already installed.

```bash
uv venv --python /usr/bin/python3 ~/vision_env
source ~/vision_env/bin/activate
uv pip install <your vision packages>
```

**After a joint was repaired or its motor was moved,** calibrate that joint again, install the new `zero.json` and restart the server. If you have a calibration file with the new values, `python3 tools/import_zero.py <calibration file>` creates it.

## Start the robot

> ⚠ Always use the harness, and have one person ready at the emergency stop.

**1. Start the server:**

```bash
cd ~/RobotAPI
bash server/start_server.sh
```

MotorTestGUI and the server cannot use the robot at the same time. Disconnect the GUI first.

**2. Boot the robot:**

```bash
python3 -m asmr_robot boot
```

It explains each step, waits for Enter, and repeats a step that failed:

| Step | Robot | What happens |
|---|---|---|
| `connect` | Drivers on, legs straight, **not moving** | Checks all 12 drivers, encoders, IMU and battery (about 3 s) |
| `align_zero` | A person holds both legs straight and still | Finds the true joint angles |
| `stand_up` | Hanging in the harness | Motors on, moves to the standing pose in 4 s |
| `start_balance` | Both feet on the floor, body upright, harness loose but attached | Starts balancing |

After this the robot stands and accepts `move()`. Start your vision program.

**3. When you are done:** hold the robot, then

```bash
python3 -m asmr_robot kill
bash server/stop_server.sh
```

## A complete vision loop

```python
import sys
from asmr_robot import Robot

robot = Robot()
if robot.state().state != "balancing":
    sys.exit("boot the robot first: python3 -m asmr_robot boot")

while True:
    target = detect()                        # your code; the robot is standing still here
    if target is None or target.reached:
        break
    action, seconds = plan(target)           # your code, for example ("turn_left", 1.2)
    r = robot.move(action, seconds)          # returns when the robot stands still again
    if not r:
        print("move failed:", r.code, r.reason)
        break
```

[examples/detect_and_move.py](examples/detect_and_move.py) is a runnable version.

**Duration is not distance or angle.** The robot moves for the time you give, but how far it gets varies. In real tests, turning at 0.3 rad/s for 5 s should give 86°, and gave between 53° and 106° depending on the policy. It can also rotate a little while stopping. So:

- Move in short steps (1 to 3 s), then look again.
- The first half second of walking forward hardly moves the robot. In the simulation at 0.2 m/s, it walked 0.11 m in 1 s, 0.31 m in 2 s and 0.48 m in 3 s. It also turned by up to 10° on the way.
- **A short left turn may barely turn, or turn the wrong way.** With the current policy (8c) on the real robot at 0.3 rad/s, a left turn of 1.2 s ended 10° to the right, and one of 5 s ended 53° to the left. Never assume that the robot turned; check every time.
- Use `r.yaw_deg` for the angle that was really turned. It is measured by the IMU and includes the stop.
- There is no distance measurement for walking forward. Measure it with the camera.

## API reference

Every call waits until it is finished and returns a [`Result`](#result).

### `robot.move(action, duration, speed=None)`

Moves, stops, waits until the robot is still (up to 5 s more), and returns. Only possible in state `balancing`.

| `action` | Motion | Default speed | Allowed speed |
|---|---|---|---|
| `"forward"` | Walk forward | 0.2 m/s | 0.15 to 0.3 m/s |
| `"turn_left"` | Turn left in place | 0.3 rad/s | 0.2 to 0.6 rad/s |
| `"turn_right"` | Turn right in place | 0.3 rad/s | 0.2 to 0.6 rad/s |

- `duration`: seconds, decimals are fine. `forward`: 1 to 10. Turns: 0.3 to 10. The lowest values are also in `asmr_robot.MIN_DURATION[action]`.
- `forward` has these lower limits because slower or shorter commands do not move the robot: below about 0.15 m/s the walking policy just stands.
- `speed`: optional and always positive. The action decides the direction.
- A wrong action, duration or speed raises `ValueError`. Values are never changed silently.

```python
robot.move("forward", 2.5)
robot.move("turn_right", 1.0, speed=0.5)
```

Extra values in the result:

| Value | Meaning |
|---|---|
| `r.yaw_deg` | Measured heading change in degrees, + = left, stop included |
| `r.elapsed_s` | How long the motion command was active |
| `r.settled` | `False` if the robot was still moving 5 s after the stop |
| `r.max_tilt_deg` | Largest body tilt during the motion |

### `robot.state()`

Reads the state and changes nothing. Values: `r.state`, `r.battery_v`, `r.tilt_deg`, `r.yaw_deg` (heading since the server connected; drifts slowly), `r.aligned`, `r.problems` (list of texts), `r.last_stop` (why the motors last went off), `r.motors_on_s`, `r.loop_period_ms` (should stay near 20).

### `robot.stop()`

Ends a running `move()` early and stands still. The motors stay on. Since `move()` blocks, this only makes sense from another thread or terminal. The interrupted `move()` returns the code `STOPPED`.

### `robot.kill()`

**Switches all motors off immediately.** The robot collapses into the harness. Works at any time and from any terminal:

```bash
python3 -m asmr_robot kill
```

`kill()` does not replace the emergency stop. It cannot work if the server, the Radxa or a CAN cable fails.

After `kill()`, continue with `stand_up()`. A new `align_zero()` is only needed if the drivers lost power.

### Boot calls

`python3 -m asmr_robot boot` uses these. Call them yourself only if you write your own start program.

| Call | Needs state | Notes |
|---|---|---|
| `robot.connect()` | any | Fails if a single driver is missing and names it. Safe to repeat, also while the robot stands |
| `robot.align_zero()` | `connected`, `aligned` | See below |
| `robot.stand_up()` | `aligned` | The robot must hang in the harness |
| `robot.start_balance()` | `standing` | Refused if the body leans more than 15° |
| `robot.clear_errors()` | motors off | Clears latched driver errors. Find the cause first, then call `connect()` again |
| `robot.disconnect()` | motors off | Releases the CAN adapters for MotorTestGUI. `align_zero()` is needed again afterwards |

**About `align_zero()`.** After power-on a driver knows its position only within one motor turn, which is 24° at the joint. With the legs held straight, the server can tell which turn is right.

- Call it after every power-on of the drivers. `stand_up()` is refused until it is done.
- Joints must be within 10° of straight. At 12° the result becomes ambiguous, so the limit is a little lower.
- ⚠ **It cannot detect every mistake.** A joint that is really 20° off reads as 4° off and is accepted. Only some bent knees are recognised. Look at the legs: they must be straight.
- It does not replace the calibration of a joint. If a joint was repaired or its motor was moved, calibrate it again and replace `config/zero.json`.

### Result

| Field | Meaning |
|---|---|
| `bool(r)`, `r.ok` | `True` if the call succeeded |
| `r.code` | `"OK"` or a code from the table below |
| `r.reason` | Explanation for people |
| `r.state` | Robot state after the call |
| `r.data` | Extra values as a dictionary. Also available directly, for example `r.yaw_deg` |

### States

```
offline ─connect→ connected ─align_zero→ aligned ─stand_up→ rising → standing ─start_balance→ balancing ⇄ moving
```

`kill()` or a safety stop leads back to `aligned`. If a driver lost power, the state becomes `connected`.

### Result codes

| Code | Meaning | What to do |
|---|---|---|
| `SERVER_UNREACHABLE` | The server is not running | `bash server/start_server.sh` |
| `SETUP` | Package, policy or `config/zero.json` missing | See `r.reason` |
| `CAN_FAILED` | CAN adapter missing or in use | Check USB; disconnect MotorTestGUI |
| `DRIVER_MISSING` | One or more drivers do not answer | Check the power and CAN cable of the named joint |
| `DRIVER_ERROR` | A driver reports an error | Find the cause, `clear_errors()`, `connect()` |
| `ENCODER_MISSING` | A driver sends no joint angle | Check the named joint |
| `IMU_FAILED` | No IMU data | Check the IMU cable; keep the robot still and repeat |
| `LOW_BATTERY` | Battery below 21.5 V | Charge it |
| `MOTORS_ON` | Motors were already on at `connect()` | Hold the robot, `kill()`, `connect()` |
| `NOT_ALIGNED` | `align_zero()` is missing | Hold the legs straight, `align_zero()` |
| `ALIGN_RANGE` | A joint is too far from straight | Straighten the named joint and repeat |
| `JOINTS_MOVING` | The legs moved during `align_zero()` | Hold them still and repeat |
| `NOT_UPRIGHT` | The body leans too much to start balancing | Hold it upright and repeat |
| `WRONG_STATE` | The call is not possible in this state | See `r.reason` |
| `BUSY` | Another call is still running | Wait; use one vision program at a time |
| `STOPPED` | `stop()` ended the move | Robot stands; continue |
| `KILLED` | `kill()` was called | Motors are off |
| `SAFETY_STOP` | **The robot switched its own motors off** | See below |
| `KILL_UNCONFIRMED` | A motor may still be on | **Use the emergency stop** |
| `TIMEOUT`, `INTERNAL`, `BAD_REQUEST` | Unexpected | Read `logs/server.log` |

## Safety

The server switches all motors off by itself, and the robot falls into the harness, when:

- the body tilts more than 30°
- a joint is more than 30° away from its target for 0.5 s
- a driver reports an error or stops answering
- IMU data or encoder data is missing
- the battery falls below 21.5 V
- the 50 Hz control loop is repeatedly late

`move()` then returns `SAFETY_STOP` with the cause in `r.reason`. Put the robot back in the harness and start again at `stand_up()`. For a driver error, start at `clear_errors()` and `connect()`.

What stays your responsibility:

- **If the Radxa loses power or the server process is killed with `kill -9`, the motors can stay on and hold their last position.** Only the emergency stop helps then.
- **`stop_server.sh` switches the motors off.** Hold the robot first.
- **Leave computing time for the server.** It shares four CPU cores and 1.9 GB of memory with your program. Start heavy programs with lower priority and on three cores:

  ```bash
  nice -n 10 taskset -c 0-2 python3 my_vision.py
  ```

- **Every 30 minutes of standing, `kill()` and stand up again.** The server keeps its log in memory while the motors are on. `robot.state().problems` reminds you.

## Command line

```bash
python3 -m asmr_robot state
python3 -m asmr_robot move forward 2
python3 -m asmr_robot move turn_left 1.5 0.4
python3 -m asmr_robot stop
python3 -m asmr_robot kill
```

All calls in this document are available under the same name.

## First test on the real robot

Do these in order, with the harness and a person at the emergency stop. Go on only if the step worked.

1. `connect` with all drivers on. Then switch one driver off: `connect` must fail and name it.
2. `align_zero`, then compare the printed angles with the legs.
3. `stand_up` hanging in the harness, and leave it for two minutes. There must be no `SAFETY_STOP`, and `loop_period_ms` in `state` must stay near 20. Then `kill`: all motors must go limp at once. (Done once on 2026-12-17, without a problem.) If the motors go off by themselves, do not continue on the floor; send `logs/server.log` to the robot owner.
4. `stand_up` and `start_balance` on the floor. Let it stand for one minute.
5. `move forward 1`, `move turn_left 1`, `move turn_right 1`.
6. Start `move forward 5` and press Ctrl-C. The robot must stop and stay standing.
7. Run your vision program without moving the robot, and check that `loop_period_ms` in `state` stays near 20.

## Files

| Path | Content |
|---|---|
| `asmr_robot/` | The library for vision programs (standard library only) |
| `server/` | Robot server. `server/runtime/` holds unchanged copies from `MotorTestGUI/radxa`; do not edit them there |
| `config/robot.json` | Robot settings, such as limits and which policies are used |
| `config/zero.json` | Zero values of this robot (not in Git) |
| `examples/` | Example vision loop |
| `tools/` | `import_zero.py`, `sync_runtime.py` (update `server/runtime`) |
| `sim/` | Walking simulation and its camera |
| `tests/` | `test_sim.py` runs anywhere; `test_walk_sim.py` uses the walking simulation (about 8 minutes) |
| `logs/` | `server.log`, and one recording per run (`api_*.npz`, last 20 kept) |

**Policies.** Walking uses `real_clamp12_viblift`, standing and turning use `real_clamp12_stopturn8c`. To change the turning policy, set `turn_policy` in `config/robot.json` to `real_clamp12_stopturn6` or `real_clamp12_stopturn8b` and restart the server.

**Only in the `SOBANG_MotorTest` repository**, where `server/runtime/` is developed: `tools/sync_runtime.py` and `tests/test_server_virtual.py`.
