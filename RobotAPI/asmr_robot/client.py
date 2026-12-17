"""Robot: the class the vision program uses. Standard library only, Python 3.9+."""
import json
import os
import socket

from .limits import check_move
from .result import Result

DEFAULT_ADDRESS = "/tmp/asmr_robot.sock"


class Robot:
    """Walking robot, controlled through the robot server that runs on the Radxa.

    Every call waits until it is finished and returns a Result (use it like a bool).
    The server keeps the robot standing on its own: if this program ends or crashes, the robot stops walking and stands.

    Robot()                real robot (the server must be running)
    Robot(sim=True)        no robot and no server: same calls, realistic durations, made-up motion
    """

    def __init__(self, address=None, sim=False, sim_speedup=1.0, sim_fail_on_move=None):
        self.address = address or os.environ.get("ASMR_ROBOT_ADDRESS") or DEFAULT_ADDRESS
        self._sim = None
        if sim:
            from .sim import SimRobot
            self._sim = SimRobot(speedup=sim_speedup, fail_on_move=sim_fail_on_move)

    # ------------------------------------------------------------ boot
    def connect(self):
        """Check all 12 motor drivers, their encoders, the IMU and the battery. Keep the robot still (about 3 s).

        Fails if a single driver is missing. Calling it again is safe, also while the robot stands."""
        return self._call("connect", timeout=40)

    def clear_errors(self):
        """Clear latched driver errors (motors must be off). Call connect() again afterwards."""
        return self._call("clear_errors", timeout=10)

    def align_zero(self):
        """Tell the robot that its legs are straight now (every joint within 10 degrees of 0, held by a person).

        Needed once after every power-on of the motor drivers. The motors must be off."""
        return self._call("align_zero", timeout=10)

    def stand_up(self):
        """Motors on; move to the standing pose in 4 s. The robot must hang in the harness."""
        return self._call("stand_up", timeout=40)

    def start_balance(self):
        """Start balancing. The feet must be on the floor and the harness loose. Afterwards the robot accepts move()."""
        return self._call("start_balance", timeout=20)

    # ------------------------------------------------------------ motion
    def move(self, action, duration, speed=None):
        """Walk for `duration` seconds, stop, wait until the robot is still, return.

        action    "forward", "turn_left" or "turn_right"
        duration  seconds (float), forward: 1 to 10, turns: 0.3 to 10
        speed     forward: m/s, 0.15 to 0.3 (default 0.2); turns: rad/s, 0.2 to 0.6 (default 0.3); always positive

        Result: yaw_deg (measured heading change, + = left), elapsed_s, settled, max_tilt_deg.
        Raises ValueError for a wrong argument."""
        duration, speed, _ = check_move(action, duration, speed)
        return self._call("move", timeout=duration + 20, action=action, duration=duration, speed=speed)

    def stop(self):
        """Cut the running move() short (from another thread or program) and stand still. The motors stay on.

        Not needed in a normal loop: move() always stops by itself."""
        return self._call("stop", timeout=15)

    def kill(self):
        """Motors off NOW, in any state. The robot collapses into the harness."""
        return self._call("kill", timeout=10)

    # ------------------------------------------------------------ other
    def state(self):
        """Current state without changing anything: r.state, r.battery_v, r.tilt_deg, r.yaw_deg, r.problems, ..."""
        return self._call("state", timeout=5)

    def disconnect(self):
        """Release the CAN adapters (motors must be off), so that MotorTestGUI can use them."""
        return self._call("disconnect", timeout=10)

    # ------------------------------------------------------------ transport: one connection per call
    def _call(self, cmd, timeout, **args):
        if self._sim is not None:
            return self._sim.call(cmd, **args)
        try:
            sock = self._open()
        except OSError as e:
            return Result(False, "SERVER_UNREACHABLE",
                          f"robot server does not answer at {self.address} ({type(e).__name__}). Start it: server/start_server.sh",
                          "offline")
        # Closing the socket during a move makes the server stop the robot: this also covers Ctrl-C and a crash.
        with sock:
            try:
                sock.settimeout(timeout)
                sock.sendall(json.dumps({"cmd": cmd, **args}).encode() + b"\n")
                buf = b""
                while not buf.endswith(b"\n"):
                    chunk = sock.recv(65536)
                    if not chunk:
                        return Result(False, "SERVER_UNREACHABLE", "the robot server closed the connection", "unknown")
                    buf += chunk
            except socket.timeout:
                return Result(False, "TIMEOUT", f"no answer to {cmd} within {timeout:g} s", "unknown")
            except OSError as e:
                return Result(False, "SERVER_UNREACHABLE", f"connection to the robot server lost: {type(e).__name__}", "unknown")
        return Result.from_dict(json.loads(buf))

    def _open(self):
        if self.address.startswith("tcp://"):
            host, port = self.address[6:].rsplit(":", 1)
            return socket.create_connection((host, int(port)), timeout=3)
        if not hasattr(socket, "AF_UNIX"):
            raise OSError("this computer has no Unix sockets; run on the Radxa or use Robot(sim=True)")
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            s.settimeout(3)
            s.connect(self.address)
        except OSError:
            s.close()
            raise
        return s
