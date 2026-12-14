"""Run a configured ASMR walking policy on the 12 leg drives over CAN, or on fake drives.

    uv run python legs/run_policy.py --fake                 fake drives on the ASMR MuJoCo model, no hardware
    uv run python legs/run_policy.py                        the robot: CAN buses and IMU of robot/config.toml
    uv run python legs/run_policy.py --vx 0.2 --knee-max 1.4 --seconds 30
    uv run python legs/run_policy.py --udp                  velocity from aim/run.py on the walk port (robot/launch.py)

Sequence: the robot hangs from the gantry, legs straight down. The code zeroes the joints, ramps them to the
policy standing pose in 4 s and holds it. Lower the robot until it stands, then press Enter: the policy starts.
With --udp, the velocity comes from aim/run.py through actuators/walk_bridge.py: clipped, and 0 after 0.5 s without a message.
While the policy runs, the program sends a pose estimate to aim/run.py (pose port) and robot/launch.py (supervisor port):
yaw, roll and pitch from the IMU, x and y from the commanded vx along that yaw. With --fake, it also sends the true
MuJoCo torso pose to the sim_truth port (the fake camera of robot/launch.py --sim).
Ctrl+C, SIGTERM or any fault (drive error, lost drive, joint beyond its limits, torso tilt > 0.78 rad):
damping for 3 s, then the motors go idle.
"""
import argparse
import json
import math
import select
import signal
import socket
import sys
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

import policy_runtime
import robot as rb
from source.robot_models.robots import asmr2026_policy as policy_model
from robot_config import CONF, HOST, ROOT  # noqa: E402  robot/ is on sys.path after `import robot`

if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from policies import policy_select  # noqa: E402

POLICY_DIR = policy_select.folder(CONF["legs"].get("policy"))
PORTS = CONF["ports"]


def enter_pressed():
    return bool(select.select([sys.stdin], [], [], 0)[0]) and sys.stdin.readline() is not None


def check_policy(turn_policy_dir=None):
    """Check the configured ONNX file and observation/action shapes without opening CAN buses."""
    policies = [policy_runtime.RealWalkPolicy(POLICY_DIR)]
    if turn_policy_dir is not None:
        switching = policy_runtime.SwitchingWalkPolicy(POLICY_DIR, turn_policy_dir)
        policies = [switching.walk, switching.turn]
    for policy in policies:
        session = policy.session
        inputs, outputs = session.get_inputs(), session.get_outputs()
        if len(inputs) != 1:
            raise RuntimeError(f"expected one ONNX input, got {[x.name for x in inputs]}")
        if len(outputs) != 1:
            raise RuntimeError(f"expected one ONNX output, got {[x.name for x in outputs]}")
        if inputs[0].shape[-1] != policy.num_observations:
            raise RuntimeError(
                f"expected {policy.num_observations} policy observations, got {inputs[0].shape}"
            )
        policy.observation_buffer[0] = policy.observation(
            np.zeros(3, np.float32), np.zeros(3, np.float32),
            policy_runtime.projected_gravity(np.array([1.0, 0.0, 0.0, 0.0], np.float32)),
            policy.standing_pose, np.zeros(12, np.float32),
        )
        action = session.run(None, {inputs[0].name: policy.observation_buffer})[0]
        expected_action_shape = (1, len(policy.joint_names))
        if action.shape != expected_action_shape or not np.isfinite(action).all():
            raise RuntimeError(f"expected finite policy output with shape {expected_action_shape}, got {action.shape}")
        print(f"Policy check passed: {Path(policy.policy_dir) / 'policy.onnx'}")
        print(f"  input {inputs[0].name}: {policy.observation_buffer.shape}; "
              f"output {outputs[0].name}: {action.shape}")
        print(f"  policy joints: {len(policy.joint_names)}; simulation modules were not loaded")


def zyx(quat):
    """yaw (left +), pitch (nose down +), roll (left side up +) of a quaternion [w, x, y, z], as aim/run.py wants them."""
    r = Rotation.from_quat(quat, scalar_first=True).as_matrix()
    return math.atan2(r[1, 0], r[0, 0]), math.asin(-np.clip(r[2, 0], -1, 1)), math.atan2(r[2, 1], r[2, 2])


class PoseOut:
    """Pose estimate for aim/run.py: IMU yaw (0 at the policy start), roll and pitch; x and y from the commanded vx.

    Limit: odometry from the command, not from the legs. Add leg odometry when the drift matters on the floor."""

    def __init__(self, truth=None):
        self.tx, self.truth = socket.socket(socket.AF_INET, socket.SOCK_DGRAM), truth
        self.yaw0, self.xy, self.t = None, np.zeros(2), None

    def _send(self, msg, ports):
        for port in ports:
            try:
                self.tx.sendto(json.dumps(msg).encode(), (HOST, port))
            except OSError:
                pass

    def send(self, quat, vx):
        now = time.monotonic()
        yaw, pitch, roll = zyx(quat)
        self.yaw0 = yaw if self.yaw0 is None else self.yaw0
        yaw = math.remainder(yaw - self.yaw0, 2 * math.pi)
        if self.t is not None:
            self.xy += vx * (now - self.t) * np.array([math.cos(yaw), math.sin(yaw)])
        self.t = now
        r = lambda v: round(float(v), 4)
        self._send(dict(timestamp=now, x=r(self.xy[0]), y=r(self.xy[1]), yaw=r(yaw), roll=r(roll), pitch=r(pitch), vx=r(vx)),
                   (PORTS["pose"], PORTS["supervisor"]))
        if self.truth:
            pos, q, sim_t = self.truth()
            yaw, pitch, roll = zyx(q)
            self._send(dict(timestamp=now, truth=True, x=r(pos[0]), y=r(pos[1]), z=r(pos[2]), yaw=r(yaw), roll=r(roll), pitch=r(pitch),
                            sim_t=r(sim_t)),
                       (PORTS["sim_truth"], PORTS["supervisor"]))


def run(robot, read_imu, ready, seconds, cmd, log=print, pose_out=None, turn_policy_dir=None,
        sim=False, log_path=None):
    """Ramp to the policy's standing pose, hold until ready(), then run the policy.

    The real hardware runtime intentionally does not apply the Radxa target clamp.
    The fake robot applies policy.yaml's torque_clamp_nm once per policy step.
    """
    if turn_policy_dir is None:
        policy = policy_runtime.RealWalkPolicy(POLICY_DIR)
    else:
        policy = policy_runtime.SwitchingWalkPolicy(POLICY_DIR, turn_policy_dir)
    contract = policy.contract if hasattr(policy, "contract") else policy
    log(f"Walking policy: {POLICY_DIR.name} ({POLICY_DIR.relative_to(ROOT)})")
    if text := policy_select.mismatch(POLICY_DIR.name, "asmr2026"):
        log("WARNING: " + text)
    robot.enable()
    log("Ramp to the standing pose in 4 s. Then lower the robot until it stands, and press Enter.")
    if f := robot.move_to(rb.to_hardware_coordinates(policy.standing_pose), 4.0,
                          until=ready, rate=1.0 / policy.policy_dt):
        return "; ".join(f)

    policy.reset()
    log(f"Policy runs for {seconds:.0f} s. Ctrl+C stops it.")
    get_cmd = cmd if callable(cmd) else (lambda: cmd)
    period, body, late = policy.policy_dt, [], 0
    t_end, reason = time.monotonic() + seconds, "error"
    record = {key: [] for key in (
        "time", "command", "observation", "action", "target", "q", "qd", "quat", "gyro",
        "loop_ms", "mode",
    )}
    t_start = time.monotonic()
    try:
        for _ in rb.ticks(1.0 / period):
            t0 = time.monotonic()
            q, qd = robot.read()
            quat, gyro = read_imu()
            gravity = policy_runtime.projected_gravity(quat)
            tilt = policy_runtime.tilt_deg(gravity)
            if f := robot.faults(q) + ([f"torso tilt {tilt:.2f} deg"] if tilt > np.degrees(policy_model.TILT_LIMIT) else []):
                reason = "; ".join(f)
                break

            c = np.clip(np.asarray(get_cmd(), np.float32),
                        -policy_runtime.COMMAND_LIMITS, policy_runtime.COMMAND_LIMITS)
            q_policy, qd_policy = rb.to_asmr(q), rb.to_asmr(qd)
            target_policy = policy.step(c, gyro, gravity, q_policy, qd_policy)
            if sim and contract.torque_clamp_nm is not None:
                target_policy = policy_runtime.clamp_targets(
                    target_policy, q_policy, qd_policy, contract.joint_kp, contract.joint_kd,
                    contract.torque_clamp_nm,
                )
            robot.command(rb.to_hardware_coordinates(target_policy))
            if pose_out:
                pose_out.send(quat, float(c[0]))

            elapsed = time.monotonic() - t0
            body.append(elapsed)
            late = late + 1 if elapsed > period + 0.01 else 0
            record["time"].append(time.monotonic() - t_start)
            record["command"].append(c)
            record["observation"].append(policy.observation_buffer[0].copy())
            record["action"].append(policy.last_action.copy())
            record["target"].append(target_policy)
            record["q"].append(q_policy)
            record["qd"].append(qd_policy)
            record["quat"].append(quat)
            record["gyro"].append(gyro)
            record["loop_ms"].append(1000.0 * elapsed)
            record["mode"].append(1 if getattr(policy, "mode", "walk") == "turn" else 0)

            if not sim and late >= 5:
                reason = "5 policy cycles in a row more than 10 ms late"
                break
            if time.monotonic() > t_end:
                reason = "time"
                break
    finally:
        if body:
            b = np.array(body) * 1000
            log(f"Policy loop: {len(b)} ticks, time per tick mean {b.mean():.1f} ms, "
                f"max {b.max():.1f} ms, "
                f"{int((b > period * 1000).sum())} ticks longer than {period * 1000:.0f} ms")
        if log_path:
            np.savez(log_path, reason=reason, joints=policy.joint_names,
                     standing_pose=policy.standing_pose,
                     **{key: np.asarray(value) for key, value in record.items()})
    return reason


def _stop(*_):
    raise KeyboardInterrupt  # SIGTERM (robot/launch.py, systemd) stops like Ctrl+C: damping, then idle


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fake", action="store_true", help="fake drives on a MuJoCo biped")
    ap.add_argument("--check", action="store_true", help="check the configured network and shapes; do not open CAN")
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--vx", type=float, default=0.0, help="m/s, training range -0.5 to 0.5")
    ap.add_argument("--vy", type=float, default=0.0, help="m/s, training range -0.25 to 0.25")
    ap.add_argument("--yaw", type=float, default=0.0, help="rad/s, training range -1 to 1")
    ap.add_argument("--policy", metavar="NAME",
                    help="policy folder name in policies/ (default: [legs] policy in robot/config.toml)")
    ap.add_argument("--turn-policy", metavar="NAME",
                    help="second policy folder (default: [legs] turn_policy in robot/config.toml)")
    ap.add_argument("--imu", choices=("bmi088", "im10a"),
                    help="IMU driver (default: [imu] kind in robot/config.toml)")
    ap.add_argument("--log", metavar="PATH", help="save policy loop arrays to a .npz log")
    ap.add_argument("--knee-max", type=float, help="knee target limit (rad). F2 needs 1.4 (robot/config.toml [legs] knee_max).")
    ap.add_argument("--udp", action="store_true", help="velocity from aim/run.py on the walk port, not from --vx, --vy, --yaw")
    a = ap.parse_args()
    signal.signal(signal.SIGTERM, _stop)
    if a.policy:
        global POLICY_DIR
        POLICY_DIR = policy_select.folder(a.policy)
    turn_policy_name = a.turn_policy or CONF["legs"].get("turn_policy")
    turn_policy_dir = policy_select.folder(turn_policy_name) if turn_policy_name else None

    if a.check:
        check_policy(turn_policy_dir)
        return

    fake_torque_limit, fake_kp, fake_kd = rb.TORQUE_LIMIT, rb.KP, rb.KD
    if a.fake:
        contract = policy_runtime.RealWalkPolicy(POLICY_DIR)
        fake_torque_limit = float(max(contract.effort_limits))
        fake_kp, fake_kd = contract.joint_kp, contract.joint_kd
    buses, sim = rb.open_buses(a.fake, torque_limit=fake_torque_limit, kp=fake_kp, kd=fake_kd)
    robot = rb.Robot(buses, calib=None if sim else rb.CALIB)
    if missing := robot.missing():
        sys.exit("Drives not found: " + ", ".join(missing))
    imu_device = None
    if sim:
        robot.calibrate(robot.turns(), rb.ZERO_POSE)  # the fake starts exactly in ZERO_POSE, like a jig
        read_imu, ready = sim.imu, sim.ready
    else:
        imu_kind = a.imu or CONF["imu"].get("kind", "bmi088")
        if imu_kind == "bmi088":
            from bmi088 import Bmi088Imu
            imu_cfg = CONF["imu"]
            imu_device = Bmi088Imu(
                bus=int(imu_cfg.get("bus", 3)),
                axes=tuple(imu_cfg.get("axes", ("+x", "+y", "+z"))),
                rate_hz=float(imu_cfg.get("rate_hz", 400.0)),
                calibration_s=float(imu_cfg.get("calibration_s", 2.0)),
                kp=float(imu_cfg.get("kp", 2.0)),
                ki=float(imu_cfg.get("ki", 0.02)),
                accel_gate=float(imu_cfg.get("accel_gate", 0.3)),
            )
            imu_device.run_forever()
            if not imu_device.is_calibrated.wait(timeout=10.0):
                imu_device.stop()
                raise RuntimeError("BMI088 calibration did not complete")
            read_imu = lambda: (imu_device.quaternion.copy(),
                                np.deg2rad(imu_device.angular_velocity))
        elif imu_kind == "im10a":
            from imu import Im10a
            imu_device = Im10a()
            time.sleep(0.3)
            read_imu = imu_device.read
        else:
            raise ValueError(f"unknown IMU kind {imu_kind!r}")
        ready = enter_pressed
    read_imu()  # fails now, before a motor moves, when the IMU sends nothing
    if a.knee_max is not None:
        knees = [i for i, n in enumerate(rb.NAMES) if "knee" in n]
        robot.lo[knees] = np.maximum(robot.lo[knees], -a.knee_max)
        robot.hi[knees] = np.minimum(robot.hi[knees], a.knee_max)
    v = min(robot.vbus().values())
    print(f"Lowest bus voltage: {v:.1f} V" + ("  (low: charge the battery, the drives trip at 21.0 V)" if v < 22.0 else ""))
    robot.zero()
    print("Joint angles after zeroing (deg):", np.round(np.degrees(robot.read()[0]), 1))

    cmd, bridge = (a.vx, a.vy, a.yaw), None
    if a.udp:
        sys.path.append(str(Path(__file__).resolve().parents[1] / "actuators"))
        from walk_bridge import AimGamepad
        bridge = AimGamepad()
        bridge.start_udp()
        cmd = lambda: (bridge.commands["velocity_x"], 0.0, bridge.commands["velocity_yaw"])  # noqa: E731
        print(f"Walk command from UDP port {PORTS['walk_cmd']}")
    reason = "error"
    try:
        reason = run(robot, read_imu, ready, a.seconds, cmd,
                     pose_out=PoseOut(sim.truth if sim else None),
                     turn_policy_dir=turn_policy_dir, sim=bool(sim), log_path=a.log)
    except KeyboardInterrupt:
        reason = "Ctrl+C"
    except Exception as e:  # noqa: BLE001  stop the motors safely on any error, then report it
        reason = f"error: {e!r}"
    finally:
        print(f"Stop: {reason}. Damping for 3 s, then idle.")
        if sim:
            print(f"Fake robot: torso height {sim.height():.2f} m, lowest since the hoist let go {sim.min_height:.2f} m")
        if imu_device is not None and hasattr(imu_device, "stop"):
            imu_device.stop()
        robot.relax()
        if bridge:
            bridge.stop()
        for b in buses:
            b.close()
        if sim:
            sim.close()


if __name__ == "__main__":
    main()
