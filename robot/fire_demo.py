#!/usr/bin/env python3
"""Firefighting demo using RobotAPI (blocking detect -> move -> detect -> spray loop).

Designed for the Sobang-I F3 robot (fixed camera + straight nozzle + water trolley pump)
working with the separate RobotAPI server on the ROCK 3C.

Examples:
    # 1. Laptop / macOS test without hardware (simulated robot & synthetic fire target):
    python3 robot/fire_demo.py --sim --sim-speedup 10

    # 2. Laptop test with a recorded video or image folder + simulated robot:
    python3 robot/fire_demo.py --sim --source video:path/to/clip.mp4 --no-pump

    # 3. Linux/WSL MuJoCo walking simulation (with RobotAPI/sim/walk_sim.py running & booted):
    python3 robot/fire_demo.py --walk-sim --no-pump

    # 4. Real robot on ROCK 3C — vision dry-run (checks loop_period_ms without moving):
    nice -n 10 taskset -c 0-2 python3 robot/fire_demo.py --dry-run

    # 5. Real robot on ROCK 3C — walking & aiming only (first tests in harness, no water):
    nice -n 10 taskset -c 0-2 python3 robot/fire_demo.py --no-pump

    # 6. Real robot on ROCK 3C — full demo (boot first: python3 -m asmr_robot boot):
    nice -n 10 taskset -c 0-2 python3 robot/fire_demo.py
"""
import argparse
import json
import math
import statistics
import sys
import time
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "RobotAPI"))
sys.path.insert(0, str(ROOT / "robot"))
sys.path.insert(0, str(ROOT / "aim"))

from asmr_robot import ACTIONS, MIN_DURATION, Robot  # noqa: E402
from geometry import CONCEPTS, Intrinsics, intrinsics_from_fov, localise  # noqa: E402
from pump import open_pump  # noqa: E402
from robot_config import CONF  # noqa: E402


@dataclass
class TargetObservation:
    """Confirmed fire observation in the robot frame while standing still."""
    angle_deg: float      # + = left, - = right
    distance_m: float     # horizontal distance on the floor
    confidence: float     # median detector confidence
    hits: int             # frames with a valid detection
    frames: int           # total frames observed


@dataclass
class PlannerConfig:
    standoff_m: float = 1.95        # m; spray range for F3 straight nozzle
    dist_tol_m: float = 0.25        # m; spray if distance <= standoff_m + dist_tol_m
    angle_tol_deg: float = 10.0     # deg; aligned when |angle_deg| <= angle_tol_deg
    turn_speed: float = 0.3         # rad/s (RobotAPI default)
    walk_speed: float = 0.2         # m/s (RobotAPI default)
    max_turn_s: float = 3.0         # s; keep turns short, then re-detect
    max_walk_s: float = 2.5         # s; re-check heading often (walking can drift)
    walk_lag_s: float = 0.5         # s; first ~0.5 s of forward walk barely translates
    search_action: str = "turn_right"  # right turns are more consistent on the real robot
    search_step_s: float = 2.0      # s per search turn (~34 deg at 0.3 rad/s)
    spray_s: float = 3.0            # s per spray burst (< pump max_spray_s = 4.0 s)
    verify_s: float = 3.0           # s to wait after spraying before re-checking
    max_sprays: int = 3


def build_camera_geometry():
    """Load F3 camera geometry and calibrated intrinsics from robot/config.toml."""
    concept = CONF["robot"]["concept"]
    cam = CONF["camera"]
    cfg = dict(CONCEPTS[concept], cameras={k: dict(v) for k, v in CONCEPTS[concept]["cameras"].items()})
    if "rgb" in cfg["cameras"]:
        cal_rel = cam.get("calib", "vision/camera_b0201.json")
        cal_path = ROOT / cal_rel if cal_rel else None
        c = json.loads(cal_path.read_text()) if cal_path and cal_path.exists() else {}
        if (c.get("width"), c.get("height")) == (cam["width"], cam["height"]):
            cfg["cameras"]["rgb"]["K"] = Intrinsics(c["fx"], c["fy"], c["cx"], c["cy"], c["width"], c["height"])
        else:
            cfg["cameras"]["rgb"]["K"] = intrinsics_from_fov(cam["width"], cam["height"], cam["hfov_deg"])
        if "pitch_deg" in cam:
            cfg["cameras"]["rgb"]["pitch"] = math.radians(float(cam["pitch_deg"]))
    return cfg


def default_planner_config():
    """Build PlannerConfig seeded from F3 defaults and robot/config.toml overrides."""
    concept = CONF["robot"]["concept"]
    f3 = CONCEPTS[concept].get("controller", {})
    overrides = CONF.get("aim", {}).get("controller", {})
    merged = {**f3, **overrides}
    return PlannerConfig(
        standoff_m=float(merged.get("standoff", 1.95)),
        angle_tol_deg=math.degrees(float(merged.get("spray_heading_tol", math.radians(10.0)))),
        spray_s=min(float(merged.get("max_spray", 3.0)), float(CONF["pump"]["max_spray_s"]) - 0.5),
        verify_s=float(merged.get("verify_time", 3.0)),
    )


def plan_step(obs, cfg: PlannerConfig, left_turn_boost_s: float = 0.0):
    """Decide the next single action from a static observation.

    Returns (action, duration_s, speed) where action is one of:
      - "turn_left", "turn_right", "forward" (valid RobotAPI move arguments)
      - "spray" (aligned and within standoff range; speed is None)
    """
    if obs is None:
        dur = max(MIN_DURATION[cfg.search_action], min(cfg.max_turn_s, cfg.search_step_s))
        return cfg.search_action, round(dur, 2), cfg.turn_speed

    if abs(obs.angle_deg) > cfg.angle_tol_deg:
        action = "turn_left" if obs.angle_deg > 0 else "turn_right"
        raw_s = math.radians(abs(obs.angle_deg)) / cfg.turn_speed
        if action == "turn_left":
            raw_s += left_turn_boost_s
        dur = max(MIN_DURATION[action], min(cfg.max_turn_s, raw_s))
        return action, round(dur, 2), cfg.turn_speed

    if obs.distance_m > cfg.standoff_m + cfg.dist_tol_m:
        needed_m = obs.distance_m - cfg.standoff_m
        raw_s = cfg.walk_lag_s + needed_m / cfg.walk_speed
        dur = max(MIN_DURATION["forward"], min(cfg.max_walk_s, raw_s))
        return "forward", round(dur, 2), cfg.walk_speed

    return "spray", cfg.spray_s, None


class SimFireTarget:
    """Synthetic fire target for --sim mode (no camera needed)."""

    def __init__(self, angle_deg: float = -45.0, distance_m: float = 2.8, fov_deg: float = 70.0, sprays_to_extinguish: int = 1):
        self.angle_deg = float(angle_deg)
        self.distance_m = float(distance_m)
        self.fov_deg = float(fov_deg)
        self.sprays_left = int(sprays_to_extinguish)

    def observe(self):
        if self.sprays_left <= 0:
            return None
        if abs(self.angle_deg) > self.fov_deg / 2:
            return None
        return TargetObservation(
            angle_deg=self.angle_deg,
            distance_m=self.distance_m,
            confidence=0.85,
            hits=3,
            frames=5,
        )

    def on_move(self, action: str, result):
        self.angle_deg -= float(getattr(result, "yaw_deg", 0.0))
        # Wrap to [-180, 180]
        self.angle_deg = (self.angle_deg + 180.0) % 360.0 - 180.0
        if action == "forward":
            eff_s = max(0.0, float(getattr(result, "elapsed_s", 0.0)) - 0.3)
            dx = ACTIONS["forward"][0] * eff_s
            rad = math.radians(self.angle_deg)
            fx = self.distance_m * math.cos(rad) - dx
            fy = self.distance_m * math.sin(rad)
            self.distance_m = max(0.2, math.hypot(fx, fy))
            self.angle_deg = math.degrees(math.atan2(fy, fx))

    def on_spray(self):
        if self.sprays_left > 0 and abs(self.angle_deg) <= 15.0:
            self.sprays_left -= 1

    def close(self):
        pass


class WalkSimObserver:
    """Wraps RobotAPI/sim/fake_camera.py for --walk-sim mode."""

    def __init__(self, forward: float = 2.6, left: float = 0.8, fov_deg: float = 75.0):
        sys.path.insert(0, str(ROOT / "RobotAPI" / "sim"))
        from fake_camera import FakeCamera
        self.cam = FakeCamera(forward=forward, left=left, fov_deg=fov_deg)
        self.extinguished = False

    def observe(self):
        if self.extinguished:
            return None
        seen = self.cam.look()
        if seen is None:
            return None
        angle_deg, distance_m = seen
        return TargetObservation(angle_deg=angle_deg, distance_m=distance_m, confidence=0.9, hits=3, frames=5)

    def on_move(self, action, result):
        pass

    def on_spray(self):
        self.extinguished = True

    def close(self):
        pass


class CameraFireObserver:
    """Reads frames from the camera (or video/folder), runs vision/detector.py, and projects to the floor."""

    def __init__(self, source: str = "real", observe_frames: int = 5, min_hits: int = 3, min_conf: float = 0.3):
        import camera_node as cn
        self.cfg = build_camera_geometry()
        self.detect = cn.load_detector(cn.detector_file(source=source))
        self.frames_iter, self.closer, _ = cn.open_source(source)
        self.observe_frames = int(observe_frames)
        self.min_hits = int(min_hits)
        self.min_conf = float(min_conf)

    def observe(self):
        xs, ys, confs = [], [], []
        for _ in range(self.observe_frames):
            t, rgb = next(self.frames_iter)
            dets = [d for d in self.detect(rgb, t) if d.confidence >= self.min_conf]
            if not dets:
                continue
            best = max(dets, key=lambda d: d.confidence)
            pos = localise(self.cfg, best, pan=0.0, tilt=0.0)
            if pos is None or pos[0] <= 0.1:
                continue
            xs.append(float(pos[0]))
            ys.append(float(pos[1]))
            confs.append(float(best.confidence))
        if len(xs) < self.min_hits:
            return None
        x_med = statistics.median(xs)
        y_med = statistics.median(ys)
        return TargetObservation(
            angle_deg=math.degrees(math.atan2(y_med, x_med)),
            distance_m=math.hypot(x_med, y_med),
            confidence=statistics.median(confs),
            hits=len(xs),
            frames=self.observe_frames,
        )

    def on_move(self, action, result):
        pass

    def on_spray(self):
        pass

    def close(self):
        if self.closer is not None:
            self.closer.close()


def spray_burst(pump, duration_s: float, speedup: float = 1.0):
    """Run the water pump for duration_s while feeding the keepalive watchdog."""
    real_s = max(0.05, duration_s / max(1.0, speedup))
    end = time.monotonic() + real_s
    try:
        while time.monotonic() < end:
            pump.set(True)
            time.sleep(0.05)
    finally:
        pump.set(False)


def run_demo(robot, observer, cfg: PlannerConfig, *, pump=None, dry_run: bool = False,
             max_steps: int = 30, max_search_steps: int = 12, speedup: float = 1.0, log=print):
    """Run the blocking detect -> move -> detect -> spray mission loop.

    Returns a short status string: "extinguished", "reached_no_pump", "dry_run",
    "no_fire_found", "max_steps", or "robot_error:<code>".
    """
    st = robot.state()
    if not dry_run and st.state != "balancing":
        log(f"Robot is not ready (state={st.state}, reason={st.reason}). Run: python3 -m asmr_robot boot")
        return f"robot_error:{st.code if not st else st.state}"
    log(f"Connected: state={st.state} battery={getattr(st, 'battery_v', '?')}V "
        f"loop_period_ms={getattr(st, 'loop_period_ms', '?')}")

    search_steps = 0
    sprays_done = 0
    left_turn_boost_s = 0.0
    left_stalls = 0

    for step in range(1, max_steps + 1):
        obs = observer.observe()
        if obs is None:
            log(f"[step {step}] No fire confirmed.")
        else:
            log(f"[step {step}] Fire: angle={obs.angle_deg:+.1f} deg, dist={obs.distance_m:.2f} m "
                f"(conf={obs.confidence:.2f}, hits={obs.hits}/{obs.frames})")

        action, duration_s, speed = plan_step(obs, cfg, left_turn_boost_s=left_turn_boost_s)

        if obs is None:
            search_steps += 1
            if search_steps > max_search_steps:
                log("Completed search sweep without finding a fire.")
                return "no_fire_found"
        else:
            search_steps = 0

        if dry_run:
            st_now = robot.state()
            log(f"[dry-run] Would execute: {action} {duration_s:.2f}s (speed={speed}) | "
                f"server loop_period_ms={getattr(st_now, 'loop_period_ms', '?')}")
            if step >= 5:
                return "dry_run"
            time.sleep(0.2 / max(1.0, speedup))
            continue

        if action == "spray":
            if pump is None:
                log("Fire aligned and within spray range (pump disabled). Stopping cleanly.")
                return "reached_no_pump"
            sprays_done += 1
            log(f"[step {step}] Spraying burst {sprays_done}/{cfg.max_sprays} for {duration_s:.1f} s...")
            spray_burst(pump, duration_s, speedup=speedup)
            observer.on_spray()
            log(f"[step {step}] Waiting {cfg.verify_s:.1f} s to verify...")
            time.sleep(cfg.verify_s / max(1.0, speedup))
            after = observer.observe()
            if after is None:
                log("Fire extinguished!")
                return "extinguished"
            log(f"[step {step}] Fire still visible (angle={after.angle_deg:+.1f} deg, dist={after.distance_m:.2f} m).")
            if sprays_done >= cfg.max_sprays:
                log("Reached maximum spray bursts; stopping.")
                return "max_sprays"
            continue

        log(f"[step {step}] Move: {action} {duration_s:.2f} s @ {speed:.2f}")
        r = robot.move(action, duration_s, speed=speed)
        if not r:
            log(f"Move failed: {r.code}: {r.reason} (state={r.state})")
            return f"robot_error:{r.code}"

        yaw_deg = float(getattr(r, "yaw_deg", 0.0))
        log(f"          Done: elapsed={getattr(r, 'elapsed_s', 0.0):.2f}s "
            f"yaw={yaw_deg:+.1f}deg max_tilt={getattr(r, 'max_tilt_deg', 0.0):.1f}deg "
            f"settled={getattr(r, 'settled', True)}")

        # Guard against real-robot short left-turn under-rotation (RobotAPI README)
        if action == "turn_left":
            if yaw_deg <= 1.0:
                left_stalls += 1
                left_turn_boost_s = min(1.5, left_turn_boost_s + 0.5)
                log(f"          Note: left turn yielded {yaw_deg:+.1f} deg (stall #{left_stalls}); "
                    f"adding +{left_turn_boost_s:.1f} s boost on next left turn.")
            else:
                left_stalls = 0
                left_turn_boost_s = 0.0

        observer.on_move(action, r)

    log(f"Reached max_steps ({max_steps}) without completing mission.")
    return "max_steps"


def parse_args(argv=None):
    base = default_planner_config()
    ap = argparse.ArgumentParser(description="SOBANG firefighting demo using RobotAPI.")
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--sim", action="store_true", help="Use Robot(sim=True) with no hardware or server.")
    mode.add_argument("--walk-sim", action="store_true", help="Use real Robot() connected to RobotAPI/sim/walk_sim.py + FakeCamera.")
    ap.add_argument("--sim-speedup", type=float, default=1.0, help="Speedup factor for --sim (default: 1.0).")
    ap.add_argument("--fire-angle", type=float, default=-45.0, help="Initial simulated fire angle in deg (+ left, --sim and --walk-sim).")
    ap.add_argument("--fire-dist", type=float, default=2.8, help="Initial simulated fire distance in m (--sim and --walk-sim).")
    ap.add_argument("--source", default="", help="Camera source: 'real', 'video:PATH', 'folder:PATH' (default: real on robot, synthetic in --sim).")
    ap.add_argument("--dry-run", action="store_true", help="Detect and print planned moves without moving or spraying.")
    ap.add_argument("--no-pump", action="store_true", help="Disable water pump (stop when aligned in spray range).")
    ap.add_argument("--standoff", type=float, default=base.standoff_m, help=f"Spray standoff distance in m (default: {base.standoff_m}).")
    ap.add_argument("--angle-tol", type=float, default=base.angle_tol_deg, help=f"Heading alignment tolerance in deg (default: {base.angle_tol_deg:.1f}).")
    ap.add_argument("--spray-s", type=float, default=base.spray_s, help=f"Spray burst duration in s (default: {base.spray_s}).")
    ap.add_argument("--max-steps", type=int, default=30, help="Maximum detect/move iterations (default: 30).")
    return ap.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    cfg = default_planner_config()
    cfg.standoff_m = args.standoff
    cfg.angle_tol_deg = args.angle_tol
    cfg.spray_s = args.spray_s

    speedup = args.sim_speedup if args.sim else 1.0
    robot = Robot(sim=args.sim, sim_speedup=speedup)
    if args.sim:
        for boot in (robot.connect, robot.align_zero, robot.stand_up, robot.start_balance):
            r = boot()
            if not r:
                sys.exit(f"sim boot failed: {r.code}: {r.reason}")

    if args.walk_sim:
        rad = math.radians(args.fire_angle)
        observer = WalkSimObserver(forward=args.fire_dist * math.cos(rad), left=args.fire_dist * math.sin(rad))
    elif args.sim and not args.source:
        observer = SimFireTarget(angle_deg=args.fire_angle, distance_m=args.fire_dist)
    else:
        observer = CameraFireObserver(source=args.source or "real")

    pump = None
    if not args.no_pump and not args.dry_run:
        pump = open_pump(mock=args.sim or args.walk_sim)

    try:
        status = run_demo(
            robot,
            observer,
            cfg,
            pump=pump,
            dry_run=args.dry_run,
            max_steps=args.max_steps,
            speedup=speedup,
        )
        print(f"Demo finished: {status}")
        return 0 if status in ("extinguished", "reached_no_pump", "dry_run") else 1
    except KeyboardInterrupt:
        print("\nInterrupted by user. Robot server will stop walking and stay standing.")
        return 130
    finally:
        if pump is not None:
            pump.close()
        observer.close()


if __name__ == "__main__":
    raise SystemExit(main())
