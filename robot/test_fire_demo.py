"""Tests for robot/fire_demo.py (RobotAPI blocking detect -> move -> spray loop)."""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "RobotAPI"))
sys.path.insert(0, str(ROOT / "robot"))

from asmr_robot import Robot  # noqa: E402
from asmr_robot.limits import check_move  # noqa: E402
import fire_demo as fd  # noqa: E402
from pump import open_pump  # noqa: E402


def _boot_sim(**kwargs):
    robot = Robot(sim=True, sim_speedup=200.0, **kwargs)
    for fn in (robot.connect, robot.align_zero, robot.stand_up, robot.start_balance):
        assert fn()
    return robot


def test_plan_step_valid_robotapi_commands():
    cfg = fd.default_planner_config()

    # No fire -> search turn
    action, dur, speed = fd.plan_step(None, cfg)
    assert action == cfg.search_action
    check_move(action, dur, speed)

    # Fire to the left -> turn_left (and boost applies)
    obs_left = fd.TargetObservation(angle_deg=25.0, distance_m=2.5, confidence=0.8, hits=3, frames=5)
    a1, d1, s1 = fd.plan_step(obs_left, cfg)
    a2, d2, s2 = fd.plan_step(obs_left, cfg, left_turn_boost_s=0.5)
    assert a1 == "turn_left" and a2 == "turn_left"
    assert d2 > d1
    check_move(a1, d1, s1)
    check_move(a2, d2, s2)

    # Fire aligned and far -> forward
    obs_far = fd.TargetObservation(angle_deg=2.0, distance_m=3.2, confidence=0.8, hits=3, frames=5)
    action, dur, speed = fd.plan_step(obs_far, cfg)
    assert action == "forward"
    check_move(action, dur, speed)

    # Fire aligned and in standoff range -> spray
    obs_ready = fd.TargetObservation(angle_deg=-3.0, distance_m=cfg.standoff_m, confidence=0.9, hits=4, frames=5)
    action, dur, speed = fd.plan_step(obs_ready, cfg)
    assert action == "spray"
    assert dur == cfg.spray_s
    assert speed is None


def test_run_demo_search_approach_and_extinguish():
    robot = _boot_sim()
    cfg = fd.default_planner_config()
    # Start outside the 70 deg FOV so the robot must search first, then approach and spray
    target = fd.SimFireTarget(angle_deg=-100.0, distance_m=2.8, fov_deg=70.0, sprays_to_extinguish=1)
    pump = open_pump(mock=True)
    try:
        status = fd.run_demo(robot, target, cfg, pump=pump, speedup=200.0, log=lambda *_: None)
    finally:
        pump.close()
    assert status == "extinguished"
    assert target.sprays_left == 0
    assert not pump.on


def test_run_demo_no_pump_stops_when_aligned():
    robot = _boot_sim()
    cfg = fd.default_planner_config()
    target = fd.SimFireTarget(angle_deg=35.0, distance_m=2.6)
    status = fd.run_demo(robot, target, cfg, pump=None, speedup=200.0, log=lambda *_: None)
    assert status == "reached_no_pump"


def test_run_demo_handles_safety_stop():
    robot = _boot_sim(sim_fail_on_move=2)
    cfg = fd.default_planner_config()
    target = fd.SimFireTarget(angle_deg=-45.0, distance_m=3.0)
    status = fd.run_demo(robot, target, cfg, pump=None, speedup=200.0, log=lambda *_: None)
    assert status == "robot_error:SAFETY_STOP"


def test_run_demo_refuses_unbooted_robot_unless_dry_run():
    robot = Robot(sim=True, sim_speedup=200.0)
    cfg = fd.default_planner_config()
    target = fd.SimFireTarget(angle_deg=0.0, distance_m=1.8)
    assert fd.run_demo(robot, target, cfg, dry_run=False, speedup=200.0, log=lambda *_: None).startswith("robot_error:")
    assert fd.run_demo(robot, target, cfg, dry_run=True, speedup=200.0, log=lambda *_: None) == "dry_run"
