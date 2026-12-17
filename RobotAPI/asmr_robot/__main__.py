"""Command line: python3 -m asmr_robot <command>

  boot                           guided start: connect, align, stand up, balance (asks before each step)
  state | connect | clear_errors | align_zero | stand_up | start_balance | stop | kill | disconnect
  move ACTION SECONDS [SPEED]    for example: move forward 2     move turn_left 1.5 0.4
"""
import sys

from .client import Robot

SIMPLE = ("state", "connect", "clear_errors", "align_zero", "stand_up", "start_balance", "stop", "kill", "disconnect")
BOOT = (
    ("connect", "Switch the motor drivers on, with the legs straight. Keep the robot still."),
    ("align_zero", "Hold both legs straight and still (every joint within 10 degrees of straight)."),
    ("stand_up", "The robot must hang in the harness. The motors switch on and move to the standing pose."),
    ("start_balance", "Lower the robot until both feet carry it, body upright, harness loose but attached."),
)


def show(name, r):
    print(f"{'OK  ' if r else 'FAIL'} {name}" + ("" if r else f"  [{r.code}] {r.reason}"))
    for k, v in r.data.items():
        print(f"       {k}: {v}")
    print(f"       state: {r.state}")
    return bool(r)


def boot(robot):
    r = robot.connect()
    if r.state == "balancing":
        print("The robot is already balancing.")
        return True
    if r.state == "standing":
        steps = BOOT[3:]
    elif r and r.state == "aligned":
        steps = BOOT[2:]
    else:
        steps = BOOT if not r else BOOT[1:]
    for name, text in steps:
        while True:
            print(f"\n[{name}] {text}")
            if input("Enter = go, q = quit: ").strip().lower() == "q":
                return False
            if show(name, getattr(robot, name)()):
                break
    print("\nReady: the robot accepts move().")
    return True


def main(argv):
    if not argv or argv[0] in ("-h", "--help"):
        print(__doc__)
        return 0
    robot, cmd = Robot(), argv[0]
    if cmd == "boot":
        return 0 if boot(robot) else 1
    if cmd in SIMPLE and len(argv) == 1:
        return 0 if show(cmd, getattr(robot, cmd)()) else 1
    if cmd == "move" and len(argv) in (3, 4):
        try:
            r = robot.move(argv[1], *(float(x) for x in argv[2:]))
        except ValueError as e:
            print(f"FAIL move  {e}")
            return 2
        return 0 if show("move", r) else 1
    print(__doc__)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
