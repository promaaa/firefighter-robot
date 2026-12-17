"""Actions, default speeds and limits, shared by the client, the server and the simulated robot."""
import math

# action: (default speed, lowest, highest, unit, sign of the command)
ACTIONS = {
    "forward": (0.2, 0.15, 0.3, "m/s", 1.0),
    "turn_left": (0.3, 0.2, 0.6, "rad/s", 1.0),
    "turn_right": (0.3, 0.2, 0.6, "rad/s", -1.0),
}
# s. Forward: the first 0.5 s of a walk hardly moves the robot, and below 0.15 m/s the policy does not walk at all
# (walking simulation, 2026-12-17). Turns: shorter key taps on the real robot (2026-12-16) were unpredictable.
MIN_DURATION = {"forward": 1.0, "turn_left": 0.3, "turn_right": 0.3}
MAX_DURATION = 10.0     # s


def _number(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def check_move(action, duration, speed=None):
    """Return (duration, speed, (vx, vy, wz)). Raises ValueError if an argument is wrong: values are never clipped."""
    if action not in ACTIONS:
        raise ValueError(f"unknown action {action!r}; use one of {', '.join(map(repr, ACTIONS))}")
    default, low, high, unit, sign = ACTIONS[action]
    try:
        duration = float(duration) if not isinstance(duration, (str, bool)) else duration    # numpy scalars too
        speed = default if speed is None else float(speed) if not isinstance(speed, (str, bool)) else speed
    except (TypeError, ValueError):
        raise ValueError("duration and speed must be numbers") from None
    if not _number(duration) or not MIN_DURATION[action] <= duration <= MAX_DURATION:
        raise ValueError(f"duration of {action!r} must be {MIN_DURATION[action]:g} to {MAX_DURATION:g} seconds, got {duration!r}")
    if not _number(speed) or not low - 1e-9 <= speed <= high + 1e-9:
        raise ValueError(f"speed of {action!r} must be {low:g} to {high:g} {unit} (positive), got {speed!r}")
    command = (speed, 0.0, 0.0) if action == "forward" else (0.0, 0.0, sign * speed)
    return duration, speed, command
