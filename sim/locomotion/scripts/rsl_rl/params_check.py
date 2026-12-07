"""Compare a policy.yaml with the env.yaml of the training run it comes from (and, if asked, take the values from env.yaml).

policy.yaml is a copy of a template config (export_onnx.py --template), so it describes the robot model of the template, not
necessarily the one the policy was trained on. env.yaml (policies/<name>/params/ or the run folder) records the training
environment. This script reads from env.yaml what policy.yaml also holds (gains, effort limits, torque clamp, action scale,
the real-robot effects, friction, link masses) and lists every value that differs.

Not checked, because env.yaml does not hold them: the torso CoM (a constant of the robot model), joint names and order,
default pose, ports, control periods. Nothing is checked for a policy trained without the real-robot actuators (baseline ...).

Usage (from the repository root):
    uv run --project sim/locomotion sim/locomotion/scripts/rsl_rl/params_check.py --policy real_clamp12_highstep
    ... --all                      every policy that has params/env.yaml
export_onnx.py calls the same check after it writes policy.yaml; --from_params there writes the env.yaml values into it.
"""

import argparse
import math
import re
import sys
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[4]))  # repository root: policies/policy_select.py


class _EnvLoader(yaml.SafeLoader):
    """env.yaml is dumped by Isaac Lab: python tuples and class tags. Tuples become lists, the other tags are ignored."""


_EnvLoader.add_multi_constructor("tag:yaml.org,2002:python/tuple", lambda loader, _s, node: list(loader.construct_sequence(node)))
_EnvLoader.add_multi_constructor("tag:yaml.org,2002:python/", lambda _l, _s, _n: None)


def load_env(path) -> dict:
    with open(path, encoding="utf-8") as f:
        return yaml.load(f, Loader=_EnvLoader)


def _per_joint(joints, actuators, key):
    """The value of one actuator setting for every joint of policy.yaml, in its order (None where no group matches)."""
    values = []
    for joint in joints:
        match = [a[key] for a in actuators.values() if any(re.fullmatch(e, joint) for e in a["joint_names_expr"])]
        values.append(match[0] if match else None)
    return values


def derive(env: dict, joints: list[str]) -> dict:
    """The entries of policy.yaml that env.yaml fixes (nested like policy.yaml). Empty for a non real-robot environment."""
    robot = env["scene"]["robot"]
    actuators = robot.get("actuators", {})
    if not actuators or "backlash_range" not in next(iter(actuators.values())):
        return {}
    out = {
        "joint_kp": _per_joint(joints, actuators, "stiffness"),
        "joint_kd": _per_joint(joints, actuators, "damping"),
        "effort_limits": _per_joint(joints, actuators, "effort_limit"),
    }
    action = env.get("actions", {}).get("joint_pos", {})
    if "scale" in action:
        out["action_scale"] = action["scale"]
    if action.get("torque_limit") is not None:
        out["torque_clamp_nm"] = action["torque_limit"]
    first = next(iter(actuators.values()))
    ms = 1000.0 * env["sim"]["dt"]  # the delays are in physics steps
    real = {
        "zero_offset": first["zero_offset_range"],
        "backlash": first["backlash_range"],
        "action_delay_ms": [ms * s for s in first["action_delay_steps"]],
        "joint_obs_delay_ms": [ms * s for s in robot["joint_obs_delay_steps"]],
        "imu_obs_delay_ms": [ms * s for s in robot["imu_obs_delay_steps"]],
        "imu_tilt": robot["imu_tilt_range"],
        "gyro_bias": robot["gyro_bias_range"],
    }
    for name, event in env.get("events", {}).items():
        if name.startswith("randomize_armature_") and event:
            real[name.replace("randomize_", "")] = event["params"]["armature_range"]
    out["sim_real_robot"] = real
    out["joint_friction"] = {
        "coulomb": _per_joint(joints, actuators, "coulomb_friction"),
        "viscous": _per_joint(joints, actuators, "viscous_friction"),
        "stribeck_ratio": _per_joint(joints, actuators, "stribeck_ratio"),
        "stribeck_velocity": first["stribeck_velocity"],
        "load_linear": first["load_friction_linear"],
        "load_quadratic": first["load_friction_quadratic"],
    }
    if robot.get("body_masses"):
        out["sim_body_masses"] = dict(robot["body_masses"])
    return out


def _differences(name, expected, actual, out):
    if isinstance(expected, dict):
        if not isinstance(actual, dict):
            out.append(f"{name}: env.yaml has it, policy.yaml has not")
            return
        for key, value in expected.items():
            if key in actual:
                _differences(f"{name}.{key}" if name else key, value, actual[key], out)
            else:
                out.append(f"{name}.{key}: env.yaml {value}, policy.yaml has no entry")
    elif isinstance(expected, list):
        if not isinstance(actual, list) or len(actual) != len(expected):
            out.append(f"{name}: env.yaml {expected}, policy.yaml {actual}")
        else:
            for i, (e, a) in enumerate(zip(expected, actual, strict=True)):
                _differences(f"{name}[{i}]", e, a, out)
    elif isinstance(expected, (int, float)) and isinstance(actual, (int, float)):
        if not math.isclose(expected, actual, rel_tol=1e-6, abs_tol=1e-9):
            out.append(f"{name}: env.yaml {expected:g}, policy.yaml {actual:g}")
    elif expected != actual:
        out.append(f"{name}: env.yaml {expected}, policy.yaml {actual}")


def compare(policy_cfg: dict, env: dict) -> list[str] | None:
    """The values in which policy.yaml differs from env.yaml; None when env.yaml is not a real-robot environment."""
    derived = derive(env, list(policy_cfg["joints"]))
    if not derived:
        return None
    out: list[str] = []
    _differences("", derived, policy_cfg, out)
    return out


def main():
    from policies import policy_select

    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--policy", type=str, default=None, help="A folder of policies/ with policy.yaml and params/env.yaml.")
    parser.add_argument("--all", action="store_true", help="Every policy that has params/env.yaml.")
    args = parser.parse_args()
    names = [p.name for p in sorted(policy_select.POLICIES.iterdir()) if (p / "params" / "env.yaml").is_file()] if args.all else [args.policy]
    if names == [None]:
        parser.error("give --policy NAME or --all")
    for name in names:
        with open(policy_select.config(name), encoding="utf-8") as f:
            policy_cfg = yaml.safe_load(f)
        env = load_env(policy_select.POLICIES / name / "params" / "env.yaml")
        diffs = compare(policy_cfg, env)
        if diffs is None:
            print(f"{name}: not a real-robot environment, nothing checked")
        elif diffs:
            print(f"{name}: {len(diffs)} values differ")
            print("\n".join(f"  {d}" for d in diffs))
        else:
            print(f"{name}: policy.yaml matches env.yaml")


if __name__ == "__main__":
    main()
