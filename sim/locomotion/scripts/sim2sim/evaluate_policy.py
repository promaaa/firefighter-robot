"""Run an experiment on a walking policy of policies/ (MuJoCo, the real-robot effects of its policy.yaml).

An experiment is a named set of measurements; its results go to sim/sim2sim/results/<experiment>/<policy>/. Without --experiment
the fundamental performance is measured.

    fundamental_performance     the policy with the CoM of the training condition: tracking of the commands, single-support time,
                                steps per second, swing height, torso angular speed and tilt, torque above the clamp, falls
                                (gait/, mean ± std over the seeds) and two continuous videos with the torque and tracking plots
                                (scenes/)
    leg_com_sensitivity         the CoM of every leg link moved by its own random offset (x, y, z, xyz; 0.5 to 5 cm)
    leg_com_sensitivity_bias    the CoM of all 12 leg links moved the same way (forward, back, up, down, left, right, out, in; 1 to 5 cm)
    policy_comparison           two policies walk the two scenes at the same time (same commands, same seed): one side by side video
                                per scene and a table; --compare_policy names the second policy (results/policy_comparison/<A>_vs_<B>/)

Usage (from the repository root):
    uv run --project sim/locomotion python sim/locomotion/scripts/sim2sim/evaluate_policy.py --policy real_clamp12_highstep
    ... --experiment leg_com_sensitivity_bias --seeds 6 --jobs 2 [--video]
    ... --experiment policy_comparison --compare_policy real_clamp12_com [--no_video]
    ... --list                    the experiments and their commands
    ... --dry_run                 only print the commands

--video makes the side by side video of the run that changed the walk most after a leg CoM experiment; the scenes of the fundamental
performance are videos already (--no_video leaves them out; it also leaves the videos out of policy_comparison). Each command is the one of the script that is named in the list: call
that script itself for the other options (ranges, axes, single cases, tables again).
"""

import argparse
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT))  # repository root: policies/policy_select.py
from policies import policy_select

HERE = Path(__file__).resolve().parent
GAIT = HERE / "eval_leg_com_sensitivity_mujoco.py"
SCENES = HERE.parent / "scenario" / "check_clamp_mujoco.py"
COMPARE = HERE.parent / "scenario" / "compare_policies_mujoco.py"
RESULTS = "sim/sim2sim/results"

DEFAULT_EXPERIMENT = "fundamental_performance"
EXPERIMENTS = {
    "fundamental_performance": "gait numbers over the seeds, then the two scenes with videos and torque plots",
    "leg_com_sensitivity": "random offset of the CoM of every leg link, tables and figure",
    "leg_com_sensitivity_bias": "all 12 leg links moved the same way, tables and figure",
    "policy_comparison": "two policies side by side in the two scenes (needs --compare_policy), videos and a table",
}


def commands(experiment: str, policy: str, seeds: int, jobs: int, video: bool, no_video: bool,
             compare_policy: str | None = None) -> list[list[str]]:
    py = [sys.executable]
    if experiment == "policy_comparison":
        return [[*py, str(COMPARE), "--policy", policy, "--compare_policy", compare_policy or "<compare_policy>",
                 *(["--no_video"] if no_video else [])]]
    gait = [*py, str(GAIT), "--policy", policy, "--seeds", str(seeds), "--jobs", str(jobs)]
    if experiment == "fundamental_performance":
        scenes = [*py, str(SCENES), "--policy", policy]
        return [[*gait, "--mode", "base"], [*scenes, *(["--no_video"] if no_video else [])]]
    mode = ["--mode", "bias"] if experiment == "leg_com_sensitivity_bias" else []
    out = [[*gait, *mode]]
    if video:
        out.append([*py, str(GAIT), "--policy", policy, *mode, "--video"])
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    policy_select.add_argument(parser)
    parser.add_argument("--experiment", choices=list(EXPERIMENTS), default=DEFAULT_EXPERIMENT,
                        help=f"The experiment (default {DEFAULT_EXPERIMENT}).")
    parser.add_argument("--compare_policy", type=str, default=None,
                        help="policy_comparison: the second policy (right in the videos); always named, never guessed.")
    parser.add_argument("--seeds", type=int, default=6, help="Seeds per case (default 6).")
    parser.add_argument("--jobs", type=int, default=2, help="Runs at the same time (default 2).")
    parser.add_argument("--video", action="store_true", help="After a leg CoM experiment: the side by side video.")
    parser.add_argument("--no_video", action="store_true", help="Fundamental performance without the videos (much faster).")
    parser.add_argument("--list", action="store_true", help="List the experiments and their commands.")
    parser.add_argument("--dry_run", action="store_true", help="Only print the commands.")
    args = parser.parse_args()
    policy = args.policy if isinstance(args.policy, str) else getattr(args.policy, "name", str(args.policy))

    if args.list:
        for name, text in EXPERIMENTS.items():
            print(f"{name}{' (default)' if name == DEFAULT_EXPERIMENT else ''}: {text}")
            print(f"    results: {RESULTS}/{name}/{'<policy>_vs_<compare_policy>' if name == 'policy_comparison' else '<policy>'}/")
            for cmd in commands(name, "<policy>", args.seeds, args.jobs, True, False):
                print("    " + " ".join(["python", *[Path(c).name if c.endswith(".py") else c for c in cmd[1:]]]))
        return
    folder = policy
    if args.experiment == "policy_comparison":
        if not args.compare_policy:
            sys.exit("policy_comparison needs --compare_policy NAME (the policy to compare with; it is never chosen for you)")
        policy_select.folder(args.compare_policy)  # a clear error for an unknown name
        folder = f"{policy}_vs_{args.compare_policy}"
    elif args.compare_policy:
        sys.exit("--compare_policy is only for --experiment policy_comparison")
    steps = commands(args.experiment, policy, args.seeds, args.jobs, args.video, args.no_video, args.compare_policy)
    print(f"experiment {args.experiment}, policy {folder}: results in {RESULTS}/{args.experiment}/{folder}/")
    for cmd in steps:
        print("  " + " ".join(cmd))
        if not args.dry_run and subprocess.run(cmd, check=False, cwd=ROOT).returncode != 0:
            sys.exit(f"stopped: {Path(cmd[1]).name} failed")


if __name__ == "__main__":
    main()
