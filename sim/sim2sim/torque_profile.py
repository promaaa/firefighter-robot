"""Torque profile of a policy at several torque limits: does it saturate the drives, which joint, and when?

    uv run python sim/sim2sim/torque_profile.py --policy NAME                        limits 9 12 15 18 Nm, vx 0.3, 10 s
    uv run python sim/sim2sim/torque_profile.py --policy NAME --limits 6 9 --command "vx 0.2 + yaw 0.5" --seconds 20
    uv run python sim/sim2sim/torque_profile.py --check                              a 3 s run, writes nothing

Runs the policy in MuJoCo with the drive model of hw_risks.py (torque = K (goal - q) - D qd, clipped at the limit, the MJCF
gains) with the observation noise of the training. For each limit it writes, to sim/sim2sim/results/:

    torque_profile_<policy>_<limit>Nm.png   torque of the 12 joints over time, the limit as dashed lines, the clipped samples in red
    torque_profile_<policy>.md              per limit: falls, speed, and per joint the peak torque, the mean |torque| and the share of
                                            physics steps at which the PD asked for more than the limit (the drive clipped it)

The torque in the plot is the one that the drive gives (after the clipping), so a flat top at the limit is a saturated joint.
"Saturated" = the PD torque of that step was over the limit. The first second (the start drop) is left out. Limits above the
18.09 / 22.57 N m of the MJCF change nothing there.
"""
import argparse
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE)]
for _option, _variable in (("--policy", "SIM2SIM_POLICY"), ("--payload", "SIM2SIM_PAYLOAD")):  # before run.py reads them
    if _option in sys.argv:
        os.environ[_variable] = sys.argv[sys.argv.index(_option) + 1]
        del sys.argv[sys.argv.index(_option):sys.argv.index(_option) + 2]
import hw_risks as hw  # noqa: E402  the drive model and the simulation loop
import run as s2s  # noqa: E402

plt = hw.plt


def profile(limit, command, seconds, seed):
    """One run with every joint limited at `limit` N m (or its MJCF limit when that is lower). Returns the result and the log."""
    lim = np.minimum(float(limit), s2s.EFFORT_LIMITS)
    log = []
    res = hw.simulate({**hw.BASE, "lim": lim}, s2s.COMMANDS[command], seed, seconds, log=log)
    return res, np.asarray(log).reshape(-1, 24), lim


def plot(path, policy, limit, command, res, log, lim):
    torque, t = log[:, :12], 1.0 + np.arange(len(log)) * s2s.PHYSICS_DT
    names = [n.replace("leg_", "").replace("_joint", "") for n in s2s.JOINTS]
    fig, axes = plt.subplots(6, 2, figsize=(12, 13), sharex=True)
    for j, ax in enumerate(axes.T.flat):  # left leg in the first column, right leg in the second, the joints in the order of the policy
        ax.plot(t, torque[:, j], lw=0.7, color=plt_color("blue"))
        hit = np.abs(torque[:, j]) >= lim[j] - 1e-6
        ax.plot(t[hit], torque[hit, j], ".", ms=2, color=plt_color("red"))
        ax.axhline(lim[j], ls="--", lw=0.8, color=plt_color("red"))
        ax.axhline(-lim[j], ls="--", lw=0.8, color=plt_color("red"))
        ax.set_title(f"{names[j]}: peak {np.abs(torque[:, j]).max():.1f} Nm, at the limit {100 * hit.mean():.1f} %", fontsize=9)
        ax.set_ylim(-1.15 * lim.max(), 1.15 * lim.max())
    for ax in axes[-1]:
        ax.set_xlabel("time (s)")
    fell = f", fell at {res['fall']:.1f} s" if res["fall"] is not None else ""
    fig.suptitle(f"{policy}: torque of the joints, limit {limit:g} Nm, command {command}{fell}")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def plt_color(name):
    return {"blue": hw.report.S1, "red": hw.report.S2}[name]


def table(rows):
    out = ["| Limit (Nm) | Falls | Fall time (s) | vx (m/s) | Steps with any joint over the limit (%) | Peak torque (Nm) | Mean abs torque (Nm) |",
           "|---|---|---|---|---|---|---|"]
    for limit, res in rows:
        fall = "-" if res["fall"] is None else f"{res['fall']:.1f}"
        vx = "-" if res["vx"] is None else f"{res['vx']:.2f}"
        out.append(f"| {limit:g} | {'yes' if res['fall'] is not None else 'no'} | {fall} | {vx} | {res['sat']:.1f} | {res['peak']:.1f} | {res['tau_mean']:.2f} |")
    return out


def joint_table(res):
    names = [n.replace("leg_", "").replace("_joint", "") for n in s2s.JOINTS]
    out = ["| Joint | Peak torque (Nm) | Steps over the limit (%) |", "|---|---|---|"]
    out += [f"| {n} | {p:.1f} | {s:.1f} |" for n, p, s in zip(names, res["peak_j"], res["sat_j"])]
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--limits", type=float, nargs="+", default=[9, 12, 15, 18], help="torque limits in Nm (default 9 12 15 18)")
    parser.add_argument("--command", default="vx 0.3", choices=list(s2s.COMMANDS), help="velocity command (default 'vx 0.3')")
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--check", action="store_true", help="3 s at 12 Nm, print the result, write nothing")
    args = parser.parse_args()
    policy = os.environ.get("SIM2SIM_POLICY") or "baseline"
    if args.check:
        res, log, lim = profile(12.0, "vx 0.3", 3.0, 0)
        assert log.shape[1] == 24 and len(log) > 0 and np.abs(log[:, :12]).max() <= lim.max() + 1e-6
        print(f"check passed: {len(log)} steps, peak {res['peak']:.1f} Nm, over the limit {res['sat']:.1f} % of the steps")
        return
    rows, md = [], []
    for limit in args.limits:
        res, log, lim = profile(limit, args.command, args.seconds, args.seed)
        png = s2s.OUT / f"torque_profile_{policy}_{limit:g}Nm.png"
        plot(png, policy, limit, args.command, res, log, lim)
        rows.append((limit, res))
        md += [f"### Limit {limit:g} Nm", "", *joint_table(res), "", f"![{limit:g} Nm]({png.name})", ""]
        print(f"limit {limit:g} Nm: fall {res['fall']}, vx {res['vx']}, over the limit {res['sat']:.1f} % of the steps, peak {res['peak']:.1f} Nm -> {png.name}")
    text = [f"# Torque profile of `{policy}` (payload {hw.MODEL})", "",
            f"Command {args.command}, {args.seconds:g} s, seed {args.seed}, observation noise of the training, drive model of hw_risks.py. "
            "The first second is left out. Over the limit = the PD torque of the step was above the limit and the drive clipped it.", "",
            *table(rows), "", *md]
    (s2s.OUT / f"torque_profile_{policy}.md").write_text("\n".join(text), encoding="utf-8")
    print(f"wrote {s2s.OUT / f'torque_profile_{policy}.md'}")


if __name__ == "__main__":
    main()
