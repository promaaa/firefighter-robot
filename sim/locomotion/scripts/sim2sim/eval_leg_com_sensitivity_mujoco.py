"""How sensitive is a walking policy to errors of the leg link CoM? (MuJoCo sim2sim)

The CoM of the 12 leg links is the course model's and cannot be measured on the assembled robot. This script shifts
it and asks how much the policy minds: the policy is trained with the nominal CoM and evaluated with the CoM of every
leg link shifted, in steps of growing size. Two kinds of shift (--mode):
    random   every link gets its own random offset (signs differ between links and partly cancel): along x, y, z, xyz
    bias     all 12 links are shifted the same way by exactly r cm (a systematic error, e.g. a motor missing from the
             CAD that sits on the same side of every link): forward, back, up, down, left, right, out, in

Command sequence (the "sequence" scene of check_clamp_mujoco.py, 15 s, in the base frame, wz > 0 turns left):
    stand 1 s, forward vx 0.3 for 3 s, turn right wz -0.8 for 2 s, forward 3 s, turn left wz +0.8 for 2 s, forward 3 s, stand 1 s

Shift (random): every leg link gets its own offset, drawn once per seed from a uniform distribution on [-1, 1] per axis
and multiplied by the range r (cm). For one seed the directions are the same at every range, only their size grows with
r; another seed draws other directions. Case "x" shifts only along x (the y and z draws are not used), "xyz" along all
three.
Shift (bias): the offset of every link is the direction times r (cm); no random draw. "left"/"right" move all 12 links to
the left/right, "out"/"in" mirror it (left leg +y and right leg -y, away from / towards the midline).
Both are given in the standing pose's world frame (x forward, y LEFT, z up) and converted to each link's frame, so the
offset turns with the link when the leg moves. The seed fixes the observation noise (training-matched, on), so for a seed
the runs differ only in the CoM. Range 0 is the nominal model and is the base of every line.

Metrics (per run; the first 40 % of every segment is the transient and is left out):
    fall            tilt of the torso above 60 deg (the run stops there)
    vx              mean forward speed in the three forward segments (m/s, command 0.3)
    wz_ratio        mean |turn rate| / 0.8 in the two turn segments (1 = tracks the command)
    drift           |mean yaw rate| in the forward segments, deg/s (straight command: 0 = straight)
    single_support  mean length of a single-support phase (exactly one foot off the ground), forward segments (s)
    step_rate       swings per second, both feet together (steps/s)
    swing_peak      mean peak sole height of a swing (mm)
    w_med, pitch    median torso angular speed and the standard deviation of its pitch component (rad/s)
    over            share of physics steps with a joint torque above the clamp of the policy (%)
The summary also holds the change against the nominal run of the same seed (paired: the observation noise is the same,
so a small change is not buried in the spread between seeds): mean change ± standard error, * = more than 2 standard errors.
A foot is "off the ground" when the lowest corner of its sole box is more than 2 mm above its own resting height (the
5th percentile of the run), sampled at the policy rate (50 Hz).

Usage (from the repository root; the policy is a folder of policies/):
    uv run --project sim/locomotion sim/locomotion/scripts/sim2sim/eval_leg_com_sensitivity_mujoco.py --policy real_clamp12
    ... --policy real_clamp12_com                 the other policy (own folder)
    ... --mode bias                               all links shifted the same way (own folder, ranges 1 2 3 5 cm)
    ... --mode base                               the nominal model only: the gait numbers of the policy (no shift)
    ... --seeds 3 --jobs 2 --ranges 1 3 --axes x xyz      a smaller sweep (runs that exist are skipped)
    ... --report_only                             tables and figure again from the runs
    ... --video                                   side by side video of the run that changed the walk most
    ... --video --video_case xyz:3:2              a given case (axis:range:seed; bias: fwd:3:0)
    ... --dry_run                                 only print the commands

Results (--out_dir, default sim/sim2sim/results/<experiment>/<policy>, with the experiment leg_com_sensitivity (random),
leg_com_sensitivity_bias (bias) or fundamental_performance/<policy>/gait (base); runs/ and compare_*/ are git-ignored):
    runs/<axis>_<range>_s<seed>.json   one run: metrics and the shift of the 12 links (cm, world frame)
    runs.csv                           all runs, one line each
    summary.md, summary.csv            per axis and range: mean +- std over the seeds, then the paired change
    summary_paired.csv                 the paired change, one line per axis, range and metric
    sensitivity.png / sensitivity_bias.png   metric vs range, one line per axis, the band is the spread of the nominal model
    compare.mp4, compare_<...>/        the video (--video) and the two runs behind it
"""

import argparse
import csv
import importlib
import json
import math
import subprocess
import sys
import types
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[4]))  # repository root: policies/policy_select.py
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scenario"))  # scenario_common.py
from policies import policy_select

AXES = {"x": (1.0, 0.0, 0.0), "y": (0.0, 1.0, 0.0), "z": (0.0, 0.0, 1.0), "xyz": (1.0, 1.0, 1.0)}  # mode random: mask
# mode bias: (direction in the world frame, mirror y: the right leg gets the opposite y), description for the video
BIAS = {
    "fwd": ((1.0, 0.0, 0.0), False, "forward (+x)"),
    "back": ((-1.0, 0.0, 0.0), False, "backward (-x)"),
    "up": ((0.0, 0.0, 1.0), False, "up (+z)"),
    "down": ((0.0, 0.0, -1.0), False, "down (-z)"),
    "left": ((0.0, 1.0, 0.0), False, "to the left (+y)"),
    "right": ((0.0, -1.0, 0.0), False, "to the right (-y)"),
    "out": ((0.0, 1.0, 0.0), True, "outward (away from the midline)"),
    "in": ((0.0, -1.0, 0.0), True, "inward (towards the midline)"),
}
DEFAULT_RANGES_CM = {"random": (0.5, 1.0, 2.0, 3.0, 5.0), "bias": (1.0, 2.0, 3.0, 5.0), "base": ()}
# (label, duration in s, (vx, vy, wz) in the base frame, kind)
SEGMENTS = [
    ("stand", 1.0, (0.0, 0.0, 0.0), "stand"),
    ("forward", 3.0, (0.3, 0.0, 0.0), "forward"),
    ("turn right", 2.0, (0.0, 0.0, -0.8), "turn"),
    ("forward", 3.0, (0.3, 0.0, 0.0), "forward"),
    ("turn left", 2.0, (0.0, 0.0, 0.8), "turn"),
    ("forward", 3.0, (0.3, 0.0, 0.0), "forward"),
    ("stand", 1.0, (0.0, 0.0, 0.0), "stand"),
]
SETTLE_FRACTION = 0.4
FALL_TILT_DEG = 60.0
AIR_MM = 2.0
WIDTH, HEIGHT = 1280, 720
# key, label, number of digits in the table
METRICS = (
    ("fall_pct", "Fall rate (%)", 0),
    ("vx", "Forward speed (m/s), command 0.3", 3),
    ("wz_ratio", "Turn rate / command", 2),
    ("drift", "Heading drift on a straight command (deg/s)", 1),
    ("single_support", "Single-support time (s)", 3),
    ("step_rate", "Steps per second", 2),
    ("swing_peak", "Swing peak height (mm)", 1),
    ("w_med", "Torso angular speed, median (rad/s)", 2),
    ("over", "Torque above the clamp (% of steps)", 2),
)
SCORE_FLOOR = {"w_med": 0.05, "pitch": 0.05, "vx": 0.01, "wz_ratio": 0.02, "single_support": 0.01, "swing_peak": 1.0}
# one hue per pair of opposite shifts, solid for the first and dashed for the second
COLORS = {"x": "#2a6fb0", "y": "#2a8f6a", "z": "#c98a2b", "xyz": "#c0392b", "fwd": "#2a6fb0", "back": "#2a6fb0", "up": "#c98a2b",
          "down": "#c98a2b", "left": "#2a8f6a", "right": "#2a8f6a", "out": "#7b4fa8", "in": "#7b4fa8"}
DASHES = {"back": (0, (4, 2)), "down": (0, (4, 2)), "right": (0, (4, 2)), "in": (0, (4, 2))}

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
policy_select.add_argument(parser)
parser.add_argument("--mode", choices=("random", "bias", "base"), default="random",
                    help="random: every link its own random offset; bias: all links the same way; "
                         "base: no shift, only the nominal model (default random).")
parser.add_argument("--out_dir", type=str, default=None,
                    help="Results folder (default sim/sim2sim/results/<experiment>/<policy>, see above).")
parser.add_argument("--seeds", type=int, default=6, help="Seeds per case (default 6).")
parser.add_argument("--ranges", type=float, nargs="*", default=None,
                    help="CoM size in cm (default random: 0.5 1 2 3 5, bias: 1 2 3 5); 0, the nominal model, is always run.")
parser.add_argument("--axes", nargs="*", choices=[*AXES, *BIAS], default=None,
                    help="Cases to shift (default all: random x y z xyz, bias fwd back up down left right out in).")
parser.add_argument("--jobs", type=int, default=2, help="Runs at the same time (default 2).")
parser.add_argument("--force", action="store_true", help="Run again the runs that exist.")
parser.add_argument("--report_only", action="store_true", help="Only the tables and the figure, from the runs that exist.")
parser.add_argument("--video", action="store_true", help="Make the side by side video instead of the sweep.")
parser.add_argument("--video_case", type=str, default=None, metavar="AXIS:RANGE:SEED",
                    help="Case of the video (default: the run that changed the walk most).")
parser.add_argument("--dry_run", action="store_true", help="Only print the commands.")
parser.add_argument("--duration_scale", type=float, default=1.0, help="Scale the length of the segments (tests only).")
# one run (called by the sweep and the video)
parser.add_argument("--single", nargs=3, metavar=("AXIS", "RANGE_CM", "SEED"), default=None, help=argparse.SUPPRESS)
parser.add_argument("--run_json", type=str, default=None, help=argparse.SUPPRESS)
parser.add_argument("--render", type=str, default=None, help=argparse.SUPPRESS)
args = parser.parse_args()

SELF = Path(__file__).resolve()
POLICY = args.policy if isinstance(args.policy, str) else getattr(args.policy, "name", str(args.policy))
BIAS_MODE = args.mode == "bias"
BASE_MODE = args.mode == "base"
_EXPERIMENT = {"random": "leg_com_sensitivity", "bias": "leg_com_sensitivity_bias", "base": f"fundamental_performance/{POLICY}/gait"}
OUT = Path(args.out_dir or (f"sim/sim2sim/results/{_EXPERIMENT[args.mode]}" if BASE_MODE
                            else f"sim/sim2sim/results/{_EXPERIMENT[args.mode]}/{POLICY}"))
CASES = ["base"] if BASE_MODE else list(BIAS if BIAS_MODE else AXES)
PLOT_NAME = "sensitivity_bias.png" if BIAS_MODE else "sensitivity.png"
if args.axes is None:
    args.axes = CASES
if args.ranges is None:
    args.ranges = list(DEFAULT_RANGES_CM[args.mode])


def case_id(axis, range_cm, seed):
    return f"{axis}_{range_cm:g}_s{seed}"


# ---------------------------------------------------------------------------------------------------- one run


def shift_leg_coms(mujoco, model, data, axis, range_cm, seed):
    """Shift the CoM of the 12 leg links (see the module docstring); returns {link: world shift in cm}."""
    names = {b: mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b) or "" for b in range(model.nbody)}
    legs = [b for b, n in names.items() if n.startswith("leg_")]
    unit = np.random.default_rng(10_000 + seed).uniform(-1.0, 1.0, (len(legs), 3))
    mujoco.mj_forward(model, data)  # the standing pose: body orientations in data.xmat
    mask = np.array(AXES.get(axis, (0.0, 0.0, 0.0)))  # "base": nothing shifted
    shifts = {}
    for body, u in zip(legs, unit, strict=True):
        if axis in BIAS:
            direction, mirror, _ = BIAS[axis]
            side = -1.0 if (mirror and "_right_" in names[body]) else 1.0
            world = np.array([direction[0], direction[1] * side, direction[2]]) * range_cm * 0.01
        else:
            world = u * mask * range_cm * 0.01
        model.body_ipos[body] += data.xmat[body].reshape(3, 3).T @ world  # world -> link frame
        shifts[names[body]] = (100.0 * world).tolist()
    if range_cm > 0:
        mujoco.mj_setConst(model, data)
    return shifts


def runs_of(flag):
    """(start, length) of every run of True in a boolean array."""
    padded = np.concatenate([[False], flag, [False]]).astype(int)
    edges = np.flatnonzero(np.diff(padded))
    return list(zip(edges[::2], edges[1::2] - edges[::2], strict=True))


def run_single(axis, range_cm, seed):
    """Run the command sequence once; returns the metrics dict (and writes the video with --render)."""
    import mujoco
    import mujoco.viewer
    import torch
    from omegaconf import OmegaConf

    class ScriptedCommands:
        """Stands in for Se2Gamepad; the sequence writes the commands."""

        def __init__(self, *a, **k):
            self.commands = {"velocity_x": 0.0, "velocity_y": 0.0, "velocity_yaw": 0.0, "mode_switch": 0}

        def run(self):
            pass

    # headless and as fast as possible: no viewer window, no gamepad, no real-time sleep
    mujoco.viewer.launch_passive = lambda model, data: types.SimpleNamespace(sync=lambda: None)
    mujoco_env = importlib.import_module("berkeley_humanoid_lite.environments.mujoco")
    mujoco_env.Se2Gamepad = ScriptedCommands
    mujoco_env.time.sleep = lambda seconds: None
    from berkeley_humanoid_lite.environments import MujocoSimulator
    from berkeley_humanoid_lite_lowlevel.policy.rl_controller import RlController
    from scenario_common import CAM_EYE, CAM_LOOKAT

    cfg = OmegaConf.load(policy_select.config(args.policy))
    limit = float(cfg.get("torque_clamp_nm", 12.0) or 12.0)
    dt = cfg.policy_dt
    torch.manual_seed(seed)
    robot = MujocoSimulator(cfg, obs_noise=True)
    obs = robot.reset()
    model, data = robot.mj_model, robot.mj_data
    shifts = shift_leg_coms(mujoco, model, data, axis, range_cm, seed)
    controller = RlController(cfg)
    controller.load_policy()

    tau_log = []
    original_apply = robot._apply_actions

    def logged_apply(actions):
        original_apply(actions)
        tau_log.append(np.abs(np.array(robot.motor_torque if robot.real is not None else data.ctrl, dtype=np.float64)))

    robot._apply_actions = logged_apply

    base_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base")
    feet = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"{side}_foot_collision") for side in ("left", "right")]
    corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], dtype=float)

    def sole_height(g):
        box = data.geom_xpos[g] + (corners * model.geom_size[g]) @ data.geom_xmat[g].reshape(3, 3).T
        return float(box[:, 2].min())

    writer = renderer = camera = None
    if args.render:
        import imageio

        model.vis.global_.offwidth, model.vis.global_.offheight = WIDTH, HEIGHT
        renderer = mujoco.Renderer(model, height=HEIGHT, width=WIDTH)
        camera = mujoco.MjvCamera()
        camera.type = mujoco.mjtCamera.mjCAMERA_FREE
        view = np.array(CAM_LOOKAT) - np.array(CAM_EYE)
        camera.distance = float(np.linalg.norm(view))
        camera.azimuth = float(np.degrees(np.arctan2(view[1], view[0])))
        camera.elevation = float(np.degrees(np.arcsin(view[2] / camera.distance)))
        writer = imageio.get_writer(args.render, fps=round(1.0 / dt), codec="libx264", quality=8, macro_block_size=1)

    cols = {k: [] for k in ("tilt", "yaw", "vx", "gyro", "sole_l", "sole_r")}
    steps_label, windows, fell_t, step = [], [], None, 0
    for label, seconds, cmd, kind in SEGMENTS:
        start = step
        for _ in range(round(seconds * args.duration_scale / dt)):
            vx, vy, wz = cmd
            robot.command_controller.commands.update(velocity_x=vx, velocity_y=vy / 0.5, velocity_yaw=wz)
            obs = robot.step(torch.tensor(controller.update(obs.numpy())))
            step += 1
            q = data.qpos[3:7]
            cols["tilt"].append(math.degrees(math.acos(np.clip(1.0 - 2.0 * (q[1] ** 2 + q[2] ** 2), -1.0, 1.0))))
            cols["yaw"].append(math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2)))
            cols["vx"].append(float((data.xmat[base_id].reshape(3, 3).T @ data.qvel[0:3])[0]))
            cols["gyro"].append(data.qvel[3:6].copy())
            cols["sole_l"].append(sole_height(feet[0]))
            cols["sole_r"].append(sole_height(feet[1]))
            steps_label.append((label, cmd))
            if renderer is not None:
                camera.lookat[:] = data.xpos[base_id] + np.array(CAM_LOOKAT)
                renderer.update_scene(data, camera=camera)
                writer.append_data(renderer.render().copy())
            if cols["tilt"][-1] > FALL_TILT_DEG:
                fell_t = step * dt
                break
        windows.append((kind, cmd, start, step))
        if fell_t is not None:
            break
    if writer is not None:
        writer.close()

    tilt, yaw = np.array(cols["tilt"]), np.unwrap(cols["yaw"])
    vx, gyro = np.array(cols["vx"]), np.array(cols["gyro"])
    sole = np.array([cols["sole_l"], cols["sole_r"]])
    air = sole > (np.percentile(sole, 5, axis=1, keepdims=True) + AIR_MM / 1000.0)

    def settled(start, end):
        return start + round(SETTLE_FRACTION * (end - start)), end

    fwd = [settled(s, e) for kind, _, s, e in windows if kind == "forward" and e - s > 5]
    turns = [(cmd[2], *settled(s, e)) for kind, cmd, s, e in windows if kind == "turn" and e - s > 5]
    out = {"axis": axis, "range_cm": range_cm, "seed": seed, "fell": fell_t is not None, "fell_t": fell_t,
           "shifts_cm": shifts, "labels": steps_label if args.render else None, "n_steps": step}
    nan = float("nan")
    out["vx"] = float(np.mean(np.concatenate([vx[a:b] for a, b in fwd]))) if fwd else nan
    out["wz_ratio"] = float(np.mean([abs(gyro[a:b, 2].mean()) / abs(c) for c, a, b in turns])) if turns else nan
    out["drift"] = abs(float(np.mean([math.degrees((yaw[b - 1] - yaw[a]) / ((b - 1 - a) * dt)) for a, b in fwd]))) if fwd else nan
    if fwd:
        gyro_fwd = np.concatenate([gyro[a:b] for a, b in fwd])
        out["w_med"] = float(np.median(np.linalg.norm(gyro_fwd, axis=1)))
        out["pitch"] = float(gyro_fwd[:, 1].std())
        single, swings, peaks, total = [], 0, [], 0.0
        for a, b in fwd:
            total += (b - a) * dt
            single += [n * dt for _, n in runs_of(air[0, a:b] ^ air[1, a:b])]
            for foot in (0, 1):
                for s0, n in runs_of(air[foot, a:b]):
                    swings += 1
                    peaks.append(1000.0 * (sole[foot, a + s0:a + s0 + n].max() - np.percentile(sole[foot], 5)))
        out["single_support"] = float(np.mean(single)) if single else nan
        out["step_rate"] = swings / total
        out["swing_peak"] = float(np.mean(peaks)) if peaks else nan
    else:
        out.update(w_med=nan, pitch=nan, single_support=nan, step_rate=nan, swing_peak=nan)
    tau = np.array(tau_log)
    out["over"] = float(100.0 * (tau.max(axis=1) > limit + 0.05).mean())
    out["max_tilt"] = float(tilt.max())
    return out


# ---------------------------------------------------------------------------------------------------- the sweep


def child_command(axis, range_cm, seed, run_json, render=None):
    cmd = [sys.executable, str(SELF), "--policy", POLICY, "--single", axis, f"{range_cm:g}", str(seed), "--run_json", str(run_json),
           "--duration_scale", str(args.duration_scale)]
    return cmd + (["--render", str(render)] if render else [])


def read_runs():
    runs = []
    for path in sorted((OUT / "runs").glob("*.json")):
        run = json.loads(path.read_text())
        run["path"] = path
        runs.append(run)
    return runs


def cell(values, digits):
    values = [v for v in values if not (isinstance(v, float) and math.isnan(v))]
    return f"{np.mean(values):.{digits}f} ± {np.std(values):.{digits}f}" if values else "-"


def report():
    runs = read_runs()
    if not runs:
        sys.exit(f"no runs in {OUT / 'runs'}")
    keys = [k for k, _, _ in METRICS if k != "fall_pct"] + ["pitch"]
    with open(OUT / "runs.csv", "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["axis", "range_cm", "seed", "fell", "fell_t", "max_tilt", *keys])
        for r in sorted(runs, key=lambda r: (r["axis"], r["range_cm"], r["seed"])):
            writer.writerow([r["axis"], r["range_cm"], r["seed"], int(r["fell"]), r["fell_t"], f"{r['max_tilt']:.1f}",
                             *[f"{r[k]:.4g}" for k in keys]])
    base = [r for r in runs if r["range_cm"] == 0]
    ranges = sorted({r["range_cm"] for r in runs if r["range_cm"] > 0})
    axes = [a for a in CASES if any(r["axis"] == a for r in runs)]

    def group(axis, range_cm):
        return base if range_cm == 0 else [r for r in runs if r["axis"] == axis and r["range_cm"] == range_cm]

    def value(rs, key):
        return 100.0 * np.mean([r["fell"] for r in rs]) if key == "fall_pct" else [r[key] for r in rs]

    what = ("the nominal model, the CoM of the training condition" if BASE_MODE
            else "all 12 leg links shifted the same way by r cm" if BIAS_MODE else "every leg link shifted by its own random +- r cm per axis")
    header = (f"Policy {POLICY}: {what} (mean ± std over the seeds; "
              f"command sequence: stand, forward 0.3, turn right -0.8, forward, turn left +0.8, forward, stand)")
    lines = [header, ""]
    csv_rows = []
    for axis in axes:
        lines += [f"### {'Nominal model' if BASE_MODE else 'Axis ' + axis}", "",
                  "| range (cm) | runs | " + " | ".join(label for _, label, _ in METRICS) + " |",
                  "|---|---|" + "---|" * len(METRICS)]
        for r_cm in [0.0, *ranges]:
            rs = group(axis, r_cm)
            if not rs:
                continue
            cells = [f"{value(rs, k):.0f}" if k == "fall_pct" else cell(value(rs, k), d) for k, _, d in METRICS]
            lines.append(f"| {r_cm:g} | {len(rs)} | " + " | ".join(cells) + " |")
            for k, _, _ in METRICS:
                v = [100.0 * float(r["fell"]) for r in rs] if k == "fall_pct" else [x for x in value(rs, k) if not math.isnan(x)]
                csv_rows.append([axis, r_cm, len(rs), k, f"{np.mean(v):.5g}" if v else "", f"{np.std(v):.5g}" if v else ""])
        lines.append("")
    if not BASE_MODE:
        lines += paired_tables(base, axes, ranges, group)
    (OUT / "summary.md").write_text("\n".join(lines), encoding="utf-8")
    with open(OUT / "summary.csv", "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["axis", "range_cm", "runs", "metric", "mean", "std"])
        writer.writerows(csv_rows)
    if not BASE_MODE:
        plot(runs, base, axes, ranges, group)
    print("\n".join(lines))
    print(f"the tables and the figure are in {OUT}" if not BASE_MODE else f"runs.csv, summary.md and summary.csv are in {OUT}")


def paired_tables(base, axes, ranges, group):
    """Change of every run against the nominal run of the same seed: mean ± standard error (* = more than 2 standard errors)."""
    base_by_seed = {r["seed"]: r for r in base}
    note = ("mean change ± standard error over the seeds; * = mean more than 2 standard errors away from 0 "
            "(about 1 cell in 20 is flagged by chance alone); fall rate in percentage points")
    lines = ["## Change against the nominal model with the same seed (paired)", "", note, ""]
    rows, flagged, total = [], 0, 0
    for axis in axes:
        lines += [f"### Axis {axis}", "", "| size (cm) | pairs | " + " | ".join(label for _, label, _ in METRICS) + " |",
                  "|---|---|" + "---|" * len(METRICS)]
        for r_cm in ranges:
            rs = [r for r in group(axis, r_cm) if r["seed"] in base_by_seed]
            if not rs:
                continue
            cells = []
            for key, _, digits in METRICS:
                if key == "fall_pct":
                    d = [100.0 * (float(r["fell"]) - float(base_by_seed[r["seed"]]["fell"])) for r in rs]
                else:
                    d = [r[key] - base_by_seed[r["seed"]][key] for r in rs]
                    d = [x for x in d if not math.isnan(x)]
                if not d:
                    cells.append("-")
                    continue
                mean, se = float(np.mean(d)), float(np.std(d, ddof=1) / math.sqrt(len(d))) if len(d) > 1 else 0.0
                star = abs(mean) > 2.0 * se and abs(mean) > 0.5 * 10.0 ** -digits
                flagged, total = flagged + int(star), total + 1
                cells.append(f"{mean:+.{digits}f} ± {se:.{digits}f}{'*' if star else ''}")
                rows.append([axis, r_cm, len(d), key, f"{mean:.5g}", f"{se:.5g}", int(star)])
            lines.append(f"| {r_cm:g} | {len(rs)} | " + " | ".join(cells) + " |")
        lines.append("")
    lines.append(f"Flagged cells: {flagged} of {total} ({100.0 * flagged / max(total, 1):.0f} %).")
    lines.append("")
    with open(OUT / "summary_paired.csv", "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["axis", "range_cm", "pairs", "metric", "mean_change", "std_error", "flagged"])
        writer.writerows(rows)
    return lines


def plot(runs, base, axes, ranges, group):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axs = plt.subplots(3, 3, figsize=(14, 10.5))
    xs = [0.0, *ranges]
    for ax, (key, label, _) in zip(axs.ravel(), METRICS, strict=True):
        def stats(rs, key=key):
            if key == "fall_pct":
                return 100.0 * np.mean([r["fell"] for r in rs]), 0.0
            v = [r[key] for r in rs if not math.isnan(r[key])]
            return (np.mean(v), np.std(v)) if v else (float("nan"), float("nan"))

        b_mean, b_std = stats(base)
        ax.axhspan(b_mean - b_std, b_mean + b_std, color="#cfcfcf", alpha=0.6, lw=0)
        ax.axhline(b_mean, color="#7f7f7f", lw=0.8, ls="--")
        for axis in axes:
            m = np.array([stats(group(axis, x))[0] if group(axis, x) else np.nan for x in xs])
            s = np.array([stats(group(axis, x))[1] if group(axis, x) else np.nan for x in xs])
            ax.plot(xs, m, color=COLORS[axis], lw=1.8, marker="o", ms=4, ls=DASHES.get(axis, "-"),
                    label=axis if BIAS_MODE else f"shift along {axis}")
            if key != "fall_pct":
                ax.fill_between(xs, m - s, m + s, color=COLORS[axis], alpha=0.12, lw=0)
        if key == "fall_pct":
            ax.set_ylim(-3, 103)
        ax.set_title(label, fontsize=10, loc="left")
        ax.set_xlabel("CoM shift of every link (cm)" if BIAS_MODE else "CoM shift range per axis (± cm)", fontsize=9)
        ax.grid(color="#e6e6e6", lw=0.5)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
    axs[0, 0].legend(frameon=False, fontsize=8, ncol=2 if BIAS_MODE else 1)
    n_base = len(base)
    kind = "all 12 links shifted the same way" if BIAS_MODE else "random shift per link"
    fig.suptitle(f"Leg link CoM sensitivity ({kind}), policy {POLICY}: mean and ± std over {n_base} seeds. "
                 "Gray band = spread of the nominal model (size 0)", fontsize=11)
    fig.tight_layout()
    fig.savefig(OUT / PLOT_NAME, dpi=130)


def sweep():
    (OUT / "runs").mkdir(parents=True, exist_ok=True)
    jobs = [("base", 0.0, s) for s in range(args.seeds)]
    jobs += [(axis, r, s) for axis in args.axes for r in args.ranges if r > 0 for s in range(args.seeds)]
    todo = []
    for axis, r, s in jobs:
        path = OUT / "runs" / f"{case_id(axis, r, s)}.json"
        if args.force or not path.exists():
            todo.append((axis, r, s, path))
    print(f"{len(jobs)} runs, {len(todo)} to do; results in {OUT}")
    if args.dry_run:
        for axis, r, s, path in todo:
            print(" ".join(child_command(axis, r, s, path)))
        return

    def run(job):
        axis, r, s, path = job
        done = subprocess.run(child_command(axis, r, s, path), capture_output=True, text=True, check=False)
        if done.returncode != 0 or not path.exists():
            print(f"[WARN] {case_id(axis, r, s)} failed:\n{done.stdout[-600:]}\n{done.stderr[-900:]}", flush=True)
        else:
            print(f"[done] {case_id(axis, r, s)}", flush=True)

    with ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        list(pool.map(run, todo))
    report()


# ---------------------------------------------------------------------------------------------------- the video


def pick_case():
    if args.video_case:
        axis, r, s = args.video_case.split(":")
        return axis, float(r), int(s), "chosen by hand"
    runs = read_runs()
    base = [r for r in runs if r["range_cm"] == 0 and not r["fell"]]
    if not base:
        sys.exit(f"no nominal runs in {OUT / 'runs'}: run the sweep first, or give --video_case")
    mean = {k: np.nanmean([r[k] for r in base]) for k in SCORE_FLOOR}
    spread = {k: max(float(np.nanstd([r[k] for r in base])), floor) for k, floor in SCORE_FLOOR.items()}
    best = None
    for r in runs:
        if r["range_cm"] == 0:
            continue
        score = math.inf if r["fell"] else sum(abs(r[k] - mean[k]) / spread[k] for k in SCORE_FLOOR if not math.isnan(r[k]))
        key = (score, r["range_cm"])
        if best is None or key > best[0]:
            best = (key, r)
    r = best[1]
    why = "the robot fell" if r["fell"] else f"the metrics changed most, score {best[0][0]:.1f} (sum of |change| / spread of the nominal model)"
    return r["axis"], r["range_cm"], r["seed"], why


def caption(frame, lines, table=None):
    from PIL import Image, ImageDraw
    from scenario_common import _get_fonts

    title, main, small = _get_fonts()
    img = Image.fromarray(frame).convert("RGBA")
    layer = Image.new("RGBA", img.size, (0, 0, 0, 0))
    draw = ImageDraw.Draw(layer)
    height = 18 + sum((title if i == 0 else main).size + 8 for i in range(len(lines)))
    draw.rounded_rectangle((12, 12, img.size[0] - 12, 12 + height), radius=10, fill=(0, 0, 0, 160))
    y = 20
    for i, text in enumerate(lines):
        font = title if i == 0 else main
        draw.text((26, y), text, font=font, fill=(255, 255, 255) if i == 0 else (225, 225, 225))
        y += font.size + 8
    if table:
        row = small.size + 6
        top = 12 + height + 10
        draw.rounded_rectangle((12, top, 560, top + row * (len(table) + 1) + 14), radius=10, fill=(0, 0, 0, 160))
        columns = (26, 250, 340, 430)
        for x, text in zip(columns, ("link", "x fwd", "y left", "z up (cm)"), strict=True):
            draw.text((x, top + 8), text, font=small, fill=(200, 200, 200))
        for k, (name, dx, dy, dz) in enumerate(table):
            color = (255, 170, 120) if max(abs(dx), abs(dy), abs(dz)) >= 1.5 else (235, 235, 235)
            y = top + 8 + row * (k + 1)
            draw.text((columns[0], y), name, font=small, fill=color)
            for x, v in zip(columns[1:], (dx, dy, dz), strict=True):
                draw.text((x, y), f"{(v if abs(v) >= 0.05 else 0.0):+.1f}", font=small, fill=color)
    return np.array(Image.alpha_composite(img, layer).convert("RGB"))


def make_video():
    import imageio

    axis, r_cm, seed, why = pick_case()
    folder = OUT / f"compare_{axis}_{r_cm:g}_s{seed}"
    folder.mkdir(parents=True, exist_ok=True)
    print(f"case: {axis}, {r_cm:g} cm, seed {seed} ({why}); rendering two runs, this is slow")
    jobs = [("nominal", "base", 0.0), ("shifted", axis, r_cm)]
    if args.dry_run:
        for name, ax_, r in jobs:
            print(" ".join(child_command(ax_, r, seed, folder / f"{name}.json", folder / f"{name}.mp4")))
        return
    for name, ax_, r in jobs:
        done = subprocess.run(child_command(ax_, r, seed, folder / f"{name}.json", folder / f"{name}.mp4"),
                              capture_output=True, text=True, check=False)
        if done.returncode != 0 or not (folder / f"{name}.mp4").exists():
            sys.exit(f"the {name} run failed:\n{done.stdout[-600:]}\n{done.stderr[-900:]}")
    clips = {}
    for name, _, _ in jobs:
        reader = imageio.get_reader(str(folder / f"{name}.mp4"))
        clips[name] = ([np.asarray(f) for f in reader], json.loads((folder / f"{name}.json").read_text()))
        fps = reader.get_meta_data()["fps"]
        reader.close()
    (left, left_run), (right, right_run) = clips["nominal"], clips["shifted"]
    table = [(n.replace("leg_", ""), *v) for n, v in right_run["shifts_cm"].items()]
    total = max(len(left), len(right))
    left += [left[-1]] * (total - len(left))  # a run that fell stops early: hold its last frame
    right += [right[-1]] * (total - len(right))
    out = OUT / "compare.mp4"
    writer = imageio.get_writer(str(out), fps=fps, codec="libx264", quality=8, macro_block_size=1)
    for k in range(total):
        i = min(k, len(left_run["labels"]) - 1)
        j = min(k, len(right_run["labels"]) - 1)
        shown = f"t = {k / fps:4.1f} s"
        a = caption(left[k], ["Same CoM as the training condition", f"policy {POLICY}, seed {seed}   {shown}",
                              f"command: {left_run['labels'][i][0]} {tuple(left_run['labels'][i][1])}"])
        lab, cmd = right_run["labels"][j]
        b = caption(right[k], [f"All 12 leg link CoMs shifted {r_cm:g} cm {BIAS[axis][2]}" if axis in BIAS
                               else f"Leg link CoM shifted, random up to ±{r_cm:g} cm along {axis}",
                               f"{why}", f"command: {lab} {tuple(cmd)}   {shown}"], table)
        writer.append_data(np.hstack([a, b]))
    writer.close()
    print(f"wrote {out}; the two runs and their json are in {folder}")


def main():
    if args.single:
        axis, r_cm, seed = args.single[0], float(args.single[1]), int(args.single[2])
        run = run_single(axis, r_cm, seed)
        Path(args.run_json).parent.mkdir(parents=True, exist_ok=True)
        Path(args.run_json).write_text(json.dumps(run), encoding="utf-8")
        print({k: run[k] for k in ("axis", "range_cm", "seed", "fell", "vx", "wz_ratio", "drift", "single_support", "step_rate",
                                   "swing_peak", "w_med", "over")})
    elif args.video:
        if BASE_MODE:
            sys.exit("no side by side video for the nominal model alone: check_clamp_mujoco.py films it (fundamental_performance)")
        make_video()
    elif args.report_only:
        report()
    else:
        sweep()


if __name__ == "__main__":
    main()
