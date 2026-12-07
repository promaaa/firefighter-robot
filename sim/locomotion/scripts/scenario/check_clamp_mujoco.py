"""Check a torque-limited policy in MuJoCo: does the applied joint torque exceed the limit, and does it walk well?

Runs two continuous scenes with a deployment config (policies/<name>/policy.yaml), each as ONE video:
  * sequence: stand, forward, turn right, forward, turn left, forward, stand (separate commands one after another)
  * combined: commands with vx and wz (and vy and wz) both non-zero: arcs to the left and right, a tight arc,
    a sideways step while turning, and a backward arc
It logs the torque at every physics step (2 kHz), compares it with the torque limit of the config (torque_clamp_nm,
or --limit), and writes per scene: a video (mp4), a torque plot (png), and a summary (csv + printed text).

The logged torque is the motor torque command (PD with the delayed target, bounded by the drive current limit) when
the config has sim_real_robot, and the actuator torque otherwise. The Radxa clamp keeps the PD torque at the instant
of the policy step within the limit; during the 40 physics steps in between the readings change while the target is
held, so the torque can leave the limit. This script measures how much (the first physics step after each clamp
update is reported separately).

Usage (from the repository root):
    uv run --project sim/locomotion sim/locomotion/scripts/scenario/check_clamp_mujoco.py --policy real_clamp12 \
        [--out_dir sim/sim2sim/results/fundamental_performance/real_clamp12/scenes] [--limit 12] [--seed 0] [--no_video] [--no_obs_noise]
"""

import argparse
import csv
import importlib
import math
import os
import sys
import types
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[4]))  # repository root: policies/policy_select.py
import matplotlib
import mujoco
import mujoco.viewer
import numpy as np
import torch
from omegaconf import OmegaConf

from policies import policy_select

matplotlib.use("Agg")
import matplotlib.pyplot as plt

parser = argparse.ArgumentParser(description="Torque limit check and continuous scene videos in MuJoCo.")
policy_select.add_argument(parser)
parser.add_argument("--out_dir", type=str, default=None,
                    help="Output folder for videos, plots and summaries (default sim/sim2sim/results/fundamental_performance/<policy>/scenes).")
parser.add_argument("--limit", type=float, default=None, help="Torque limit in N m (default: torque_clamp_nm of the config).")
parser.add_argument("--scene", choices=["sequence", "combined", "all"], default="all")
parser.add_argument("--label", type=str, default=None, help="Policy name in the captions (default: config name).")
parser.add_argument("--no_video", action="store_true", help="Only log and plot, no rendering (much faster).")
parser.add_argument("--no_caption", action="store_true", help="Do not draw the text captions.")
parser.add_argument("--no_obs_noise", action="store_true", help="Feed noise-free observations to the policy.")
parser.add_argument("--seed", type=int, default=0, help="Seed of the observation noise and the real-robot draws.")
parser.add_argument("--clamp_every", type=int, default=None, metavar="N",
                    help="Diagnostic: recompute the torque clamp every N physics steps (0.5 ms each) instead of once per "
                         "policy step, to see how much of the excess comes from the 20 ms update interval.")
parser.add_argument("--set", nargs="*", default=[], metavar="KEY=VALUE",
                    help="Override config entries (OmegaConf dotlist), e.g. sim_real_robot=null or "
                         "sim_real_robot.action_delay_ms=[0,0], to find which real-robot effect causes what.")
args = parser.parse_args()
if args.out_dir is None:
    args.out_dir = f"sim/sim2sim/results/fundamental_performance/{args.policy}/scenes"


class ScriptedCommands:
    """Stands in for Se2Gamepad; the scene writes the commands."""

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
from berkeley_humanoid_lite_lowlevel.policy.rl_controller import (
    RlController,
)
from scenario_common import ARROW_HEIGHT, CAM_EYE, CAM_LOOKAT, overlay

WIDTH, HEIGHT = 1280, 720
FALL_TILT_DEG = 60.0
SETTLE_FRACTION = 0.4  # per segment, the first 40 % is the transient and is left out of the tracking numbers

# (label, duration in s, (vx, vy, wz) in the base frame). wz > 0 turns left. All within the training command ranges.
SCENES = {
    "sequence": [
        ("준비 (정지)", 1.0, (0.0, 0.0, 0.0)),
        ("전진", 3.0, (0.3, 0.0, 0.0)),
        ("오른쪽 회전", 2.0, (0.0, 0.0, -0.8)),
        ("전진", 3.0, (0.3, 0.0, 0.0)),
        ("왼쪽 회전", 2.0, (0.0, 0.0, 0.8)),
        ("전진", 3.0, (0.3, 0.0, 0.0)),
        ("정지", 1.0, (0.0, 0.0, 0.0)),
    ],
    "combined": [
        ("준비 (정지)", 1.0, (0.0, 0.0, 0.0)),
        ("전진 + 왼쪽 회전", 4.0, (0.3, 0.0, 0.5)),
        ("전진 + 오른쪽 회전", 4.0, (0.3, 0.0, -0.5)),
        ("빠른 전진 + 왼쪽 회전", 4.0, (0.5, 0.0, 0.5)),
        ("전진 + 급한 오른쪽 회전", 4.0, (0.3, 0.0, -0.8)),
        ("왼쪽 이동 + 왼쪽 회전", 4.0, (0.0, 0.2, 0.5)),
        ("후진 + 왼쪽 회전", 4.0, (-0.3, 0.0, 0.5)),
        ("정지", 1.0, (0.0, 0.0, 0.0)),
    ],
}
SCENE_TITLES = {"sequence": "연속 동작 (직진 → 회전 → 직진 …)", "combined": "동시 명령 (v와 w가 모두 0이 아님)"}


def add_arrow(scene, start, vec, rgba, width=0.02):
    if scene.ngeom >= scene.maxgeom or np.linalg.norm(vec) < 1e-3:
        return
    geom = scene.geoms[scene.ngeom]
    mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_ARROW, np.zeros(3), np.zeros(3), np.zeros(9),
                        np.array(rgba, dtype=np.float32))
    mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_ARROW, width, start, start + vec)
    scene.ngeom += 1


def arrow_vec(base_rot, vel_xy_base):
    return base_rot @ np.array([vel_xy_base[0], vel_xy_base[1], 0.0]) * 1.5


def tilt_deg(quat_wxyz):
    _, x, y, _ = quat_wxyz
    return math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))))


def yaw_rad(quat_wxyz):
    w, x, y, z = quat_wxyz
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def run_scene(name, cfg, limit, label):
    """Run one scene; returns the traces (dict of arrays), the segment list and whether the robot fell."""
    import imageio

    torch.manual_seed(args.seed)
    obs_noise = not args.no_obs_noise
    robot = MujocoSimulator(cfg, obs_noise=obs_noise)
    obs = robot.reset()
    controller = RlController(cfg)
    controller.load_policy()
    model, data = robot.mj_model, robot.mj_data
    substeps = robot.physics_substeps

    # log the torque of every physics step, as computed right before the step applies it
    tau_log, first_flags = [], []
    original_apply = robot._apply_actions

    raw_action = {}
    if args.clamp_every is not None and robot.torque_clamp is not None:
        original_clamp = robot._clamp_targets

        def remembered_clamp(actions):
            raw_action["value"] = actions
            return original_clamp(actions)

        robot._clamp_targets = remembered_clamp
        counter = {"n": 0}

    def logged_apply(actions):
        if args.clamp_every is not None and "value" in raw_action:
            counter["n"] += 1
            if counter["n"] % args.clamp_every == 0:
                actions = original_clamp(raw_action["value"])
        original_apply(actions)
        tau = robot.motor_torque if robot.real is not None else data.ctrl
        tau_log.append(np.array(tau, dtype=np.float64))
        first_flags.append(len(tau_log) % substeps == 1)

    robot._apply_actions = logged_apply

    render = not args.no_video
    if render:
        model.vis.global_.offwidth, model.vis.global_.offheight = WIDTH, HEIGHT
        renderer = mujoco.Renderer(model, height=HEIGHT, width=WIDTH)
        camera = mujoco.MjvCamera()
        camera.type = mujoco.mjtCamera.mjCAMERA_FREE
        view = np.array(CAM_LOOKAT) - np.array(CAM_EYE)
        camera.distance = float(np.linalg.norm(view))
        camera.azimuth = float(np.degrees(np.arctan2(view[1], view[0])))
        camera.elevation = float(np.degrees(np.arcsin(view[2] / camera.distance)))
        writer = imageio.get_writer(os.path.join(args.out_dir, f"{name}.mp4"), fps=round(1.0 / cfg.policy_dt),
                                    codec="libx264", quality=8, macro_block_size=1)
    base_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base")
    title = f"MuJoCo  |  {SCENE_TITLES[name]}  |  정책: {label}  |  관측 노이즈 {'있음' if obs_noise else '없음'}"

    dt = cfg.policy_dt
    trace = {k: [] for k in ("t", "pos", "yaw", "tilt", "vel_base", "cmd")}
    segments, fell, t = [], False, 0.0
    peak_so_far, over_so_far, n_so_far = 0.0, 0, 0
    for seg_label, duration, cmd in SCENES[name]:
        vx, vy, wz = cmd
        start_step = len(trace["t"])
        for _ in range(round(duration / dt)):
            # MujocoSimulator halves velocity_y (gamepad scaling) before it reaches the policy, so pre-scale it
            robot.command_controller.commands.update(velocity_x=vx, velocity_y=vy / 0.5, velocity_yaw=wz)
            obs = robot.step(torch.tensor(controller.update(obs.numpy())))
            t += dt
            base_rot = data.xmat[base_id].reshape(3, 3)
            vel_base = base_rot.T @ data.qvel[0:3]
            trace["t"].append(t)
            trace["pos"].append(data.xipos[base_id].copy())  # torso CoM, as in the tracking reward
            trace["cmd"].append(cmd)
            trace["yaw"].append(yaw_rad(data.qpos[3:7]))
            trace["tilt"].append(tilt_deg(data.qpos[3:7]))
            trace["vel_base"].append(vel_base.copy())

            new = np.abs(np.array(tau_log[n_so_far:]))
            peak_so_far = max(peak_so_far, float(new.max()))
            over_so_far += int((new.max(axis=1) > limit + 0.05).sum())
            n_so_far = len(tau_log)
            if render:
                arrow_start = data.xpos[base_id] + np.array([0.0, 0.0, ARROW_HEIGHT])
                camera.lookat[:] = data.xpos[base_id] + np.array(CAM_LOOKAT)
                renderer.update_scene(data, camera=camera)
                add_arrow(renderer.scene, arrow_start, arrow_vec(base_rot, (vx, vy)), (0.0, 1.0, 0.0, 1.0))
                add_arrow(renderer.scene, arrow_start, arrow_vec(base_rot, vel_base[:2]), (0.0, 0.0, 1.0, 1.0))
                frame = renderer.render().copy()
                if not args.no_caption:
                    note = (f"토크 최대 {new.max():5.1f} N·m (제한 {limit:g}) | 지금까지 최대 {peak_so_far:.1f} N·m, "
                            f"제한 초과 {100.0 * over_so_far / n_so_far:.1f} %")
                    frame = overlay(frame, title, t, seg_label, cmd, None, note)
                writer.append_data(frame)
            if trace["tilt"][-1] > FALL_TILT_DEG:
                fell = True
                print(f"[INFO] {name}: robot fell at t={t:.1f}s in '{seg_label}'")
                break
        segments.append((seg_label, cmd, start_step, len(trace["t"])))
        if fell:
            break
    if render:
        writer.close()
    trace = {k: np.array(v) for k, v in trace.items()}
    trace["tau"] = np.array(tau_log)
    trace["first"] = np.array(first_flags)
    trace["substeps"] = substeps
    return trace, segments, fell


def segment_table(trace, segments, dt):
    """Per segment: achieved velocity in the heading frame (after the transient) against the command, plus torque."""
    rows = []
    sub = trace["substeps"]
    yaw = np.unwrap(trace["yaw"])
    pos = trace["pos"]
    for seg_label, cmd, a, b in segments:
        n = b - a
        if n < 5:
            continue
        s = max(a + int(SETTLE_FRACTION * n), 1)
        step = np.diff(pos[s - 1:b], axis=0)
        mid_yaw = 0.5 * (yaw[s - 1:b - 1] + yaw[s:b])
        cos, sin = np.cos(mid_yaw), np.sin(mid_yaw)
        vx = float(((cos * step[:, 0] + sin * step[:, 1]) / dt).mean())
        vy = float(((-sin * step[:, 0] + cos * step[:, 1]) / dt).mean())
        wz = float((yaw[b - 1] - yaw[s - 1]) / ((b - s) * dt))
        tau = np.abs(trace["tau"][a * sub:b * sub])
        rows.append({"segment": seg_label, "cmd_vx": cmd[0], "cmd_vy": cmd[1], "cmd_wz": cmd[2],
                     "vx": vx, "vy": vy, "wz": wz,
                     "heading_change_deg": math.degrees(yaw[b - 1] - yaw[max(a - 1, 0)]),
                     "max_tilt_deg": float(trace["tilt"][a:b].max()),
                     "tau_peak": float(tau.max()), "tau_rms": float(np.sqrt((tau ** 2).mean()))})
    return rows


def plot_torque(name, trace, segments, joints, limit, current_limits, label, path):
    sub, dt = trace["substeps"], trace["t"][1] - trace["t"][0]
    tau = np.abs(trace["tau"])
    n = len(tau)
    time = (np.arange(n) + 1) * dt / sub
    envelope = tau.max(axis=1)
    over = envelope > limit + 0.05
    first = trace["first"][:n]
    ink, grid, blue, red = "#222222", "#dddddd", "#2a6fb0", "#c0392b"

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 8), gridspec_kw={"height_ratios": [2.2, 1.4]})
    ax1.plot(time, envelope, color=blue, lw=0.7, label="max |torque| over the 12 joints (every 0.5 ms physics step)")
    ax1.axhline(limit, color=red, lw=1.6, label=f"torque limit {limit:g} N·m")
    ax1.axhline(float(np.min(current_limits)), color="#777777", lw=1.0, ls="--",
                label=f"drive current limit ({np.min(current_limits):.1f} N·m hip/knee)")
    for _, _, a, b in segments[1:]:
        ax1.axvline(a * dt, color=grid, lw=0.8)
    ymax = max(float(np.max(current_limits)) + 2.0, float(envelope.max()) * 1.08)
    for seg_label, cmd, a, b in segments:
        ax1.text((a + b) / 2 * dt, ymax * 0.985, f"v=({cmd[0]:+.1f},{cmd[1]:+.1f})\nw={cmd[2]:+.1f}", ha="center",
                 va="top", fontsize=7, color="#555555")
    ax1.set_ylim(0, ymax)
    ax1.set_xlim(0, time[-1])
    ax1.set_xlabel("time (s)")
    ax1.set_ylabel("|torque| (N·m)")
    ax1.set_title(f"{label} - {name}: applied joint torque vs the {limit:g} N·m limit "
                  f"(over the limit in {100 * over.mean():.1f} % of physics steps, peak {envelope.max():.1f} N·m)",
                  fontsize=10)
    ax1.legend(loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=3, fontsize=8, frameon=False)
    ax1.grid(color=grid, lw=0.5)

    per_joint_peak = tau.max(axis=0)
    per_joint_over = 100 * (tau > limit + 0.05).mean(axis=0)
    names = [j.replace("leg_", "").replace("_joint", "").replace("left_", "L ").replace("right_", "R ") for j in joints]
    x = np.arange(len(joints))
    ax2.bar(x, per_joint_peak, color=blue, width=0.6)
    ax2.axhline(limit, color=red, lw=1.6)
    for xi, (peak, pct) in enumerate(zip(per_joint_peak, per_joint_over)):
        ax2.text(xi, peak + 0.3, f"{peak:.1f}\n{pct:.1f} %", ha="center", va="bottom", fontsize=7, color=ink)
    ax2.set_xticks(x)
    ax2.set_xticklabels(names, rotation=30, ha="right", fontsize=8)
    ax2.set_ylim(0, max(per_joint_peak.max() * 1.3, limit * 1.3))
    ax2.set_ylabel("peak |torque| (N·m)")
    ax2.set_title("Peak per joint (label: peak N·m, share of physics steps over the limit)", fontsize=9)
    ax2.grid(axis="y", color=grid, lw=0.5)
    ax2.set_axisbelow(True)
    for ax in (ax1, ax2):
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)

    return {"limit": limit, "peak": float(envelope.max()), "over_share_pct": float(100 * over.mean()),
            "over_share_first_substep_pct": float(100 * over[first].mean()) if first.any() else math.nan,
            "p99": float(np.percentile(envelope, 99)), "p999": float(np.percentile(envelope, 99.9)),
            "peak_first_substep": float(envelope[first].max()) if first.any() else math.nan}


def tracking_signals(trace, dt):
    """Velocity of the torso CoM in the heading frame (vx, vy) and the yaw rate, one value per policy step."""
    yaw = np.unwrap(trace["yaw"])
    pos = trace["pos"]
    step = np.diff(pos, axis=0, prepend=pos[:1])
    cos, sin = np.cos(yaw), np.sin(yaw)
    vx = (cos * step[:, 0] + sin * step[:, 1]) / dt
    vy = (-sin * step[:, 0] + cos * step[:, 1]) / dt
    wz = np.diff(yaw, prepend=yaw[:1]) / dt
    return np.stack([vx, vy, wz], axis=1)


def plot_tracking(name, trace, segments, label, dt, path, window_s=0.5):
    """Command against the measured vx, vy, wz over the scene (thin: every policy step, thick: 0.5 s average)."""
    actual = tracking_signals(trace, dt)
    cmd = np.array(trace["cmd"])
    n = len(actual)
    time = np.arange(1, n + 1) * dt
    k = max(round(window_s / dt), 1)
    kernel = np.ones(k) / k
    smooth = np.stack([np.convolve(np.pad(actual[:, i], (k // 2, k - 1 - k // 2), mode="edge"), kernel, mode="valid")
                       for i in range(3)], axis=1)
    blue, red, grid = "#2a6fb0", "#c0392b", "#dddddd"
    fig, axes = plt.subplots(3, 1, figsize=(12, 8.5), sharex=True)
    for i, (ax, title, unit) in enumerate(zip(axes, ("forward velocity vx", "sideways velocity vy", "yaw rate wz"),
                                              ("m/s", "m/s", "rad/s"))):
        ax.plot(time, actual[:, i], color=blue, lw=0.5, alpha=0.35)
        ax.plot(time, smooth[:, i], color=blue, lw=1.8, label=f"measured ({window_s:g} s average)")
        ax.step(time, cmd[:, i], where="post", color=red, lw=1.6, label="command")
        for _, _, a, _ in segments[1:]:
            ax.axvline(a * dt, color=grid, lw=0.8)
        ax.set_ylabel(f"{title} ({unit})", fontsize=9)
        ax.grid(color=grid, lw=0.5)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
    for _, c, a, b in segments:
        axes[0].text((a + b) / 2 * dt, axes[0].get_ylim()[1], f"({c[0]:+.1f}, {c[1]:+.1f}, {c[2]:+.1f})",
                     ha="center", va="bottom", fontsize=7, color="#555555")
    axes[-1].set_xlabel("time (s)")
    handles, labels = axes[0].get_legend_handles_labels()
    axes[0].set_title(f"{label} - {name}: command vs measured velocity (torso CoM, heading frame); "
                      "top labels: command (vx, vy, wz)", fontsize=10, pad=18)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.legend(handles, labels, loc="lower center", ncol=2, fontsize=8, frameon=False)
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main():
    cfg = OmegaConf.load(policy_select.config(args.policy))
    if args.set:
        cfg = OmegaConf.merge(cfg, OmegaConf.from_dotlist(args.set))
    label = args.label or args.policy
    limit = args.limit if args.limit is not None else cfg.get("torque_clamp_nm", None)
    if limit is None:
        raise SystemExit("the config has no torque_clamp_nm; pass --limit")
    limit = float(limit)
    os.makedirs(args.out_dir, exist_ok=True)
    current_limits = np.array(cfg.effort_limits, dtype=float)
    scenes = list(SCENES) if args.scene == "all" else [args.scene]

    all_rows, lines = [], []
    for name in scenes:
        trace, segments, fell = run_scene(name, cfg, limit, label)
        rows = segment_table(trace, segments, cfg.policy_dt)
        stats = plot_torque(name, trace, segments, list(cfg.joints), limit, current_limits, label,
                            os.path.join(args.out_dir, f"{name}_torque.png"))
        plot_tracking(name, trace, segments, label, cfg.policy_dt, os.path.join(args.out_dir, f"{name}_tracking.png"))
        lines.append(f"[{name}] fell: {fell}, max tilt {trace['tilt'].max():.1f} deg, duration {trace['t'][-1]:.1f} s")
        lines.append(f"  torque: peak {stats['peak']:.2f} N·m, over {limit:g} N·m in {stats['over_share_pct']:.2f} % of "
                     f"physics steps (first step after a clamp update: {stats['over_share_first_substep_pct']:.2f} %, "
                     f"peak {stats['peak_first_substep']:.2f}), 99 % {stats['p99']:.2f}, 99.9 % {stats['p999']:.2f}")
        lines.append(f"  {'segment':24s} {'vx':>14s} {'vy':>14s} {'wz':>14s} {'heading':>9s} {'tilt':>6s} {'peak':>6s}")
        for r in rows:
            lines.append(f"  {r['segment']:24s} {r['vx']:+6.3f}/{r['cmd_vx']:+5.2f} {r['vy']:+6.3f}/{r['cmd_vy']:+5.2f} "
                         f"{r['wz']:+6.3f}/{r['cmd_wz']:+5.2f} {r['heading_change_deg']:+8.1f}° {r['max_tilt_deg']:5.1f}° "
                         f"{r['tau_peak']:6.2f}")
            all_rows.append({"scene": name, "fell": int(fell), **r, **{f"scene_{k}": v for k, v in stats.items()}})
    text = "\n".join(lines)
    print(text)
    with open(os.path.join(args.out_dir, "summary.txt"), "w", encoding="utf-8") as f:
        f.write(f"policy {label}, seed {args.seed}, obs noise {not args.no_obs_noise}, limit {limit:g} N·m\n{text}\n")
    if all_rows:
        with open(os.path.join(args.out_dir, "summary.csv"), "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(all_rows[0]))
            writer.writeheader()
            writer.writerows(all_rows)


if __name__ == "__main__":
    main()
