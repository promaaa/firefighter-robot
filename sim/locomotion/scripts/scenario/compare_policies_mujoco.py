"""Two walking policies side by side in MuJoCo: the same commands, the same seed, one video per scene, and a table of the numbers.

Both policies walk the two scenes of check_clamp_mujoco.py at the same time (sequence: stand, forward, turn right, forward, turn left,
forward, stand; combined: arcs with vx and wz, a sideways step while turning, a backward arc). Each is simulated with the real-robot
effects of its own policy.yaml. The video has --policy on the left and --compare_policy on the right, with the current command and, per
policy, the share of physics steps in which a joint torque is above the torque limit so far.

Writes to --out_dir (default sim/sim2sim/results/policy_comparison/<policy>_vs_<compare_policy>):
    sequence.mp4, combined.mp4    the videos (git-ignored)
    summary.md, summary.csv       per scene and policy: fall, torque above the limit, and per command segment the velocity that was
                                  reached (after the first 40 % of the segment) against the command

Usage (from the repository root):
    uv run --project sim/locomotion sim/locomotion/scripts/scenario/compare_policies_mujoco.py \
        --policy real_clamp12_highstep --compare_policy real_clamp12_com [--scene sequence|combined|all] [--no_video] [--seed 0]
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
import mujoco
import mujoco.viewer
import numpy as np
import torch
from omegaconf import OmegaConf

from policies import policy_select

parser = argparse.ArgumentParser(description="Two policies side by side in MuJoCo (same commands, same seed).")
policy_select.add_argument(parser)
parser.add_argument("--compare_policy", type=str, required=True, help="The policy on the right (a folder name in policies/).")
parser.add_argument("--out_dir", type=str, default=None,
                    help="Output folder (default sim/sim2sim/results/policy_comparison/<policy>_vs_<compare_policy>).")
parser.add_argument("--scene", choices=["sequence", "combined", "all"], default="all")
parser.add_argument("--limit", type=float, default=None,
                    help="Torque limit in N m for both (default: torque_clamp_nm of each config; 0 counts nothing).")
parser.add_argument("--no_video", action="store_true", help="Only the table, no rendering (much faster).")
parser.add_argument("--no_obs_noise", action="store_true", help="Feed noise-free observations to the policies.")
parser.add_argument("--seed", type=int, default=0, help="Seed of the observation noise and the real-robot draws.")
args = parser.parse_args()
if args.out_dir is None:
    args.out_dir = f"sim/sim2sim/results/policy_comparison/{args.policy}_vs_{args.compare_policy}"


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

PANEL_W, PANEL_H = 960, 540  # one policy; the video is 2 * PANEL_W + DIVIDER wide
DIVIDER = 6
FALL_TILT_DEG = 60.0
SETTLE_FRACTION = 0.4  # per segment, the first 40 % is the transient and is left out of the tracking numbers

# The scenes of check_clamp_mujoco.py (that script runs at import, so the lists are repeated here: keep them the same).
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
SCENE_TITLES = {"sequence": "연속 동작", "combined": "동시 명령"}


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


class Run:
    """One policy in one simulator: steps, logs and renders its own panel."""

    def __init__(self, name, render):
        self.name = name
        self.cfg = OmegaConf.load(policy_select.config(name))
        limit = args.limit if args.limit is not None else self.cfg.get("torque_clamp_nm", None)
        if limit is None:
            raise SystemExit(f"{name}: the config has no torque_clamp_nm; pass --limit")
        self.limit = float(limit)
        torch.manual_seed(args.seed)
        self.robot = MujocoSimulator(self.cfg, obs_noise=not args.no_obs_noise)
        self.obs = self.robot.reset()
        self.controller = RlController(self.cfg)
        self.controller.load_policy()
        self.model, self.data = self.robot.mj_model, self.robot.mj_data
        self.base_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "base")
        self.dt = self.cfg.policy_dt
        self.over = self.n = 0
        self.peak = 0.0
        self.fell_at = None
        self.trace = {k: [] for k in ("t", "pos", "yaw", "tilt")}
        self.last_frame = None

        original_apply = self.robot._apply_actions

        def logged_apply(actions):
            original_apply(actions)
            tau = self.robot.motor_torque if self.robot.real is not None else self.data.ctrl
            m = float(np.abs(tau).max())
            self.peak = max(self.peak, m)
            self.over += int(m > self.limit + 0.05)
            self.n += 1

        self.robot._apply_actions = logged_apply
        self.renderer = None
        if render:
            self.model.vis.global_.offwidth, self.model.vis.global_.offheight = PANEL_W, PANEL_H
            self.renderer = mujoco.Renderer(self.model, height=PANEL_H, width=PANEL_W)
            self.camera = mujoco.MjvCamera()
            self.camera.type = mujoco.mjtCamera.mjCAMERA_FREE
            view = np.array(CAM_LOOKAT) - np.array(CAM_EYE)
            self.camera.distance = float(np.linalg.norm(view))
            self.camera.azimuth = float(np.degrees(np.arctan2(view[1], view[0])))
            self.camera.elevation = float(np.degrees(np.arcsin(view[2] / self.camera.distance)))

    @property
    def over_pct(self):
        return 100.0 * self.over / max(self.n, 1)

    def step(self, cmd, t):
        vx, vy, wz = cmd
        if self.fell_at is None:
            # MujocoSimulator halves velocity_y (gamepad scaling) before it reaches the policy, so pre-scale it
            self.robot.command_controller.commands.update(velocity_x=vx, velocity_y=vy / 0.5, velocity_yaw=wz)
            self.obs = self.robot.step(torch.tensor(self.controller.update(self.obs.numpy())))
            self.trace["t"].append(t)
            self.trace["pos"].append(self.data.xipos[self.base_id].copy())  # torso CoM, as in the tracking reward
            self.trace["yaw"].append(yaw_rad(self.data.qpos[3:7]))
            self.trace["tilt"].append(tilt_deg(self.data.qpos[3:7]))
            if self.trace["tilt"][-1] > FALL_TILT_DEG:
                self.fell_at = t
                print(f"[INFO] {self.name}: fell at t={t:.1f}s")
        else:  # a fallen robot stays where it is; its length stays the same as the other one's
            self.trace["t"].append(t)
            for key in ("pos", "yaw", "tilt"):
                self.trace[key].append(self.trace[key][-1])

    def frame(self, title, t, seg_label, cmd):
        if self.fell_at is None:
            base_rot = self.data.xmat[self.base_id].reshape(3, 3)
            vel_base = base_rot.T @ self.data.qvel[0:3]
            arrow_start = self.data.xpos[self.base_id] + np.array([0.0, 0.0, ARROW_HEIGHT])
            self.camera.lookat[:] = self.data.xpos[self.base_id] + np.array(CAM_LOOKAT)
            self.renderer.update_scene(self.data, camera=self.camera)
            add_arrow(self.renderer.scene, arrow_start, arrow_vec(base_rot, cmd[:2]), (0.0, 1.0, 0.0, 1.0))
            add_arrow(self.renderer.scene, arrow_start, arrow_vec(base_rot, vel_base[:2]), (0.0, 0.0, 1.0, 1.0))
            self.last_frame = self.renderer.render().copy()
        note = f"제한 {self.limit:g} N·m 초과 {self.over_pct:.1f} %   최대 {self.peak:.1f} N·m"
        if self.fell_at is not None:
            note = f"넘어짐 (t = {self.fell_at:.1f} s)   " + note
        return overlay(self.last_frame, title, t, seg_label, cmd, None, note)


def segment_rows(trace, segments, dt):
    """Per segment: velocity reached in the heading frame (after the transient) against the command."""
    rows = []
    yaw = np.unwrap(np.array(trace["yaw"]))
    pos = np.array(trace["pos"])
    for seg_label, cmd, a, b in segments:
        n = b - a
        if n < 5:
            continue
        s = max(a + int(SETTLE_FRACTION * n), 1)
        step = np.diff(pos[s - 1:b], axis=0)
        mid_yaw = 0.5 * (yaw[s - 1:b - 1] + yaw[s:b])
        cos, sin = np.cos(mid_yaw), np.sin(mid_yaw)
        rows.append({"segment": seg_label, "cmd_vx": cmd[0], "cmd_vy": cmd[1], "cmd_wz": cmd[2],
                     "vx": float(((cos * step[:, 0] + sin * step[:, 1]) / dt).mean()),
                     "vy": float(((-sin * step[:, 0] + cos * step[:, 1]) / dt).mean()),
                     "wz": float((yaw[b - 1] - yaw[s - 1]) / ((b - s) * dt)),
                     "heading_change_deg": math.degrees(yaw[b - 1] - yaw[max(a - 1, 0)]),
                     "max_tilt_deg": float(np.array(trace["tilt"][a:b]).max())})
    return rows


def run_scene(name, runs):
    """Both policies walk the scene together. Returns {policy: (segment rows, fell)} and writes the video."""
    import imageio

    dt = runs[0].dt
    if abs(runs[1].dt - dt) > 1e-9:
        raise SystemExit(f"the policies run at different policy_dt ({dt} and {runs[1].dt}); cannot step them together")
    writer = None
    if not args.no_video:
        writer = imageio.get_writer(os.path.join(args.out_dir, f"{name}.mp4"), fps=round(1.0 / dt), codec="libx264",
                                    quality=8, macro_block_size=1)
    divider = np.full((PANEL_H, DIVIDER, 3), 255, dtype=np.uint8)
    segments, t = [], 0.0
    for seg_label, duration, cmd in SCENES[name]:
        start = len(runs[0].trace["t"])
        for _ in range(round(duration / dt)):
            t += dt
            for r in runs:
                r.step(cmd, t)
            if writer is not None:
                left, right = (r.frame(f"{side}: {r.name}  |  {SCENE_TITLES[name]}", t, seg_label, cmd)
                               for r, side in zip(runs, ("왼쪽", "오른쪽"), strict=True))
                writer.append_data(np.hstack([left, divider, right]))
        segments.append((seg_label, cmd, start, len(runs[0].trace["t"])))
        if all(r.fell_at is not None for r in runs):
            break
    if writer is not None:
        writer.close()
    return {r.name: (segment_rows(r.trace, segments, dt), r.fell_at, r.over_pct, r.peak, r.limit,
                     max(r.trace["tilt"])) for r in runs}


def main():
    names = (args.policy, args.compare_policy)
    if names[0] == names[1]:
        raise SystemExit("--policy and --compare_policy are the same policy")
    os.makedirs(args.out_dir, exist_ok=True)
    scenes = list(SCENES) if args.scene == "all" else [args.scene]
    lines = [f"# {names[0]} (left) against {names[1]} (right)", "",
             (f"Seed {args.seed}, observation noise {'off' if args.no_obs_noise else 'on'}. "
              "Velocities are the mean after the first 40 % of each command segment, in the heading frame (vy, wz: signed)."), ""]
    csv_rows = []
    for scene in scenes:
        runs = [Run(n, not args.no_video) for n in names]
        result = run_scene(scene, runs)
        lines += [f"## {scene}", "", "| policy | fell | max tilt (deg) | torque limit (N·m) | physics steps above the limit | peak torque (N·m) |",
                  "|---|---|---|---|---|---|"]
        for n in names:
            _, fell_at, over, peak, limit, tilt = result[n]
            fell_text = f"t = {fell_at:.1f} s" if fell_at is not None else "no"
            lines.append(f"| {n} | {fell_text} | {tilt:.1f} | {limit:g} | "
                         f"{over:.2f} % | {peak:.1f} |")
        lines += ["", "| command segment | cmd (vx, vy, wz) | " + " | ".join(f"{n}: vx / vy / wz" for n in names) + " |",
                  "|---|---|" + "---|" * len(names)]
        for i, row0 in enumerate(result[names[0]][0]):
            cells = []
            for n in names:
                r = result[n][0][i]
                cells.append(f"{r['vx']:+.3f} / {r['vy']:+.3f} / {r['wz']:+.3f}")
                csv_rows.append({"scene": scene, "policy": n, "fell_at_s": result[n][1] if result[n][1] is not None else "",
                                 "torque_over_pct": result[n][2], "torque_peak": result[n][3], **r})
            lines.append(f"| {row0['segment']} | ({row0['cmd_vx']:+.1f}, {row0['cmd_vy']:+.1f}, {row0['cmd_wz']:+.1f}) | "
                         + " | ".join(cells) + " |")
        lines.append("")
    text = "\n".join(lines)
    print(text)
    with open(os.path.join(args.out_dir, "summary.md"), "w", encoding="utf-8") as f:
        f.write(text + "\n")
    if csv_rows:
        with open(os.path.join(args.out_dir, "summary.csv"), "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(csv_rows[0]))
            writer.writeheader()
            writer.writerows(csv_rows)
    print(f"[INFO] results in {args.out_dir}")


if __name__ == "__main__":
    main()
