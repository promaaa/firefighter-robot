"""Look at one link of the ASMR 2026 robot at a time in a MuJoCo viewer, with its model CoM as a red dot.

    uv run python view_link_com.py [path/to/scene.xml]

A numbered menu lists the bodies (torso included). Type a number: a viewer window opens with only that link (the
others and the floor are hidden), the link drawn translucent, and its center of mass as a red dot. Nothing is simulated
(the pose is fixed: the default standing pose), so the robot does not fall. Close the window to get the menu back;
type q (or press Ctrl-C) to quit. Rotate with the left mouse button, zoom with the wheel.

The numbers are the model's (the course MJCF). For the torso the CoM measured on the robot is a second, blue dot.
Options: --link NAME opens that link directly (and quits when its window is closed).
On macOS start it with `mjpython` instead of `python`.
"""

import argparse
import os
import sys
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

DEFAULT_SCENE = (
    "source/robot_models/data/robots/asmr2026/asmr2026_humanoid_v1/mjcf/scene.xml"
)
# default standing pose (policy.yaml): hip pitch, knee, ankle pitch; left +, -, + and right mirrored
STAND = {"hip_pitch": 0.2458, "knee_pitch": -0.4, "ankle_pitch": 0.1542}
# torso CoM measured on the robot (asmr2026_real.MEASURED_BODY_COMS, base frame, m)
MEASURED_TORSO_COM = (-0.007, -0.001, 0.7398)
HIDDEN_GROUP = 5


def load(scene: Path):
    m = mujoco.MjModel.from_xml_path(str(scene))
    d = mujoco.MjData(m)
    for side, sign in (("left", 1), ("right", -1)):
        for joint, value in STAND.items():
            jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"leg_{side}_{joint}_joint")
            d.qpos[m.jnt_qposadr[jid]] = value * sign
    mujoco.mj_forward(m, d)
    return m, d


def body_names(m):
    return [
        mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b)
        for b in range(1, m.nbody)
        if m.body_mass[b] > 0.05 and not mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b).startswith("imu")
    ]


def show(scene: Path, name: str, auto_close: float | None):
    m, d = load(scene)
    b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, name)
    own = [g for g in range(m.ngeom) if m.geom_bodyid[g] == b]
    mesh = [g for g in own if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH]
    visual_group = int(m.geom_group[mesh[0]]) if mesh else 2
    for g in range(m.ngeom):
        if g not in own:
            m.geom_group[g] = HIDDEN_GROUP  # the other links, the floor
    for g in mesh:
        m.geom_matid[g] = -1
        m.geom_rgba[g] = (0.72, 0.74, 0.8, 0.35)  # translucent so the dot inside is visible
    com = d.xipos[b].copy()
    inertia = m.body_inertia[b]
    print(f"\n{name}: mass {m.body_mass[b]:.4f} kg (as in this MJCF)")
    print(f"  CoM in the body frame (m): {np.round(m.body_ipos[b], 5).tolist()}")
    print(f"  principal inertia (kg m^2): {np.round(inertia, 7).tolist()}")
    print("  red dot = model CoM" + (", blue dot = CoM measured on the robot" if name == "base" else ""))
    dots = [(com, (1.0, 0.1, 0.1, 1.0))]
    if name == "base":
        dots.append((d.xpos[b] + d.xmat[b].reshape(3, 3) @ np.array(MEASURED_TORSO_COM), (0.1, 0.3, 1.0, 1.0)))
    with mujoco.viewer.launch_passive(m, d) as viewer:
        viewer.opt.geomgroup[:] = 0
        viewer.opt.geomgroup[visual_group] = 1
        viewer.cam.lookat[:] = com
        viewer.cam.distance = 0.6 if name != "base" else 1.2
        viewer.cam.azimuth, viewer.cam.elevation = 90, 0
        with viewer.lock():
            for i, (pos, rgba) in enumerate(dots):
                mujoco.mjv_initGeom(
                    viewer.user_scn.geoms[i], mujoco.mjtGeom.mjGEOM_SPHERE, np.array([0.008, 0, 0]),
                    pos, np.eye(3).flatten(), np.array(rgba, dtype=np.float32),
                )
            viewer.user_scn.ngeom = len(dots)
        start = time.time()
        while viewer.is_running():
            viewer.sync()  # only redraws; no physics step, the pose stays
            time.sleep(0.02)
            if auto_close is not None and time.time() - start > auto_close:
                break


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("scene", nargs="?", default=DEFAULT_SCENE, help="path of scene.xml")
    parser.add_argument("--link", help="open this body directly, e.g. leg_left_hip_pitch")
    parser.add_argument("--auto_close", type=float, default=None, help="close the window after this many seconds (tests)")
    args = parser.parse_args()
    scene = Path(args.scene)
    if not scene.exists():
        sys.exit(f"{scene} not found: pass the path of scene.xml")
    names = body_names(load(scene)[0])
    if args.link:
        if args.link not in names:
            sys.exit(f"unknown link {args.link}; choose from {names}")
        show(scene, args.link, args.auto_close)
        return
    while True:
        print("\nWhich link?")
        for i, n in enumerate(names, 1):
            print(f"  {i:2d}  {n}")
        choice = input("number (q to quit): ").strip().lower()
        if choice in ("q", "quit", "exit", ""):
            return
        if not choice.isdigit() or not 1 <= int(choice) <= len(names):
            print("not a number from the list")
            continue
        show(scene, names[int(choice) - 1], args.auto_close)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    sys.stdout.flush()
    os._exit(0)  # skip the interpreter teardown (the GLFW threads can crash it on some systems)
