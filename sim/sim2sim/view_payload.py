"""Look at the ASMR robot with a payload in the MuJoCo viewer (no policy runs, the robot stands in its default pose).

    uv run python sim/sim2sim/view_payload.py                  the F3 parts (default)
    uv run python sim/sim2sim/view_payload.py --payload none   the robot only
    uv run python sim/sim2sim/view_payload.py --payload box_1kg
    uv run python sim/sim2sim/view_payload.py --all-f3         all 47 layout parts, also the ones the weighed torso holds
    uv run python sim/sim2sim/view_payload.py --check          build the model, print the parts and the masses, no window

The payload parts are the red boxes (one per part, from source/robot_models/robots/asmr2026_payload.py). They are only drawn
here: they have mass but no collision. --all-f3 adds the batteries, relays, computer, IMU and printed pod of the layout too
(IN_WEIGHED_TORSO): these are inside the weighed torso, so only look at them, do not use that mass. The viewer is MuJoCo's own: drag with the left mouse button to rotate, right button
to move, wheel to zoom. Tick "Group enable" > "Geom groups" in the left panel to show or hide geoms.
"""
import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1])]
import mujoco  # noqa: E402
import mujoco.viewer  # noqa: E402

import run as s2s  # noqa: E402  the ASMR runner (model, default pose, payload)
from source.robot_models.robots import asmr2026_payload as payloads  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--payload", default="f3", choices=payloads.NAMES, metavar="NAME", help=f"{', '.join(payloads.NAMES)} (default f3)")
    parser.add_argument("--all-f3", action="store_true", help="f3 with all 47 layout parts (to look at, the mass counts the torso parts twice)")
    parser.add_argument("--check", action="store_true", help="print the parts and the masses, open no window")
    args = parser.parse_args()

    if args.all_f3:
        args.payload, payloads.IN_WEIGHED_TORSO = "f3", ()
    model = s2s.load_model(payload=args.payload)
    data = mujoco.MjData(model)
    data.qpos[:3] = s2s.DEFAULT_BASE_POSITION
    data.qpos[7:19] = s2s.DEFAULT
    mujoco.mj_forward(model, data)

    print(payloads.describe(args.payload))
    for part in payloads.parts(args.payload):
        print(f"  {part['name']:28s} {part['mass']:.4f} kg  size {[round(v * 1000) for v in part['size']]} mm")
    print(f"robot with the payload: {model.body_subtreemass[1]:.3f} kg")
    if args.check:
        return
    mujoco.viewer.launch(model, data)


if __name__ == "__main__":
    main()
