#!/usr/bin/env python3
"""Copy the tested runtime and policies from MotorTestGUI/radxa into server/runtime (--check: only compare).

Never edit server/runtime by hand: change MotorTestGUI/radxa, test it there, then run this."""
import argparse
import json
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
POLICIES = ("real_clamp12_viblift", "real_clamp12_stopturn6", "real_clamp12_stopturn8b", "real_clamp12_stopturn8c")
FILES = ["can_bridge.py", "walk_policy.py", "real_walk.py", "real_walk_loop.py", "imu_reader.py", "bmi088.py"]
FILES += [f"policies/{p}/{f}" for p in POLICIES for f in ("policy.onnx", "policy.yaml")]


def content(path):
    data = path.read_bytes()
    return data if path.suffix == ".onnx" else data.replace(b"\r\n", b"\n")     # git may change line ends


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--source", type=Path, default=ROOT.parent / "MotorTestGUI" / "radxa")
    ap.add_argument("--check", action="store_true")
    a = ap.parse_args()
    cfg = json.loads((ROOT / "config" / "robot.json").read_text(encoding="utf-8"))
    if not {cfg["walk_policy"], cfg["turn_policy"]} <= set(POLICIES):
        sys.exit("config/robot.json names a policy that is not listed in this script")
    different = []
    for name in FILES:
        src, dst = a.source / name, ROOT / "server" / "runtime" / name
        if not dst.exists() or content(src) != content(dst):
            different.append(name)
            if not a.check:
                dst.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(src, dst)
    print(("different: " if a.check else "copied: ") + (", ".join(different) or "nothing"))
    return 1 if a.check and different else 0


if __name__ == "__main__":
    sys.exit(main())
