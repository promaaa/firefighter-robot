#!/usr/bin/env python3
"""Make config/zero.json from the team calibration (legs/calibration.json of the team repository).

    python3 tools/import_zero.py path/to/legs/calibration.json

Also accepts MotorTestGUI/config/team_zero.json. Only the 0 degree encoder reading of each joint is kept."""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    src = Path(sys.argv[1])
    data = json.loads(src.read_text(encoding="utf-8"))
    cfg = json.loads((ROOT / "config" / "robot.json").read_text(encoding="utf-8"))
    out = {}
    for name in (j["name"] for j in cfg["joints"]):
        if isinstance(data.get("joints"), dict):                   # MotorTestGUI format
            v = data["joints"].get(name)
        else:                                                      # team format: {"left_hip_roll": {"enc_ref": ...}}
            d = data.get(name.replace("leg_", "", 1).replace("_joint", "")) or {}
            v = d.get("enc_ref")
            if abs(float(d.get("ref_pose") or 0.0)) > 1e-9:
                sys.exit(f"{name}: ref_pose is {d['ref_pose']}, expected 0")
        if not isinstance(v, (int, float)):
            sys.exit(f"{name}: no zero value in {src}")
        out[name] = float(v) % 1.0
    dst = ROOT / "config" / "zero.json"
    dst.write_text(json.dumps({"source": src.name, "joints": out}, indent=1) + "\n", encoding="utf-8")
    print(f"wrote {dst} ({len(out)} joints)")


if __name__ == "__main__":
    main()
