"""The weighed masses of the real robot, and how they go into the robot model.

The masses are in data/measured_masses.json (one value per body, kg). The model keeps the course inertia tensors and centres of
mass and scales each tensor with the mass of its body, as if the extra mass (bolts, bearings, cables) had the density of the
body; the weighing gives no distribution.

Where the masses are applied:
  - mjcf/asmr2026_humanoid.xml and urdf/asmr2026_humanoid.urdf hold them (this module writes them: see main()). MuJoCo, the
    static analysis and the robot software read the MJCF.
  - The USD of Isaac Lab still holds the course masses. The startup event mdp.set_body_masses scales each body of the
    loaded robot to the weighed mass, so the USD does not have to be made again.

    uv run python -m source.robot_models.robots.measured_masses          write the MJCF and the URDF (safe to repeat)
    uv run python -m source.robot_models.robots.measured_masses --check  only print the masses and the total

The module uses the standard library only.
"""

import json
import re
import sys
from pathlib import Path

DATA = Path(__file__).resolve().parents[1] / "data"
MODEL = DATA / "robots" / "asmr2026" / "asmr2026_humanoid_v1"
MJCF = MODEL / "mjcf" / "asmr2026_humanoid.xml"
URDF = MODEL / "urdf" / "asmr2026_humanoid.urdf"

_TABLE = json.loads((DATA / "measured_masses.json").read_text(encoding="utf-8"))
COURSE_KG = {name: body["course"] for name, body in _TABLE["bodies"].items()}
MEASURED_KG = {name: body["measured"] for name, body in _TABLE["bodies"].items()}


def total(masses=None):
    """Total mass (kg) of the bodies."""
    return sum((MEASURED_KG if masses is None else masses).values())


def _number(value):
    return f"{value:.6g}"


def _scale_mjcf(text):
    """Set mass and scale fullinertia in the first <inertial> after each <body name="...">."""
    for name, target in MEASURED_KG.items():
        match = re.search(rf'<body name="{name}"', text)
        if match is None:
            raise ValueError(f"body {name} not found in the MJCF")
        inertial = re.compile(r'(<inertial [^>]*?)mass="([^"]+)" fullinertia="([^"]+)"').search(text, match.end())
        mass = float(inertial.group(2))
        ratio = target / mass
        tensor = " ".join(_number(float(x) * ratio) for x in inertial.group(3).split())
        text = text[:inertial.start()] + f'{inertial.group(1)}mass="{_number(target)}" fullinertia="{tensor}"' + text[inertial.end():]
    return text


def _scale_urdf(text):
    """Set the mass and scale the inertia of each <link name="...">."""
    for name, target in MEASURED_KG.items():
        match = re.search(rf'<link name="{name}">', text)
        if match is None:
            raise ValueError(f"link {name} not found in the URDF")
        mass_match = re.compile(r'<mass value="([^"]+)" />').search(text, match.end())
        ratio = target / float(mass_match.group(1))
        inertia = re.compile(r'<inertia ([^>]*?) />').search(text, mass_match.end())
        fields = re.sub(r'="([^"]+)"', lambda m: f'="{_number(float(m.group(1)) * ratio)}"', inertia.group(1))
        text = (text[:mass_match.start()] + f'<mass value="{_number(target)}" />' + text[mass_match.end():inertia.start()]
                + f'<inertia {fields} />' + text[inertia.end():])
    return text


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if "--check" not in argv:
        MJCF.write_text(_scale_mjcf(MJCF.read_text(encoding="utf-8")), encoding="utf-8")
        URDF.write_text(_scale_urdf(URDF.read_text(encoding="utf-8")), encoding="utf-8")
    for name, kg in MEASURED_KG.items():
        print(f"{name:24s} course {COURSE_KG[name]:.5f}  measured {kg:.5f}  ({kg - COURSE_KG[name]:+.5f})")
    print(f"total: course {total(COURSE_KG):.4f} kg, measured {total():.4f} kg")


if __name__ == "__main__":
    main()
