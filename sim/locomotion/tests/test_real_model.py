"""The real robot's masses and torso CoM in the Isaac Lab training model (source/robot_models/robots/asmr2026_real.py)
and in the MuJoCo deployment configs of the real walking policies (policies/real_*/policy.yaml) must be the same
numbers, and the MuJoCo model built from a config must carry them. Needs neither Isaac Sim nor a GPU (asmr2026_real.py
is read as text, since importing it needs Isaac Lab; the MuJoCo loader is run on its own).

Run from the repository root:  uv run --extra sim --extra dev pytest sim/locomotion/tests/test_real_model.py -q
"""

import ast
from pathlib import Path

import mujoco
import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
REAL = ROOT / "source" / "robot_models" / "robots" / "asmr2026_real.py"
MUJOCO_ENV = ROOT / "sim" / "locomotion" / "packages" / "berkeley_humanoid_lite" / "berkeley_humanoid_lite" / "environments" / "mujoco.py"
REAL_POLICIES = sorted((ROOT / "policies").glob("real_*/policy.yaml"))


def _constant(name):
    """A module-level constant of asmr2026_real.py made of numbers (evaluated without builtins)."""
    for node in ast.parse(REAL.read_text(encoding="utf-8")).body:
        if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", None) == name:
            return eval(compile(ast.Expression(node.value), name, "eval"), {"__builtins__": {}}, {})
    raise KeyError(name)


def _load_mujoco_model():
    """load_mujoco_model of environments/mujoco.py, without importing the module (it needs torch and the robot package)."""
    node = next(n for n in ast.parse(MUJOCO_ENV.read_text(encoding="utf-8")).body
                if isinstance(n, ast.FunctionDef) and n.name == "load_mujoco_model")
    namespace = {"mujoco": mujoco, "np": np, "Cfg": object}
    exec(compile(ast.Module([node], []), "load_mujoco_model", "exec"), namespace)  # noqa: S102 (our own function)
    return namespace["load_mujoco_model"]


def _config(path):
    cfg = yaml.safe_load(path.read_text(encoding="utf-8"))
    cfg["mjcf_path"] = str(ROOT / cfg["mjcf_path"])
    return cfg


def test_there_are_real_policies():
    assert REAL_POLICIES


@pytest.mark.parametrize("path", REAL_POLICIES, ids=lambda p: p.parent.name)
def test_deployment_config_has_the_training_masses_and_com(path):
    cfg = yaml.safe_load(path.read_text(encoding="utf-8"))
    assert cfg["sim_body_masses"] == pytest.approx(_constant("MEASURED_BODY_MASSES"))
    coms = _constant("MEASURED_BODY_COMS")
    assert cfg["sim_body_coms"].keys() == coms.keys()
    for name, com in coms.items():
        assert cfg["sim_body_coms"][name] == pytest.approx(list(com))


def test_mujoco_model_carries_the_masses_and_com():
    cfg = _config(ROOT / "policies" / "real_walk" / "policy.yaml")
    model = _load_mujoco_model()(cfg)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    for name, mass in cfg["sim_body_masses"].items():
        assert model.body_mass[model.body(name).id] == pytest.approx(mass)
    base = model.body("base").id
    assert model.body_ipos[base] == pytest.approx(cfg["sim_body_coms"]["base"])
    # the derived quantities follow: subtree mass of the world body and the CoM of the whole robot
    assert model.body_subtreemass[0] == pytest.approx(model.body_mass.sum())
    centre = (model.body_mass[:, None] * data.xipos).sum(axis=0) / model.body_mass.sum()
    assert data.subtree_com[0] == pytest.approx(centre)
