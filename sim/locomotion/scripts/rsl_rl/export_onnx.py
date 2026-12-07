"""Export an RSL-RL checkpoint's actor to ONNX and write its deployment config, without Isaac Sim.

The actor is rebuilt from the checkpoint (linear layers with ELU in between, as in RslRlPpoActorCriticCfg
with activation "elu"), exported with the input name "obs" and a batch size of 1 like play.py, and a
deployment config is written next to it by copying a template config (same robot and task) and pointing it
at the new ONNX file. The result goes to policies/<name>/ (policy.onnx, policy.yaml and a copy of the checkpoint),
so every script and the robot select it by NAME afterwards (--policy NAME).
If the checkpoint sits in a run folder with params/ (env.yaml, agent.yaml: the rewards, randomization and PPO settings of the
training), params/ is copied too.
policy.yaml is a copy of the --template config, so it can describe another robot model than the one the policy was trained on:
the values that env.yaml of the run fixes (gains, effort limits, torque clamp, real-robot effects, friction, link masses) are compared
with the template's and every difference is printed; --from_params writes the env.yaml values into policy.yaml instead (see
params_check.py, which checks any policy of policies/ by itself).

Usage (from the repository root):
    uv run --project sim/locomotion sim/locomotion/scripts/rsl_rl/export_onnx.py \
        --checkpoint logs/rsl_rl/asmr_biped/<run>/model_5999.pt --name my_policy
    (or --checkpoint model_5999.pt [--load_run <run>], a run folder, or no --checkpoint: the last model of the newest run) [--template baseline] [--payload f3]

For a real walking policy (task Velocity-ASMR-Biped-Real*) pass --template real_walk: the config keeps the template's
sim_real_robot, sim_body_masses and sim_body_coms (the measured link masses and torso CoM, which
tests/test_real_model.py keeps equal to source/robot_models/robots/asmr2026_real.py).

--payload NAME says which payload the policy was trained with (none, box_1kg or f3, as train.py --payload). It is
written to info.json and to the sim_payload of policy.yaml, so MuJoCo scripts weld the same parts. Without it,
the template's sim_payload stays and info.json does not name a payload.
"""

import argparse
import json
import shutil
import sys
from pathlib import Path

import torch
from omegaconf import OmegaConf

sys.path.insert(0, str(Path(__file__).resolve().parents[4]))  # repository root: policies/policy_select.py
import params_check

from policies import policy_select  # noqa: E402
from source.robot_models.robots import asmr2026_payload  # noqa: E402

parser = argparse.ArgumentParser(description="Export an RSL-RL actor to ONNX with a deployment config.")
parser.add_argument("--checkpoint", type=str, default=None,
                    help="RSL-RL checkpoint: a path, a file name inside the run folder (like play.py), a run folder (its last "
                         "model_*.pt is used) or nothing (the last model of the newest run).")
parser.add_argument("--load_run", type=str, default=None,
                    help="Run folder name in logs/rsl_rl/asmr_biped/ for a file name or no --checkpoint (default: the newest run).")
parser.add_argument("--name", type=str, required=True, help="Name of the new policy: written to policies/<name>/.")
parser.add_argument("--force", action="store_true", help="Overwrite an existing policies/<name>/policy.onnx.")
parser.add_argument("--from_params", action="store_true",
                    help="Write the values that env.yaml of the training run fixes (gains, effort limits, torque clamp, real-robot "
                         "effects, friction, link masses) into policy.yaml instead of keeping the template's. "
                         "Without it they are only compared and the differences printed.")
parser.add_argument("--template", type=str, default=policy_select.DEFAULT,
                    help="Name of the policy whose policy.yaml is copied (same robot and task). Default baseline.")
parser.add_argument("--action_limit", type=float, default=None,
                    help="Action bound the policy was trained with (the runner's clip_actions), for the config.")
asmr2026_payload.add_argument(parser)
args = parser.parse_args()

LOG_ROOT = Path("logs") / "rsl_rl" / "asmr_biped"  # relative to the working directory, like play.py


def last_model(folder):
    """The model_<iteration>.pt with the highest iteration in a run folder."""
    models = [(int(f.stem.split("_")[1]), f) for f in Path(folder).glob("model_*.pt") if f.stem.split("_")[1].isdigit()]
    if not models:
        raise FileNotFoundError(f"no model_*.pt in {folder}")
    return max(models)[1]


def resolve_checkpoint(checkpoint, load_run, log_root=LOG_ROOT):
    """A path, a file name in the run folder, a run folder, or nothing: the file to export."""
    if checkpoint is not None and Path(checkpoint).is_file():
        return Path(checkpoint)
    if checkpoint is not None and Path(checkpoint).is_dir():
        return last_model(checkpoint)
    runs = sorted(d for d in Path(log_root).glob("*") if d.is_dir())
    if load_run is not None:
        run = Path(log_root) / load_run
    elif runs:
        run = runs[-1]
    else:
        raise FileNotFoundError(f"no run in {log_root}; give --checkpoint with the path of a model_*.pt")
    if checkpoint is None:
        return last_model(run)
    if (run / checkpoint).is_file():
        return run / checkpoint
    raise FileNotFoundError(f"{checkpoint!r} is not a file, a folder or a file in {run}")


def build_actor(state_dict):
    layers = []
    index = 0
    while f"actor.{index}.weight" in state_dict:
        weight = state_dict[f"actor.{index}.weight"]
        linear = torch.nn.Linear(weight.shape[1], weight.shape[0])
        linear.weight.data.copy_(weight)
        linear.bias.data.copy_(state_dict[f"actor.{index}.bias"])
        layers.append(linear)
        index += 2
        if f"actor.{index}.weight" in state_dict:
            layers.append(torch.nn.ELU())
    return torch.nn.Sequential(*layers).eval()


checkpoint_path = resolve_checkpoint(args.checkpoint, args.load_run)
print(f"checkpoint: {checkpoint_path}")
checkpoint = torch.load(checkpoint_path, map_location="cpu", weights_only=False)
actor = build_actor(checkpoint["model_state_dict"])
num_obs = actor[0].in_features
if "/" in args.name or "\\" in args.name:
    raise ValueError(f"--name is a folder name in policies/, not a path: {args.name!r}")
out_dir = policy_select.POLICIES / args.name
if (out_dir / "policy.onnx").exists() and not args.force:
    raise FileExistsError(f"policies/{args.name}/ already has a policy.onnx; pick another --name or pass --force")
out_dir.mkdir(parents=True, exist_ok=True)
onnx_path = str(out_dir / "policy.onnx")
torch.onnx.export(actor, torch.zeros(1, num_obs), onnx_path, input_names=["obs"], output_names=["actions"],
                  opset_version=11)

config = OmegaConf.load(policy_select.config(args.template))
# repository-relative like the other policy.yaml files
config.policy_checkpoint_path = f"policies/{args.name}/policy.onnx"
if args.action_limit is not None:
    config.action_limit_lower, config.action_limit_upper = -args.action_limit, args.action_limit
if args.payload is not None:
    config.pop("sim_payload", None)
    if (payload := asmr2026_payload.sim_payload(args.payload)) is not None:
        config.sim_payload = payload
if (env_yaml := checkpoint_path.resolve().parent / "params" / "env.yaml").is_file():
    env = params_check.load_env(env_yaml)
    differences = params_check.compare(OmegaConf.to_container(config), env)
    if differences:
        print(f"[WARN] policy.yaml (template {args.template}) differs from env.yaml of the training run in {len(differences)} values:")
        print("\n".join(f"  {d}" for d in differences))
        if args.from_params:
            config = OmegaConf.merge(config, OmegaConf.create(params_check.derive(env, list(config.joints))))
            print("[INFO] --from_params: these values now come from env.yaml")
        else:
            print("[WARN] kept the template's values; pass --from_params to take them from env.yaml, or pick another --template")
    elif differences is not None:
        print("[INFO] policy.yaml matches env.yaml of the training run")
config_path = out_dir / "policy.yaml"
OmegaConf.save(config, config_path)
shutil.copy2(checkpoint_path, out_dir / checkpoint_path.name)
if (run_params := checkpoint_path.resolve().parent / "params").is_dir():  # env.yaml and agent.yaml of the training run
    shutil.copytree(run_params, out_dir / "params", dirs_exist_ok=True)
info = {"trained_on": "asmr2026", "observation_size": 45}
if args.payload is not None:
    info["payload"] = args.payload
(out_dir / "info.json").write_text(json.dumps(info, indent=1) + "\n")
print(f"[INFO] {checkpoint_path} (iteration {checkpoint.get('iter')}, {num_obs} observations) -> {onnx_path}")
print(f"[INFO] Deployment config: {config_path}")
