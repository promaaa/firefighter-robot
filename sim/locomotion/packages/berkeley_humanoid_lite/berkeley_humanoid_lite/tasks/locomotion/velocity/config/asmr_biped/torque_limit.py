"""Torque limit and torque saturation penalty of the ASMR biped tasks, for stage-wise training (9, 12, 15, 18 Nm).

    train.py --task Velocity-ASMR-Biped-v0 --payload f3 --torque_limit 9 --saturation_penalty 1.0

`select_torque_limit` does two things to a task config, each only when asked for:

* torque_limit (N m): every actuator gets at most this effort limit (`effort_limit_sim`), so PhysX clips the drive torque there. The
  default limits are 18.09 N m (hip, knee) and 22.57 N m (ankle), the 18 A current limit of the drives. A real drive that has
  its current limit set to the same torque clips the same way.
* saturation_penalty: the reward term `torque_saturation` (mdp.torque_saturation_l2) with the weight -saturation_penalty. It
  counts how far the torque that the PD asks for goes over the limit. The limit of the term is the lowest effort limit of the
  actuators after the cap (so it is the torque_limit when given, else 18.09 N m). Without torque_limit the ankles can still give 22.57 N m
  while the term already penalizes them above 18.09 N m.

The weight is a first guess, not tuned: the tracking terms are at most 1 per step, a joint that asks for 30 % over the limit
costs 0.09 per step (weight 1). Look at Episode_Reward/torque_saturation in TensorBoard and at sim/sim2sim/torque_profile.py.
"""

from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg

import berkeley_humanoid_lite.tasks.locomotion.velocity.mdp as mdp


def select_torque_limit(env_cfg, limit=None, penalty=None):
    """Cap the effort limit of the actuators of a task config at `limit` N m and/or add the saturation penalty of weight -penalty."""
    robot = env_cfg.scene.robot
    if limit is not None:
        if limit <= 0:
            raise ValueError(f"torque limit must be positive, got {limit}")
        robot = robot.replace(
            actuators={name: act.replace(effort_limit_sim=min(act.effort_limit_sim, float(limit))) for name, act in robot.actuators.items()}
        )
        env_cfg.scene.robot = robot
    threshold = min(act.effort_limit_sim for act in robot.actuators.values())
    if penalty:
        env_cfg.rewards.torque_saturation = RewTerm(
            func=mdp.torque_saturation_l2,
            weight=-float(penalty),
            params={"limit": float(threshold), "asset_cfg": SceneEntityCfg("robot")},
        )
    limits = {name: round(act.effort_limit_sim, 2) for name, act in robot.actuators.items()}
    print(f"[INFO] effort limits (N m): {limits}; saturation penalty: {'weight -%g above %.2f N m' % (penalty, threshold) if penalty else 'off'}")
