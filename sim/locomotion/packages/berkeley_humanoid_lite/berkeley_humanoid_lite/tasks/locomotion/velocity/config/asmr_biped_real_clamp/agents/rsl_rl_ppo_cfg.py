from isaaclab.utils import configclass

from berkeley_humanoid_lite.tasks.locomotion.velocity.config.asmr_biped_real.agents.rsl_rl_ppo_cfg import (
    AsmrBipedRealPPORunnerCfg,
)


@configclass
class AsmrBipedRealClamp6PPORunnerCfg(AsmrBipedRealPPORunnerCfg):
    experiment_name = "asmr_real_clamp6"


@configclass
class AsmrBipedRealClamp9PPORunnerCfg(AsmrBipedRealPPORunnerCfg):
    experiment_name = "asmr_real_clamp9"


@configclass
class AsmrBipedRealClamp12PPORunnerCfg(AsmrBipedRealPPORunnerCfg):
    experiment_name = "asmr_real_clamp12"


@configclass
class AsmrBipedRealClamp12GaitPPORunnerCfg(AsmrBipedRealClamp12PPORunnerCfg):
    # the same experiment folder as RealClamp12, so that --load_run finds the run of real_clamp12_com
    run_name = "gait"
    max_iterations = 2000  # fine-tuning (real_clamp6/9/12 were fine-tuned for about 1700)
