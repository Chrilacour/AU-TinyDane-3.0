# Custom quadruped: flat-ground velocity tracking (registered automatically when isaaclab_tasks is imported).

import gymnasium as gym

from . import agents

gym.register(
    id="Isaac-Velocity-Flat-Quadruped-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.flat_env_cfg:QuadrupedFlatEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_cfg:QuadrupedFlatPPORunnerCfg",
    },
)

gym.register(
    id="Isaac-Velocity-Flat-Quadruped-Play-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.flat_env_cfg:QuadrupedFlatEnvCfg_PLAY",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_cfg:QuadrupedFlatPPORunnerCfg",
    },
)
