# Local TinyDane tasks: registered explicitly by run.py.

import gymnasium as gym

from . import agents

gym.register(
    id="TinyDane-Velocity-Flat-v0",
    entry_point=f"{__name__}.compatibility:make_env",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.flat_env_cfg:QuadrupedFlatEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_cfg:QuadrupedFlatPPORunnerCfg",
    },
)

gym.register(
    id="TinyDane-Velocity-Flat-Play-v0",
    entry_point=f"{__name__}.compatibility:make_env",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.flat_env_cfg:QuadrupedFlatEnvCfg_PLAY",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_cfg:QuadrupedFlatPPORunnerCfg",
    },
)

# Separate, deterministic zero-action standing diagnostic.
gym.register(
    id="TinyDane-Standing-v0",
    entry_point=f"{__name__}.compatibility:make_env",
    disable_env_checker=True,
    kwargs={"env_cfg_entry_point": f"{__name__}.flat_env_cfg:QuadrupedStandingEnvCfg"},
)
