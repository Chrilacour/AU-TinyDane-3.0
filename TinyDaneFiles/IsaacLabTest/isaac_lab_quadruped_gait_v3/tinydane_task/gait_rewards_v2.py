from .gait_rewards import torch, LEGS, as_tensor, cycle_phase

def balanced_gait_reward(env, frequency, duty_factor):
    phase = cycle_phase(env, frequency)
    offsets = phase.new_tensor([0.0, 0.5, 0.5, 0.0])
    desired = (phase[:, None] + offsets) % 1.0 < duty_factor
    support = []

    for leg in LEGS:
        data = env.scene.sensors[f"contact_{leg}"].data
        if hasattr(data, "net_normal_forces_w"):
            force = as_tensor(data.net_normal_forces_w)
        else:
            force = as_tensor(data.net_forces_w)

        support.append((force[:, 0, 2] / 2.0).clamp(0, 1))

    support = torch.stack(support, dim=-1)
    score = torch.where(desired, support, 1.0 - support)
    return 0.5 * score.mean(dim=-1) + 0.5 * score.min(dim=-1).values

def leg_duration_penalty(env, max_air, max_stance):
    penalties = []

    for leg in LEGS:
        data = env.scene.sensors[f"contact_{leg}"].data
        air = as_tensor(data.current_air_time)[:, 0]
        stance = as_tensor(data.current_contact_time)[:, 0]

        excess_air = torch.relu(air - max_air) / 0.2
        excess_stance = torch.relu(stance - max_stance) / 0.3

        penalties.append((excess_air + excess_stance).clamp(max=2.0))

    return torch.stack(penalties, dim=-1).max(dim=-1).values
