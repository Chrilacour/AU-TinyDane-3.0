
import math
import torch

LEGS = ("fl", "fr", "rl", "rr")


def as_tensor(value):
    if hasattr(value, "torch"):
        return value.torch
    return torch.as_tensor(value)


def cycle_phase(env, frequency):
    steps = as_tensor(env.episode_length_buf)
    return torch.remainder(
        steps.float() * env.step_dt * frequency, 1.0
    )


def gait_phase_observation(env, frequency):
    phase = cycle_phase(env, frequency)
    angle = 2.0 * math.pi * phase

    return torch.stack(
        (torch.sin(angle), torch.cos(angle)), dim=-1
    )


def diagonal_gait_reward(env, frequency, duty_factor):
    phase = cycle_phase(env, frequency)

    # FL/RR are synchronized.
    # FR/RL are shifted by half a cycle.
    offsets = phase.new_tensor([0.0, 0.5, 0.5, 0.0])

    leg_phase = torch.remainder(
        phase[:, None] + offsets, 1.0
    )

    desired_contact = leg_phase < duty_factor

    contacts = []

    for leg in LEGS:
        data = env.scene.sensors[f"contact_{leg}"].data

        if hasattr(data, "net_normal_forces_w"):
            force = as_tensor(data.net_normal_forces_w)
        else:
            force = as_tensor(data.net_forces_w)

        contact = torch.linalg.vector_norm(
            force[:, 0, :], dim=-1
        ) > 1.0

        contacts.append(contact)

    actual_contact = torch.stack(contacts, dim=-1)

    # Reward agreement with the desired contact pattern.
    reward = (
        actual_contact == desired_contact
    ).float().mean(dim=-1)

    command = as_tensor(
        env.command_manager.get_command("base_velocity")
    )

    moving = torch.linalg.vector_norm(
        command[:, :2], dim=-1
    ) > 0.1

    return reward * moving.float()
