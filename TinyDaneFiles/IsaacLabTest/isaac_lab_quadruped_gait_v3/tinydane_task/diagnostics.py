
import torch

def tensor(value):
    return value.torch if hasattr(value, "torch") else torch.as_tensor(value)

def attach_diagnostics(env):
    original_step = env.step
    steps = 0
    resets = 0

    def diagnostic_step(actions):
        nonlocal steps, resets

        result = original_step(actions)
        steps += 1

        resets += int((tensor(result[2]) | tensor(result[3])).sum().item())

        if steps % 7 == 0:
            robot = env.scene["robot"]
            height = tensor(robot.data.root_link_pos_w)[0, 2].item()

            forces = {}
            for name in ("contact_forces", "contact_fl", "contact_fr",
                         "contact_rl", "contact_rr"):

                data = env.scene.sensors[name].data
                if hasattr(data, "net_normal_forces_w"):
                    force = tensor(data.net_normal_forces_w)
                else:
                    force = tensor(data.net_forces_w)

                forces[name] = force[0, 0, 2].item()

            total = sum(forces[n] for n in forces if n != "contact_forces")

            print(
                f"[DIAG] Step={steps} "
                f"Height={height:.3f} m "
                f"Resets={resets} "
                f"FL={forces['contact_fl']:.2f} N "
                f"FR={forces['contact_fr']:.2f} N "
                f"RL={forces['contact_rl']:.2f} N "
                f"RR={forces['contact_rr']:.2f} N "
                f"Trunk={forces['contact_forces']:.2f} N "
                f"Feet_total={total:.2f} N",
                flush=True
            )

        return result

    env.step = diagnostic_step

    from .joint_trace import attach_joint_trace
    attach_joint_trace(env)
