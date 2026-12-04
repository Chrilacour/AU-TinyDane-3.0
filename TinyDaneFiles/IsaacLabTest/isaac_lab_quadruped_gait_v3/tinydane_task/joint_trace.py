import csv
from .diagnostics import tensor

def attach_joint_trace(env):
    robot = env.scene["robot"]
    names = list(robot.joint_names)
    original_step = env.step
    steps = 0

    with open("joint_trace.csv", "w") as f:
        csv.writer(f).writerow(
            ["step", "time"] +
            [f"{n}_pos" for n in names] +
            [f"{n}_target" for n in names] +
            [f"{n}_vel" for n in names]
        )

    def trace_step(actions):
        nonlocal steps
        result = original_step(actions)
        steps += 1

        if steps < 1000:
            q = tensor(robot.data.joint_pos)[0].tolist()
            target = tensor(robot.data.joint_pos_target)[0].tolist()
            dq = tensor(robot.data.joint_vel)[0].tolist()

            with open("joint_trace.csv", "a") as f:
                csv.writer(f).writerow(
                    [steps, steps * env.step_dt] + q + target + dq
                )

        return result

    env.step = trace_step
