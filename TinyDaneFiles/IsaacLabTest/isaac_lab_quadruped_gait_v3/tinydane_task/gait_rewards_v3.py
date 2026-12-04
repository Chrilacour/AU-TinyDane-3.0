"""TinyDane reference gait, derived from walk_pybullet.py and quadruped_walk.urdf.

Reference coordinates are trunk-oriented, relative to the nominal thigh pivot.
The foot is the center of the URDF collision sphere. No world-space clearance
or ground-relative sliding is inferred from this reward.
"""
import math
import torch

from .gait_rewards import as_tensor, cycle_phase

LEGS = ("FL", "FR", "RL", "RR")
JOINTS = tuple(f"{leg}_{part}_joint" for leg in LEGS
               for part in ("hip", "thigh", "knee"))
FREQ = 2.0
DUTY = 0.60
HEIGHT = 0.105
LIFT = 0.025

GEOMETRY = {'thigh': [[0.0293, 0.04415, -1.91230097703e-07],
           [0.0293, -0.04215, 8.67361737988e-16],
           [-0.0387, 0.04415, -1.91230096844e-07],
           [-0.0387, -0.04215, 5.46437894933e-16]],
 'knee': [[-0.0576880581674, -6.93889390391e-17, -0.0539730297915],
          [-0.0558614357137, -2.77555756156e-17, -0.0558614357137],
          [-0.0576880581675, 8.32667268469e-16, -0.0539730297915],
          [-0.0558614357137, 6.66133814775e-16, -0.0558614357137]],
 'foot': [[0.0716963116249, -0.0169820944533, -0.0476857291092],
          [0.0589988717068, 0.0151, -0.062732276319],
          [0.0716963116249, -0.0169820944533, -0.0476857291092],
          [0.0589988717068, 0.0151, -0.062732276319]],
 'l1': [0.07899999999999666, 0.07899999999994732, 0.07900000000006968, 0.07899999999994732],
 'l2': [0.08610627074313912, 0.08611739287065542, 0.08610627074313912, 0.08611739287065542],
 'a1': [-2.389452795242105, -2.356194490192345, -2.3894527952429696, -2.356194490192345],
 'a2': [-0.5869221572196712, -0.8160578160952161, -0.5869221572196712, -0.8160578160952161]}

def constants(like):
    return {key: like.new_tensor(value) for key, value in GEOMETRY.items()}


def reference(phase, vx, g):
    """Return ideal foot locations and joint angles; shape (N, 4, 3)."""
    ph = (phase[:, None] + phase.new_tensor([0., .5, .5, 0.])) % 1.
    # Stance foot speed relative to body equals commanded forward speed.
    stride = vx.clamp(0., .20)[:, None] * DUTY / FREQ
    u = ((ph - DUTY) / (1. - DUTY)).clamp(0., 1.)
    swing_x = -stride/2 + stride*(u - torch.sin(2*math.pi*u)/(2*math.pi))
    stance_x = stride/2 - stride * ph / DUTY
    x = torch.where(ph < DUTY, stance_x, swing_x)
    z = torch.where(ph < DUTY, torch.full_like(ph, -HEIGHT),
                    -HEIGHT + LIFT*(1. - torch.cos(2*math.pi*u))/2)
    y = (g["knee"][:, 1] + g["foot"][:, 1]).expand_as(x)
    xyz = torch.stack((x, y, z), dim=-1)

    l1, l2 = g["l1"], g["l2"]
    cg = ((x*x + z*z - l1*l1 - l2*l2)/(2*l1*l2)).clamp(-1., 1.)
    bend = torch.acos(cg)
    A = torch.atan2(z, x) - torch.atan2(l2*torch.sin(bend),
                                       l1 + l2*torch.cos(bend))
    q1 = (g["a1"] - A + math.pi) % (2*math.pi) - math.pi
    q2 = (g["a2"] - g["a1"] - bend + math.pi) % (2*math.pi) - math.pi
    q = torch.stack((torch.zeros_like(q1), q1, q2), dim=-1)
    return xyz, q


def ry(q, v):
    c, s = torch.cos(q), torch.sin(q)
    x, y, z = v.unbind(-1)
    return torch.stack((c*x+s*z, y.expand_as(q), -s*x+c*z), dim=-1)


def rx(q, v):
    c, s = torch.cos(q), torch.sin(q)
    x, y, z = v.unbind(-1)
    return torch.stack((x, c*y-s*z, s*y+c*z), dim=-1)


def foot_fk(q, g):
    """URDF forward kinematics relative to nominal (hip=0) thigh pivot."""
    hip, thigh, knee = q.unbind(-1)
    local = g["thigh"] + ry(thigh, g["knee"]) + ry(thigh+knee, g["foot"])
    return rx(hip, local) - g["thigh"]


def reference_state(env):
    robot = env.scene["robot"]
    all_q = as_tensor(robot.data.joint_pos)
    # Resolve by name, not by assumptions about simulator DOF ordering.
    ids = [robot.joint_names.index(name) for name in JOINTS]
    q = all_q[:, ids].reshape(-1, 4, 3)
    g = constants(q)
    phase = cycle_phase(env, FREQ).to(q)
    vx = as_tensor(env.command_manager.get_command("base_velocity"))[:, 0].to(q)
    xyz, ref_q = reference(phase, vx, g)
    return q, ref_q, foot_fk(q, g), xyz, vx > 0.1


def reference_foot_reward(env, std=0.025):
    q, ref_q, actual, target, moving = reference_state(env)
    score = torch.exp(-((actual-target).square().sum(dim=-1))/(std*std))
    # Keep an incentive to track the reference on every leg.
    return (0.5*score.mean(dim=-1) + 0.5*score.min(dim=-1).values)*moving.float()


def reference_joint_reward(env, std=0.30):
    q, ref_q, actual, target, moving = reference_state(env)
    # Joint reference distinguishes the intended IK branch and discourages
    # large asymmetric hip offsets, while allowing balancing corrections.
    err = (q-ref_q+math.pi) % (2*math.pi) - math.pi
    score = torch.exp(-err.square().mean(dim=-1)/(std*std))
    return score.mean(dim=-1)*moving.float()
