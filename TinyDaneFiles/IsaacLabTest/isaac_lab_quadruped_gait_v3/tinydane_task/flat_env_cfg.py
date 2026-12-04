from .gait_rewards_v3 import reference_foot_reward, reference_joint_reward
from .gait_rewards_v2 import balanced_gait_reward, leg_duration_penalty
# Flat-ground velocity-tracking task for the custom quadruped.
# Adapted from the built-in Unitree Go2 flat task (Isaac Lab 6.1.11, tag perf-2026-06-24).
# Every number marked "start" is a starting guess for a ~2 kg, ~0.3 m robot - tune it from training results.

from isaaclab_physx.physics import PhysxCfg
from isaaclab_physx.sensors import ContactSensorCfg as PhysXContactSensorCfg

from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.sim import SimulationCfg
from isaaclab.utils.configclass import configclass

import isaaclab_tasks.manager_based.locomotion.velocity.mdp as mdp
from isaaclab_tasks.manager_based.locomotion.velocity.velocity_env_cfg import LocomotionVelocityRoughEnvCfg, MySceneCfg
from isaaclab_tasks.utils import PresetCfg

from .quadruped_cfg import QUADRUPED_CFG

from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import ObservationTermCfg as ObsTerm

from .gait_rewards import (
    gait_phase_observation,
    diagonal_gait_reward,
)



# Exact rigid-body paths from the workstation's USD traversal. Each sensor
# observes ONE body, avoiding the old backend's shared-parent assumption.
ROBOT_ROOT = "{ENV_REGEX_NS}/Robot/Geometry/trunk"
LEGS = ("FL", "FR", "RL", "RR")

def calf_sensor(leg):
    return PhysXContactSensorCfg(
        prim_path=f"{ROBOT_ROOT}/{leg}_hip/{leg}_thigh/{leg}_calf",
        history_length=3, track_air_time=True,
    )

@configclass
class TinyDaneSceneCfg(MySceneCfg):
    contact_forces: PhysXContactSensorCfg = PhysXContactSensorCfg(
        prim_path=ROBOT_ROOT, history_length=3, track_air_time=True,
    )
    contact_fl: PhysXContactSensorCfg = calf_sensor("FL")
    contact_fr: PhysXContactSensorCfg = calf_sensor("FR")
    contact_rl: PhysXContactSensorCfg = calf_sensor("RL")
    contact_rr: PhysXContactSensorCfg = calf_sensor("RR")

def four_feet_air_time(env, command_name, threshold, fl, fr, rl, rr):
    # The original reward is additive over feet; this is the same sum over
    # four independent sensor views, using the installed reward function.
    return sum(mdp.feet_air_time(env, command_name, cfg, threshold)
               for cfg in (fl, fr, rl, rr))


@configclass
class PhysicsCfg(PresetCfg):
    default = PhysxCfg(gpu_max_rigid_patch_count=10 * 2**15)
    physx = default




from isaaclab.managers import TerminationTermCfg as DoneTerm

def low_base_height(env, minimum_height):
    height = env.scene["robot"].data.root_link_pos_w
    if hasattr(height, "torch"):
        height = height.torch
    return height[:, 2] < minimum_height

@configclass
class QuadrupedFlatEnvCfg(LocomotionVelocityRoughEnvCfg):
    sim: SimulationCfg = SimulationCfg(physics=PhysicsCfg())
    scene: TinyDaneSceneCfg = TinyDaneSceneCfg(num_envs=64, env_spacing=2.5)

    def __post_init__(self):
        # post init of parent
        super().__post_init__()

        # -- robot
        self.scene.robot = QUADRUPED_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")

        # -- flat ground, no height scan, no terrain curriculum
        self.scene.terrain.terrain_type = "plane"
        self.scene.terrain.terrain_generator = None
        self.scene.height_scanner = None
        self.observations.policy.height_scan = None
        self.curriculum.terrain_levels = None

        # -- commands: slow, because the robot is small (m/s and rad/s)           (start)
        self.commands.base_velocity.ranges.lin_vel_x = (-0.3, 0.3)
        self.commands.base_velocity.ranges.lin_vel_y = (-0.2, 0.2)
        self.commands.base_velocity.ranges.ang_vel_z = (-0.6, 0.6)

        # -- actions: offsets [rad] around the standing pose
        self.actions.joint_pos.scale = 0.25

        # -- events: the body is called "trunk" here (Go2: "base")
        self.events.add_base_mass.params["asset_cfg"].body_names = "trunk"
        self.events.base_com = EventTerm(
            func=mdp.randomize_rigid_body_com,
            mode="startup",
            params={
                "asset_cfg": SceneEntityCfg("robot", body_names="trunk"),
                "com_range": {"x": (-0.01, 0.01), "y": (-0.01, 0.01), "z": (-0.005, 0.005)},  # [m]
            },
        )
        self.events.base_external_force_torque.params["asset_cfg"].body_names = "trunk"
        # gentler resets and pushes than Go2: this robot is 10x lighter
        self.events.reset_base.params["velocity_range"] = {
            "x": (-0.2, 0.2),
            "y": (-0.2, 0.2),
            "z": (-0.2, 0.2),
            "roll": (-0.3, 0.3),
            "pitch": (-0.3, 0.3),
            "yaw": (-0.3, 0.3),
        }
        self.events.push_robot.params["velocity_range"] = {"x": (-0.2, 0.2), "y": (-0.2, 0.2)}

        # -- rewards
        # feet are the calf links (the foot sphere is part of the calf); a trot swing lasts ~0.2 s
        self.rewards.feet_air_time.func = four_feet_air_time
        self.rewards.feet_air_time.params = {
            "command_name": "base_velocity", "threshold": 0.2,
            **{leg.lower(): SceneEntityCfg(f"contact_{leg.lower()}", body_names=f"{leg}_calf")
               for leg in LEGS},
        }
        for leg in LEGS:
            getattr(self.scene, f"contact_{leg.lower()}").update_period = self.sim.dt
        self.rewards.feet_air_time.weight = 0.25
        self.rewards.undesired_contacts = None
        self.rewards.flat_orientation_l2.weight = -2.5
        self.rewards.dof_torques_l2.weight = -0.002  # torques here are ~10x smaller than Go2's
        self.rewards.track_lin_vel_xy_exp.weight = 1.5
        self.rewards.track_ang_vel_z_exp.weight = 0.75
        self.rewards.dof_acc_l2.weight = -2.5e-7

        # -- terminations: episode ends when the trunk touches the ground
        self.terminations.base_contact.params["sensor_cfg"].body_names = "trunk"

        # -- Simplified forward-walking training
        cmd = self.commands.base_velocity

        cmd.heading_command = False
        cmd.rel_heading_envs = 0.0
        cmd.rel_standing_envs = 0.0

        cmd.ranges.lin_vel_x = (0.15, 0.20)
        cmd.ranges.lin_vel_y = (0.0, 0.0)
        cmd.ranges.ang_vel_z = (0.0, 0.0)
        cmd.debug_vis = False

        # Disable randomisation and disturbances
        self.events.add_base_mass = None
        self.events.base_com = None
        self.events.physics_material = None
        self.events.base_external_force_torque = None
        self.events.push_robot = None

        # Start from the validated standing pose
        self.events.reset_base.params["pose_range"] = {}
        self.events.reset_base.params["velocity_range"] = {}

        self.events.reset_robot_joints.params["position_range"] = (1.0, 1.0)
        self.events.reset_robot_joints.params["velocity_range"] = (0.0, 0.0)

        self.observations.policy.enable_corruption = False
        self.actions.joint_pos.use_default_offset = True

        # Increase incentive to follow forward commands
        self.rewards.track_lin_vel_xy_exp.weight = 2.5
        self.rewards.track_lin_vel_xy_exp.params["std"] = 0.15

        # -- Improved diagonal trot
        self.actions.joint_pos.scale = {
            ".*_hip_joint": 0.25,
            ".*_thigh_joint": 0.50,
            ".*_knee_joint": 0.50,
        }

        # Encourage longer and smoother movements.
        self.rewards.feet_air_time.weight = 0.0
        self.rewards.feet_air_time.params["threshold"] = 0.15
        self.rewards.action_rate_l2.weight = -0.03
        self.rewards.dof_pos_limits.weight = -1.0

        # Give the policy information about gait timing.
        self.observations.policy.gait_phase = ObsTerm(
            func=gait_phase_observation,
            params={"frequency": 2.0},
        )

        # Encourage coordinated diagonal stepping.
        self.rewards.leg_duration = RewTerm(
            func=leg_duration_penalty, weight=-1.5,
            params=dict(max_air=0.35, max_stance=0.45))
        self.rewards.reference_foot = RewTerm(
            func=reference_foot_reward, weight=2.0,
            params={"std": 0.025},
        )
        self.rewards.reference_joint = RewTerm(
            func=reference_joint_reward, weight=1.0,
            params={"std": 0.30},
        )

        self.rewards.diagonal_gait = RewTerm(
            func=balanced_gait_reward,
            weight=2.0,
            params={
                "frequency": 2.0,
                "duty_factor": 0.60,
            },
        )


        # End episodes if the robot collapses too far
        self.terminations.low_base_height = DoneTerm(
            func=low_base_height,
            params={"minimum_height": 0.060},
        )



@configclass
class QuadrupedFlatEnvCfg_PLAY(QuadrupedFlatEnvCfg):
    def __post_init__(self) -> None:
        # post init of parent
        super().__post_init__()

        # make a smaller scene for play
        self.scene.num_envs = 50
        self.scene.env_spacing = 2.5
        # disable randomization for play
        self.observations.policy.enable_corruption = False
        # remove random pushing event
        self.events.base_external_force_torque = None
        self.events.push_robot = None


@configclass
class QuadrupedStandingEnvCfg(QuadrupedFlatEnvCfg_PLAY):
    def __post_init__(self):
        super().__post_init__()
        self.scene.num_envs = 1
        # Remove inherited random perturbations only for the standing test.
        self.events.add_base_mass = None
        self.events.base_com = None
        self.events.physics_material = None
        self.events.reset_base.params["pose_range"] = {}
        self.events.reset_base.params["velocity_range"] = {}
        self.events.reset_robot_joints.params["position_range"] = (1.0, 1.0)
        self.events.reset_robot_joints.params["velocity_range"] = (0.0, 0.0)
        self.commands.base_velocity.heading_command = False
        self.commands.base_velocity.rel_heading_envs = 0.0
        self.commands.base_velocity.rel_standing_envs = 1.0
        self.commands.base_velocity.ranges.lin_vel_x = (0.0, 0.0)
        self.commands.base_velocity.ranges.lin_vel_y = (0.0, 0.0)
        self.commands.base_velocity.ranges.ang_vel_z = (0.0, 0.0)
        self.actions.joint_pos.use_default_offset = True
