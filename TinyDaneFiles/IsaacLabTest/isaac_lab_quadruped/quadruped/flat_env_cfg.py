# Flat-ground velocity-tracking task for the custom quadruped.
# Adapted from the built-in Unitree Go2 flat task (Isaac Lab 6.1.11, tag perf-2026-06-24).
# Every number marked "start" is a starting guess for a ~2 kg, ~0.3 m robot - tune it from training results.

from isaaclab_physx.physics import PhysxCfg

from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.sim import SimulationCfg
from isaaclab.utils.configclass import configclass

import isaaclab_tasks.manager_based.locomotion.velocity.mdp as mdp
from isaaclab_tasks.manager_based.locomotion.velocity.velocity_env_cfg import LocomotionVelocityRoughEnvCfg
from isaaclab_tasks.utils import PresetCfg

from .quadruped_cfg import QUADRUPED_CFG


@configclass
class PhysicsCfg(PresetCfg):
    default = PhysxCfg(gpu_max_rigid_patch_count=10 * 2**15)
    physx = default


@configclass
class QuadrupedFlatEnvCfg(LocomotionVelocityRoughEnvCfg):
    sim: SimulationCfg = SimulationCfg(physics=PhysicsCfg())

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
        self.rewards.feet_air_time.params["sensor_cfg"].body_names = ".*_calf"
        self.rewards.feet_air_time.params["threshold"] = 0.2
        self.rewards.feet_air_time.weight = 0.25
        self.rewards.undesired_contacts = None
        self.rewards.flat_orientation_l2.weight = -2.5
        self.rewards.dof_torques_l2.weight = -0.002  # torques here are ~10x smaller than Go2's
        self.rewards.track_lin_vel_xy_exp.weight = 1.5
        self.rewards.track_ang_vel_z_exp.weight = 0.75
        self.rewards.dof_acc_l2.weight = -2.5e-7

        # -- terminations: episode ends when the trunk touches the ground
        self.terminations.base_contact.params["sensor_cfg"].body_names = "trunk"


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
