# Custom quadruped (4 legs x hip/thigh/knee, ~2.03 kg) for Isaac Lab 6.1.11 (tag perf-2026-06-24).
#
# Loads quadruped_walk.urdf directly: Isaac Lab converts it to USD on first use and caches the result
# in <QUADRUPED_DIR>/usd (re-converted automatically if the URDF changes).

import os

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg
from isaaclab.sim.converters import UrdfConverterCfg

# Folder holding quadruped_walk.urdf AND its meshes/ folder (copy the whole Quadruped_Full_Test folder).
# Override without editing this file:  export QUADRUPED_DIR=/some/other/path
QUADRUPED_DIR = os.environ.get("QUADRUPED_DIR", os.path.expanduser("~/quadruped/Quadruped_Full_Test"))
QUADRUPED_URDF = os.path.join(QUADRUPED_DIR, "quadruped_walk.urdf")
QUADRUPED_USD_DIR = os.path.join(QUADRUPED_DIR, "usd")

# ---------------------------------------------------------------------------------------------
# PLACEHOLDER ACTUATOR VALUES - replace with real servo data when you have it.
#   effort   [N*m]       maximum joint torque
#   velocity [rad/s]     maximum joint speed
#   stiffness [N*m/rad]  PD position gain; damping [N*m*s/rad] PD velocity gain
#   armature [kg*m^2]    extra rotor/gearbox inertia seen at the joint (keeps the PD loop well behaved)
# ---------------------------------------------------------------------------------------------
EFFORT_LIMIT = 3.0
VELOCITY_LIMIT = 10.0
STIFFNESS = 8.0
DAMPING = 0.15
ARMATURE = 0.001

QUADRUPED_CFG = ArticulationCfg(
    spawn=sim_utils.UrdfFileCfg(
        asset_path=QUADRUPED_URDF,
        usd_dir=QUADRUPED_USD_DIR,
        fix_base=False,  # floating base: the robot must be free to stand and walk
        merge_fixed_joints=False,
        self_collision=False,
        activate_contact_sensors=True,
        # The drive values written into the USD are overridden by the actuator config below.
        joint_drive=UrdfConverterCfg.JointDriveCfg(
            gains=UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=STIFFNESS, damping=DAMPING),
            target_type="position",
        ),
        rigid_props=sim_utils.RigidBodyPropertiesCfg(
            disable_gravity=False,
            retain_accelerations=False,
            linear_damping=0.0,
            angular_damping=0.0,
            max_linear_velocity=1000.0,
            max_angular_velocity=1000.0,
            max_depenetration_velocity=1.0,
        ),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=False, solver_position_iteration_count=4, solver_velocity_iteration_count=0
        ),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        # Standing: trunk origin is ~0.106 m above the ground, spawned slightly higher so it settles.
        pos=(0.0, 0.0, 0.12),
        # Standing joint angles [rad] from the inverse kinematics used in the PyBullet demo
        # (stance height 0.105 m, foot under the thigh pivot). Left and right differ because the
        # CAD reference pose is slightly asymmetric - do not mirror them.
        joint_pos={
            ".*_hip_joint": 0.0,
            "(FL|RL)_thigh_joint": 0.1163,
            "(FR|RR)_thigh_joint": 0.1497,
            "(FL|RL)_knee_joint": 0.0372,
            "(FR|RR)_knee_joint": -0.2253,
        },
        joint_vel={".*": 0.0},
    ),
    soft_joint_pos_limit_factor=0.9,
    actuators={
        "legs": ImplicitActuatorCfg(
            joint_names_expr=[".*_hip_joint", ".*_thigh_joint", ".*_knee_joint"],
            effort_limit_sim=EFFORT_LIMIT,
            velocity_limit_sim=VELOCITY_LIMIT,
            stiffness=STIFFNESS,
            damping=DAMPING,
            armature=ARMATURE,
        ),
    },
)
"""Configuration of the custom quadruped using an implicit PD actuator model."""
