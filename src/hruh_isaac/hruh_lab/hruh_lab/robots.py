"""HRUH articulation for Isaac Lab, spawned straight from the URDF.

The URDF comes from `ros2 run hruh_isaac export_isaac_urdf.py` (absolute mesh
paths, no Gazebo / ros2_control tags); override with the HRUH_URDF variable.
Isaac Lab converts it to USD once and caches it.
"""
import os
import xml.etree.ElementTree as ET

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg

from .joints import STAND_HEIGHT, STAND_POSE

HRUH_URDF = os.path.expanduser(os.environ.get("HRUH_URDF", "~/.cache/hruh/hruh_isaac.urdf"))
if not os.path.exists(HRUH_URDF):
    raise FileNotFoundError(f"{HRUH_URDF} not found: run `ros2 run hruh_isaac export_isaac_urdf.py` first")

JOINT_LIMITS = {
    joint.get("name"): (float(joint.find("limit").get("lower")), float(joint.find("limit").get("upper")))
    for joint in ET.parse(HRUH_URDF).getroot().findall("joint") if joint.get("type") == "revolute"
}


def _usd_dir(fix_base: bool) -> str:
    """USD cache folder of this exact URDF. Isaac Lab re-converts an edited URDF into a *new*
    importer folder (hruh_isaac_1, _2, ...), but every later process loads the default
    hruh_isaac/ - the first conversion. Until 2026-11-05 that meant training ran on the right
    arm's old 2.8 kg masses after the URDF said 10.8 kg. One folder per URDF content keeps
    hruh_isaac/ current."""
    import hashlib
    with open(HRUH_URDF, "rb") as f:
        digest = hashlib.sha256(f.read()).hexdigest()[:12]
    return os.path.join(os.path.dirname(HRUH_URDF), f"{'usd_fixed' if fix_base else 'usd'}_{digest}")


def _spawn(fix_base: bool) -> sim_utils.UrdfFileCfg:
    return sim_utils.UrdfFileCfg(
        asset_path=HRUH_URDF,
        fix_base=fix_base,
        merge_fixed_joints=True,                       # massless frames (cameras, palm, pelvis) fold into parents
        convert_mimic_joints_to_normal_joints=False,
        # self-collision ON: a real robot's legs, hip actuators and arms can hit each other
        # (the joint limits already keep each hip mechanism clear of itself)
        self_collision=True,
        collision_type="Convex Hull",
        usd_dir=_usd_dir(fix_base),
        activate_contact_sensors=True,
        joint_drive=sim_utils.UrdfConverterCfg.JointDriveCfg(
            gains=sim_utils.UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=0.0, damping=0.0)),
        rigid_props=sim_utils.RigidBodyPropertiesCfg(
            disable_gravity=False, retain_accelerations=False, linear_damping=0.0, angular_damping=0.0,
            max_linear_velocity=1000.0, max_angular_velocity=1000.0, max_depenetration_velocity=1.0),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=True, solver_position_iteration_count=4, solver_velocity_iteration_count=1),
    )


ACTUATORS = {
    # PD gains in N*m/rad, N*m*s/rad; effort / speed limits follow the URDF
    "legs": ImplicitActuatorCfg(
        joint_names_expr=[".*_hip_yaw_joint", ".*_hip_roll_joint", ".*_hip_pitch_joint", ".*_knee_joint"],
        effort_limit_sim={".*_hip_yaw_joint": 150.0, ".*_hip_roll_joint": 200.0,
                          ".*_hip_pitch_joint": 250.0, ".*_knee_joint": 300.0},
        velocity_limit_sim={".*_hip_.*": 8.0, ".*_knee_joint": 10.0},
        stiffness={".*_hip_yaw_joint": 150.0, ".*_hip_roll_joint": 200.0, ".*_hip_pitch_joint": 200.0,
                   ".*_knee_joint": 250.0},
        damping={".*_hip_yaw_joint": 5.0, ".*_hip_roll_joint": 5.0, ".*_hip_pitch_joint": 5.0, ".*_knee_joint": 6.0},
        armature=0.01,
    ),
    "feet": ImplicitActuatorCfg(
        joint_names_expr=[".*_ankle_pitch_joint", ".*_ankle_roll_joint", ".*_toe_joint"],
        effort_limit_sim={".*_ankle_pitch_joint": 150.0, ".*_ankle_roll_joint": 100.0, ".*_toe_joint": 40.0},
        velocity_limit_sim=10.0,
        stiffness={".*_ankle_.*": 60.0, ".*_toe_joint": 15.0},
        damping={".*_ankle_.*": 3.0, ".*_toe_joint": 0.5},
        armature=0.01,
    ),
    "arms": ImplicitActuatorCfg(
        joint_names_expr=["chest_to_.*_shoulder", ".*_shoulder_to_bisecp", ".*_bisecp_to_elbow_inword",
                          ".*_elbow_inword_to_midle", ".*_forarm_to_wrist"],
        effort_limit_sim=60.0, velocity_limit_sim=4.0, stiffness=60.0, damping=3.0, armature=0.01,
    ),
    "head": ImplicitActuatorCfg(
        joint_names_expr=["chest_to_neck", "neck_to_head"], effort_limit_sim=20.0, velocity_limit_sim=4.0,
        stiffness=30.0, damping=2.0,
    ),
    "hands": ImplicitActuatorCfg(
        joint_names_expr=[".*_thomb.*", ".*finger.*"], effort_limit_sim=10.0, velocity_limit_sim=6.0,
        stiffness=5.0, damping=0.2,
        # reflected rotor inertia of geared finger servos. Without it the 0.1-0.2 kg finger
        # segments on the 10.8 kg arm diverged at reset (66 rad/s on step 0, NaN by step 8).
        armature=0.001,
    ),
}

HRUH_CFG = ArticulationCfg(
    spawn=_spawn(fix_base=False),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, STAND_HEIGHT + 0.01), joint_pos=STAND_POSE, joint_vel={".*": 0.0}),
    soft_joint_pos_limit_factor=0.9,
    actuators=ACTUATORS,
)
"""Free-floating HRUH (locomotion, motion imitation)."""

HRUH_FIXED_CFG = HRUH_CFG.replace(
    spawn=_spawn(fix_base=True),
    init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.0, 1.0), joint_pos=STAND_POSE, joint_vel={".*": 0.0}),
)
"""Pelvis fixed in the air (arm skills without balancing)."""
