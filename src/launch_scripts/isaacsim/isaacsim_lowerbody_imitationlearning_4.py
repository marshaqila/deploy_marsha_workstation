import argparse
import numpy as np

from isaacsim import SimulationApp

parser = argparse.ArgumentParser()
parser.add_argument("--test", default=False, action="store_true", help="Run in test mode")
args, unknown = parser.parse_known_args()

simulation_app = SimulationApp({"headless": False})

import carb
from isaacsim.core.api import World
from isaacsim.core.api.robots import Robot
from isaacsim.core.utils.stage import add_reference_to_stage, get_stage_units
from isaacsim.core.utils.types import ArticulationAction
from omni.isaac.core.utils.extensions import enable_extension
from isaacsim.sensors.physics import IMUSensor
from isaacsim.core.utils.numpy.rotations import euler_angles_to_quats
from isaacsim.core.prims import Articulation

from interfaces.msg import CustomJointState
from interfaces.msg import KeyInfo
from vectornav_msgs.msg import CommonGroup

# -----------------------------------------------------------------------------
# World
# -----------------------------------------------------------------------------
my_world = World(stage_units_in_meters=1.0, physics_dt=0.005, rendering_dt=0.002)
my_world.scene.add_default_ground_plane()

enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

# -----------------------------------------------------------------------------
# ROS2
# -----------------------------------------------------------------------------
import rclpy
from sensor_msgs.msg import JointState

ACTION_DIM = 10

# -----------------------------------------------------------------------------
# Joint order definitions
# -----------------------------------------------------------------------------
# ROS / joint_planner hardware order
HW_JOINT_NAMES = [
    "R_hip_joint",
    "R_hip2_joint",
    "R_thigh_joint",
    "R_calf_joint",
    "L_hip_joint",
    "L_hip2_joint",
    "L_thigh_joint",
    "L_calf_joint",
    "L_toe_joint",
    "R_toe_joint",
]

# Isaac default order expected from USD (will also be read from humanoid.dof_names)
ISAAC_DEFAULT_ORDER = [
    "L_hip_joint",
    "R_hip_joint",
    "L_hip2_joint",
    "R_hip2_joint",
    "L_thigh_joint",
    "R_thigh_joint",
    "L_calf_joint",
    "R_calf_joint",
    "L_toe_joint",
    "R_toe_joint",
]

# -----------------------------------------------------------------------------
# Initial values stored in ISAAC ORDER
# -----------------------------------------------------------------------------
# default pose from your config, but converted to ISAAC order
joint_cmd = np.array(
    [
        0.0,          # L_hip_joint
        0.0,          # R_hip_joint
        0.0,          # L_hip2_joint
        0.0,          # R_hip2_joint
        0.21838507,   # L_thigh_joint
        0.21838507,   # R_thigh_joint
        -0.34,        # L_calf_joint
        -0.34,        # R_calf_joint
        0.121407785,  # L_toe_joint
        0.121407785,  # R_toe_joint
    ],
    dtype=np.float64,
)

# kp/kd also in ISAAC ORDER
kps = np.array(
    [
        120.2955,  # L_hip_joint
        120.2955,  # R_hip_joint
        175.8912,  # L_hip2_joint
        175.8912,  # R_hip2_joint
        187.6172,  # L_thigh_joint
        187.6172,  # R_thigh_joint
        90.0528,   # L_calf_joint
        90.0528,   # R_calf_joint
        47.9561,   # L_toe_joint
        47.9561,   # R_toe_joint
    ],
    dtype=np.float64,
)

kds = np.array(
    [
        7.7285,  # L_hip_joint
        7.7285,  # R_hip_joint
        11.3003, # L_hip2_joint
        11.3003, # R_hip2_joint
        12.0537, # L_thigh_joint
        12.0537, # R_thigh_joint
        5.7855,  # L_calf_joint
        5.7855,  # R_calf_joint
        3.0810,  # L_toe_joint
        3.0810,  # R_toe_joint
    ],
    dtype=np.float64,
)

# Transition poses in ISAAC ORDER
joint_cmd_init1 = np.array(
    [
        0.0,    # L_hip_joint
        0.0,    # R_hip_joint
        0.0,    # L_hip2_joint
        0.0,    # R_hip2_joint
        -0.78,  # L_thigh_joint
        -0.78,  # R_thigh_joint
        0.0,    # L_calf_joint
        0.0,    # R_calf_joint
        0.0,    # L_toe_joint
        0.0,    # R_toe_joint
    ],
    dtype=np.float64,
)

joint_cmd_init2 = np.array(
    [
        0.0,    # L_hip_joint
        0.0,    # R_hip_joint
        0.0,    # L_hip2_joint
        0.0,    # R_hip2_joint
        -0.78,  # L_thigh_joint
        -0.78,  # R_thigh_joint
        1.58,   # L_calf_joint
        1.58,   # R_calf_joint
        -0.78,  # L_toe_joint
        -0.78,  # R_toe_joint
    ],
    dtype=np.float64,
)

transfer_to_init1_pose = False
transfer_to_init2_pose = False
blend_alpha = 0.0

# Will be filled after robot is spawned
isaac_joint_names = None
isaac_to_hw = None

# -----------------------------------------------------------------------------
# Helpers
# -----------------------------------------------------------------------------
def clamp_nan_inf_array(arr, fallback=0.0):
    arr = np.asarray(arr, dtype=np.float64).copy()
    mask = ~np.isfinite(arr)
    arr[mask] = fallback
    return arr


def isaac_imu_to_common_group(node, imu_data, frame_id="imu_link"):
    msg = CommonGroup()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = frame_id

    quat = clamp_nan_inf_array(imu_data["orientation"])
    ang_vel = clamp_nan_inf_array(imu_data["ang_vel"])

    # Isaac quaternion assumed [w, x, y, z]
    msg.quaternion.x = float(quat[1])
    msg.quaternion.y = float(quat[2])
    msg.quaternion.z = float(quat[3])
    msg.quaternion.w = float(quat[0])

    msg.angularrate.x = float(ang_vel[0])
    msg.angularrate.y = float(ang_vel[1])
    msg.angularrate.z = float(ang_vel[2])

    return msg


# -----------------------------------------------------------------------------
# ROS callbacks
# -----------------------------------------------------------------------------
def joint_cmd_callback(msg):
    global joint_cmd, kps, kds, isaac_to_hw

    raw_cmd_hw = np.array(msg.state.position[:ACTION_DIM], dtype=np.float64)
    raw_kp_hw = np.array(msg.kp[:ACTION_DIM], dtype=np.float64)
    raw_kd_hw = np.array(msg.kd[:ACTION_DIM], dtype=np.float64)

    # before mapping is ready, ignore callback
    if isaac_to_hw is None:
        return

    # Convert HW order -> ISAAC order once here
    joint_cmd = raw_cmd_hw[isaac_to_hw]
    kps = raw_kp_hw[isaac_to_hw]
    kds = raw_kd_hw[isaac_to_hw]


def key_info_callback(msg):
    global transfer_to_init1_pose, transfer_to_init2_pose, blend_alpha

    if msg.key_event == "KEY_HOLDING_3S" and msg.key_value == "X":
        transfer_to_init2_pose = False
        transfer_to_init1_pose = True
        blend_alpha = 0.0

    if msg.key_event == "KEY_HOLDING_3S" and msg.key_value == "Y":
        transfer_to_init1_pose = False
        transfer_to_init2_pose = True
        blend_alpha = 0.0


# -----------------------------------------------------------------------------
# ROS node
# -----------------------------------------------------------------------------
rclpy.init()
node = rclpy.create_node("Humanoid_HWITL")

pub_joint_state = node.create_publisher(JointState, "/joint_states", 10)
pub_imu = node.create_publisher(CommonGroup, "vectornav/raw/common", 10)

sub_joint_feedback = node.create_subscription(CustomJointState, "/joint_cmds", joint_cmd_callback, 10)
sub_key_info = node.create_subscription(KeyInfo, "/key_info", key_info_callback, 10)

# -----------------------------------------------------------------------------
# Spawn robot
# -----------------------------------------------------------------------------
humanoid_asset_path = "/home/humanoid2/Marsha/ros2_ws/src/launch_scripts/isaacsim/ChangeIMU_Original/change_leg_limit.usd"

add_reference_to_stage(usd_path=humanoid_asset_path, prim_path="/World/Humanoid")
humanoid: Robot = my_world.scene.add(Robot(prim_path="/World/Humanoid", name="my_humanoid"))

humanoid.set_world_pose(
    position=np.array([0.0, 0.0, 0.863]) / get_stage_units(),
    orientation=euler_angles_to_quats(np.array([0, 0, 0])),
)
humanoid.set_joint_positions(joint_cmd)
humanoid.set_joint_velocities(np.zeros_like(joint_cmd))

humanoid_articulation = Articulation(prim_paths_expr="/World/Humanoid/Pelvis")

imu_sensor: IMUSensor = my_world.scene.add(
    IMUSensor(
        prim_path="/World/Humanoid/Pelvis/imu_sensor",
        name="imu",
        translation=np.array([0, 0, 0]),
    )
)

my_world.reset()

# -----------------------------------------------------------------------------
# Build joint mapping
# -----------------------------------------------------------------------------
joint_names = humanoid.dof_names
if joint_names is not None:
    print("-" * 30)
    print("ISAAC SIM JOINT ORDER:")
    for i, name in enumerate(joint_names):
        print(f"Index {i}: {name}")
    print("-" * 30)
else:
    print("Error: Joint names still not found. Check if /World/Humanoid is a valid Articulation.")

isaac_joint_names = list(humanoid.dof_names)
hw_name_to_index = {name: i for i, name in enumerate(HW_JOINT_NAMES)}
isaac_to_hw = np.array([hw_name_to_index[name] for name in isaac_joint_names], dtype=np.int64)

print("ISAAC -> HW mapping:")
for i, name in enumerate(isaac_joint_names):
    print(f"Isaac idx {i}: {name} <- HW idx {isaac_to_hw[i]}")

# -----------------------------------------------------------------------------
# Controller init
# -----------------------------------------------------------------------------
humanoid.get_articulation_controller().set_gains(kps, kds)

joint_states = JointState()
joint_states.name = isaac_joint_names

joint_cmd_applied = joint_cmd.copy()
reset_needed = False
debug_counter = 0

# -----------------------------------------------------------------------------
# Main loop
# -----------------------------------------------------------------------------
while simulation_app.is_running():
    my_world.step(render=True)

    if my_world.is_stopped() and not reset_needed:
        reset_needed = True

    if my_world.is_playing():
        if reset_needed:
            my_world.reset()
            reset_needed = False

        current_time = node.get_clock().now().to_msg()

        # joint_cmd, kps, kds are already in ISAAC order
        joint_cmd_applied = joint_cmd.copy()

        if transfer_to_init1_pose:
            print("Transfer to init1 pose:", transfer_to_init1_pose, "Blend alpha:", blend_alpha)
            blend_alpha += 0.001
            blend_alpha = min(blend_alpha, 1.0)
            joint_cmd_applied = joint_cmd * (1 - blend_alpha) + joint_cmd_init1 * blend_alpha

        if transfer_to_init2_pose:
            print("Transfer to init2 pose:", transfer_to_init2_pose, "Blend alpha:", blend_alpha)
            blend_alpha += 0.001
            blend_alpha = min(blend_alpha, 1.0)
            joint_cmd_applied = joint_cmd_init1 * (1 - blend_alpha) + joint_cmd_init2 * blend_alpha

        debug_counter += 1
        if debug_counter % 200 == 0:
            print("Isaac-order cmd:", joint_cmd.tolist())
            print("Isaac-order kp:", kps.tolist())
            print("Isaac-order kd:", kds.tolist())

        humanoid.get_articulation_controller().set_gains(kps, kds)
        humanoid.get_articulation_controller().apply_action(
            ArticulationAction(joint_positions=joint_cmd_applied)
        )

        # Joint state feedback
        joint_states.header.stamp = current_time
        joint_states.position = humanoid.get_joint_positions().tolist()
        joint_states.velocity = humanoid.get_joint_velocities().tolist()
        pub_joint_state.publish(joint_states)

        # IMU publish
        imu_data = imu_sensor.get_current_frame()
        vn_msg = isaac_imu_to_common_group(
            node=node,
            imu_data=imu_data,
            frame_id="imu_sensor",
        )
        pub_imu.publish(vn_msg)

        rclpy.spin_once(node, timeout_sec=0.0)

simulation_app.close()