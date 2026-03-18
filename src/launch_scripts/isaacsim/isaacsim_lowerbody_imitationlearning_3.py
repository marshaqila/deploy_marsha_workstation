import argparse

from isaacsim import SimulationApp

parser = argparse.ArgumentParser()
parser.add_argument("--test", default=False, action="store_true", help="Run in test mode")
args, unknown = parser.parse_known_args()


simulation_app = SimulationApp({"headless": False})

import carb
import numpy as np
from isaacsim.core.api import World
from isaacsim.core.api.robots import Robot
from isaacsim.core.utils.stage import add_reference_to_stage, get_stage_units
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.core.prims import SingleXFormPrim
# from isaacsim.core.prims.articulation import Articulation
from omni.isaac.core.utils.extensions import enable_extension
from omni.isaac.dynamic_control import _dynamic_control
from isaacsim.sensors.physics import IMUSensor
from isaacsim.core.utils.numpy.rotations import quats_to_rot_matrices, euler_angles_to_quats
from isaacsim.core.prims import Articulation
from interfaces.msg import CustomJointState
from interfaces.msg import KeyInfo
from vectornav_msgs.msg import CommonGroup
my_world = World(stage_units_in_meters=1.0, physics_dt = 0.005, rendering_dt = 0.002)
my_world.scene.add_default_ground_plane()

# enable ROS bridge extension
enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

import rclpy
from sensor_msgs.msg import JointState, Imu
from std_msgs.msg import Float32MultiArray

ACTION_DIM = 10
# joint_cmd_init1 = np.array([0, 0, 0, 0, -0.0, -0.0, 1.58, 1.58, -0.78, -0.78])
joint_cmd_init1 = np.array([0, 0, 0, 0, -0.78, -0.78, 0.0, 0.0, 0.0, 0.0])
# joint_cmd_init2 = np.array([0, 0, 0, 0, 0.25, 0.25, -0.55, -0.55, 0.30, 0.30])
# joint_cmd_init2 = np.array([0, 0, 0, 0, 0.30, 0.30, -0.75, -0.75, 0.40, 0.40]) #coba2
# joint_cmd_init2 = np.array([0, 0, 0, 0, -0.78, -0.78, 0.95, 0.95, -0.50, -0.50])
# joint_cmd_init2 = np.array([
#     0.0, 0.0,      # Hip Yaw
#     0.0, 0.0,      # Hip Roll
#     -1.1, -1.1,    # Thigh Pitch (Lebih condong ke depan dari -0.78)
#     1.4, 1.4,      # Knee/Calf (Lebih menekuk)
#     -0.3, -0.3     # Toe/Ankle (Sesuaikan agar kaki tidak jinjit/nonggeng)
# ])
joint_cmd_init2 = np.array([0, 0, 0, 0, -0.78, -0.78, 1.58, 1.58, -0.78, -0.78])

# joint_cmd = np.array([0, 0, 0, 0, -0.0, -0.0, 0.0, 0.0, -0.0, -0.0])
joint_cmd = np.array([0.0, 0.0, 0.21838507, -0.34, 0.0, 0.0, 0.21838507, -0.34, 0.121407785, 0.121407785], dtype=np.float64)
# kps = np.array([10000, 10000, 10000, 10000, 100000, 100000, 10000, 10000, 10000, 10000])
# kds = np.array([10, 10, 10, 10, 10, 10, 10, 10, 10, 10])
kps = np.array([120.2955, 120.2955, 175.8912, 175.8912, 187.6172, 187.6172, 90.0528, 90.0528, 47.9561, 47.9561], dtype=np.float64)
kds = np.array([7.7285, 7.7285, 11.3003, 11.3003, 12.0537, 12.0537, 5.7855, 5.7855, 3.0810, 3.0810], dtype=np.float64)
transfer_to_init1_pose = False
transfer_to_init2_pose = False
blend_alpha = 0.0

def joint_cmd_callback(msg):
    # For general, the velocity field is used as pds gains
    global joint_cmd, kps, kds, ACTION_DIM
    joint_cmd = np.array(msg.state.position[:ACTION_DIM], dtype=np.float64)
    kps = np.array(msg.kp[:ACTION_DIM], dtype=np.float64)
    kds = np.array(msg.kd[:ACTION_DIM], dtype=np.float64)
    # joint_cmd = np.array(msg.state.position)
    # kps = np.array(msg.kp[:ACTION_DIM])
    # kds = np.array(msg.kd[:ACTION_DIM])

def key_info_callback(msg):
    global transfer_to_init1_pose, transfer_to_init2_pose, blend_alpha

    # Chỉ trigger khi giữ nút X đủ 3 giây
    if msg.key_event == "KEY_HOLDING_3S" and msg.key_value == "X":
        transfer_to_init2_pose = False
        transfer_to_init1_pose = True
        blend_alpha = 0.0
    
    if msg.key_event == "KEY_HOLDING_3S" and msg.key_value == "Y":
        transfer_to_init1_pose = False
        transfer_to_init2_pose = True
        blend_alpha = 0.0

def clamp_nan_inf_array(arr, fallback=0.0):
    """Replace NaN/Inf in a numpy array."""
    arr = np.asarray(arr, dtype=np.float64).copy()
    mask = ~np.isfinite(arr)
    arr[mask] = fallback
    return arr

def isaac_imu_to_common_group(node, imu_data, frame_id="imu_link"):
    """
    Bridge Isaac Sim IMUSensor output dict -> vectornav_msgs/CommonGroup

    Assumption:
    - imu_data["orientation"] is scalar-first quaternion: [w, x, y, z]
      This is the common convention in Isaac Sim helper utilities.
    - imu_data["ang_vel"] is angular velocity in sensor/body frame
    - imu_data["lin_acc"] is linear acceleration in sensor/body frame
    - humanoid.get_linear_velocity() returns world-frame linear velocity

    If your CommonGroup.msg has different field names, only edit this function.
    """
    msg = CommonGroup()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = frame_id

    # ----- Read raw Isaac IMU dict -----
    quat = clamp_nan_inf_array(imu_data["orientation"])
    ang_vel = clamp_nan_inf_array(imu_data["ang_vel"])

    # Isaac Sim quaternion is assumed [w, x, y, z]
    # ROS / VectorNav-style message fields are x, y, z, w
    msg.quaternion.x = float(quat[1])
    msg.quaternion.y = float(quat[2])
    msg.quaternion.z = float(quat[3])
    msg.quaternion.w = float(quat[0])

    msg.angularrate.x = float(ang_vel[0])
    msg.angularrate.y = float(ang_vel[1])
    msg.angularrate.z = float(ang_vel[2])

    return msg

# ROS2 node and publishers and subscribers
rclpy.init()
node = rclpy.create_node('Humanoid_HWITL')
pub_joint_state = node.create_publisher(JointState, '/joint_states', 10)
# pub_body_pose = node.create_publisher(Float32MultiArray, '/body_pose_feedback', 10)
# pub_body_vel = node.create_publisher(Float32MultiArray, '/body_vel_feedback', 10)
sub_joint_feedback = node.create_subscription(CustomJointState, '/joint_cmds', joint_cmd_callback, 10)
sub_key_info = node.create_subscription(KeyInfo, '/key_info', key_info_callback, 10)
pub_imu = node.create_publisher(CommonGroup, 'vectornav/raw/common', 10)
rate = node.create_rate(50, node.get_clock())

# Spawn Humanoid, set initial pose, initialize controller
# humanoid_asset_path = "/home/humanoid/HoangAnh/sandbox_ws/src/launch_scripts/isaacsim/ChangeIMU_Original/change_leg_limit.usd"
humanoid_asset_path = "/home/humanoid2/Marsha/ros2_ws/src/launch_scripts/isaacsim/ChangeIMU_Original/change_leg_limit.usd"

add_reference_to_stage(usd_path=humanoid_asset_path, prim_path="/World/Humanoid")
humanoid: Robot = my_world.scene.add(Robot(prim_path="/World/Humanoid", name="my_humanoid"))


humanoid.set_world_pose(position=np.array([0.0, 0.0, 0.863]) / get_stage_units()
                        , orientation=euler_angles_to_quats(np.array([0, 0, 0])))
humanoid.set_joint_positions(joint_cmd)
humanoid.set_joint_velocities(np.zeros_like(joint_cmd))

# Step the simulation for a few steps to let everything settle
# for _ in range(600):               # 30 bước * 0.005s = 0.15s
#     my_world.step(render=False)

humanoid_articulation = Articulation(prim_paths_expr="/World/Humanoid/Pelvis")
# humanoid_articulation.set_joint_positions(np.array([0.0, 0.0, 0.0, 0.0, -0.2, -0.2, 0.25, 0.25, 0.0, 0.0]))
# humanoid_articulation.set_friction_coefficients(np.array([0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5]))

imu_sensor: IMUSensor = my_world.scene.add(
    IMUSensor(
        prim_path="/World/Humanoid/Pelvis/imu_sensor",

        # prim_path="/World/Humanoid/base/imu_sensor",
        name="imu",
        # frequency=100,
        translation=np.array([0, 0, 0]),
    )
)


my_world.reset()
# Now that the world has reset, the robot's joints are initialized
joint_names = humanoid.dof_names
if joint_names is not None:
    print("-" * 30)
    print("ISAAC SIM JOINT ORDER:")
    for i, name in enumerate(joint_names):
        print(f"Index {i}: {name}")
    print("-" * 30)
else:
    print("Error: Joint names still not found. Check if /World/Humanoid is a valid Articulation.")
# Hardware order from joint_planner output
hw_joint_names = [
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

isaac_joint_names = list(humanoid.dof_names)
hw_name_to_index = {name: i for i, name in enumerate(hw_joint_names)}
isaac_to_hw = [hw_name_to_index[name] for name in isaac_joint_names]

print("ISAAC -> HW mapping:")
for i, name in enumerate(isaac_joint_names):
    print(f"Isaac idx {i}: {name} <- HW idx {isaac_to_hw[i]}")

humanoid.get_articulation_controller().set_gains(kps, kds)
joint_states = JointState()
# joint_states.name = ["L_hip_joint",   yaw
#                      "L_hip2_joint",  roll    
#                      "L_thigh_joint", pitch
#                      "L_calf_joint",  knee
#                      "L_toe_joint",   toe
#                      "R_hip_joint", 
#                      "R_hip2_joint", 
#                      "R_thigh_joint", 
#                      "R_calf_joint", 
#                      "R_toe_joint"]
### Thu tu nay khong dung, thu tu dung theo USD file phai la nhu duoi day co
# joint_states.name = ["L_hip_joint",       yaw
#                      "R_hip_joint",       
#                      "L_hip2_joint",      roll
#                      "R_hip2_joint",
#                      "L_thigh_joint",     pitch
#                      "R_thigh_joint",
#                      "L_calf_joint",      knee
#                      "R_calf_joint",
#                      "L_ankle_joint",     ankle
#                      "R_ankle_joint"]

joint_init = np.array([0, 0, 0, 0, 0, 0, 0, 0, 0, 0])
joint_kneel = np.array([0, 0, 0, 0, -0.5735, -0.5735, 1.147, 1.147, -0.5735, -0.5735])

joint_cmd_applied = joint_cmd.copy()
state = 0
cnt0 = 0
cnt1 = 0
reset_needed = False
debug_counter = 0

while simulation_app.is_running():
    my_world.step(render=True)
    if my_world.is_stopped() and not reset_needed:
        reset_needed = True
    if my_world.is_playing():
        if reset_needed:
            my_world.reset()
            reset_needed = False

        current_time = node.get_clock().now().to_msg()

        # if state == 0:
        #     joint_cmd = joint_init
        #     cnt0 += 1
        #     if cnt0 > 100:
        #         state = 1
        #         cnt0 = 0
        # elif state == 1:
        #     cnt1 += 1
        #     alpha = cnt1/200
        #     cnt1 = cnt1 if cnt1 < 200 else 200
        #     joint_cmd = joint_init*(1-alpha) + joint_kneel*alpha
        #     if cnt1 == 200:
        #         state = 2


        # # Set PD gains
        # humanoid.get_articulation_controller().set_gains(kps, kds)

        # if transfer_to_init1_pose:
        #     print("Transfer to init1 pose:", transfer_to_init1_pose, "Blend alpha:", blend_alpha)
        #     blend_alpha += 0.001  
        #     blend_alpha = min(blend_alpha, 1.0) 
        #     joint_cmd_applied = joint_cmd * (1 - blend_alpha) + joint_cmd_init1 * blend_alpha
        
        # if transfer_to_init2_pose:
        #     print("Transfer to init2 pose:", transfer_to_init2_pose, "Blend alpha:", blend_alpha)
        #     blend_alpha += 0.001  
        #     blend_alpha = min(blend_alpha, 1.0) 
        #     joint_cmd_applied = joint_cmd_init1 * (1 - blend_alpha) + joint_cmd_init2 * blend_alpha

        # # print("Joint cmd applied:", joint_cmd_applied)
        # # Apply joint commands
        # humanoid.get_articulation_controller().apply_action(
        #     ArticulationAction(joint_positions=joint_cmd_applied)
        # )
        # Reorder incoming HW-order cmd/kp/kd -> Isaac-order
        # joint_cmd_reordered = np.array([joint_cmd[i] for i in isaac_to_hw], dtype=np.float64)
        # kps_reordered = np.array([kps[i] for i in isaac_to_hw], dtype=np.float64)
        # kds_reordered = np.array([kds[i] for i in isaac_to_hw], dtype=np.float64)

        # joint_cmd_applied = joint_cmd_reordered.copy()

        joint_cmd_applied = joint_cmd.copy()

        if transfer_to_init1_pose:
            print("Transfer to init1 pose:", transfer_to_init1_pose, "Blend alpha:", blend_alpha)
            blend_alpha += 0.001
            blend_alpha = min(blend_alpha, 1.0)
            joint_cmd_applied = joint_cmd * (1 - blend_alpha) + joint_cmd_init1 * blend_alpha

            # joint_cmd_applied = joint_cmd_reordered * (1 - blend_alpha) + joint_cmd_init1 * blend_alpha

        if transfer_to_init2_pose:
            print("Transfer to init2 pose:", transfer_to_init2_pose, "Blend alpha:", blend_alpha)
            blend_alpha += 0.001
            blend_alpha = min(blend_alpha, 1.0)
            joint_cmd_applied = joint_cmd_init1 * (1 - blend_alpha) + joint_cmd_init2 * blend_alpha
            # joint_cmd_applied = joint_cmd_init1 * (1 - blend_alpha) + joint_cmd_init2 * blend_alpha
         # Periodic debug print
        debug_counter += 1
        if debug_counter % 200 == 0:
            print("Incoming HW-order cmd:", joint_cmd.tolist())
            print("Isaac-order cmd:", joint_cmd.tolist())
            # print("Reordered Isaac-order cmd:", joint_cmd_reordered.tolist())
            print("Reordered Isaac-order kp:", kps.tolist())

        # humanoid.get_articulation_controller().set_gains(kps, kds)
        humanoid.get_articulation_controller().set_gains(kps, kds)

        humanoid.get_articulation_controller().apply_action(
            ArticulationAction(joint_positions=joint_cmd_applied)
        )
        
        # Joint states feedback
        joint_states.header.stamp = current_time
        joint_states.position = humanoid.get_joint_positions().tolist()
        joint_states.velocity = humanoid.get_joint_velocities().tolist()
        pub_joint_state.publish(joint_states)

        # # Body Pose feedback
        # body_pose_data = Float32MultiArray()
        # body_position = humanoid.get_world_pose()[0].tolist()
        # body_orientation = humanoid.get_world_pose()[1].tolist()
        # body_pose_data.data = body_position + body_orientation

        # # Body Velocity feedback
        # body_vel_data = Float32MultiArray()
        # body_angular_vel = humanoid.get_angular_velocity().tolist()
        # body_vel_data.data = body_linear_vel + body_angular_vel

        # -------------------------
        # Read Isaac IMU and bridge
        # -------------------------
        imu_data = imu_sensor.get_current_frame()

        # print("imu_data keys:", imu_data.keys())
        # print("imu orientation raw:", imu_data["orientation"])
        # print("imu ang_vel raw:", imu_data["ang_vel"])

        vn_msg = isaac_imu_to_common_group(
            node=node,
            imu_data=imu_data,
            frame_id="imu_sensor",
        )
        pub_imu.publish(vn_msg)

        rclpy.spin_once(node, timeout_sec=0.0)

simulation_app.close()