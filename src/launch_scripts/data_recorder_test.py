#!/usr/bin/env python3
"""
Data Recorder Node for Robot Testing
Subscribes to joint states, IMU data, and joint commands
Saves data to CSV and plots upon exit
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu
from interfaces.msg import CustomJointState
######s
from vectornav_msgs.msg import CommonGroup
######
import csv
import os
from datetime import datetime
import numpy as np
import matplotlib.pyplot as plt
from collections import defaultdict
#####
from scipy.spatial.transform import Rotation
import math
#####

class DataRecorder(Node):
    def __init__(self):
        super().__init__('data_recorder')
        
        # Create results directory
        self.results_dir = os.path.expanduser("~/robot_test_data")
        os.makedirs(self.results_dir, exist_ok=True)
        
        # Timestamp for filename
        self.timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.csv_file = os.path.join(self.results_dir, f"robot_data_{self.timestamp}.csv")
        
        #create an empty csv file with given header
        # Data storage
        self.data = defaultdict(list)
        self.time_start = None
        
        ######
        # IMU state machine variables
        self.imu_state = 0  # 0: init, 1: collecting data
        self.imu_signal = 0  # 0: entry, 1: waiting
        self.imu_start_time = None
        self.qx_pi = Rotation.from_rotvec([math.pi, 0, 0])
        self.q_glob_init = None
        self.q_imu_init = None
        self.q_robot_init = None
        ######
        
        # Subscribe to topics
        self.sub_joint_state = self.create_subscription(
            JointState, '/joint_states', self.joint_state_callback, 10)
    
        self.sub_joint_cmd = self.create_subscription(
            CustomJointState, '/joint_cmds', self.joint_cmd_callback, 10)
        
        #####
        self.sub_imu_data = self.create_subscription(
            CommonGroup, 'vectornav/raw/common', self.imu_callback, 10)
        #####
        
        # CSV writer
        self.csv_file_handle = None
        self.csv_writer = None
        self.header_written = False
        
        self.get_logger().info(f"Data Recorder started. Saving to {self.csv_file}")

    def joint_state_callback(self, msg):
        if self.time_start is None:
            self.time_start = self.get_clock().now().to_msg().sec + self.get_clock().now().to_msg().nanosec / 1e9
        
        current_time = self.get_clock().now().to_msg().sec + self.get_clock().now().to_msg().nanosec / 1e9
        elapsed = current_time - self.time_start
        
        self.data['time'].append(elapsed)
        self.data['joint_pos'].append(list(msg.position))
        self.data['joint_vel'].append(list(msg.velocity))

    #####
    def imu_callback(self, msg):
        """
        Convert C++ ROSDataInterface::imu_callback to Python
        Calculates projected gravity from quaternion and angular rate
        """
        # Check NaN values
        ang_nan = (np.isnan(msg.angularrate.x) or np.isnan(msg.angularrate.y) or 
                   np.isnan(msg.angularrate.z))
        quat_nan = (np.isnan(msg.quaternion.x) or np.isnan(msg.quaternion.y) or 
                    np.isnan(msg.quaternion.z) or np.isnan(msg.quaternion.w))
        if ang_nan or quat_nan:
            return
        
        # Check infinite values
        ang_inf = (np.isinf(msg.angularrate.x) or np.isinf(msg.angularrate.y) or 
                   np.isinf(msg.angularrate.z))
        quat_inf = (np.isinf(msg.quaternion.x) or np.isinf(msg.quaternion.y) or 
                    np.isinf(msg.quaternion.z) or np.isinf(msg.quaternion.w))
        if ang_inf or quat_inf:
            return
        
        # State machine for first initialization
        if self.imu_state == 0 and self.imu_signal == 0:
            self.imu_signal = 1
            return
        elif self.imu_state == 0 and self.imu_signal == 1:
            if self.imu_start_time is None:
                self.imu_start_time = datetime.now()
            elapsed = (datetime.now() - self.imu_start_time).total_seconds()
            if elapsed > 1.0:
                self.imu_state = 1
                self.imu_signal = 0
            return
        elif self.imu_state == 1 and self.imu_signal == 0:
            # Initial configuration
            q_imu_init = Rotation.from_quat([msg.quaternion.x, msg.quaternion.y, 
                                              msg.quaternion.z, msg.quaternion.w])
            
            # Rotate by 180 degrees around X to align with robot frame
            q_robot_init = q_imu_init * self.qx_pi
            
            # Extract yaw from q_robot_init
            euler_angles = q_robot_init.as_euler('xyz')
            yaw = euler_angles[2]
            
            # Create q_glob_init as rotation around Z by yaw angle
            # Multiply by qx_pi to rotate from IMU frame to robot frame
            # Store the initial yaw angle as the 0 reference, so we can compute relative orientation later
            self.q_glob_init = Rotation.from_rotvec([0, 0, yaw]) * self.qx_pi
            
            self.imu_signal = 1
            return
        
        # Normal case - process IMU data
        # Convert quaternion
        q_imu = Rotation.from_quat([msg.quaternion.x, msg.quaternion.y, 
                                     msg.quaternion.z, msg.quaternion.w])
        
        # q_robot = q_glob_init^-1 * q_imu * qx_pi
        # q_imu * self.qx_pi is rotate from IMU frame to robot frame
        # Then, q_robot is the relative orientation of the robot in the global frame to the q_glob_init
        q_robot = self.q_glob_init.inv() * q_imu * self.qx_pi
        
        # Convert angular velocity from IMU frame to robot frame
        # Rotate a vector 180 degrees around X axis (not rotate a quaternion like above)
        w_imu = np.array([msg.angularrate.x, msg.angularrate.y, msg.angularrate.z])
        w_robot = self.qx_pi.inv().apply(w_imu)
        
        # Convert projected gravity from global frame to robot frame
        # g_world = [0, 0, -1]
        g_world = np.array([0.0, 0.0, -1.0])
        g_body = q_robot.inv().apply(g_world)
        
        # Compute heading angle (yaw) in world frame (relative to initial orientation)
        quat_array = q_robot.as_quat()  # [x, y, z, w]
        w = quat_array[3]
        x = quat_array[0]
        y = quat_array[1]
        z = quat_array[2]
        
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        heading_angle = math.atan2(siny_cosp, cosy_cosp)
        
        # Store data
        self.data['proj_g_x'].append(g_body[0])
        self.data['proj_g_y'].append(g_body[1])
        self.data['proj_g_z'].append(g_body[2])
        self.data['wb_x'].append(w_robot[0])
        self.data['wb_y'].append(w_robot[1])
        self.data['wb_z'].append(w_robot[2])
        self.data['quat_w'].append(w)
        self.data['quat_x'].append(x)
        self.data['quat_y'].append(y)
        self.data['quat_z'].append(z)
        self.data['heading_angle'].append(heading_angle)
        
    #####

    def joint_cmd_callback(self, msg):
        self.data['cmd_pos'].append(list(msg.state.position))
        self.data['cmd_kp'].append(list(msg.kp))
        self.data['cmd_kd'].append(list(msg.kd))

    def save_to_csv(self):
        """Save collected data to CSV"""
        if not self.data or 'time' not in self.data:
            self.get_logger().warn("No data collected!")
            return
        
        try:
            with open(self.csv_file, 'w', newline='') as f:
                writer = csv.writer(f)
                
                # Write header
                num_samples = len(self.data['time'])
                header = ['time']
                
                if 'joint_pos' in self.data and len(self.data['joint_pos']) > 0:
                    num_joints = len(self.data['joint_pos'][0])
                    header.extend([f'joint_pos_{i}' for i in range(num_joints)])
                if 'joint_vel' in self.data and len(self.data['joint_vel']) > 0:
                    num_joints = len(self.data['joint_vel'][0])
                    header.extend([f'joint_vel_{i}' for i in range(num_joints)])
                if 'cmd_pos' in self.data and len(self.data['cmd_pos']) > 0:
                    num_joints = len(self.data['cmd_pos'][0])
                    header.extend([f'cmd_pos_{i}' for i in range(num_joints)])
                
                ####
                # Add IMU projected gravity and other data
                header.extend(['proj_g_x', 'proj_g_y', 'proj_g_z',
                              'wb_x', 'wb_y', 'wb_z',
                              'quat_w', 'quat_x', 'quat_y', 'quat_z',
                              'heading_angle'])
                
                writer.writerow(header)
                
                # Write data rows
                for i in range(num_samples):
                    row = [self.data['time'][i] if i < len(self.data['time']) else '']
                    
                    if 'joint_pos' in self.data and i < len(self.data['joint_pos']):
                        row.extend(self.data['joint_pos'][i])
                    if 'joint_vel' in self.data and i < len(self.data['joint_vel']):
                        row.extend(self.data['joint_vel'][i])
                    if 'cmd_pos' in self.data and i < len(self.data['cmd_pos']):
                        row.extend(self.data['cmd_pos'][i])
                    
                    ######
                    # Add IMU data
                    row.append(self.data['proj_g_x'][i] if i < len(self.data['proj_g_x']) else '')
                    row.append(self.data['proj_g_y'][i] if i < len(self.data['proj_g_y']) else '')
                    row.append(self.data['proj_g_z'][i] if i < len(self.data['proj_g_z']) else '')
                    row.append(self.data['wb_x'][i] if i < len(self.data['wb_x']) else '')
                    row.append(self.data['wb_y'][i] if i < len(self.data['wb_y']) else '')
                    row.append(self.data['wb_z'][i] if i < len(self.data['wb_z']) else '')
                    row.append(self.data['quat_w'][i] if i < len(self.data['quat_w']) else '')
                    row.append(self.data['quat_x'][i] if i < len(self.data['quat_x']) else '')
                    row.append(self.data['quat_y'][i] if i < len(self.data['quat_y']) else '')
                    row.append(self.data['quat_z'][i] if i < len(self.data['quat_z']) else '')
                    row.append(self.data['heading_angle'][i] if i < len(self.data['heading_angle']) else '')
                    ######

                    writer.writerow(row)
            
            self.get_logger().info(f"Data saved to {self.csv_file}")
        except Exception as e:
            self.get_logger().error(f"Failed to save CSV: {e}")

    def plot_data(self):
        """Plot:
        1) joint_pos and cmd_pos together for each joint (2x5 subplots)
        2) joint_vel for each joint (2x5 subplots)
        using real joint names.
        """
        if not self.data or 'time' not in self.data or len(self.data['time']) == 0:
            self.get_logger().warn("No data to plot!")
            return

        try:
            import numpy as np
            import matplotlib.pyplot as plt

            joint_names = [
                "R_hip_joint",
                "R_hip2_joint",
                "R_thigh_joint",
                "R_calf",
                "L_hip_joint",
                "L_hip2_joint",
                "L_thigh_joint",
                "L_calf",
                "L_toe_joint",
                "R_toe_joint",
            ]

            times = np.array(self.data['time'])

            # -------------------------
            # Figure 1: joint_pos + cmd_pos
            # -------------------------
            has_joint_pos = 'joint_pos' in self.data and len(self.data['joint_pos']) > 0
            has_cmd_pos = 'cmd_pos' in self.data and len(self.data['cmd_pos']) > 0

            if has_joint_pos:
                joint_pos = np.array(self.data['joint_pos'])
                if joint_pos.ndim != 2:
                    self.get_logger().warn(f"joint_pos has invalid shape: {joint_pos.shape}")
                    joint_pos = None
            else:
                joint_pos = None

            if has_cmd_pos:
                cmd_pos = np.array(self.data['cmd_pos'])
                if cmd_pos.ndim != 2:
                    self.get_logger().warn(f"cmd_pos has invalid shape: {cmd_pos.shape}")
                    cmd_pos = None
            else:
                cmd_pos = None

            if joint_pos is not None or cmd_pos is not None:
                fig1, axes1 = plt.subplots(2, 5, figsize=(20, 8))
                fig1.suptitle(f'Joint Position vs Command Position - {self.timestamp}', fontsize=16)
                axes1 = axes1.flatten()

                for i in range(10):
                    ax = axes1[i]

                    plotted = False

                    if joint_pos is not None:
                        if joint_pos.shape[1] <= i:
                            self.get_logger().warn(
                                f"joint_pos has only {joint_pos.shape[1]} components, missing index {i}"
                            )
                        else:
                            t_pos = times[:len(joint_pos)]
                            ax.plot(t_pos, joint_pos[:, i], label='joint_pos')
                            plotted = True

                    if cmd_pos is not None:
                        if cmd_pos.shape[1] <= i:
                            self.get_logger().warn(
                                f"cmd_pos has only {cmd_pos.shape[1]} components, missing index {i}"
                            )
                        else:
                            t_cmd = times[:len(cmd_pos)]
                            ax.plot(t_cmd, cmd_pos[:, i], label='cmd_pos')
                            plotted = True

                    joint_title = joint_names[i] if i < len(joint_names) else f'Joint {i}'
                    ax.set_title(joint_title)
                    ax.set_xlabel('Time (s)')
                    ax.set_ylabel('Position (rad)')
                    ax.grid(True)

                    if plotted:
                        ax.legend()

                plt.tight_layout(rect=[0, 0, 1, 0.96])

                plot_file_1 = self.csv_file.replace('.csv', '_joint_pos_cmd.png')
                plt.savefig(plot_file_1, dpi=150)
                self.get_logger().info(f"Joint position/command plot saved to {plot_file_1}")
                plt.show()
            else:
                self.get_logger().warn("No valid joint_pos or cmd_pos data to plot.")

            # -------------------------
            # Figure 2: joint_vel
            # -------------------------
            if 'joint_vel' in self.data and len(self.data['joint_vel']) > 0:
                joint_vel = np.array(self.data['joint_vel'])

                if joint_vel.ndim != 2:
                    self.get_logger().warn(f"joint_vel has invalid shape: {joint_vel.shape}")
                else:
                    fig2, axes2 = plt.subplots(2, 5, figsize=(20, 8))
                    fig2.suptitle(f'Joint Velocities - {self.timestamp}', fontsize=16)
                    axes2 = axes2.flatten()

                    t_vel = times[:len(joint_vel)]

                    for i in range(10):
                        ax = axes2[i]

                        if joint_vel.shape[1] <= i:
                            self.get_logger().warn(
                                f"joint_vel has only {joint_vel.shape[1]} components, missing index {i}"
                            )
                            continue

                        ax.plot(t_vel, joint_vel[:, i], label='joint_vel')
                        joint_title = joint_names[i] if i < len(joint_names) else f'Joint {i}'
                        ax.set_title(joint_title)
                        ax.set_xlabel('Time (s)')
                        ax.set_ylabel('Velocity (rad/s)')
                        ax.grid(True)
                        ax.legend()

                    plt.tight_layout(rect=[0, 0, 1, 0.96])

                    plot_file_2 = self.csv_file.replace('.csv', '_joint_vel.png')
                    plt.savefig(plot_file_2, dpi=150)
                    self.get_logger().info(f"Joint velocity plot saved to {plot_file_2}")
                    plt.show()
            else:
                self.get_logger().warn("No joint_vel data to plot.")

            # -------------------------
            # Figure 3: Projected gravity
            # -------------------------
            if all(key in self.data and len(self.data[key]) > 0 
                   for key in ['proj_g_x', 'proj_g_y', 'proj_g_z']):
                fig3, axes3 = plt.subplots(1, 3, figsize=(15, 4))
                fig3.suptitle(f'Projected Gravity - {self.timestamp}', fontsize=16)
                
                proj_g_x = np.array(self.data['proj_g_x'])
                proj_g_y = np.array(self.data['proj_g_y'])
                proj_g_z = np.array(self.data['proj_g_z'])
                
                t_imu = times[:len(proj_g_x)]
                
                axes3[0].plot(t_imu, proj_g_x)
                axes3[0].set_title('Projected Gravity X')
                axes3[0].set_xlabel('Time (s)')
                axes3[0].set_ylabel('Acceleration (m/s²)')
                axes3[0].grid(True)
                
                axes3[1].plot(t_imu, proj_g_y)
                axes3[1].set_title('Projected Gravity Y')
                axes3[1].set_xlabel('Time (s)')
                axes3[1].set_ylabel('Acceleration (m/s²)')
                axes3[1].grid(True)
                
                axes3[2].plot(t_imu, proj_g_z)
                axes3[2].set_title('Projected Gravity Z')
                axes3[2].set_xlabel('Time (s)')
                axes3[2].set_ylabel('Acceleration (m/s²)')
                axes3[2].grid(True)
                
                plt.tight_layout(rect=[0, 0, 1, 0.96])
                
                plot_file_3 = self.csv_file.replace('.csv', '_proj_gravity.png')
                plt.savefig(plot_file_3, dpi=150)
                self.get_logger().info(f"Projected gravity plot saved to {plot_file_3}")
                plt.show()
            else:
                self.get_logger().warn("No projected gravity data to plot.")
            
            # -------------------------
            # Figure 4: Angular velocities and heading angle
            # -------------------------
            if all(key in self.data and len(self.data[key]) > 0 
                   for key in ['wb_x', 'wb_y', 'wb_z', 'heading_angle']):
                fig4, axes4 = plt.subplots(2, 2, figsize=(12, 8))
                fig4.suptitle(f'Base Angular Velocity and Heading Angle - {self.timestamp}', fontsize=16)
                axes4 = axes4.flatten()
                
                wb_x = np.array(self.data['wb_x'])
                wb_y = np.array(self.data['wb_y'])
                wb_z = np.array(self.data['wb_z'])
                heading_angle = np.array(self.data['heading_angle'])
                
                t_imu = times[:len(wb_x)]
                
                axes4[0].plot(t_imu, wb_x)
                axes4[0].set_title('Angular Velocity X')
                axes4[0].set_xlabel('Time (s)')
                axes4[0].set_ylabel('Angular Velocity (rad/s)')
                axes4[0].grid(True)
                
                axes4[1].plot(t_imu, wb_y)
                axes4[1].set_title('Angular Velocity Y')
                axes4[1].set_xlabel('Time (s)')
                axes4[1].set_ylabel('Angular Velocity (rad/s)')
                axes4[1].grid(True)
                
                axes4[2].plot(t_imu, wb_z)
                axes4[2].set_title('Angular Velocity Z')
                axes4[2].set_xlabel('Time (s)')
                axes4[2].set_ylabel('Angular Velocity (rad/s)')
                axes4[2].grid(True)
                
                axes4[3].plot(t_imu, heading_angle)
                axes4[3].set_title('Heading Angle')
                axes4[3].set_xlabel('Time (s)')
                axes4[3].set_ylabel('Heading Angle (rad)')
                axes4[3].grid(True)
                
                plt.tight_layout(rect=[0, 0, 1, 0.96])
                
                plot_file_4 = self.csv_file.replace('.csv', '_ang_vel_heading.png')
                plt.savefig(plot_file_4, dpi=150)
                self.get_logger().info(f"Angular velocity and heading angle plot saved to {plot_file_4}")
                plt.show()
            else:
                self.get_logger().warn("No angular velocity or heading angle data to plot.")

        except Exception as e:
            self.get_logger().error(f"Failed to plot data: {e}")
        


def main(args=None):
    rclpy.init(args=args)
    recorder = DataRecorder()
    
    try:
        rclpy.spin(recorder)
    except KeyboardInterrupt:
        print("\n\nStopping data recorder...")
        recorder.save_to_csv()
        recorder.plot_data()
        print("Data recorder stopped.")
    finally:
        recorder.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
