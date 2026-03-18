#ifndef ROS_DATA_INTERFACE_H
#define ROS_DATA_INTERFACE_H

#include <vector>
#include <unordered_map>
#include <chrono>
#include <algorithm>
#include <cmath>
#include <string>

#include "Robot.h"
#include "../EventManager/EventManager.h"

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "interfaces/msg/key_info.hpp"
#include <vectornav_msgs/msg/common_group.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <Eigen/Geometry>

#define DEBUG_IMU 1
using namespace std::chrono_literals;

class ROSDataInterface : public Robot
{
public:
    explicit ROSDataInterface(rclcpp::Node::SharedPtr node) : Robot(), _node(node)
    {
#if DEBUG_IMU
        _pose_stamp_pub = _node->create_publisher<geometry_msgs::msg::PoseStamped>("/est_pose", 10);
#endif

        _joint_state_sub = _node->create_subscription<sensor_msgs::msg::JointState>(
            "joint_states", 10, std::bind(&ROSDataInterface::joint_state_callback, this, std::placeholders::_1)
        );

        _imu_sub = _node->create_subscription<vectornav_msgs::msg::CommonGroup>(
            "vectornav/raw/common", 10, std::bind(&ROSDataInterface::imu_callback, this, std::placeholders::_1)
        );

        _joystick_sub = _node->create_subscription<sensor_msgs::msg::Joy>(
            "joy", 10, std::bind(&ROSDataInterface::joy_stick_callback, this, std::placeholders::_1)
        );

        _joystick_keyinfo_sub = _node->create_subscription<interfaces::msg::KeyInfo>(
            "key_info", 10, std::bind(&ROSDataInterface::joystick_keyinfo_callback, this, std::placeholders::_1)
        );

        // ===== readiness flags =====
        _sensor_state_map = {
            {"joint_states", 0},
            {"imu", 1},
            {"motion", 2},   // NEW: dataset loaded + ticking
        };
        _are_all_sensors_recieved = std::vector<bool>(_sensor_state_map.size(), false);

        // ===== joint mapping (optional) =====
        _policy_joint_names = {
            "L_hip_joint","L_hip2_joint","L_thigh_joint","L_calf_joint","L_toe_joint",
            "R_hip_joint","R_hip2_joint","R_thigh_joint","R_calf_joint","R_toe_joint",
        };
        for (int i = 0; i < static_cast<int>(_policy_joint_names.size()); ++i)
            _joint_name_to_index[_policy_joint_names[i]] = i;

        // init anchors
        _robot_anchor_pos_w.setZero();
        _robot_anchor_quat_w = Eigen::Quaternionf(1,0,0,0);
        _anchor_pos_w.setZero();
        _anchor_quat_w = Eigen::Quaternionf(1,0,0,0);

        // ===== load CSV motion reference =====
        _motion_csv_path = _node->declare_parameter<std::string>(
            "motion.csv_path",
            "/home/gene/Marsha/ros2_ws/src/joint_planner/src/RLPolicy/dataset/motion_ref_2.csv"
            // "/home/humanoid2/Marsha/ros2_ws/src/joint_planner/src/RLPolicy/dataset/motion_ref.csv"
        );
        _motion_loop = _node->declare_parameter<bool>("motion.loop", true);
        _motion_fps = _node->declare_parameter<double>("motion.fps", 50.0);

        load_motion_csv(_motion_csv_path);

        if (_motion_length > 0)
        {
            // Timer mengikuti fps dataset (50Hz)
            auto period = std::chrono::duration<double>(1.0 / std::max(1.0, _motion_fps));
            _motion_timer = _node->create_wall_timer(
                std::chrono::duration_cast<std::chrono::nanoseconds>(period),
                std::bind(&ROSDataInterface::update_motion_frame, this)
            );
            // _are_all_sensors_recieved[_sensor_state_map["motion"]] = true;
        }
        else
        {
            RCLCPP_WARN(_node->get_logger(), "Motion CSV not loaded. Will fallback to joystick command.");
            _are_all_sensors_recieved[_sensor_state_map["motion"]] = true; // biar is_ready tetap true
        }
    }

    bool is_ready()
    {
        return std::all_of(
            _are_all_sensors_recieved.begin(),
            _are_all_sensors_recieved.end(),
            [](bool r){ return r; }
        );
    }

    // ===== getters for policy inputs (kalau kamu mau pakai) =====
    std::vector<float> get_command() const { return {_raw_v_cmds[0], _raw_v_cmds[1], _raw_v_cmds[2]}; }
    std::vector<float> get_base_ang_vel() const { return {_wb[0], _wb[1], _wb[2]}; }

    std::vector<float> get_ref_joint_positions() const { return _current_ref_joint_pos; }
    std::vector<float> get_ref_joint_velocities() const { return _current_ref_joint_vel; }
    // motion_anchor_pos_b = robot_anchor^-1 ⊕ anchor  (pos in robot-anchor/body frame)
    std::vector<float> get_motion_anchor_pos_b() const
    {
        Eigen::Matrix3f R = _robot_anchor_quat_w.toRotationMatrix();
        Eigen::Vector3f p_b = R.transpose() * (_anchor_pos_w - _robot_anchor_pos_w);
        return {p_b.x(), p_b.y(), p_b.z()};
    }

private:
    // ===== dataset motion storage =====
    std::string _motion_csv_path;
    bool _motion_loop{true};
    double _motion_fps{50.0};

    std::vector<Eigen::Vector3f> _ref_pos_w;
    std::vector<Eigen::Quaternionf> _ref_quat_w;
    std::vector<Eigen::Vector3f> _ref_cmd;      // vx, vy, wz

    std::vector<std::vector<float>> _ref_joint_pos;
    std::vector<std::vector<float>> _ref_joint_vel;

    std::vector<float> _current_ref_joint_pos;
    std::vector<float> _current_ref_joint_vel;
    size_t _motion_index{0};
    size_t _motion_length{0};
    rclcpp::TimerBase::SharedPtr _motion_timer;

    void load_motion_csv(const std::string& path);
    void update_motion_frame();

private:
    std::vector<bool> _are_all_sensors_recieved;
    std::unordered_map<std::string, uint8_t> _sensor_state_map;
    std::unordered_map<std::string, rclcpp::Time> _last_rx;

private:
    rclcpp::Node::SharedPtr _node;

    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr _joint_state_sub;
    rclcpp::Subscription<vectornav_msgs::msg::CommonGroup>::SharedPtr _imu_sub;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr _joystick_sub;
    rclcpp::Subscription<interfaces::msg::KeyInfo>::SharedPtr _joystick_keyinfo_sub;

#if DEBUG_IMU
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr _pose_stamp_pub;
#endif

    // optional mapping
    std::vector<std::string> _policy_joint_names;
    std::unordered_map<std::string, int> _joint_name_to_index;

    // store anchor + robot anchor (world)
    Eigen::Vector3f _robot_anchor_pos_w;
    Eigen::Quaternionf _robot_anchor_quat_w;

    Eigen::Vector3f _anchor_pos_w;
    Eigen::Quaternionf _anchor_quat_w;

private:
    // callbacks (senior original)
    void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg);
    void imu_callback(const vectornav_msgs::msg::CommonGroup::SharedPtr msg);
    void joy_stick_callback(const sensor_msgs::msg::Joy::SharedPtr msg);
    void joystick_keyinfo_callback(const interfaces::msg::KeyInfo::SharedPtr msg);
};

#endif // ROS_DATA_INTERFACE_H