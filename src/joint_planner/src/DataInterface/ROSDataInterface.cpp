#include "ROSDataInterface.h"

#include <fstream>
#include <sstream>

// ======================
// NEW: CSV loader + tick
// ======================
void ROSDataInterface::load_motion_csv(const std::string& path)
{
    std::ifstream file(path);
    if (!file.is_open())
    {
        RCLCPP_ERROR(_node->get_logger(), "Failed to open motion csv: %s", path.c_str());
        _motion_length = 0;
        return;
    }

    std::string line;
    std::getline(file, line); // skip header

    _ref_pos_w.clear();
    _ref_quat_w.clear();
    _ref_cmd.clear();
    _ref_joint_pos.clear();
    _ref_joint_vel.clear();

    while (std::getline(file, line))
    {
        if (line.empty()) continue;

        std::stringstream ss(line);
        std::string cell;
        std::vector<float> v;
        v.reserve(31);

        while (std::getline(ss, cell, ','))
        {
            // if (!cell.empty()) v.push_back(std::stof(cell));
            v.push_back(cell.empty() ? 0.0f : std::stof(cell));

        }

        // CSV baru:
        // t, px,py,pz, qx,qy,qz,qw, jpos_0..9, jvel_0..9, vx,vy,wz
        // total = 1 + 3 + 4 + 10 + 10 + 3 = 31
        if (v.size() < 31)
        {
            RCLCPP_WARN(_node->get_logger(), "Skip malformed csv row. Expected >=31 cols, got %zu", v.size());
            continue;
        }

        float px = v[1], py = v[2], pz = v[3];
        float qx = v[4], qy = v[5], qz = v[6], qw = v[7];

        std::vector<float> joint_pos(10, 0.0f);
        std::vector<float> joint_vel(10, 0.0f);

        for (int i = 0; i < 10; ++i)
            joint_pos[i] = v[8 + i];

        for (int i = 0; i < 10; ++i)
            joint_vel[i] = v[18 + i];

        float vx = v[28], vy = v[29], wz = v[30];

        _ref_pos_w.emplace_back(px, py, pz);

        // Eigen quaternion constructor: (w, x, y, z)
        Eigen::Quaternionf q(qw, qx, qy, qz);
        q.normalize();
        if (q.w() < 0.0f) q.coeffs() *= -1.0f;
        _ref_quat_w.push_back(q);

        _ref_joint_pos.push_back(joint_pos);
        _ref_joint_vel.push_back(joint_vel);
        _ref_cmd.emplace_back(vx, vy, wz);
    }

    _motion_length = _ref_pos_w.size();
    _motion_index = 0;

    if (_motion_length > 0)
    {
        _current_ref_joint_pos = _ref_joint_pos[0];
        _current_ref_joint_vel = _ref_joint_vel[0];
    }
    else
    {
        _current_ref_joint_pos.assign(10, 0.0f);
        _current_ref_joint_vel.assign(10, 0.0f);
    }

    RCLCPP_INFO(_node->get_logger(), "Loaded motion csv frames: %zu", _motion_length);
}
//     while (std::getline(file, line))
//     {
//         if (line.empty()) continue;

//         std::stringstream ss(line);
//         std::string cell;

//         // csv columns: t, px,py,pz, qx,qy,qz,qw, vx,vy,wz
//         std::vector<float> v;
//         v.reserve(31);

//         while (std::getline(ss, cell, ','))
//         {
//             if (!cell.empty()) v.push_back(std::stof(cell));
//         }
//         if (v.size() < 11) continue;

//         float px = v[1], py = v[2], pz = v[3];
//         float qx = v[4], qy = v[5], qz = v[6], qw = v[7];
//         float vx = v[8], vy = v[9], wz = v[10];

//         _ref_pos_w.emplace_back(px, py, pz);

//         // Eigen quaternion constructor is (w, x, y, z)
//         Eigen::Quaternionf q(qw, qx, qy, qz);
//         q.normalize();
//         if (q.w() < 0.0f) q.coeffs() *= -1.0f;
//         _ref_quat_w.push_back(q);

//         _ref_cmd.emplace_back(vx, vy, wz);
//     }

//     _motion_length = _ref_pos_w.size();
//     _motion_index = 0;

//     RCLCPP_INFO(_node->get_logger(), "Loaded motion csv frames: %zu", _motion_length);
// }

void ROSDataInterface::update_motion_frame()
{
    if (_motion_length == 0) return;

    // Target anchor pose from dataset
    _anchor_pos_w  = _ref_pos_w[_motion_index];
    _anchor_quat_w = _ref_quat_w[_motion_index];

    // current reference joint state from dataset
    _current_ref_joint_pos = _ref_joint_pos[_motion_index];
    _current_ref_joint_vel = _ref_joint_vel[_motion_index];

    // Fallback robot pos jika belum ada odom / estimator
    _robot_anchor_pos_w = _anchor_pos_w;
    
    // Command (vx,vy,wz) from dataset
    _raw_v_cmds[0] = _ref_cmd[_motion_index].x();
    _raw_v_cmds[1] = _ref_cmd[_motion_index].y();
    _raw_v_cmds[2] = _ref_cmd[_motion_index].z();

    _motion_index++;
    if (_motion_index >= _motion_length)
    {
        _motion_index = _motion_loop ? 0 : (_motion_length - 1);
    }
    _are_all_sensors_recieved.at(_sensor_state_map.at("motion")) = true;
}

// ======================
// Senior original callbacks
// ======================
void ROSDataInterface::joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    /* Check nan */
    bool is_pos_nan = std::any_of(msg->position.begin(), msg->position.end(),
                                  [](double val) { return std::isnan(val); });
    bool is_vel_nan = std::any_of(msg->velocity.begin(), msg->velocity.end(),
                                  [](double val) { return std::isnan(val); });
    if (is_pos_nan || is_vel_nan) return;

    /* Check infinite */
    bool is_pos_inf = std::any_of(msg->position.begin(), msg->position.end(),
                                  [](double val) { return std::isinf(val); });
    bool is_vel_inf = std::any_of(msg->velocity.begin(), msg->velocity.end(),
                                  [](double val) { return std::isinf(val); });
    if (is_pos_inf || is_vel_inf) return;

    // NOTE: pastikan _joint_positions/_joint_velocities ukurannya sama dengan msg->position/msg->velocity
    std::copy(msg->position.begin(), msg->position.end(), _joint_positions.begin());
    std::copy(msg->velocity.begin(), msg->velocity.end(), _joint_velocities.begin());

    // effort kadang size beda, jadi amanin
    if (!msg->effort.empty())
    {
        size_t n = std::min(msg->effort.size(), _joint_torques.size());
        std::copy(msg->effort.begin(), msg->effort.begin() + n, _joint_torques.begin());
    }

    // OPTIONAL: kalau kamu mau robot anchor pose = base pose (tanpa odom), pakai IMU yaw-only atau identity
    // Saat ini kita set robot anchor pos tetap zero dan quat identity (cukup untuk motion_anchor_pos_b "relative")
    // Kalau kamu punya estimator / odom, baru diisi dengan benar.

    _are_all_sensors_recieved[_sensor_state_map["joint_states"]] = true;
}

void ROSDataInterface::imu_callback(const vectornav_msgs::msg::CommonGroup::SharedPtr msg)
{
    /* Check nan */
    bool is_angular_nan = std::isnan(msg->angularrate.x) || std::isnan(msg->angularrate.y) || std::isnan(msg->angularrate.z);
    bool is_quat_nan = std::isnan(msg->quaternion.x) || std::isnan(msg->quaternion.y) || std::isnan(msg->quaternion.z) || std::isnan(msg->quaternion.w);
    if (is_angular_nan || is_quat_nan) return;

    /* Check infinite */
    bool is_angular_inf = std::isinf(msg->angularrate.x) || std::isinf(msg->angularrate.y) || std::isinf(msg->angularrate.z);
    bool is_quat_inf = std::isinf(msg->quaternion.x) || std::isinf(msg->quaternion.y) || std::isinf(msg->quaternion.z) || std::isinf(msg->quaternion.w);
    if (is_angular_inf || is_quat_inf) return;

    /* Define static value */
    static Eigen::Quaternionf qx_pi(
        Eigen::AngleAxisf(float(M_PI), Eigen::Vector3f::UnitX())
    );
    static Eigen::Quaternionf q_glob_init;
    static Eigen::Quaternionf q_imu_init(1, 0, 0, 0);
    static Eigen::Quaternionf q_robot_init(1, 0, 0, 0);

    /* Small State Machine for handle first initialize yaw angle */
    static uint8_t state = 0;  // init
    static uint8_t signal = 0; // entry
    if ((state == 0) && (signal == 0))
    {
        signal = 1;
        return;
    }
    else if ((state == 0) && (signal == 1))
    {
        static const auto start_time = std::chrono::steady_clock::now();
        auto time_now = std::chrono::steady_clock::now();
        std::chrono::duration<double> duration = time_now - start_time;
        if (duration.count() > 1)
        {
            state = 1;
            signal = 0;
        }
        return;
    }
    else if ((state == 1) && (signal == 0))
    {
        const float w = msg->quaternion.w, x = msg->quaternion.x, y = msg->quaternion.y, z = msg->quaternion.z;
        q_imu_init = Eigen::Quaternionf(w, x, y, z);
        q_imu_init.normalize();
        if (q_imu_init.w() < 0.0f) q_imu_init.coeffs() *= -1.0f;

        q_robot_init = q_imu_init * qx_pi;
        q_robot_init.normalize();
        if (q_robot_init.w() < 0.0f) q_robot_init.coeffs() *= -1.0f;

        float siny_cosp = 2.0f * (q_robot_init.w() * q_robot_init.z() + q_robot_init.x() * q_robot_init.y());
        float cosy_cosp = 1.0f - 2.0f * (q_robot_init.y() * q_robot_init.y() + q_robot_init.z() * q_robot_init.z());
        float yaw = std::atan2(siny_cosp, cosy_cosp);

        q_glob_init = Eigen::Quaternionf(Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()));
        q_glob_init = q_glob_init * qx_pi;
        q_glob_init.normalize();
        if (q_glob_init.w() < 0.0f) q_glob_init.coeffs() *= -1.0f;

        signal = 1;
        return;
    }

    /* Normal case */
    Eigen::Quaternionf q_imu(
        msg->quaternion.w,
        msg->quaternion.x,
        msg->quaternion.y,
        msg->quaternion.z
    );
    q_imu.normalize();
    if (q_imu.w() < 0.0f) q_imu.coeffs() *= -1.0f;

    // align yaw
    Eigen::Quaternionf q_robot = q_glob_init.inverse() * q_imu * qx_pi;
    q_robot.normalize();
    if (q_robot.w() < 0.0f) q_robot.coeffs() *= -1.0f;

    /* Convert angular velocity */
    Eigen::Vector3f w_imu(msg->angularrate.x, msg->angularrate.y, msg->angularrate.z);
    Eigen::Vector3f w_robot = qx_pi.inverse() * w_imu;

    /* Convert projected g */
    static const Eigen::Vector3f g_world(0.f, 0.f, -1.f);
    Eigen::Vector3f g_body = q_robot.conjugate() * g_world;

    /* heading angle */
    float w = q_robot.w(), x = q_robot.x(), y = q_robot.y(), z = q_robot.z();
    float siny_cosp = 2.0f * (w * z + x * y);
    float cosy_cosp = 1.0f - 2.0f * (y * y + z * z);
    float heading_angle = std::atan2(siny_cosp, cosy_cosp);

    /* cache */
    _wb[0] = w_robot.x(); _wb[1] = w_robot.y(); _wb[2] = w_robot.z();
    _qw[0] = q_robot.w(); _qw[1] = q_robot.x(); _qw[2] = q_robot.y(); _qw[3] = q_robot.z();
    _proj_g[0] = g_body.x(); _proj_g[1] = g_body.y(); _proj_g[2] = g_body.z();
    _yaw_angle = heading_angle;

    // OPTIONAL: kalau kamu mau robot_anchor_quat_w mengikuti IMU orientation
    // ini sering kepake untuk get_motion_anchor_pos_b yang benar.
    _robot_anchor_quat_w = q_robot;

    _are_all_sensors_recieved[_sensor_state_map["imu"]] = true;
}

void ROSDataInterface::joy_stick_callback(const sensor_msgs::msg::Joy::SharedPtr msg)
{
    // FULL motion tracking: dataset update_motion_frame() yang mengisi _raw_v_cmds.
    // Jadi joystick hanya dipakai kalau motion CSV tidak ada.
    if (_motion_length > 0) return;

    _raw_v_cmds[1] = -msg->axes[0]; // vy = left x
    _raw_v_cmds[0] =  msg->axes[1]; // vx = left y
    _raw_v_cmds[2] =  msg->axes[3]; // w  = right x
}

void ROSDataInterface::joystick_keyinfo_callback(const interfaces::msg::KeyInfo::SharedPtr msg)
{
    auto key_value = msg->key_value;
    auto key_event = msg->key_event;

    if (key_value == "START" && key_event == "KEY_HOLDING_3S")
    {
        static event_manager::Event const start_button_3s_event(
            static_cast<uint8_t>(event_manager::Signal::START_BUTTON_3S)
        );
        event_manager::g_event_manager.post_event(&start_button_3s_event);
    }
    else if (key_value == "BACK" && key_event == "KEY_PRESSED")
    {
        static event_manager::Event const back_button_pressed_event(
            static_cast<uint8_t>(event_manager::Signal::BACK_BUTTON_PRESSED)
        );
        event_manager::g_event_manager.post_event(&back_button_pressed_event);
    }
}