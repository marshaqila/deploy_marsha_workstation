#include "RLPolicy_IL4_History.h"

#include <algorithm>
#include <stdexcept>
#include <cmath>

namespace 
{
    constexpr float PI = 3.14159265358979323846f;
}

RLPolicy::RLPolicy(const rclcpp::Node::SharedPtr node) : _node(node)
{
    _load_model_config();

    // ORT session options
    _opts.SetIntraOpNumThreads(1);
    _opts.SetInterOpNumThreads(1);

    // Load model
    _ready = _load_model(_cfg.policy_file_path);
    RCLCPP_INFO(_node->get_logger(), "Motion Tracking Policy: model load %s (%s)", _ready ? "ok" : "failed", _cfg.policy_file_path.c_str());

    // Reset model internal variables
    reset();

    RCLCPP_INFO(node->get_logger(), "Initialize Motion Tracking Policy Done!");
}

std::vector<float> RLPolicy::run(const Inputs& in)
{
    _compute_observation(in);
    if (_input_obs.size() != static_cast<size_t>(_cfg.observation_dim))
    {
        RCLCPP_ERROR(
            _node->get_logger(),
            "Skip ONNX run due to obs dim mismatch! expected=%d actual=%zu",
            _cfg.observation_dim,
            _input_obs.size()
        );
        return std::vector<float>(_cfg.action_dim, 0.0f);
    }
    _run_onnx();
    return _preprocess_actions();
}

void RLPolicy::reset()
{
    _prev_action.assign(static_cast<size_t>(_cfg.action_dim), 0.0f);
    _action.assign(static_cast<size_t>(_cfg.action_dim), 0.0f);

    _time_step = 0;
    _obs_debug_printed = false;


    // _joint_pos.clear();
    // _joint_vel.clear();
    // _body_pos_w.clear();
    // _body_quat_w.clear();
    // _body_lin_vel_w.clear();
    // _body_ang_vel_w.clear();

    for (auto& buffer : _buffers)
    {
        buffer.clear();
    }
}

void RLPolicy::_load_model_config()
{       
    // core
    _node->declare_parameter("model.action_dim", 0);
    _node->get_parameter("model.action_dim", _cfg.action_dim);

    _node->declare_parameter("model.observation_dim", 0);
    _node->get_parameter("model.observation_dim", _cfg.observation_dim);

    _cfg.observation_history_length = _node->declare_parameter("model.observation_history_length", 0);
    _node->get_parameter("model.observation_history_length", _cfg.observation_history_length);

    std::vector<double> tmp(_cfg.action_dim, 0.0f);

    _node->declare_parameter("model.action_scale", std::vector<double>(_cfg.action_dim, 1.0f));
    _node->get_parameter("model.action_scale", tmp);
    _cfg.action_scales.reserve(_cfg.action_dim);
    _cfg.action_scales.assign(tmp.begin(), tmp.end());
    
    _node->declare_parameter("model.default_joint_positions", std::vector<double>(_cfg.action_dim, 0.0f));
    _node->get_parameter("model.default_joint_positions", tmp);
    _cfg.default_joint_positions.reserve(_cfg.action_dim);
    _cfg.default_joint_positions.assign(tmp.begin(), tmp.end());

    _node->declare_parameter("model.joint_names", std::vector<std::string>{});
    _node->get_parameter("model.joint_names", _cfg.joint_names);
    _cfg.policy_file_path = _node->declare_parameter("model.policy_file_path", std::string(""));
    _node->get_parameter("model.policy_file_path", _cfg.policy_file_path);
    
    _node->declare_parameter("model.gains.kps", std::vector<double>(_cfg.action_dim, 0.0f));
    _node->get_parameter("model.gains.kps", tmp);
    _cfg.rl_kps.reserve(_cfg.action_dim);
    _cfg.rl_kps.assign(tmp.begin(), tmp.end());

    _node->declare_parameter("model.gains.kds", std::vector<double>(_cfg.action_dim, 0.0f));
    _node->get_parameter("model.gains.kds", tmp);
    _cfg.rl_kds.reserve(_cfg.action_dim);
    _cfg.rl_kds.assign(tmp.begin(), tmp.end());

    // // limits
    // _node->declare_parameter("model.cmd_limits.max_linear_velocity_x", 0.0);
    // _node->get_parameter("model.cmd_limits.max_linear_velocity_x", _cfg.max_linear_velocity_x);
    // _node->declare_parameter("model.cmd_limits.max_linear_velocity_y", 0.0);
    // _node->get_parameter("model.cmd_limits.max_linear_velocity_y", _cfg.max_linear_velocity_y);
    // _node->declare_parameter("model.cmd_limits.max_angular_velocity", 0.0);
    // _node->get_parameter("model.cmd_limits.max_angular_velocity", _cfg.max_angular_velocity);

    // io names

    _node->declare_parameter("model.io.obs_name", std::string("obs"));
    _node->get_parameter("model.io.obs_name", _cfg.obs_name);

    _node->declare_parameter("model.io.time_step_name", std::string("time_step"));
    _node->get_parameter("model.io.time_step_name", _cfg.time_step_name);

    _node->declare_parameter("model.io.action_name", std::string("actions"));
    _node->get_parameter("model.io.action_name", _cfg.action_name);

    // _node->declare_parameter("model.io.joint_pos_name", std::string("joint_pos"));
    // _node->get_parameter("model.io.joint_pos_name", _cfg.joint_pos_name);

    // _node->declare_parameter("model.io.joint_vel_name", std::string("joint_vel"));
    // _node->get_parameter("model.io.joint_vel_name", _cfg.joint_vel_name);

    // _node->declare_parameter("model.io.body_pos_w_name", std::string("body_pos_w"));
    // _node->get_parameter("model.io.body_pos_w_name", _cfg.body_pos_w_name);

    // _node->declare_parameter("model.io.body_quat_w_name", std::string("body_quat_w"));
    // _node->get_parameter("model.io.body_quat_w_name", _cfg.body_quat_w_name);

    // _node->declare_parameter("model.io.body_lin_vel_w_name", std::string("body_lin_vel_w"));
    // _node->get_parameter("model.io.body_lin_vel_w_name", _cfg.body_lin_vel_w_name);

    // _node->declare_parameter("model.io.body_ang_vel_w_name", std::string("body_ang_vel_w"));
    // _node->get_parameter("model.io.body_ang_vel_w_name", _cfg.body_ang_vel_w_name);

    // _node->declare_parameter("model.io.obs_name",    std::string("obs"));
    // _node->get_parameter("model.io.obs_name", _cfg.obs_name);
    // _node->declare_parameter("model.io.action_name", std::string("actions"));
    // _node->get_parameter("model.io.action_name", _cfg.action_name);

    // timing (for phase auto-advance)
    _node->declare_parameter("model.control_rate", 50.0);
    _node->get_parameter("model.control_rate", _cfg.control_rate_hz);

    // print joint order
    RCLCPP_INFO(_node->get_logger(), "===== POLICY JOINT ORDER =====");
    for (size_t i = 0; i < _cfg.joint_names.size(); ++i)
    {
        RCLCPP_INFO(
            _node->get_logger(),
            "joint[%zu] = %s",
            i,
            _cfg.joint_names[i].c_str()
        );
    }
}

bool RLPolicy::_load_model(const std::string& onnx_path)
{
    try 
    {
        _session = std::make_unique<Ort::Session>(_env, onnx_path.c_str(), _opts);
        // _obs_name = _cfg.obs_name;
        // _action_name = _cfg.action_name;
        _obs_name            = _cfg.obs_name;
        _time_step_name      = _cfg.time_step_name;
        _action_name         = _cfg.action_name;
        // _joint_pos_name      = _cfg.joint_pos_name;
        // _joint_vel_name      = _cfg.joint_vel_name;
        // _body_pos_w_name     = _cfg.body_pos_w_name;
        // _body_quat_w_name    = _cfg.body_quat_w_name;
        // _body_lin_vel_w_name = _cfg.body_lin_vel_w_name;
        // _body_ang_vel_w_name = _cfg.body_ang_vel_w_name;

        _prepare_obs_buffer();
        return true;
    }
    catch (const std::exception& e) 
    {
        RCLCPP_ERROR(_node->get_logger(), "Failed to load ONNX model: %s", e.what());
    } 
    catch (...) 
    {
        RCLCPP_ERROR(_node->get_logger(), "Failed to load ONNX model: unknown error");
    }
    _session.reset();
    _obs_tensor.reset();
    return false;
}

void RLPolicy::_prepare_obs_buffer()
{
    _input_obs.assign(static_cast<size_t>(_cfg.observation_dim), 0.0f);
    _obs_shape = {1, static_cast<int64_t>(_input_obs.size())};
    // _input_time_step.assign(1, 0.0f);
    _input_time_step.assign(1, 0);
    _time_step_shape = {1, 1};

    _input_names.clear();
    _input_names.push_back(_obs_name.c_str());
    _input_names.push_back(_time_step_name.c_str());

    _output_names.clear();
    _output_names.push_back(_action_name.c_str());
  
    _action.assign(_cfg.action_dim, 0.0f);
    _prev_action.assign(_cfg.action_dim, 0.0f);
    // _action.reserve(_cfg.action_dim);
    // _prev_action.reserve(_cfg.action_dim);
    _buffers.clear();

    /* circular buffers */
    uint8_t window_length = _cfg.observation_history_length;
    uint8_t num_obs_term = 6;
    for(size_t index = 0; index < num_obs_term; index++)
    {
        _buffers.push_back(boost::circular_buffer<std::vector<float>>(window_length));
    } 
}

void RLPolicy::_compute_observation(const Inputs& in)
{
    _input_obs.clear();
    _input_obs.reserve(_cfg.observation_dim);

    /*
        obs (example total 560):
        [ 
            
            command (10+10)*10
            motion_anchor_pos_b (3)*10
            base_ang_vel (3)*10
            joint_pos (10)*10
            joint_vel (10)*10
            actions (10)*10
        ]    
    */
   
     // --- command (generated_commands) ---  
    // std::vector<float> scaled_command; scaled_command.reserve(in.command.size());
    // scaled_command = in.command; // asumsi sudah berupa joint_pos+joint_vel  
    std::vector<float> scaled_command = in.command;

  
    // --- motion_anchor_pos_b (3D vector) ---  
    // std::vector<float> scaled_motion_anchor_pos_b; scaled_motion_anchor_pos_b.reserve(in.motion_anchor_pos_b.size());
    // scaled_motion_anchor_pos_b = in.motion_anchor_pos_b; // sudah 3 elemen  
    std::vector<float> scaled_motion_anchor_pos_b = in.motion_anchor_pos_b;

  
    // --- base_ang_vel ---  
    std::vector<float> scaled_base_ang_vel; scaled_base_ang_vel.reserve(in.base_ang_vel.size());  
    for (auto w : in.base_ang_vel) scaled_base_ang_vel.push_back(w);  
   
  
    // --- joint_pos (rel) ---  
    std::vector<float> scaled_q; scaled_q.reserve(in.q.size());  
    for (size_t i = 0; i < in.q.size(); ++i)  
        scaled_q.push_back(in.q[i] - _cfg.default_joint_positions[i]);  
  
    // --- joint_vel ---  
    std::vector<float> scaled_dq; scaled_dq.reserve(in.dq.size());  
    for (auto dq : in.dq) scaled_dq.push_back(dq);  
  
    // --- actions (last_action) ---  
    std::vector<float> scaled_prev_action; scaled_prev_action.reserve(_prev_action.size());
    scaled_prev_action = _prev_action;
    // std::vector<float> scaled_prev_action = _prev_action; 
   
    
    // RCLCPP_INFO(
    //     _node->get_logger(),
    //     "OBS TERMS SIZE | command=%zu anchor=%zu base_ang_vel=%zu q=%zu dq=%zu prev_action=%zu",
    //     scaled_command.size(),
    //     scaled_motion_anchor_pos_b.size(),
    //     scaled_base_ang_vel.size(),
    //     scaled_q.size(),
    //     scaled_dq.size(),
    //     scaled_prev_action.size()
    // ); 
    

    /* First push */
    std::array<std::vector<float>*, 6> inputs = {
        &scaled_command,
        &scaled_motion_anchor_pos_b,
        &scaled_base_ang_vel,
        &scaled_q,
        &scaled_dq,
        &scaled_prev_action,
    };

    if(_buffers[0].empty())
    {
        for(size_t index = 0; index < 6; index++) _buffers[index].resize(_cfg.observation_history_length, *inputs[index]);
    }
    else
    {
        for(size_t index = 0; index < 6; index++) _buffers[index].push_back((*inputs[index]));

        // for(size_t index = 0; index < 6; index++) _buffers[index].push_back(std::move(*inputs[index]));
    }


    /* Flatten the buffer and fill to the _input_obs */
    for (const auto& buffer : _buffers) 
    {
        for (const auto& frame : buffer) 
        {
            _input_obs.insert(_input_obs.end(), frame.begin(), frame.end());
        }
    }
     // DEBUG DIMENSION
    // if (!_obs_debug_printed)
    // {
    //     RCLCPP_INFO(
    //         _node->get_logger(),
    //         "OBS TERMS SIZE | command=%zu anchor=%zu base_ang_vel=%zu q=%zu dq=%zu prev_action=%zu",
    //         scaled_command.size(),
    //         scaled_motion_anchor_pos_b.size(),
    //         scaled_base_ang_vel.size(),
    //         scaled_q.size(),
    //         scaled_dq.size(),
    //         scaled_prev_action.size()
    //     );
    // }
    // if (!_obs_debug_printed)
    // {
    //     RCLCPP_INFO(
    //         _node->get_logger(),
    //         "OBS TOTAL SIZE = %zu (expected %d)",
    //         _input_obs.size(),
    //         _cfg.observation_dim
    //     );
    //     _obs_debug_printed = true;
    // }

    if (!_obs_debug_printed)
    {
        RCLCPP_INFO(
            _node->get_logger(),
            "OBS TERMS SIZE | command=%zu anchor=%zu base_ang_vel=%zu q=%zu dq=%zu prev_action=%zu",
            scaled_command.size(),
            scaled_motion_anchor_pos_b.size(),
            scaled_base_ang_vel.size(),
            scaled_q.size(),
            scaled_dq.size(),
            scaled_prev_action.size()
        );

        RCLCPP_INFO(
            _node->get_logger(),
            "OBS TOTAL SIZE = %zu (expected %d)",
            _input_obs.size(),
            _cfg.observation_dim
        );

        _obs_debug_printed = true;
    }
    
    // RCLCPP_INFO(
    //     _node->get_logger(),
    //     "OBS TOTAL SIZE = %zu (expected %d)",
    //     _input_obs.size(),
    //     _cfg.observation_dim
    // );

//     /* Check obs size */

    if (_input_obs.size() != static_cast<size_t>(_cfg.observation_dim))
    {
        RCLCPP_ERROR(
            _node->get_logger(),
            "ORT run failed: obs dim mismatch! expected=%d actual=%zu",
            _cfg.observation_dim,
            _input_obs.size()
        );
    }
}
//     if(_input_obs.size() != _cfg.observation_dim)
//     {
//         RCLCPP_ERROR(_node->get_logger(), "ORT run failed: obs dim mistmatch!");
//     }

// }

void RLPolicy::_run_onnx()
{
    // _input_time_step[0] = static_cast<float>(_time_step++);
    _input_time_step[0] = static_cast<int64_t>(_time_step++);

    std::vector<Ort::Value> input_values;
    input_values.emplace_back(
        Ort::Value::CreateTensor<float>(
        // Ort::Value::CreateTensor<int64_t>(

            _mem_info,
            _input_obs.data(),
            _input_obs.size(),
            _obs_shape.data(),
            _obs_shape.size()
        )
    );

    input_values.emplace_back(
        // Ort::Value::CreateTensor<float>(
        Ort::Value::CreateTensor<int64_t>(

            _mem_info,
            _input_time_step.data(),
            _input_time_step.size(),
            _time_step_shape.data(),
            _time_step_shape.size()
        )
    );
    // static const char* in_names[]  = { _obs_name.c_str() };
    // static const char* out_names[] = { _action_name.c_str() };
    // std::vector<Ort::Value> input_values;
    // input_values.push_back(
    //     Ort::Value::CreateTensor<float>(
    //         _mem_info, _input_obs.data(), _input_obs.size(),
    //         _obs_shape.data(), _obs_shape.size()
    //     )
    // );

    // Ort::RunOptions run_options;
    // try
    // {        
    //     std::vector<Ort::Value> outputs = _session->Run(
    //         run_options,
    //         in_names, input_values.data(), 1,
    //         out_names, 1
    //     );    

    //     for (size_t index = 0; index < _cfg.action_dim; index++)
    //     {
    //         _action[index] = *(outputs[0].GetTensorMutableData<float>() + index);
    //     }
    // }

    // Ort::RunOptions run_options;
    // try
    // {
    //     std::vector<Ort::Value> outputs = _session->Run(
    //         run_options,
    //         _input_names.data(), input_values.data(), input_values.size(),
    //         _output_names.data(), _output_names.size()
    //     );

    //     // actions [1, action_dim]
    //     {
    //         const float* ptr = outputs[0].GetTensorData<float>();
    //         _action.assign(ptr, ptr + _cfg.action_dim);
    //     }
    Ort::RunOptions run_options;
    try
    {        
        std::vector<Ort::Value> outputs = _session->Run(
            run_options,
             _input_names.data(), input_values.data(), input_values.size(),
            _output_names.data(), _output_names.size()
        );    

         const float* ptr = outputs[0].GetTensorData<float>();
        _action.assign(ptr, ptr + _cfg.action_dim);
    }
    catch (const std::exception& e) 
    {
        RCLCPP_ERROR(_node->get_logger(), "ORT run failed: %s", e.what());
    }
    catch (...) 
    {
        RCLCPP_ERROR(_node->get_logger(), "ORT run failed: unknown error");
    }
} 

    //     // joint_pos [1, action_dim]
    //     {
    //         const float* ptr = outputs[1].GetTensorData<float>();
    //         _joint_pos.assign(ptr, ptr + _cfg.action_dim);
    //     }

    //     // joint_vel [1, action_dim]
    //     {
    //         const float* ptr = outputs[2].GetTensorData<float>();
    //         _joint_vel.assign(ptr, ptr + _cfg.action_dim);
    //     }

    //     // body_pos_w [1, 11, 3]
    //     {
    //         const float* ptr = outputs[3].GetTensorData<float>();
    //         auto info = outputs[3].GetTensorTypeAndShapeInfo();
    //         size_t n = info.GetElementCount();
    //         _body_pos_w.assign(ptr, ptr + n);
    //     }

    //     // body_quat_w [1, 11, 4]
    //     {
    //         const float* ptr = outputs[4].GetTensorData<float>();
    //         auto info = outputs[4].GetTensorTypeAndShapeInfo();
    //         size_t n = info.GetElementCount();
    //         _body_quat_w.assign(ptr, ptr + n);
    //     }

    //     // body_lin_vel_w [1, 11, 3]
    //     {
    //         const float* ptr = outputs[5].GetTensorData<float>();
    //         auto info = outputs[5].GetTensorTypeAndShapeInfo();
    //         size_t n = info.GetElementCount();
    //         _body_lin_vel_w.assign(ptr, ptr + n);
    //     }

    //     // body_ang_vel_w [1, 11, 3]
    //     {
    //         const float* ptr = outputs[6].GetTensorData<float>();
    //         auto info = outputs[6].GetTensorTypeAndShapeInfo();
    //         size_t n = info.GetElementCount();
    //         _body_ang_vel_w.assign(ptr, ptr + n);
    //     }
    // }
//     catch (const std::exception& e) 
//     {
//         RCLCPP_ERROR(_node->get_logger(), "ORT run failed: %s", e.what());
//     }
//     catch (...) 
//     {
//         RCLCPP_ERROR(_node->get_logger(), "ORT run failed: unknown error");
//     }
// } 

std::vector<float> RLPolicy::_preprocess_actions()
{
    _policy_counter++;
    std::vector<float> processed_action(_cfg.action_dim, 0.0f);

    // Scale and offset by default joints
    for (size_t index = 0; index < _cfg.default_joint_positions.size(); index++)
        processed_action[index] = _action[index] * _cfg.action_scales[index] + _cfg.default_joint_positions[index];

    _prev_action = _action;
    return processed_action;
}
