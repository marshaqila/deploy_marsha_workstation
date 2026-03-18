#ifndef RL_POLICY2_H
#define RL_POLICY2_H

#include <memory>
#include <string>
#include <vector>
#include <array>
#include <unordered_map>
#include <tuple>
#include <cstdint>
#include <onnxruntime_cxx_api.h>
#include <rclcpp/rclcpp.hpp>
#include <boost/circular_buffer.hpp>

class RLPolicy 
{
public:
    struct ModelConfig 
    {

        int action_dim{0};
        int observation_dim{0};
        int observation_history_length{10};

        // // limits
        // float max_linear_velocity_x{0.0};
        // float max_linear_velocity_y{0.0};
        // float max_angular_velocity{0.0};

        // timing for internal phase update
        float control_rate_hz{50.0};
        
        // model / io
        std::string policy_file_path;
        std::string obs_name{"obs"};
        std::string action_name{"actions"};
        std::string time_step_name{"time_step"};
        // std::string joint_pos_name{"joint_pos"};
        // std::string joint_vel_name{"joint_vel"};
        // std::string body_pos_w_name{"body_pos_w"};
        // std::string body_quat_w_name{"body_quat_w"};
        // std::string body_lin_vel_w_name{"body_lin_vel_w"};
        // std::string body_ang_vel_w_name{"body_ang_vel_w"};

        std::vector<std::string> joint_names;
        std::vector<float> action_scales;
        std::vector<float> default_joint_positions;
        std::vector<float> rl_kps;
        std::vector<float> rl_kds;
    };

    struct Inputs 
    {
        std::vector<float> command;     // scaled 0.25 in obs
        std::vector<float> motion_anchor_pos_b; // Target anchor position in body frame
        std::vector<float> base_ang_vel;          
        std::vector<float> q;                        // 10
        std::vector<float> dq;                       // 10 (scaled 0.05 in obs)
        std::vector<float> prev_action;
        
    };

    explicit RLPolicy(const rclcpp::Node::SharedPtr node);

public:
    std::vector<float> run(const Inputs& in);

    bool is_ready() const { return _ready; }
    void reset();
    ModelConfig* cfg() { return &_cfg; }
    const std::vector<float>& prev_action() const { return _prev_action; }

      // getters multi-output
    // const std::vector<float>& joint_pos() const { return _joint_pos; }
    // const std::vector<float>& joint_vel() const { return _joint_vel; }
    // const std::vector<float>& body_pos_w() const { return _body_pos_w; }
    // const std::vector<float>& body_quat_w() const { return _body_quat_w; }
    // const std::vector<float>& body_lin_vel_w() const { return _body_lin_vel_w; }
    // const std::vector<float>& body_ang_vel_w() const { return _body_ang_vel_w; }

private:
    rclcpp::Node::SharedPtr _node;

    ModelConfig _cfg;
    std::vector<float> _action_scale;
    bool _ready{false};
    uint64_t _policy_counter = 0;
    uint64_t _time_step =0;

    // ONNX Runtime
    Ort::Env _env{ORT_LOGGING_LEVEL_WARNING, "MOTION_TRACKING_POLICY"};
    Ort::SessionOptions _opts{};
    std::unique_ptr<Ort::Session> _session;
    Ort::MemoryInfo _mem_info = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);

    // I/O names
    std::string _obs_name{"obs"};
    std::string _time_step_name{"time_step"};
    
    std::string _action_name{"actions"};
    // std::string _joint_pos_name{"joint_pos"};
    // std::string _joint_vel_name{"joint_vel"};
    // std::string _body_pos_w_name{"body_pos_w"};
    // std::string _body_quat_w_name{"body_quat_w"};
    // std::string _body_lin_vel_w_name{"body_lin_vel_w"};
    // std::string _body_ang_vel_w_name{"body_ang_vel_w"};





    // Buffers/tensors
    std::vector<const char *> _input_names;
    std::vector<const char *> _output_names;
    std::vector<float> _prev_action;
    std::vector<float> _action;
    std::vector<float> _input_obs;
    // std::vector<float> _input_time_step;
    std::vector<int64_t> _input_time_step;
    std::unique_ptr<Ort::Value> _obs_tensor;
    std::array<int64_t, 2> _obs_shape;
    std::array<int64_t, 2> _time_step_shape{1, 1};
    // multi-output buffers
    // std::vector<float> _joint_pos;
    // std::vector<float> _joint_vel;
    // std::vector<float> _body_pos_w;
    // std::vector<float> _body_quat_w;
    // std::vector<float> _body_lin_vel_w;
    // std::vector<float> _body_ang_vel_w;


private:
    std::vector<boost::circular_buffer<std::vector<float>>> _buffers;
    bool _obs_debug_printed{false};
    
    

private:
    void _load_model_config();
    bool _load_model(const std::string& onnx_path);

    void _prepare_obs_buffer();
    void _compute_observation(const Inputs& in);

    void _run_onnx();
    std::vector<float> _preprocess_actions();
};

#endif // RL_POLICY2_H
