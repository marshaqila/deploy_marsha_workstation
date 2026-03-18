gene@gene-GENE-KBU6:~/Marsha/ros2_ws$ ros2 launch launch_scripts test_all.launch.py
[INFO] [launch]: All log files can be found below /home/gene/.ros/log/2026-03-07-14-25-05-852663-gene-GENE-KBU6-10799
[INFO] [launch]: Default logging verbosity is set to INFO
[INFO] [joy_node-1]: process started with pid [10832]
[joy_node-1] [INFO] [1772861106.593961806] [joy_node]: Opened joystick: Logitech Gamepad F710.  deadzone: 0.050000
[INFO] [motor_state_pub-2]: process started with pid [10884]
[INFO] [motor_cmd_sub-3]: process started with pid [10888]
[INFO] [remote_controller_node-4]: process started with pid [10891]
[INFO] [joint_planner-5]: process started with pid [10922]
[motor_cmd_sub-3] MotorCommandSubscriber node started
[motor_state_pub-2] MotorPublisher node started
[joint_planner-5] [INFO] [1772861109.617523966] [joint_planner]: Loaded motion csv frames: 1074
[joint_planner-5] [ERROR] [1772861109.770539593] [joint_planner]: Failed to load ONNX model: Load model from /home/gene/Marsha/ros2_ws/src/joint_planner/src/RLPolicy/exported_policy/Policy_IL_1.onnx failed:/onnxruntime_src/onnxruntime/core/graph/model_load_utils.h:46 void onnxruntime::model_load_utils::ValidateOpsetForDomain(const std::unordered_map<std::__cxx11::basic_string<char>, int>&, const onnxruntime::logging::Logger&, bool, const std::string&, int) ONNX Runtime only *guarantees* support for models stamped with official released onnx opset versions. Opset 11 is under development and support for this is limited. The operator schemas and or other functionality may change before next ONNX release and in this case ONNX Runtime will not guarantee backward compatibility. Current official support for domain ai.onnx is till opset 0.
[joint_planner-5] 
[joint_planner-5] [INFO] [1772861109.771758219] [joint_planner]: Motion Tracking Policy: model load failed (/home/gene/Marsha/ros2_ws/src/joint_planner/src/RLPolicy/exported_policy/Policy_IL_1.onnx)
[joint_planner-5] [INFO] [1772861109.772574453] [joint_planner]: Initialize Motion Tracking Policy Done!
[joint_planner-5] [INFO] [1772861109.773171444] [joint_planner]: okrl
[joint_planner-5] [INFO] [1772861109.773887972] [joint_planner]: PlannerStateMachine: Initial state
[joint_planner-5] [INFO] [1772861112.815033063] [joint_planner]: PlannerStateMachine: Configuration state
[joint_planner-5] [INFO] [1772861115.877028955] [joint_planner]: PlannerStateMachine: Planning state
[joint_planner-5] [INFO] [1772861115.877093880] [joint_planner]: PlannerStateMachine: Waiting for Starting IMITATION LEARNING!