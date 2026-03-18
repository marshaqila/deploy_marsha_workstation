# add_library(rl_policy STATIC RLPolicy_GaitObs_History.cpp RLPolicy_GaitObs_History.h) #INI PUNYA MR THANH
# add_library(rl_policy STATIC RLPolicy_IL_History.cpp RLPolicy_IL_History.h) #INI PUNYAKU
# add_library(rl_policy STATIC RLPolicy_IL3_History.cpp RLPolicy_IL3_History.h) #INI PUNYAKU
add_library(rl_policy STATIC RLPolicy_IL4_History.cpp RLPolicy_IL4_History.h) #INI PUNYAKU

# add_library(rl_policy STATIC RLPolicy_IL2_History.cpp RLPolicy_IL2_History.h) #INI PUNYAKU



# /home/humanoid2/Marsha/ros2_ws/onnxruntime-linux-x64-1.21.0
target_include_directories(rl_policy PUBLIC /home/humanoid2/Marsha/ros2_ws/onnxruntime-linux-x64-1.21.0/include ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(rl_policy /home/humanoid2/Marsha/ros2_ws/onnxruntime-linux-x64-1.21.0/lib/libonnxruntime.so)
ament_target_dependencies(rl_policy rclcpp)
