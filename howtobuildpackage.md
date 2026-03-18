### read me marsha: how to build the c package
source /opt/ros/foxy/setup.bash 
colcon build --symlink-install --packages-select interfaces
colcon build --symlink-install --packages-select vectornav_msgs
source install/setup.bash
download the onnx package in internet

change the path to the onnx package in CMakeLists.txt
#1 in cmakelist.txt RLPOLICY
#2 in cmakelist.txt Joint Planner

src/joint_planner/CMakeLists.txt:set(CMAKE_PREFIX_PATH ${CMAKE_PREFIX_PATH}; /home/gene/DanielWorkspace/ros2_ws/onnxruntime-linux-x64-1.21.0/lib/cmake)
src/joint_planner/src/RLPolicy/CMakeLists.txt:target_include_directories(rl_policy PUBLIC /home/gene/DanielWorkspace/ros2_ws/onnxruntime-linux-x64-1.21.0/include ${CMAKE_CURRENT_SOURCE_DIR})
src/joint_planner/src/RLPolicy/CMakeLists.txt:target_link_libraries(rl_policy /home/gene/DanielWorkspace/ros2_ws/onnxruntime-linux-x64-1.21.0/lib/libonnxruntime.so)

Change to the path of ur folder in that three path folder
build all the package with command:
colcon build --symlink-install 

source install/setup.bash

and after that the building done!

#colcon build --symlink-install --packages-select joint_planner


