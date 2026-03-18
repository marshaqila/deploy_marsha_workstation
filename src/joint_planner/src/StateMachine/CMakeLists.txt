# add_library(planner_sm STATIC StateMachine_ImitationLearning.h StateMachine_ImitationLearning.cpp) #INI PUNYA AKU
# add_library(planner_sm STATIC StateMachine_ImitationLearning3.h StateMachine_ImitationLearning3.cpp) #INI PUNYA AKU
add_library(planner_sm STATIC StateMachine_ImitationLearning4.h StateMachine_ImitationLearning4.cpp) #INI PUNYA AKU

# add_library(planner_sm STATIC StateMachine_ControlledYaw_History_Obs.h StateMachine_ControlledYaw_History_Obs.cpp) #INI PUNYA MR THANH UNTUK DEPLOY
# add_library(planner_sm STATIC StateMachine_DataCollection_2_Left_Leg.h StateMachine_DataCollection_2_Left_Leg.cpp)

target_include_directories(planner_sm PUBLIC fsm actuator_interface data_interface event_manager planner rl_policy ${CMAKE_CURRENT_SOURCE_DIR})
ament_target_dependencies(planner_sm
  rclcpp
  # boost
)
target_link_libraries(planner_sm fsm actuator_interface data_interface event_manager planner rl_policy)