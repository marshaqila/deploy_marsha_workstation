// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from interfaces:msg/CustomJointState.idl
// generated code does not contain a copyright notice

#ifndef INTERFACES__MSG__DETAIL__CUSTOM_JOINT_STATE__BUILDER_HPP_
#define INTERFACES__MSG__DETAIL__CUSTOM_JOINT_STATE__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "interfaces/msg/detail/custom_joint_state__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace interfaces
{

namespace msg
{

namespace builder
{

class Init_CustomJointState_kd
{
public:
  explicit Init_CustomJointState_kd(::interfaces::msg::CustomJointState & msg)
  : msg_(msg)
  {}
  ::interfaces::msg::CustomJointState kd(::interfaces::msg::CustomJointState::_kd_type arg)
  {
    msg_.kd = std::move(arg);
    return std::move(msg_);
  }

private:
  ::interfaces::msg::CustomJointState msg_;
};

class Init_CustomJointState_kp
{
public:
  explicit Init_CustomJointState_kp(::interfaces::msg::CustomJointState & msg)
  : msg_(msg)
  {}
  Init_CustomJointState_kd kp(::interfaces::msg::CustomJointState::_kp_type arg)
  {
    msg_.kp = std::move(arg);
    return Init_CustomJointState_kd(msg_);
  }

private:
  ::interfaces::msg::CustomJointState msg_;
};

class Init_CustomJointState_state
{
public:
  Init_CustomJointState_state()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_CustomJointState_kp state(::interfaces::msg::CustomJointState::_state_type arg)
  {
    msg_.state = std::move(arg);
    return Init_CustomJointState_kp(msg_);
  }

private:
  ::interfaces::msg::CustomJointState msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::interfaces::msg::CustomJointState>()
{
  return interfaces::msg::builder::Init_CustomJointState_state();
}

}  // namespace interfaces

#endif  // INTERFACES__MSG__DETAIL__CUSTOM_JOINT_STATE__BUILDER_HPP_
