// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from interfaces:msg/KeyInfo.idl
// generated code does not contain a copyright notice

#ifndef INTERFACES__MSG__DETAIL__KEY_INFO__BUILDER_HPP_
#define INTERFACES__MSG__DETAIL__KEY_INFO__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "interfaces/msg/detail/key_info__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace interfaces
{

namespace msg
{

namespace builder
{

class Init_KeyInfo_key_event
{
public:
  explicit Init_KeyInfo_key_event(::interfaces::msg::KeyInfo & msg)
  : msg_(msg)
  {}
  ::interfaces::msg::KeyInfo key_event(::interfaces::msg::KeyInfo::_key_event_type arg)
  {
    msg_.key_event = std::move(arg);
    return std::move(msg_);
  }

private:
  ::interfaces::msg::KeyInfo msg_;
};

class Init_KeyInfo_key_value
{
public:
  Init_KeyInfo_key_value()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_KeyInfo_key_event key_value(::interfaces::msg::KeyInfo::_key_value_type arg)
  {
    msg_.key_value = std::move(arg);
    return Init_KeyInfo_key_event(msg_);
  }

private:
  ::interfaces::msg::KeyInfo msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::interfaces::msg::KeyInfo>()
{
  return interfaces::msg::builder::Init_KeyInfo_key_value();
}

}  // namespace interfaces

#endif  // INTERFACES__MSG__DETAIL__KEY_INFO__BUILDER_HPP_
