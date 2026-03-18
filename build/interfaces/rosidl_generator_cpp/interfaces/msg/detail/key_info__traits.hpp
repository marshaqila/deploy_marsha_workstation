// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from interfaces:msg/KeyInfo.idl
// generated code does not contain a copyright notice

#ifndef INTERFACES__MSG__DETAIL__KEY_INFO__TRAITS_HPP_
#define INTERFACES__MSG__DETAIL__KEY_INFO__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "interfaces/msg/detail/key_info__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const KeyInfo & msg,
  std::ostream & out)
{
  out << "{";
  // member: key_value
  {
    out << "key_value: ";
    rosidl_generator_traits::value_to_yaml(msg.key_value, out);
    out << ", ";
  }

  // member: key_event
  {
    out << "key_event: ";
    rosidl_generator_traits::value_to_yaml(msg.key_event, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const KeyInfo & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: key_value
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "key_value: ";
    rosidl_generator_traits::value_to_yaml(msg.key_value, out);
    out << "\n";
  }

  // member: key_event
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "key_event: ";
    rosidl_generator_traits::value_to_yaml(msg.key_event, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const KeyInfo & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace msg

}  // namespace interfaces

namespace rosidl_generator_traits
{

[[deprecated("use interfaces::msg::to_block_style_yaml() instead")]]
inline void to_yaml(
  const interfaces::msg::KeyInfo & msg,
  std::ostream & out, size_t indentation = 0)
{
  interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const interfaces::msg::KeyInfo & msg)
{
  return interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<interfaces::msg::KeyInfo>()
{
  return "interfaces::msg::KeyInfo";
}

template<>
inline const char * name<interfaces::msg::KeyInfo>()
{
  return "interfaces/msg/KeyInfo";
}

template<>
struct has_fixed_size<interfaces::msg::KeyInfo>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<interfaces::msg::KeyInfo>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<interfaces::msg::KeyInfo>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // INTERFACES__MSG__DETAIL__KEY_INFO__TRAITS_HPP_
