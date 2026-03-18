// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from interfaces:msg/KeyInfo.idl
// generated code does not contain a copyright notice

#ifndef INTERFACES__MSG__DETAIL__KEY_INFO__STRUCT_HPP_
#define INTERFACES__MSG__DETAIL__KEY_INFO__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__interfaces__msg__KeyInfo __attribute__((deprecated))
#else
# define DEPRECATED__interfaces__msg__KeyInfo __declspec(deprecated)
#endif

namespace interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct KeyInfo_
{
  using Type = KeyInfo_<ContainerAllocator>;

  explicit KeyInfo_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->key_value = "";
      this->key_event = "";
    }
  }

  explicit KeyInfo_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : key_value(_alloc),
    key_event(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->key_value = "";
      this->key_event = "";
    }
  }

  // field types and members
  using _key_value_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _key_value_type key_value;
  using _key_event_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _key_event_type key_event;

  // setters for named parameter idiom
  Type & set__key_value(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->key_value = _arg;
    return *this;
  }
  Type & set__key_event(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->key_event = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    interfaces::msg::KeyInfo_<ContainerAllocator> *;
  using ConstRawPtr =
    const interfaces::msg::KeyInfo_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<interfaces::msg::KeyInfo_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<interfaces::msg::KeyInfo_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      interfaces::msg::KeyInfo_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<interfaces::msg::KeyInfo_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      interfaces::msg::KeyInfo_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<interfaces::msg::KeyInfo_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<interfaces::msg::KeyInfo_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<interfaces::msg::KeyInfo_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__interfaces__msg__KeyInfo
    std::shared_ptr<interfaces::msg::KeyInfo_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__interfaces__msg__KeyInfo
    std::shared_ptr<interfaces::msg::KeyInfo_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const KeyInfo_ & other) const
  {
    if (this->key_value != other.key_value) {
      return false;
    }
    if (this->key_event != other.key_event) {
      return false;
    }
    return true;
  }
  bool operator!=(const KeyInfo_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct KeyInfo_

// alias to use template instance with default allocator
using KeyInfo =
  interfaces::msg::KeyInfo_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace interfaces

#endif  // INTERFACES__MSG__DETAIL__KEY_INFO__STRUCT_HPP_
