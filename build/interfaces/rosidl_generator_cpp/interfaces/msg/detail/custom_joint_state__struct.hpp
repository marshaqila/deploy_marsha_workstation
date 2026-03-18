// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from interfaces:msg/CustomJointState.idl
// generated code does not contain a copyright notice

#ifndef INTERFACES__MSG__DETAIL__CUSTOM_JOINT_STATE__STRUCT_HPP_
#define INTERFACES__MSG__DETAIL__CUSTOM_JOINT_STATE__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


// Include directives for member types
// Member 'state'
#include "sensor_msgs/msg/detail/joint_state__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__interfaces__msg__CustomJointState __attribute__((deprecated))
#else
# define DEPRECATED__interfaces__msg__CustomJointState __declspec(deprecated)
#endif

namespace interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct CustomJointState_
{
  using Type = CustomJointState_<ContainerAllocator>;

  explicit CustomJointState_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : state(_init)
  {
    (void)_init;
  }

  explicit CustomJointState_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : state(_alloc, _init)
  {
    (void)_init;
  }

  // field types and members
  using _state_type =
    sensor_msgs::msg::JointState_<ContainerAllocator>;
  _state_type state;
  using _kp_type =
    std::vector<double, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<double>>;
  _kp_type kp;
  using _kd_type =
    std::vector<double, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<double>>;
  _kd_type kd;

  // setters for named parameter idiom
  Type & set__state(
    const sensor_msgs::msg::JointState_<ContainerAllocator> & _arg)
  {
    this->state = _arg;
    return *this;
  }
  Type & set__kp(
    const std::vector<double, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<double>> & _arg)
  {
    this->kp = _arg;
    return *this;
  }
  Type & set__kd(
    const std::vector<double, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<double>> & _arg)
  {
    this->kd = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    interfaces::msg::CustomJointState_<ContainerAllocator> *;
  using ConstRawPtr =
    const interfaces::msg::CustomJointState_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<interfaces::msg::CustomJointState_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<interfaces::msg::CustomJointState_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      interfaces::msg::CustomJointState_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<interfaces::msg::CustomJointState_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      interfaces::msg::CustomJointState_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<interfaces::msg::CustomJointState_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<interfaces::msg::CustomJointState_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<interfaces::msg::CustomJointState_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__interfaces__msg__CustomJointState
    std::shared_ptr<interfaces::msg::CustomJointState_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__interfaces__msg__CustomJointState
    std::shared_ptr<interfaces::msg::CustomJointState_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const CustomJointState_ & other) const
  {
    if (this->state != other.state) {
      return false;
    }
    if (this->kp != other.kp) {
      return false;
    }
    if (this->kd != other.kd) {
      return false;
    }
    return true;
  }
  bool operator!=(const CustomJointState_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct CustomJointState_

// alias to use template instance with default allocator
using CustomJointState =
  interfaces::msg::CustomJointState_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace interfaces

#endif  // INTERFACES__MSG__DETAIL__CUSTOM_JOINT_STATE__STRUCT_HPP_
