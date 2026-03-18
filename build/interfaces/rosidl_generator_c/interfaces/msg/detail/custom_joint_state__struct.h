// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from interfaces:msg/CustomJointState.idl
// generated code does not contain a copyright notice

#ifndef INTERFACES__MSG__DETAIL__CUSTOM_JOINT_STATE__STRUCT_H_
#define INTERFACES__MSG__DETAIL__CUSTOM_JOINT_STATE__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'state'
#include "sensor_msgs/msg/detail/joint_state__struct.h"
// Member 'kp'
// Member 'kd'
#include "rosidl_runtime_c/primitives_sequence.h"

/// Struct defined in msg/CustomJointState in the package interfaces.
typedef struct interfaces__msg__CustomJointState
{
  sensor_msgs__msg__JointState state;
  rosidl_runtime_c__double__Sequence kp;
  rosidl_runtime_c__double__Sequence kd;
} interfaces__msg__CustomJointState;

// Struct for a sequence of interfaces__msg__CustomJointState.
typedef struct interfaces__msg__CustomJointState__Sequence
{
  interfaces__msg__CustomJointState * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} interfaces__msg__CustomJointState__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // INTERFACES__MSG__DETAIL__CUSTOM_JOINT_STATE__STRUCT_H_
