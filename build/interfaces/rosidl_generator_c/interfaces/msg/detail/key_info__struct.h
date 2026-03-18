// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from interfaces:msg/KeyInfo.idl
// generated code does not contain a copyright notice

#ifndef INTERFACES__MSG__DETAIL__KEY_INFO__STRUCT_H_
#define INTERFACES__MSG__DETAIL__KEY_INFO__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'key_value'
// Member 'key_event'
#include "rosidl_runtime_c/string.h"

/// Struct defined in msg/KeyInfo in the package interfaces.
typedef struct interfaces__msg__KeyInfo
{
  rosidl_runtime_c__String key_value;
  rosidl_runtime_c__String key_event;
} interfaces__msg__KeyInfo;

// Struct for a sequence of interfaces__msg__KeyInfo.
typedef struct interfaces__msg__KeyInfo__Sequence
{
  interfaces__msg__KeyInfo * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} interfaces__msg__KeyInfo__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // INTERFACES__MSG__DETAIL__KEY_INFO__STRUCT_H_
