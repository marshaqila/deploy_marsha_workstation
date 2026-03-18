// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from interfaces:msg/CustomJointState.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "interfaces/msg/detail/custom_joint_state__rosidl_typesupport_introspection_c.h"
#include "interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "interfaces/msg/detail/custom_joint_state__functions.h"
#include "interfaces/msg/detail/custom_joint_state__struct.h"


// Include directives for member types
// Member `state`
#include "sensor_msgs/msg/joint_state.h"
// Member `state`
#include "sensor_msgs/msg/detail/joint_state__rosidl_typesupport_introspection_c.h"
// Member `kp`
// Member `kd`
#include "rosidl_runtime_c/primitives_sequence_functions.h"

#ifdef __cplusplus
extern "C"
{
#endif

void interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__CustomJointState_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  interfaces__msg__CustomJointState__init(message_memory);
}

void interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__CustomJointState_fini_function(void * message_memory)
{
  interfaces__msg__CustomJointState__fini(message_memory);
}

size_t interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__size_function__CustomJointState__kp(
  const void * untyped_member)
{
  const rosidl_runtime_c__double__Sequence * member =
    (const rosidl_runtime_c__double__Sequence *)(untyped_member);
  return member->size;
}

const void * interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__get_const_function__CustomJointState__kp(
  const void * untyped_member, size_t index)
{
  const rosidl_runtime_c__double__Sequence * member =
    (const rosidl_runtime_c__double__Sequence *)(untyped_member);
  return &member->data[index];
}

void * interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__get_function__CustomJointState__kp(
  void * untyped_member, size_t index)
{
  rosidl_runtime_c__double__Sequence * member =
    (rosidl_runtime_c__double__Sequence *)(untyped_member);
  return &member->data[index];
}

void interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__fetch_function__CustomJointState__kp(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const double * item =
    ((const double *)
    interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__get_const_function__CustomJointState__kp(untyped_member, index));
  double * value =
    (double *)(untyped_value);
  *value = *item;
}

void interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__assign_function__CustomJointState__kp(
  void * untyped_member, size_t index, const void * untyped_value)
{
  double * item =
    ((double *)
    interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__get_function__CustomJointState__kp(untyped_member, index));
  const double * value =
    (const double *)(untyped_value);
  *item = *value;
}

bool interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__resize_function__CustomJointState__kp(
  void * untyped_member, size_t size)
{
  rosidl_runtime_c__double__Sequence * member =
    (rosidl_runtime_c__double__Sequence *)(untyped_member);
  rosidl_runtime_c__double__Sequence__fini(member);
  return rosidl_runtime_c__double__Sequence__init(member, size);
}

size_t interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__size_function__CustomJointState__kd(
  const void * untyped_member)
{
  const rosidl_runtime_c__double__Sequence * member =
    (const rosidl_runtime_c__double__Sequence *)(untyped_member);
  return member->size;
}

const void * interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__get_const_function__CustomJointState__kd(
  const void * untyped_member, size_t index)
{
  const rosidl_runtime_c__double__Sequence * member =
    (const rosidl_runtime_c__double__Sequence *)(untyped_member);
  return &member->data[index];
}

void * interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__get_function__CustomJointState__kd(
  void * untyped_member, size_t index)
{
  rosidl_runtime_c__double__Sequence * member =
    (rosidl_runtime_c__double__Sequence *)(untyped_member);
  return &member->data[index];
}

void interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__fetch_function__CustomJointState__kd(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const double * item =
    ((const double *)
    interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__get_const_function__CustomJointState__kd(untyped_member, index));
  double * value =
    (double *)(untyped_value);
  *value = *item;
}

void interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__assign_function__CustomJointState__kd(
  void * untyped_member, size_t index, const void * untyped_value)
{
  double * item =
    ((double *)
    interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__get_function__CustomJointState__kd(untyped_member, index));
  const double * value =
    (const double *)(untyped_value);
  *item = *value;
}

bool interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__resize_function__CustomJointState__kd(
  void * untyped_member, size_t size)
{
  rosidl_runtime_c__double__Sequence * member =
    (rosidl_runtime_c__double__Sequence *)(untyped_member);
  rosidl_runtime_c__double__Sequence__fini(member);
  return rosidl_runtime_c__double__Sequence__init(member, size);
}

static rosidl_typesupport_introspection_c__MessageMember interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__CustomJointState_message_member_array[3] = {
  {
    "state",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(interfaces__msg__CustomJointState, state),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "kp",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(interfaces__msg__CustomJointState, kp),  // bytes offset in struct
    NULL,  // default value
    interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__size_function__CustomJointState__kp,  // size() function pointer
    interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__get_const_function__CustomJointState__kp,  // get_const(index) function pointer
    interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__get_function__CustomJointState__kp,  // get(index) function pointer
    interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__fetch_function__CustomJointState__kp,  // fetch(index, &value) function pointer
    interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__assign_function__CustomJointState__kp,  // assign(index, value) function pointer
    interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__resize_function__CustomJointState__kp  // resize(index) function pointer
  },
  {
    "kd",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(interfaces__msg__CustomJointState, kd),  // bytes offset in struct
    NULL,  // default value
    interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__size_function__CustomJointState__kd,  // size() function pointer
    interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__get_const_function__CustomJointState__kd,  // get_const(index) function pointer
    interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__get_function__CustomJointState__kd,  // get(index) function pointer
    interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__fetch_function__CustomJointState__kd,  // fetch(index, &value) function pointer
    interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__assign_function__CustomJointState__kd,  // assign(index, value) function pointer
    interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__resize_function__CustomJointState__kd  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__CustomJointState_message_members = {
  "interfaces__msg",  // message namespace
  "CustomJointState",  // message name
  3,  // number of fields
  sizeof(interfaces__msg__CustomJointState),
  interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__CustomJointState_message_member_array,  // message members
  interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__CustomJointState_init_function,  // function to initialize message memory (memory has to be allocated)
  interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__CustomJointState_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__CustomJointState_message_type_support_handle = {
  0,
  &interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__CustomJointState_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_interfaces
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, interfaces, msg, CustomJointState)() {
  interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__CustomJointState_message_member_array[0].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, sensor_msgs, msg, JointState)();
  if (!interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__CustomJointState_message_type_support_handle.typesupport_identifier) {
    interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__CustomJointState_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &interfaces__msg__CustomJointState__rosidl_typesupport_introspection_c__CustomJointState_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif
