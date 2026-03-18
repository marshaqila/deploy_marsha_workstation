// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from interfaces:msg/CustomJointState.idl
// generated code does not contain a copyright notice
#include "interfaces/msg/detail/custom_joint_state__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `state`
#include "sensor_msgs/msg/detail/joint_state__functions.h"
// Member `kp`
// Member `kd`
#include "rosidl_runtime_c/primitives_sequence_functions.h"

bool
interfaces__msg__CustomJointState__init(interfaces__msg__CustomJointState * msg)
{
  if (!msg) {
    return false;
  }
  // state
  if (!sensor_msgs__msg__JointState__init(&msg->state)) {
    interfaces__msg__CustomJointState__fini(msg);
    return false;
  }
  // kp
  if (!rosidl_runtime_c__double__Sequence__init(&msg->kp, 0)) {
    interfaces__msg__CustomJointState__fini(msg);
    return false;
  }
  // kd
  if (!rosidl_runtime_c__double__Sequence__init(&msg->kd, 0)) {
    interfaces__msg__CustomJointState__fini(msg);
    return false;
  }
  return true;
}

void
interfaces__msg__CustomJointState__fini(interfaces__msg__CustomJointState * msg)
{
  if (!msg) {
    return;
  }
  // state
  sensor_msgs__msg__JointState__fini(&msg->state);
  // kp
  rosidl_runtime_c__double__Sequence__fini(&msg->kp);
  // kd
  rosidl_runtime_c__double__Sequence__fini(&msg->kd);
}

bool
interfaces__msg__CustomJointState__are_equal(const interfaces__msg__CustomJointState * lhs, const interfaces__msg__CustomJointState * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // state
  if (!sensor_msgs__msg__JointState__are_equal(
      &(lhs->state), &(rhs->state)))
  {
    return false;
  }
  // kp
  if (!rosidl_runtime_c__double__Sequence__are_equal(
      &(lhs->kp), &(rhs->kp)))
  {
    return false;
  }
  // kd
  if (!rosidl_runtime_c__double__Sequence__are_equal(
      &(lhs->kd), &(rhs->kd)))
  {
    return false;
  }
  return true;
}

bool
interfaces__msg__CustomJointState__copy(
  const interfaces__msg__CustomJointState * input,
  interfaces__msg__CustomJointState * output)
{
  if (!input || !output) {
    return false;
  }
  // state
  if (!sensor_msgs__msg__JointState__copy(
      &(input->state), &(output->state)))
  {
    return false;
  }
  // kp
  if (!rosidl_runtime_c__double__Sequence__copy(
      &(input->kp), &(output->kp)))
  {
    return false;
  }
  // kd
  if (!rosidl_runtime_c__double__Sequence__copy(
      &(input->kd), &(output->kd)))
  {
    return false;
  }
  return true;
}

interfaces__msg__CustomJointState *
interfaces__msg__CustomJointState__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  interfaces__msg__CustomJointState * msg = (interfaces__msg__CustomJointState *)allocator.allocate(sizeof(interfaces__msg__CustomJointState), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(interfaces__msg__CustomJointState));
  bool success = interfaces__msg__CustomJointState__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
interfaces__msg__CustomJointState__destroy(interfaces__msg__CustomJointState * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    interfaces__msg__CustomJointState__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
interfaces__msg__CustomJointState__Sequence__init(interfaces__msg__CustomJointState__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  interfaces__msg__CustomJointState * data = NULL;

  if (size) {
    data = (interfaces__msg__CustomJointState *)allocator.zero_allocate(size, sizeof(interfaces__msg__CustomJointState), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = interfaces__msg__CustomJointState__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        interfaces__msg__CustomJointState__fini(&data[i - 1]);
      }
      allocator.deallocate(data, allocator.state);
      return false;
    }
  }
  array->data = data;
  array->size = size;
  array->capacity = size;
  return true;
}

void
interfaces__msg__CustomJointState__Sequence__fini(interfaces__msg__CustomJointState__Sequence * array)
{
  if (!array) {
    return;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();

  if (array->data) {
    // ensure that data and capacity values are consistent
    assert(array->capacity > 0);
    // finalize all array elements
    for (size_t i = 0; i < array->capacity; ++i) {
      interfaces__msg__CustomJointState__fini(&array->data[i]);
    }
    allocator.deallocate(array->data, allocator.state);
    array->data = NULL;
    array->size = 0;
    array->capacity = 0;
  } else {
    // ensure that data, size, and capacity values are consistent
    assert(0 == array->size);
    assert(0 == array->capacity);
  }
}

interfaces__msg__CustomJointState__Sequence *
interfaces__msg__CustomJointState__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  interfaces__msg__CustomJointState__Sequence * array = (interfaces__msg__CustomJointState__Sequence *)allocator.allocate(sizeof(interfaces__msg__CustomJointState__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = interfaces__msg__CustomJointState__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
interfaces__msg__CustomJointState__Sequence__destroy(interfaces__msg__CustomJointState__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    interfaces__msg__CustomJointState__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
interfaces__msg__CustomJointState__Sequence__are_equal(const interfaces__msg__CustomJointState__Sequence * lhs, const interfaces__msg__CustomJointState__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!interfaces__msg__CustomJointState__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
interfaces__msg__CustomJointState__Sequence__copy(
  const interfaces__msg__CustomJointState__Sequence * input,
  interfaces__msg__CustomJointState__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(interfaces__msg__CustomJointState);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    interfaces__msg__CustomJointState * data =
      (interfaces__msg__CustomJointState *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!interfaces__msg__CustomJointState__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          interfaces__msg__CustomJointState__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!interfaces__msg__CustomJointState__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
