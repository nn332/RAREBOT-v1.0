#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};


#[link(name = "robot_kinematics__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__robot_kinematics__msg__FKSolution() -> *const std::ffi::c_void;
}

#[link(name = "robot_kinematics__rosidl_generator_c")]
extern "C" {
    fn robot_kinematics__msg__FKSolution__init(msg: *mut FKSolution) -> bool;
    fn robot_kinematics__msg__FKSolution__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<FKSolution>, size: usize) -> bool;
    fn robot_kinematics__msg__FKSolution__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<FKSolution>);
    fn robot_kinematics__msg__FKSolution__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<FKSolution>, out_seq: *mut rosidl_runtime_rs::Sequence<FKSolution>) -> bool;
}

// Corresponds to robot_kinematics__msg__FKSolution
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct FKSolution {

    // This member is not documented.
    #[allow(missing_docs)]
    pub joint_angles: [f64; 6],


    // This member is not documented.
    #[allow(missing_docs)]
    pub pose: geometry_msgs::msg::rmw::Pose,

}



impl Default for FKSolution {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !robot_kinematics__msg__FKSolution__init(&mut msg as *mut _) {
        panic!("Call to robot_kinematics__msg__FKSolution__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for FKSolution {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { robot_kinematics__msg__FKSolution__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { robot_kinematics__msg__FKSolution__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { robot_kinematics__msg__FKSolution__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for FKSolution {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for FKSolution where Self: Sized {
  const TYPE_NAME: &'static str = "robot_kinematics/msg/FKSolution";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__robot_kinematics__msg__FKSolution() }
  }
}


#[link(name = "robot_kinematics__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__robot_kinematics__msg__FKSolutionArray() -> *const std::ffi::c_void;
}

#[link(name = "robot_kinematics__rosidl_generator_c")]
extern "C" {
    fn robot_kinematics__msg__FKSolutionArray__init(msg: *mut FKSolutionArray) -> bool;
    fn robot_kinematics__msg__FKSolutionArray__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<FKSolutionArray>, size: usize) -> bool;
    fn robot_kinematics__msg__FKSolutionArray__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<FKSolutionArray>);
    fn robot_kinematics__msg__FKSolutionArray__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<FKSolutionArray>, out_seq: *mut rosidl_runtime_rs::Sequence<FKSolutionArray>) -> bool;
}

// Corresponds to robot_kinematics__msg__FKSolutionArray
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct FKSolutionArray {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub solutions: rosidl_runtime_rs::Sequence<super::super::msg::rmw::FKSolution>,

}



impl Default for FKSolutionArray {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !robot_kinematics__msg__FKSolutionArray__init(&mut msg as *mut _) {
        panic!("Call to robot_kinematics__msg__FKSolutionArray__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for FKSolutionArray {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { robot_kinematics__msg__FKSolutionArray__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { robot_kinematics__msg__FKSolutionArray__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { robot_kinematics__msg__FKSolutionArray__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for FKSolutionArray {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for FKSolutionArray where Self: Sized {
  const TYPE_NAME: &'static str = "robot_kinematics/msg/FKSolutionArray";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__robot_kinematics__msg__FKSolutionArray() }
  }
}


