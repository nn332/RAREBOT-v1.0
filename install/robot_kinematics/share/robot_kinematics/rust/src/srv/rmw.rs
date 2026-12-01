#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



#[link(name = "robot_kinematics__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__robot_kinematics__srv__SolveIK_Request() -> *const std::ffi::c_void;
}

#[link(name = "robot_kinematics__rosidl_generator_c")]
extern "C" {
    fn robot_kinematics__srv__SolveIK_Request__init(msg: *mut SolveIK_Request) -> bool;
    fn robot_kinematics__srv__SolveIK_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SolveIK_Request>, size: usize) -> bool;
    fn robot_kinematics__srv__SolveIK_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SolveIK_Request>);
    fn robot_kinematics__srv__SolveIK_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SolveIK_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<SolveIK_Request>) -> bool;
}

// Corresponds to robot_kinematics__srv__SolveIK_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SolveIK_Request {
    /// 目标位姿
    pub target_pose: geometry_msgs::msg::rmw::Pose,

    /// 关节名称列表
    pub joint_names: rosidl_runtime_rs::Sequence<rosidl_runtime_rs::String>,

    /// 初始关节状态
    pub seed_state: rosidl_runtime_rs::Sequence<f64>,

}



impl Default for SolveIK_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !robot_kinematics__srv__SolveIK_Request__init(&mut msg as *mut _) {
        panic!("Call to robot_kinematics__srv__SolveIK_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SolveIK_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { robot_kinematics__srv__SolveIK_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { robot_kinematics__srv__SolveIK_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { robot_kinematics__srv__SolveIK_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SolveIK_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SolveIK_Request where Self: Sized {
  const TYPE_NAME: &'static str = "robot_kinematics/srv/SolveIK_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__robot_kinematics__srv__SolveIK_Request() }
  }
}


#[link(name = "robot_kinematics__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__robot_kinematics__srv__SolveIK_Response() -> *const std::ffi::c_void;
}

#[link(name = "robot_kinematics__rosidl_generator_c")]
extern "C" {
    fn robot_kinematics__srv__SolveIK_Response__init(msg: *mut SolveIK_Response) -> bool;
    fn robot_kinematics__srv__SolveIK_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SolveIK_Response>, size: usize) -> bool;
    fn robot_kinematics__srv__SolveIK_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SolveIK_Response>);
    fn robot_kinematics__srv__SolveIK_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SolveIK_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<SolveIK_Response>) -> bool;
}

// Corresponds to robot_kinematics__srv__SolveIK_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SolveIK_Response {
    /// 求解结果
    pub solution: rosidl_runtime_rs::Sequence<f64>,

    /// 错误码 (0=成功)
    pub error_code: i32,

    /// 错误信息
    pub error_msg: rosidl_runtime_rs::String,

}



impl Default for SolveIK_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !robot_kinematics__srv__SolveIK_Response__init(&mut msg as *mut _) {
        panic!("Call to robot_kinematics__srv__SolveIK_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SolveIK_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { robot_kinematics__srv__SolveIK_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { robot_kinematics__srv__SolveIK_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { robot_kinematics__srv__SolveIK_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SolveIK_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SolveIK_Response where Self: Sized {
  const TYPE_NAME: &'static str = "robot_kinematics/srv/SolveIK_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__robot_kinematics__srv__SolveIK_Response() }
  }
}






#[link(name = "robot_kinematics__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__robot_kinematics__srv__SolveIK() -> *const std::ffi::c_void;
}

// Corresponds to robot_kinematics__srv__SolveIK
#[allow(missing_docs, non_camel_case_types)]
pub struct SolveIK;

impl rosidl_runtime_rs::Service for SolveIK {
    type Request = SolveIK_Request;
    type Response = SolveIK_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__robot_kinematics__srv__SolveIK() }
    }
}


