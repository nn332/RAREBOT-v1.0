#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



#[link(name = "cuboid_annotation_ros2__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__cuboid_annotation_ros2__srv__CuboidAnnotation_Request() -> *const std::ffi::c_void;
}

#[link(name = "cuboid_annotation_ros2__rosidl_generator_c")]
extern "C" {
    fn cuboid_annotation_ros2__srv__CuboidAnnotation_Request__init(msg: *mut CuboidAnnotation_Request) -> bool;
    fn cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<CuboidAnnotation_Request>, size: usize) -> bool;
    fn cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<CuboidAnnotation_Request>);
    fn cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<CuboidAnnotation_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<CuboidAnnotation_Request>) -> bool;
}

// Corresponds to cuboid_annotation_ros2__srv__CuboidAnnotation_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct CuboidAnnotation_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub image_path: rosidl_runtime_rs::String,

    /// 9个元素 (3x3)
    pub camera_matrix: rosidl_runtime_rs::Sequence<f64>,

    /// 5个元素
    pub dist_coeffs: rosidl_runtime_rs::Sequence<f64>,

    /// 单位: 米
    pub object_width: f64,

    /// 单位: 米
    pub object_height: f64,

    /// 单位: 米
    pub object_depth: f64,

}



impl Default for CuboidAnnotation_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !cuboid_annotation_ros2__srv__CuboidAnnotation_Request__init(&mut msg as *mut _) {
        panic!("Call to cuboid_annotation_ros2__srv__CuboidAnnotation_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for CuboidAnnotation_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for CuboidAnnotation_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for CuboidAnnotation_Request where Self: Sized {
  const TYPE_NAME: &'static str = "cuboid_annotation_ros2/srv/CuboidAnnotation_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__cuboid_annotation_ros2__srv__CuboidAnnotation_Request() }
  }
}


#[link(name = "cuboid_annotation_ros2__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__cuboid_annotation_ros2__srv__CuboidAnnotation_Response() -> *const std::ffi::c_void;
}

#[link(name = "cuboid_annotation_ros2__rosidl_generator_c")]
extern "C" {
    fn cuboid_annotation_ros2__srv__CuboidAnnotation_Response__init(msg: *mut CuboidAnnotation_Response) -> bool;
    fn cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<CuboidAnnotation_Response>, size: usize) -> bool;
    fn cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<CuboidAnnotation_Response>);
    fn cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<CuboidAnnotation_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<CuboidAnnotation_Response>) -> bool;
}

// Corresponds to cuboid_annotation_ros2__srv__CuboidAnnotation_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct CuboidAnnotation_Response {
    /// 24个浮点数 (8个点 * XYZ)
    pub object_points: rosidl_runtime_rs::Sequence<f64>,

    /// 3个浮点数 (旋转向量)
    pub rvec: rosidl_runtime_rs::Sequence<f64>,

    /// 3个浮点数 (平移向量)
    pub tvec: rosidl_runtime_rs::Sequence<f64>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub success: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub message: rosidl_runtime_rs::String,

}



impl Default for CuboidAnnotation_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !cuboid_annotation_ros2__srv__CuboidAnnotation_Response__init(&mut msg as *mut _) {
        panic!("Call to cuboid_annotation_ros2__srv__CuboidAnnotation_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for CuboidAnnotation_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for CuboidAnnotation_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for CuboidAnnotation_Response where Self: Sized {
  const TYPE_NAME: &'static str = "cuboid_annotation_ros2/srv/CuboidAnnotation_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__cuboid_annotation_ros2__srv__CuboidAnnotation_Response() }
  }
}






#[link(name = "cuboid_annotation_ros2__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__cuboid_annotation_ros2__srv__CuboidAnnotation() -> *const std::ffi::c_void;
}

// Corresponds to cuboid_annotation_ros2__srv__CuboidAnnotation
#[allow(missing_docs, non_camel_case_types)]
pub struct CuboidAnnotation;

impl rosidl_runtime_rs::Service for CuboidAnnotation {
    type Request = CuboidAnnotation_Request;
    type Response = CuboidAnnotation_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__cuboid_annotation_ros2__srv__CuboidAnnotation() }
    }
}


