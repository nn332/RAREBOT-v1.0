#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};




// Corresponds to cuboid_annotation_ros2__srv__CuboidAnnotation_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct CuboidAnnotation_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub image_path: std::string::String,

    /// 9个元素 (3x3)
    pub camera_matrix: Vec<f64>,

    /// 5个元素
    pub dist_coeffs: Vec<f64>,

    /// 单位: 米
    pub object_width: f64,

    /// 单位: 米
    pub object_height: f64,

    /// 单位: 米
    pub object_depth: f64,

}



impl Default for CuboidAnnotation_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::CuboidAnnotation_Request::default())
  }
}

impl rosidl_runtime_rs::Message for CuboidAnnotation_Request {
  type RmwMsg = super::srv::rmw::CuboidAnnotation_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        image_path: msg.image_path.as_str().into(),
        camera_matrix: msg.camera_matrix.into(),
        dist_coeffs: msg.dist_coeffs.into(),
        object_width: msg.object_width,
        object_height: msg.object_height,
        object_depth: msg.object_depth,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        image_path: msg.image_path.as_str().into(),
        camera_matrix: msg.camera_matrix.as_slice().into(),
        dist_coeffs: msg.dist_coeffs.as_slice().into(),
      object_width: msg.object_width,
      object_height: msg.object_height,
      object_depth: msg.object_depth,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      image_path: msg.image_path.to_string(),
      camera_matrix: msg.camera_matrix
          .into_iter()
          .collect(),
      dist_coeffs: msg.dist_coeffs
          .into_iter()
          .collect(),
      object_width: msg.object_width,
      object_height: msg.object_height,
      object_depth: msg.object_depth,
    }
  }
}


// Corresponds to cuboid_annotation_ros2__srv__CuboidAnnotation_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct CuboidAnnotation_Response {
    /// 24个浮点数 (8个点 * XYZ)
    pub object_points: Vec<f64>,

    /// 3个浮点数 (旋转向量)
    pub rvec: Vec<f64>,

    /// 3个浮点数 (平移向量)
    pub tvec: Vec<f64>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub success: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub message: std::string::String,

}



impl Default for CuboidAnnotation_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::CuboidAnnotation_Response::default())
  }
}

impl rosidl_runtime_rs::Message for CuboidAnnotation_Response {
  type RmwMsg = super::srv::rmw::CuboidAnnotation_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        object_points: msg.object_points.into(),
        rvec: msg.rvec.into(),
        tvec: msg.tvec.into(),
        success: msg.success,
        message: msg.message.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        object_points: msg.object_points.as_slice().into(),
        rvec: msg.rvec.as_slice().into(),
        tvec: msg.tvec.as_slice().into(),
      success: msg.success,
        message: msg.message.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      object_points: msg.object_points
          .into_iter()
          .collect(),
      rvec: msg.rvec
          .into_iter()
          .collect(),
      tvec: msg.tvec
          .into_iter()
          .collect(),
      success: msg.success,
      message: msg.message.to_string(),
    }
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


