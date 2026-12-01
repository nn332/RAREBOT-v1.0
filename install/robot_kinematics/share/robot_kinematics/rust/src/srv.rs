#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};




// Corresponds to robot_kinematics__srv__SolveIK_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SolveIK_Request {
    /// 目标位姿
    pub target_pose: geometry_msgs::msg::Pose,

    /// 关节名称列表
    pub joint_names: Vec<std::string::String>,

    /// 初始关节状态
    pub seed_state: Vec<f64>,

}



impl Default for SolveIK_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::SolveIK_Request::default())
  }
}

impl rosidl_runtime_rs::Message for SolveIK_Request {
  type RmwMsg = super::srv::rmw::SolveIK_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        target_pose: geometry_msgs::msg::Pose::into_rmw_message(std::borrow::Cow::Owned(msg.target_pose)).into_owned(),
        joint_names: msg.joint_names
          .into_iter()
          .map(|elem| elem.as_str().into())
          .collect(),
        seed_state: msg.seed_state.into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        target_pose: geometry_msgs::msg::Pose::into_rmw_message(std::borrow::Cow::Borrowed(&msg.target_pose)).into_owned(),
        joint_names: msg.joint_names
          .iter()
          .map(|elem| elem.as_str().into())
          .collect(),
        seed_state: msg.seed_state.as_slice().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      target_pose: geometry_msgs::msg::Pose::from_rmw_message(msg.target_pose),
      joint_names: msg.joint_names
          .into_iter()
          .map(|elem| elem.to_string())
          .collect(),
      seed_state: msg.seed_state
          .into_iter()
          .collect(),
    }
  }
}


// Corresponds to robot_kinematics__srv__SolveIK_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SolveIK_Response {
    /// 求解结果
    pub solution: Vec<f64>,

    /// 错误码 (0=成功)
    pub error_code: i32,

    /// 错误信息
    pub error_msg: std::string::String,

}



impl Default for SolveIK_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::SolveIK_Response::default())
  }
}

impl rosidl_runtime_rs::Message for SolveIK_Response {
  type RmwMsg = super::srv::rmw::SolveIK_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        solution: msg.solution.into(),
        error_code: msg.error_code,
        error_msg: msg.error_msg.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        solution: msg.solution.as_slice().into(),
      error_code: msg.error_code,
        error_msg: msg.error_msg.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      solution: msg.solution
          .into_iter()
          .collect(),
      error_code: msg.error_code,
      error_msg: msg.error_msg.to_string(),
    }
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


