#pragma once

#include <moveit/kinematics_base/kinematics_base.h>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/robot_state/robot_state.h>
#include <robot_kinematics/srv/solve_ik.hpp>

namespace moveit_kinematics_plugin {

class CustomKinematicsSolver : public kinematics::KinematicsBase
{
public:
    bool initialize(
        const rclcpp::Node::SharedPtr& node,
        const moveit::core::RobotModel& robot_model,
        const std::string& group_name,
        const std::string& base_frame,
        const std::vector<std::string>& tip_frames,
        double search_discretization) override;

    bool getPositionIK(
        const geometry_msgs::msg::Pose& ik_pose,
        const std::vector<double>& ik_seed_state,
        std::vector<double>& solution,
        moveit_msgs::msg::MoveItErrorCodes& error_code,
        const kinematics::KinematicsQueryOptions& options) const override;

    // 固定1: 使用正确完整的IKCallbackFn类型
    bool searchPositionIK(
        const geometry_msgs::msg::Pose& ik_pose,
        const std::vector<double>& ik_seed_state,
        double timeout,
        std::vector<double>& solution,
        const kinematics::KinematicsBase::IKCallbackFn& solution_callback,
        moveit_msgs::msg::MoveItErrorCodes& error_code,
        const kinematics::KinematicsQueryOptions& options) const override;

    // 固定2: 使用正确完整的IKCallbackFn类型
    bool searchPositionIK(
        const geometry_msgs::msg::Pose& ik_pose,
        const std::vector<double>& ik_seed_state,
        double timeout,
        const std::vector<double>& consistency_limits,
        std::vector<double>& solution,
        const kinematics::KinematicsBase::IKCallbackFn& solution_callback,
        moveit_msgs::msg::MoveItErrorCodes& error_code,
        const kinematics::KinematicsQueryOptions& options) const override;

    // 固定3: 添加缺失的searchPositionIK重载(无回调版本)
    bool searchPositionIK(
        const geometry_msgs::msg::Pose& ik_pose,
        const std::vector<double>& ik_seed_state,
        double timeout,
        std::vector<double>& solution,
        moveit_msgs::msg::MoveItErrorCodes& error_code,
        const kinematics::KinematicsQueryOptions& options) const override;

    // 固定4: 添加缺失的searchPositionIK重载(含一致性约束)
    bool searchPositionIK(
        const geometry_msgs::msg::Pose& ik_pose,
        const std::vector<double>& ik_seed_state,
        double timeout,
        const std::vector<double>& consistency_limits,
        std::vector<double>& solution,
        moveit_msgs::msg::MoveItErrorCodes& error_code,
        const kinematics::KinematicsQueryOptions& options) const override;

    bool getPositionFK(
        const std::vector<std::string>& link_names,
        const std::vector<double>& joint_angles,
        std::vector<geometry_msgs::msg::Pose>& poses) const override;

    const std::vector<std::string>& getJointNames() const override;
    const std::vector<std::string>& getLinkNames() const override;
    const std::string& getBaseFrame() const override;
    const std::string& getTipFrame() const override;
    const std::string& getGroupName() const override;
    bool supportsGroup(const moveit::core::JointModelGroup* jmg, 
                      std::string* error_text_out) const override;

private:
    bool callIKService(const geometry_msgs::msg::Pose& ik_pose,
                      const std::vector<double>& ik_seed_state,
                      std::vector<double>& solution,
                      moveit_msgs::msg::MoveItErrorCodes& error_code) const;
    
    rclcpp::Node::SharedPtr node_;
    const moveit::core::JointModelGroup* joint_model_group_ = nullptr;  // 修正5: 使用原始指针
    rclcpp::Client<robot_kinematics::srv::SolveIK>::SharedPtr ik_service_client_;
};

} // namespace moveit_kinematics_plugin
