#include "dexarm_moveit_config/dexarm_kinematics.hpp"

#include <cmath>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <moveit/kinematics_base/kinematics_base.hpp>
#include <moveit/robot_model/joint_model_group.hpp>
#include <moveit/robot_model/robot_model.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

namespace dexarm_kinematics
{

namespace
{

template <typename T>
T lookup_param(
  const rclcpp::Node::SharedPtr & node, const std::string & group_name,
  const std::string & name, T default_value)
{
  if (!node) {
    return default_value;
  }
  const std::array<std::string, 2> candidates{
    "robot_description_kinematics." + group_name + "." + name,
    group_name + "." + name,
  };
  for (const auto & key : candidates) {
    T value{};
    if (node->get_parameter(key, value)) {
      return value;
    }
  }
  return default_value;
}

double orientation_error_rad(const geometry_msgs::msg::Quaternion & q_msg, double expected_yaw)
{
  Eigen::Quaterniond q_target(q_msg.w, q_msg.x, q_msg.y, q_msg.z);
  if (q_target.squaredNorm() < 1e-12) {
    return 0.0;
  }
  q_target.normalize();
  const Eigen::Quaterniond q_actual(Eigen::AngleAxisd(expected_yaw, Eigen::Vector3d::UnitZ()));
  return q_actual.angularDistance(q_target);
}

struct ChainJoint
{
  bool active = true;
  size_t active_index = 0;  // 0..2 into active solution [q0, q1, q2]
  double multiplier = 1.0;
  double offset = 0.0;
};

}  // namespace

class DexArmKinematicsPlugin : public kinematics::KinematicsBase
{
public:
  bool initialize(
    const rclcpp::Node::SharedPtr & node,
    const moveit::core::RobotModel & robot_model,
    const std::string & group_name,
    const std::string & base_frame,
    const std::vector<std::string> & tip_frames,
    double search_discretization) override
  {
    node_ = node;

    std::string selected_tip = lookup_param<std::string>(node_, group_name, "tip_name", "");
    if (selected_tip.empty()) {
      if (tip_frames.size() == 1 && tip_frames[0] != "Out_1" && tip_frames[0] != "Out_2") {
        selected_tip = tip_frames[0];
      } else if (robot_model.hasLinkModel("EE")) {
        selected_tip = "EE";
      } else {
        RCLCPP_ERROR(
          logger(), "DexArmKinematicsPlugin could not determine a valid tip frame");
        return false;
      }
    }

    storeValues(robot_model, group_name, base_frame, {selected_tip}, search_discretization);

    const auto * jmg = robot_model_->getJointModelGroup(group_name_);
    if (!jmg) {
      RCLCPP_ERROR(logger(), "Unknown joint model group '%s'", group_name_.c_str());
      return false;
    }

    const auto & active_joints = jmg->getActiveJointModels();
    if (active_joints.size() != 3) {
      RCLCPP_ERROR(
        logger(), "DexArmKinematicsPlugin expects 3 active joints, got %zu", active_joints.size());
      return false;
    }

    for (size_t i = 0; i < 3; ++i) {
      const auto * jm = active_joints[i];
      if (jm->getType() != moveit::core::JointModel::REVOLUTE) {
        RCLCPP_ERROR(logger(), "Joint '%s' must be revolute", jm->getName().c_str());
        return false;
      }
      const auto & bounds = jm->getVariableBounds();
      if (!bounds.empty() && bounds[0].position_bounded_) {
        geometry_.lower[i] = bounds[0].min_position_;
        geometry_.upper[i] = bounds[0].max_position_;
      }
    }

    // MoveIt's RobotState::setFromIK builds a bijection over all non-fixed joints in the group
    // (including mimic joints), so joint_names_ and IK solution vectors must cover all of them.
    joint_names_.clear();
    chain_joints_.clear();
    for (const auto * jm : jmg->getJointModels()) {
      if (jm->getType() == moveit::core::JointModel::FIXED) {
        continue;
      }
      if (jm->getType() != moveit::core::JointModel::REVOLUTE) {
        RCLCPP_ERROR(logger(), "Unsupported joint type for '%s'", jm->getName().c_str());
        return false;
      }
      ChainJoint entry{};
      const auto * mimic = jm->getMimic();
      const auto * target_joint = mimic ? mimic : jm;
      bool found = false;
      for (size_t a = 0; a < 3; ++a) {
        if (active_joints[a] == target_joint) {
          entry.active = (mimic == nullptr);
          entry.active_index = a;
          entry.multiplier = mimic ? jm->getMimicFactor() : 1.0;
          entry.offset = mimic ? jm->getMimicOffset() : 0.0;
          found = true;
          break;
        }
      }
      if (!found) {
        RCLCPP_ERROR(
          logger(), "Mimic joint '%s' does not reference an active arm joint",
          jm->getName().c_str());
        return false;
      }
      joint_names_.push_back(jm->getName());
      chain_joints_.push_back(entry);
    }

    link_names_ = {tip_frames_[0]};

    // Read link translations directly from the loaded URDF RobotModel.
    const auto read_translation = [&](const std::string & link_name, double & x, double & y,
        double & z) -> bool {
        const auto * link = robot_model_->getLinkModel(link_name);
        if (!link) {
          RCLCPP_ERROR(logger(), "Missing link '%s' in RobotModel", link_name.c_str());
          return false;
        }
        const auto t = link->getJointOriginTransform().translation();
        x = t.x();
        y = t.y();
        z = t.z();
        return true;
      };

    if (!read_translation("B_Rot", geometry_.base_x, geometry_.base_y, geometry_.base_z) ||
      !read_translation("In_1", geometry_.sh_x, geometry_.sh_y, geometry_.sh_z) ||
      !read_translation("Join", geometry_.v1_x, geometry_.v1_y, geometry_.v1_z) ||
      !read_translation("In_2", geometry_.el_x, geometry_.el_y, geometry_.el_z) ||
      !read_translation("EE", geometry_.v2_x, geometry_.v2_y, geometry_.v2_z))
    {
      return false;
    }

    // Account for any fixed transform between EE and tip_frames_[0] (e.g., if tip is Suction).
    geometry_.tip_x = 0.0;
    geometry_.tip_y = 0.0;
    geometry_.tip_z = 0.0;
    if (tip_frames_[0] != "EE") {
      moveit::core::RobotState zero_state(robot_model_);
      zero_state.setToDefaultValues();
      zero_state.updateLinkTransforms();
      const auto ee_to_tip =
        zero_state.getGlobalLinkTransform("EE").inverse() *
        zero_state.getGlobalLinkTransform(tip_frames_[0]);
      const auto t = ee_to_tip.translation();
      geometry_.tip_x = t.x();
      geometry_.tip_y = t.y();
      geometry_.tip_z = t.z();
    }

    position_only_ik_ = lookup_param<bool>(node_, group_name_, "position_only_ik", true);
    geometry_.elbow_min_angle =
      lookup_param<double>(node_, group_name_, "elbow_min_angle", geometry_.elbow_min_angle);
    geometry_.elbow_max_angle =
      lookup_param<double>(node_, group_name_, "elbow_max_angle", geometry_.elbow_max_angle);
    geometry_.min_ee_z =
      lookup_param<double>(node_, group_name_, "min_ee_z", geometry_.min_ee_z);
    orientation_tolerance_ =
      lookup_param<double>(node_, group_name_, "orientation_tolerance", 0.05);

    initialized_ = true;
    return true;
  }

  bool getPositionIK(
    const geometry_msgs::msg::Pose & ik_pose,
    const std::vector<double> & ik_seed_state,
    std::vector<double> & solution,
    moveit_msgs::msg::MoveItErrorCodes & error_code,
    const kinematics::KinematicsQueryOptions & options =
    kinematics::KinematicsQueryOptions()) const override
  {
    return solve(ik_pose, ik_seed_state, {}, solution, IKCallbackFn{}, error_code, options);
  }

  bool searchPositionIK(
    const geometry_msgs::msg::Pose & ik_pose,
    const std::vector<double> & ik_seed_state,
    double /*timeout*/,
    std::vector<double> & solution,
    moveit_msgs::msg::MoveItErrorCodes & error_code,
    const kinematics::KinematicsQueryOptions & options =
    kinematics::KinematicsQueryOptions()) const override
  {
    return solve(ik_pose, ik_seed_state, {}, solution, IKCallbackFn{}, error_code, options);
  }

  bool searchPositionIK(
    const geometry_msgs::msg::Pose & ik_pose,
    const std::vector<double> & ik_seed_state,
    double /*timeout*/,
    const std::vector<double> & consistency_limits,
    std::vector<double> & solution,
    moveit_msgs::msg::MoveItErrorCodes & error_code,
    const kinematics::KinematicsQueryOptions & options =
    kinematics::KinematicsQueryOptions()) const override
  {
    return solve(
      ik_pose, ik_seed_state, consistency_limits, solution, IKCallbackFn{}, error_code, options);
  }

  bool searchPositionIK(
    const geometry_msgs::msg::Pose & ik_pose,
    const std::vector<double> & ik_seed_state,
    double /*timeout*/,
    std::vector<double> & solution,
    const IKCallbackFn & solution_callback,
    moveit_msgs::msg::MoveItErrorCodes & error_code,
    const kinematics::KinematicsQueryOptions & options =
    kinematics::KinematicsQueryOptions()) const override
  {
    return solve(ik_pose, ik_seed_state, {}, solution, solution_callback, error_code, options);
  }

  bool searchPositionIK(
    const geometry_msgs::msg::Pose & ik_pose,
    const std::vector<double> & ik_seed_state,
    double /*timeout*/,
    const std::vector<double> & consistency_limits,
    std::vector<double> & solution,
    const IKCallbackFn & solution_callback,
    moveit_msgs::msg::MoveItErrorCodes & error_code,
    const kinematics::KinematicsQueryOptions & options =
    kinematics::KinematicsQueryOptions()) const override
  {
    return solve(
      ik_pose, ik_seed_state, consistency_limits, solution, solution_callback, error_code, options);
  }

  bool getPositionFK(
    const std::vector<std::string> & link_names,
    const std::vector<double> & joint_angles,
    std::vector<geometry_msgs::msg::Pose> & poses) const override
  {
    if (!initialized_ || joint_angles.size() != joint_names_.size()) {
      return false;
    }
    moveit::core::RobotState state(robot_model_);
    state.setToDefaultValues();
    state.setJointGroupPositions(group_name_, joint_angles);
    state.updateLinkTransforms();

    const Eigen::Isometry3d base_inv = state.getGlobalLinkTransform(base_frame_).inverse();
    poses.resize(link_names.size());
    for (size_t i = 0; i < link_names.size(); ++i) {
      if (!robot_model_->hasLinkModel(link_names[i])) {
        return false;
      }
      const Eigen::Isometry3d tf = base_inv * state.getGlobalLinkTransform(link_names[i]);
      const Eigen::Vector3d t = tf.translation();
      const Eigen::Quaterniond q(tf.linear());
      poses[i].position.x = t.x();
      poses[i].position.y = t.y();
      poses[i].position.z = t.z();
      poses[i].orientation.x = q.x();
      poses[i].orientation.y = q.y();
      poses[i].orientation.z = q.z();
      poses[i].orientation.w = q.w();
    }
    return true;
  }

  const std::vector<std::string> & getJointNames() const override {return joint_names_;}
  const std::vector<std::string> & getLinkNames() const override {return link_names_;}

  bool supportsGroup(
    const moveit::core::JointModelGroup * jmg, std::string * error_text_out = nullptr) const override
  {
    if (!jmg || jmg->getActiveJointModels().size() != 3) {
      if (error_text_out) {
        *error_text_out = "DexArmKinematicsPlugin requires a 3-DOF revolute arm group";
      }
      return false;
    }
    return true;
  }

private:
  rclcpp::Logger logger() const
  {
    return node_ ? node_->get_logger() : rclcpp::get_logger("dexarm_kinematics");
  }

  bool solve(
    const geometry_msgs::msg::Pose & ik_pose,
    const std::vector<double> & ik_seed_state,
    const std::vector<double> & consistency_limits,
    std::vector<double> & solution,
    const IKCallbackFn & solution_callback,
    moveit_msgs::msg::MoveItErrorCodes & error_code,
    const kinematics::KinematicsQueryOptions & options) const
  {
    error_code.val = moveit_msgs::msg::MoveItErrorCodes::NO_IK_SOLUTION;
    if (!initialized_) {
      return false;
    }

    double seed_q0 = 0.0;
    for (size_t i = 0; i < chain_joints_.size() && i < ik_seed_state.size(); ++i) {
      if (chain_joints_[i].active && chain_joints_[i].active_index == 0) {
        seed_q0 = ik_seed_state[i];
        break;
      }
    }

    const auto solved = inverse_kinematics(
      geometry_, ik_pose.position.x, ik_pose.position.y, ik_pose.position.z, seed_q0);
    if (!solved) {
      return false;
    }

    if (!position_only_ik_ && !options.return_approximate_solution) {
      if (orientation_error_rad(ik_pose.orientation, (*solved)[0]) > orientation_tolerance_) {
        return false;
      }
    }

    std::vector<double> full_solution(chain_joints_.size(), 0.0);
    for (size_t i = 0; i < chain_joints_.size(); ++i) {
      const auto & cj = chain_joints_[i];
      full_solution[i] = cj.multiplier * (*solved)[cj.active_index] + cj.offset;
    }

    if (!consistency_limits.empty()) {
      if (consistency_limits.size() != full_solution.size() ||
        ik_seed_state.size() != full_solution.size())
      {
        return false;
      }
      for (size_t i = 0; i < full_solution.size(); ++i) {
        if (chain_joints_[i].active &&
          std::abs(full_solution[i] - ik_seed_state[i]) > consistency_limits[i])
        {
          return false;
        }
      }
    }

    solution = std::move(full_solution);
    error_code.val = moveit_msgs::msg::MoveItErrorCodes::SUCCESS;

    if (solution_callback) {
      solution_callback(ik_pose, solution, error_code);
      if (error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
        solution.clear();
        return false;
      }
    }
    return true;
  }

  bool initialized_ = false;
  bool position_only_ik_ = true;
  double orientation_tolerance_ = 0.05;
  Geometry geometry_{};
  std::vector<std::string> joint_names_;
  std::vector<ChainJoint> chain_joints_;
  std::vector<std::string> link_names_;
};

}  // namespace dexarm_kinematics

PLUGINLIB_EXPORT_CLASS(dexarm_kinematics::DexArmKinematicsPlugin, kinematics::KinematicsBase)
