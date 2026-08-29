#include "robot_navigation/orthogonal_motion_critic.hpp"

#include <cmath>
#include <stdexcept>

#include "dwb_core/exceptions.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace robot_navigation
{

void OrthogonalMotionCritic::onInit()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("Failed to lock controller server node");
  }

  const auto parameter_prefix = dwb_plugin_name_ + "." + name_ + ".";
  linear_velocity_threshold_ = node->declare_or_get_parameter(
    parameter_prefix + "linear_velocity_threshold", linear_velocity_threshold_);
  angular_velocity_threshold_ = node->declare_or_get_parameter(
    parameter_prefix + "angular_velocity_threshold", angular_velocity_threshold_);
}

double OrthogonalMotionCritic::scoreTrajectory(
  const dwb_msgs::msg::Trajectory2D & trajectory)
{
  const auto & velocity = trajectory.velocity;
  const int active_axes =
    (std::abs(velocity.x) > linear_velocity_threshold_ ? 1 : 0) +
    (std::abs(velocity.y) > linear_velocity_threshold_ ? 1 : 0) +
    (std::abs(velocity.theta) > angular_velocity_threshold_ ? 1 : 0);

  if (active_axes > 1) {
    throw dwb_core::IllegalTrajectoryException(
            name_, "Only one of linear.x, linear.y, and angular.z may be active");
  }

  return 0.0;
}

}  // namespace robot_navigation

PLUGINLIB_EXPORT_CLASS(
  robot_navigation::OrthogonalMotionCritic,
  dwb_core::TrajectoryCritic)
