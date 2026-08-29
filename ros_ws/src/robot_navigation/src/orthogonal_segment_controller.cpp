#include "robot_navigation/orthogonal_segment_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include "nav2_core/controller_exceptions.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace robot_navigation
{
namespace
{
double yawOf(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double angleError(double target, double current)
{
  return std::atan2(std::sin(target - current), std::cos(target - current));
}

double signedClamped(double value, double minimum, double maximum)
{
  const double magnitude = std::clamp(std::abs(value), minimum, maximum);
  return std::copysign(magnitude, value);
}
}  // namespace

void OrthogonalSegmentController::configure(
  const nav2::LifecycleNode::WeakPtr & parent, std::string name,
  nav2::TransformBuffer::SharedPtr,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS>)
{
  node_ = parent;
  auto node = node_.lock();
  if (!node) {throw std::runtime_error("Failed to lock controller server node");}
  name_ = std::move(name);
  clock_ = node->get_clock();
  logger_ = node->get_logger();
  max_linear_speed_ = node->declare_or_get_parameter(name_ + ".max_linear_speed",
      max_linear_speed_);
  min_linear_speed_ = node->declare_or_get_parameter(name_ + ".min_linear_speed",
      min_linear_speed_);
  max_angular_speed_ = node->declare_or_get_parameter(name_ + ".max_angular_speed",
      max_angular_speed_);
  min_angular_speed_ = node->declare_or_get_parameter(name_ + ".min_angular_speed",
      min_angular_speed_);
  linear_gain_ = node->declare_or_get_parameter(name_ + ".linear_gain", linear_gain_);
  angular_gain_ = node->declare_or_get_parameter(name_ + ".angular_gain", angular_gain_);
  yaw_tolerance_ = node->declare_or_get_parameter(name_ + ".yaw_tolerance", yaw_tolerance_);
  corner_tolerance_ = node->declare_or_get_parameter(name_ + ".corner_tolerance",
      corner_tolerance_);
}

void OrthogonalSegmentController::cleanup() {clock_.reset();}
void OrthogonalSegmentController::activate() {}
void OrthogonalSegmentController::deactivate() {}
void OrthogonalSegmentController::newPathReceived(const nav_msgs::msg::Path &) {}
void OrthogonalSegmentController::reset() {}

geometry_msgs::msg::TwistStamped OrthogonalSegmentController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker,
  const nav_msgs::msg::Path & plan,
  const geometry_msgs::msg::PoseStamped & goal)
{
  if (plan.poses.empty()) {throw nav2_core::InvalidPath("Orthogonal path is empty");}
  geometry_msgs::msg::TwistStamped command;
  command.header = pose.header;
  command.header.stamp = clock_->now();
  const double robot_yaw = yawOf(pose.pose.orientation);

  if (goal_checker && goal_checker->isGoalXYReached(pose.pose, goal.pose, velocity, plan)) {
    const double error = angleError(yawOf(goal.pose.orientation), robot_yaw);
    if (std::abs(error) > yaw_tolerance_) {
      command.twist.angular.z = signedClamped(
        angular_gain_ * error, min_angular_speed_, max_angular_speed_);
    }
    return command;
  }

  std::size_t nearest = 0;
  double nearest_distance = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < plan.poses.size(); ++i) {
    const double dx = plan.poses[i].pose.position.x - pose.pose.position.x;
    const double dy = plan.poses[i].pose.position.y - pose.pose.position.y;
    const double distance = dx * dx + dy * dy;
    if (distance < nearest_distance) {nearest_distance = distance; nearest = i;}
  }

  while (nearest + 1 < plan.poses.size()) {
    const double dx = plan.poses[nearest].pose.position.x - pose.pose.position.x;
    const double dy = plan.poses[nearest].pose.position.y - pose.pose.position.y;
    if (std::hypot(dx, dy) > corner_tolerance_) {break;}
    ++nearest;
  }

  std::size_t segment_start = nearest;
  while (segment_start < plan.poses.size()) {
    const double desired_yaw = yawOf(plan.poses[segment_start].pose.orientation);
    std::size_t segment_end = segment_start;
    while (segment_end + 1 < plan.poses.size() &&
      std::abs(
        angleError(yawOf(plan.poses[segment_end + 1].pose.orientation), desired_yaw)) < 0.2)
    {
      ++segment_end;
    }

    const double dx = plan.poses[segment_end].pose.position.x - pose.pose.position.x;
    const double dy = plan.poses[segment_end].pose.position.y - pose.pose.position.y;
    const double remaining = std::cos(desired_yaw) * dx + std::sin(desired_yaw) * dy;

    // Judge a corner only along the active axis.  A small lateral simulation
    // drift must not leave the controller waiting forever at the old segment.
    if (remaining <= corner_tolerance_ && segment_end + 1 < plan.poses.size()) {
      segment_start = segment_end + 1;
      continue;
    }

    const double yaw_error = angleError(desired_yaw, robot_yaw);
    if (std::abs(yaw_error) > yaw_tolerance_) {
      command.twist.angular.z = signedClamped(
        angular_gain_ * yaw_error, min_angular_speed_, max_angular_speed_);
    } else if (remaining > corner_tolerance_) {
      command.twist.linear.x = std::clamp(
        linear_gain_ * remaining, min_linear_speed_, max_linear_speed_);
    }
    return command;
  }
  return command;
}

void OrthogonalSegmentController::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  if (percentage) {max_linear_speed_ = 0.15 * speed_limit / 100.0;} else {
    max_linear_speed_ = speed_limit;
  }
}

}  // namespace robot_navigation

PLUGINLIB_EXPORT_CLASS(robot_navigation::OrthogonalSegmentController, nav2_core::Controller)
