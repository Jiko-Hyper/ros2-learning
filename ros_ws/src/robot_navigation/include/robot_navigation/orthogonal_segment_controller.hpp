#ifndef ROBOT_NAVIGATION__ORTHOGONAL_SEGMENT_CONTROLLER_HPP_
#define ROBOT_NAVIGATION__ORTHOGONAL_SEGMENT_CONTROLLER_HPP_

#include <memory>
#include <string>

#include "nav2_core/controller.hpp"

namespace robot_navigation
{

class OrthogonalSegmentController : public nav2_core::Controller
{
public:
  void configure(
    const nav2::LifecycleNode::WeakPtr & parent, std::string name,
    nav2::TransformBuffer::SharedPtr tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;
  void newPathReceived(const nav_msgs::msg::Path & path) override;
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker,
    const nav_msgs::msg::Path & transformed_global_plan,
    const geometry_msgs::msg::PoseStamped & global_goal) override;
  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;
  void reset() override;

private:
  nav2::LifecycleNode::WeakPtr node_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("OrthogonalSegmentController")};
  std::string name_;
  double max_linear_speed_{0.15};
  double min_linear_speed_{0.03};
  double max_angular_speed_{0.6};
  double min_angular_speed_{0.08};
  double linear_gain_{0.8};
  double angular_gain_{1.5};
  double yaw_tolerance_{0.025};
  double corner_tolerance_{0.02};
};

}  // namespace robot_navigation

#endif
