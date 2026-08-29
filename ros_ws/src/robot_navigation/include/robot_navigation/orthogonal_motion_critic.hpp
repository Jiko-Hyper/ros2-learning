#ifndef ROBOT_NAVIGATION__ORTHOGONAL_MOTION_CRITIC_HPP_
#define ROBOT_NAVIGATION__ORTHOGONAL_MOTION_CRITIC_HPP_

#include "dwb_core/trajectory_critic.hpp"

namespace robot_navigation
{

// While moving, allow exactly one of linear.x, linear.y, and angular.z
// (represented by Twist2D::theta). A fully stopped command is also valid.
class OrthogonalMotionCritic : public dwb_core::TrajectoryCritic
{
public:
  void onInit() override;
  double scoreTrajectory(const dwb_msgs::msg::Trajectory2D & trajectory) override;

private:
  double linear_velocity_threshold_{0.005};
  double angular_velocity_threshold_{0.005};
};

}  // namespace robot_navigation

#endif  // ROBOT_NAVIGATION__ORTHOGONAL_MOTION_CRITIC_HPP_
