#include <iostream>
#include <memory>
#include <cmath>

#include "dwb_core/exceptions.hpp"
#include "dwb_core/trajectory_critic.hpp"
#include "pluginlib/class_loader.hpp"

namespace
{

bool isAccepted(
  dwb_core::TrajectoryCritic & critic,
  double x, double y, double theta)
{
  dwb_msgs::msg::Trajectory2D trajectory;
  trajectory.velocity.x = x;
  trajectory.velocity.y = y;
  trajectory.velocity.theta = theta;

  try {
    critic.scoreTrajectory(trajectory);
    return true;
  } catch (const dwb_core::IllegalTrajectoryException &) {
    return false;
  }
}

}  // namespace

int main()
{
  pluginlib::ClassLoader<dwb_core::TrajectoryCritic> loader(
    "dwb_core", "dwb_core::TrajectoryCritic");
  auto critic = loader.createSharedInstance(
    "robot_navigation::OrthogonalMotionCritic");

  const bool behavior_is_correct =
    // Stopped, X-only, Y-only, and angular-Z-only commands are valid.
    isAccepted(*critic, 0.0, 0.0, 0.0) &&
    isAccepted(*critic, 0.1, 0.0, 0.0) &&
    isAccepted(*critic, 0.0, 0.1, 0.0) &&
    isAccepted(*critic, 0.0, 0.0, 0.3) &&
    // Every two-axis combination and the three-axis combination are invalid.
    !isAccepted(*critic, 0.1, 0.0, 0.3) &&
    !isAccepted(*critic, 0.1, 0.1, 0.0) &&
    !isAccepted(*critic, 0.0, 0.1, 0.3) &&
    !isAccepted(*critic, 0.1, 0.1, 0.3);

  if (!behavior_is_correct) {
    std::cerr << "Orthogonal motion critic accepted an invalid command" << std::endl;
    return 1;
  }

  std::cout << "Orthogonal motion critic behavior verified" << std::endl;
  return 0;
}
