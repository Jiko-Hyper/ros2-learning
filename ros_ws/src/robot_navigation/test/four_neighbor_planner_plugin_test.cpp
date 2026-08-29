#include <iostream>

#include "nav2_core/global_planner.hpp"
#include "pluginlib/class_loader.hpp"

int main()
{
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader(
    "nav2_core", "nav2_core::GlobalPlanner");
  auto planner = loader.createSharedInstance(
    "robot_navigation::FourNeighborAStarPlanner");

  if (!planner) {
    std::cerr << "Failed to create four-neighbor planner plugin" << std::endl;
    return 1;
  }

  std::cout << "Four-neighbor planner plugin loading verified" << std::endl;
  return 0;
}
