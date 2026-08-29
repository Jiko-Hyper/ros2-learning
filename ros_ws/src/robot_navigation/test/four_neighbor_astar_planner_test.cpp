#include <cmath>
#include <iostream>

#include "nav2_core/planner_exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "robot_navigation/four_neighbor_astar_planner.hpp"

namespace
{

using robot_navigation::detail::GridCell;

int countTurns(const std::vector<GridCell> & path)
{
  int turns = 0;
  int previous_dx = 0;
  int previous_dy = 0;
  for (std::size_t index = 1; index < path.size(); ++index) {
    const int dx = static_cast<int>(path[index].x) - static_cast<int>(path[index - 1].x);
    const int dy = static_cast<int>(path[index].y) - static_cast<int>(path[index - 1].y);
    if (index > 1U && (dx != previous_dx || dy != previous_dy)) {
      ++turns;
    }
    previous_dx = dx;
    previous_dy = dy;
  }
  return turns;
}

bool isFourConnected(const std::vector<GridCell> & path)
{
  for (std::size_t index = 1; index < path.size(); ++index) {
    const int dx = static_cast<int>(path[index].x) - static_cast<int>(path[index - 1].x);
    const int dy = static_cast<int>(path[index].y) - static_cast<int>(path[index - 1].y);
    if (std::abs(dx) + std::abs(dy) != 1) {
      return false;
    }
  }
  return true;
}

}  // namespace

int main()
{
  nav2_costmap_2d::Costmap2D costmap(12, 12, 0.1, 0.0, 0.0, 0);
  const auto empty_cancel_checker = []() {return false;};

  const auto open_path = robot_navigation::detail::findFourNeighborPath(
    costmap, GridCell{1, 1}, GridCell{8, 6}, 8.0, 0.0, false, 252,
    empty_cancel_checker);
  if (!isFourConnected(open_path) || countTurns(open_path) != 1) {
    std::cerr << "Open-space path is not a one-corner Manhattan path" << std::endl;
    return 1;
  }

  for (unsigned int y = 0; y < 10; ++y) {
    if (y != 7U) {
      costmap.setCost(5, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }
  const auto obstacle_path = robot_navigation::detail::findFourNeighborPath(
    costmap, GridCell{1, 1}, GridCell{8, 6}, 8.0, 0.0, false, 252,
    empty_cancel_checker);
  if (!isFourConnected(obstacle_path)) {
    std::cerr << "Obstacle path contains a diagonal step" << std::endl;
    return 1;
  }
  for (const auto & cell : obstacle_path) {
    if (costmap.getCost(cell.x, cell.y) >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
      std::cerr << "Obstacle path crosses a blocked cell" << std::endl;
      return 1;
    }
  }

  std::cout << "Four-neighbor A* behavior verified" << std::endl;
  return 0;
}
