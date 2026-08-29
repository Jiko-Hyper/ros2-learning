#ifndef ROBOT_NAVIGATION__FOUR_NEIGHBOR_ASTAR_PLANNER_HPP_
#define ROBOT_NAVIGATION__FOUR_NEIGHBOR_ASTAR_PLANNER_HPP_

#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav2_ros_common/tf2_factories.hpp"
#include "nav_msgs/msg/path.hpp"

namespace robot_navigation
{

namespace detail
{

struct GridCell
{
  unsigned int x;
  unsigned int y;
};

std::vector<GridCell> findFourNeighborPath(
  const nav2_costmap_2d::Costmap2D & costmap,
  const GridCell & start,
  const GridCell & goal,
  double turn_penalty,
  double cost_penalty,
  bool allow_unknown,
  unsigned char max_traversable_cost,
  const std::function<bool()> & cancel_checker);

}  // namespace detail

class FourNeighborAStarPlanner : public nav2_core::GlobalPlanner
{
public:
  void configure(
    const nav2::LifecycleNode::WeakPtr & parent,
    std::string name,
    nav2::TransformBuffer::SharedPtr tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    const std::vector<geometry_msgs::msg::PoseStamped> & viapoints,
    std::function<bool()> cancel_checker) override;

private:
  using WorldPoint = std::pair<double, double>;

  void appendSegment(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    const std::function<bool()> & cancel_checker,
    std::vector<WorldPoint> & points) const;

  void appendOrthogonalPoint(
    const WorldPoint & point,
    std::vector<WorldPoint> & points) const;

  nav2::LifecycleNode::WeakPtr node_;
  nav2::TransformBuffer::SharedPtr tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("FourNeighborAStarPlanner")};
  std::string name_;
  std::string global_frame_;

  double turn_penalty_{8.0};
  double cost_penalty_{2.0};
  double max_planning_time_{1.0};
  bool allow_unknown_{false};
  unsigned char max_traversable_cost_{252};
};

}  // namespace robot_navigation

#endif  // ROBOT_NAVIGATION__FOUR_NEIGHBOR_ASTAR_PLANNER_HPP_
