#include "robot_navigation/four_neighbor_astar_planner.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <mutex>
#include <queue>
#include <stdexcept>
#include <utility>

#include "nav2_core/planner_exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace robot_navigation
{

namespace
{

constexpr int kDirectionCount = 4;
constexpr int kNoDirection = 4;
constexpr int kStateDirections = 5;
constexpr double kPointEpsilon = 1e-9;

const std::array<int, kDirectionCount> kDx{{1, 0, -1, 0}};
const std::array<int, kDirectionCount> kDy{{0, 1, 0, -1}};

struct QueueEntry
{
  std::size_t state;
  double g;
  double f;
  std::size_t sequence;
};

struct QueueEntryGreater
{
  bool operator()(const QueueEntry & left, const QueueEntry & right) const
  {
    if (left.f != right.f) {
      return left.f > right.f;
    }
    if (left.g != right.g) {
      return left.g < right.g;
    }
    return left.sequence > right.sequence;
  }
};

bool samePoint(
  const std::pair<double, double> & left,
  const std::pair<double, double> & right)
{
  return std::abs(left.first - right.first) < kPointEpsilon &&
         std::abs(left.second - right.second) < kPointEpsilon;
}

}  // namespace

namespace detail
{

std::vector<GridCell> findFourNeighborPath(
  const nav2_costmap_2d::Costmap2D & costmap,
  const GridCell & start,
  const GridCell & goal,
  double turn_penalty,
  double cost_penalty,
  bool allow_unknown,
  unsigned char max_traversable_cost,
  const std::function<bool()> & cancel_checker)
{
  const auto width = costmap.getSizeInCellsX();
  const auto height = costmap.getSizeInCellsY();
  if (start.x >= width || start.y >= height || goal.x >= width || goal.y >= height) {
    throw nav2_core::NoValidPathCouldBeFound("Grid endpoint is outside the costmap");
  }

  const auto traversable = [&](unsigned int x, unsigned int y) {
      const auto cost = costmap.getCost(x, y);
      if (cost == nav2_costmap_2d::NO_INFORMATION) {
        return allow_unknown;
      }
      return cost <= max_traversable_cost;
    };

  if (!traversable(start.x, start.y)) {
    throw nav2_core::StartOccupied("Start cell is occupied");
  }
  if (!traversable(goal.x, goal.y)) {
    throw nav2_core::GoalOccupied("Goal cell is occupied");
  }
  if (cancel_checker && cancel_checker()) {
    throw nav2_core::PlannerCancelled("Four-neighbor A* planning was cancelled");
  }

  const auto cellIndex = [width](unsigned int x, unsigned int y) {
      return static_cast<std::size_t>(y) * width + x;
    };
  const auto stateIndex = [&](unsigned int x, unsigned int y, int direction) {
      return cellIndex(x, y) * kStateDirections + static_cast<std::size_t>(direction);
    };
  const auto heuristic = [&](unsigned int x, unsigned int y) {
      return static_cast<double>(
        std::abs(static_cast<int>(goal.x) - static_cast<int>(x)) +
        std::abs(static_cast<int>(goal.y) - static_cast<int>(y)));
    };

  const std::size_t state_count =
    static_cast<std::size_t>(width) * height * kStateDirections;
  const auto invalid_state = std::numeric_limits<std::size_t>::max();
  std::vector<double> g_score(state_count, std::numeric_limits<double>::infinity());
  std::vector<std::size_t> parent(state_count, invalid_state);
  std::priority_queue<QueueEntry, std::vector<QueueEntry>, QueueEntryGreater> open;

  const auto start_state = stateIndex(start.x, start.y, kNoDirection);
  g_score[start_state] = 0.0;
  std::size_t sequence = 0;
  open.push(QueueEntry{start_state, 0.0, heuristic(start.x, start.y), sequence++});

  std::size_t goal_state = invalid_state;
  std::size_t expansions = 0;
  while (!open.empty()) {
    const auto current = open.top();
    open.pop();
    if (current.g > g_score[current.state] + kPointEpsilon) {
      continue;
    }

    if ((++expansions % 256U) == 0U && cancel_checker && cancel_checker()) {
      throw nav2_core::PlannerCancelled("Four-neighbor A* planning was cancelled");
    }

    const auto current_cell = current.state / kStateDirections;
    const auto current_direction = static_cast<int>(current.state % kStateDirections);
    const auto current_x = static_cast<unsigned int>(current_cell % width);
    const auto current_y = static_cast<unsigned int>(current_cell / width);
    if (current_x == goal.x && current_y == goal.y) {
      goal_state = current.state;
      break;
    }

    for (int direction = 0; direction < kDirectionCount; ++direction) {
      const int next_x = static_cast<int>(current_x) + kDx[direction];
      const int next_y = static_cast<int>(current_y) + kDy[direction];
      if (next_x < 0 || next_y < 0 ||
        next_x >= static_cast<int>(width) || next_y >= static_cast<int>(height))
      {
        continue;
      }

      const auto map_x = static_cast<unsigned int>(next_x);
      const auto map_y = static_cast<unsigned int>(next_y);
      if (!traversable(map_x, map_y)) {
        continue;
      }

      const auto map_cost = costmap.getCost(map_x, map_y);
      const double normalized_cost =
        map_cost == nav2_costmap_2d::NO_INFORMATION ? 1.0 :
        static_cast<double>(map_cost) / nav2_costmap_2d::MAX_NON_OBSTACLE;
      const double direction_change_cost =
        current_direction != kNoDirection && current_direction != direction ? turn_penalty : 0.0;
      const double next_g =
        current.g + 1.0 + cost_penalty * normalized_cost + direction_change_cost;
      const auto next_state = stateIndex(map_x, map_y, direction);

      if (next_g + kPointEpsilon < g_score[next_state]) {
        g_score[next_state] = next_g;
        parent[next_state] = current.state;
        open.push(QueueEntry{
              next_state, next_g, next_g + heuristic(map_x, map_y), sequence++});
      }
    }
  }

  if (goal_state == invalid_state) {
    throw nav2_core::NoValidPathCouldBeFound(
            "Four-neighbor A* could not find a traversable path");
  }

  std::vector<GridCell> reversed_path;
  for (auto state = goal_state; state != invalid_state; state = parent[state]) {
    const auto cell = state / kStateDirections;
    reversed_path.push_back(GridCell{
          static_cast<unsigned int>(cell % width),
          static_cast<unsigned int>(cell / width)});
    if (state == start_state) {
      break;
    }
  }

  if (reversed_path.empty() ||
    reversed_path.back().x != start.x || reversed_path.back().y != start.y)
  {
    throw nav2_core::NoValidPathCouldBeFound("Failed to reconstruct A* path");
  }

  std::reverse(reversed_path.begin(), reversed_path.end());
  return reversed_path;
}

}  // namespace detail

void FourNeighborAStarPlanner::configure(
  const nav2::LifecycleNode::WeakPtr & parent,
  std::string name,
  nav2::TransformBuffer::SharedPtr tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("Failed to lock planner server node");
  }

  name_ = std::move(name);
  tf_ = std::move(tf);
  costmap_ros_ = std::move(costmap_ros);
  costmap_ = costmap_ros_->getCostmap();
  global_frame_ = costmap_ros_->getGlobalFrameID();
  clock_ = node->get_clock();
  logger_ = node->get_logger();

  turn_penalty_ = std::max(
    0.0, node->declare_or_get_parameter(name_ + ".turn_penalty", turn_penalty_));
  cost_penalty_ = std::max(
    0.0, node->declare_or_get_parameter(name_ + ".cost_penalty", cost_penalty_));
  max_planning_time_ = std::max(
    0.01, node->declare_or_get_parameter(name_ + ".max_planning_time", max_planning_time_));
  allow_unknown_ = node->declare_or_get_parameter(name_ + ".allow_unknown", allow_unknown_);
  const int max_cost = node->declare_or_get_parameter(
    name_ + ".max_traversable_cost", static_cast<int>(max_traversable_cost_));
  max_traversable_cost_ = static_cast<unsigned char>(std::clamp(max_cost, 0, 252));

  RCLCPP_INFO(
    logger_,
    "Configured %s: turn_penalty=%.2f, cost_penalty=%.2f, max_cost=%u",
    name_.c_str(), turn_penalty_, cost_penalty_,
    static_cast<unsigned int>(max_traversable_cost_));
}

void FourNeighborAStarPlanner::cleanup()
{
  costmap_ = nullptr;
  costmap_ros_.reset();
  tf_.reset();
}

void FourNeighborAStarPlanner::activate()
{
  RCLCPP_INFO(logger_, "Activating %s", name_.c_str());
}

void FourNeighborAStarPlanner::deactivate()
{
  RCLCPP_INFO(logger_, "Deactivating %s", name_.c_str());
}

nav_msgs::msg::Path FourNeighborAStarPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  const std::vector<geometry_msgs::msg::PoseStamped> & viapoints,
  std::function<bool()> cancel_checker)
{
  if (!costmap_ || !clock_) {
    throw nav2_core::PlannerException("Four-neighbor A* planner is not configured");
  }

  const auto validate_frame = [&](const geometry_msgs::msg::PoseStamped & pose) {
      if (pose.header.frame_id != global_frame_) {
        throw nav2_core::PlannerTFError(
                "Expected frame '" + global_frame_ + "' but received '" +
                pose.header.frame_id + "'");
      }
    };
  validate_frame(start);
  validate_frame(goal);
  for (const auto & viapoint : viapoints) {
    validate_frame(viapoint);
  }

  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::duration<double>(max_planning_time_);
  const auto combined_cancel_checker = [&]() {
      if (cancel_checker && cancel_checker()) {
        return true;
      }
      if (std::chrono::steady_clock::now() > deadline) {
        throw nav2_core::PlannerTimedOut("Four-neighbor A* exceeded max_planning_time");
      }
      return false;
    };

  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
  std::vector<WorldPoint> points;
  auto segment_start = start;
  for (const auto & viapoint : viapoints) {
    appendSegment(segment_start, viapoint, combined_cancel_checker, points);
    segment_start = viapoint;
  }
  appendSegment(segment_start, goal, combined_cancel_checker, points);
  lock.unlock();

  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame_;
  path.header.stamp = clock_->now();
  path.poses.reserve(points.size());
  for (std::size_t index = 0; index < points.size(); ++index) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = points[index].first;
    pose.pose.position.y = points[index].second;

    if (index + 1U < points.size()) {
      const double yaw = std::atan2(
        points[index + 1U].second - points[index].second,
        points[index + 1U].first - points[index].first);
      pose.pose.orientation.z = std::sin(yaw * 0.5);
      pose.pose.orientation.w = std::cos(yaw * 0.5);
    } else {
      pose.pose.orientation = goal.pose.orientation;
    }
    path.poses.push_back(std::move(pose));
  }

  RCLCPP_INFO(
    logger_, "Created four-neighbor path with %zu poses and %zu viapoints",
    path.poses.size(), viapoints.size());
  return path;
}

void FourNeighborAStarPlanner::appendSegment(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  const std::function<bool()> & cancel_checker,
  std::vector<WorldPoint> & points) const
{
  unsigned int start_x;
  unsigned int start_y;
  unsigned int goal_x;
  unsigned int goal_y;
  if (!costmap_->worldToMap(start.pose.position.x, start.pose.position.y, start_x, start_y)) {
    throw nav2_core::StartOutsideMapBounds("Start pose is outside the global costmap");
  }
  if (!costmap_->worldToMap(goal.pose.position.x, goal.pose.position.y, goal_x, goal_y)) {
    throw nav2_core::GoalOutsideMapBounds("Goal pose is outside the global costmap");
  }

  const auto grid_path = detail::findFourNeighborPath(
    *costmap_, detail::GridCell{start_x, start_y}, detail::GridCell{goal_x, goal_y},
    turn_penalty_, cost_penalty_, allow_unknown_, max_traversable_cost_, cancel_checker);

  appendOrthogonalPoint(
    WorldPoint{start.pose.position.x, start.pose.position.y}, points);
  if (grid_path.size() == 1U) {
    appendOrthogonalPoint(WorldPoint{goal.pose.position.x, goal.pose.position.y}, points);
    return;
  }
  for (const auto & cell : grid_path) {
    double world_x;
    double world_y;
    costmap_->mapToWorld(cell.x, cell.y, world_x, world_y);
    appendOrthogonalPoint(WorldPoint{world_x, world_y}, points);
  }
  appendOrthogonalPoint(WorldPoint{goal.pose.position.x, goal.pose.position.y}, points);
}

void FourNeighborAStarPlanner::appendOrthogonalPoint(
  const WorldPoint & point,
  std::vector<WorldPoint> & points) const
{
  if (points.empty()) {
    points.push_back(point);
    return;
  }
  if (samePoint(points.back(), point)) {
    return;
  }

  if (std::abs(points.back().first - point.first) >= kPointEpsilon &&
    std::abs(points.back().second - point.second) >= kPointEpsilon)
  {
    points.emplace_back(point.first, points.back().second);
  }
  if (!samePoint(points.back(), point)) {
    points.push_back(point);
  }
}

}  // namespace robot_navigation

PLUGINLIB_EXPORT_CLASS(
  robot_navigation::FourNeighborAStarPlanner,
  nav2_core::GlobalPlanner)
