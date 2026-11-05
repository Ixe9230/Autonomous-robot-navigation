#include "planner_core.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include <cmath>
#include <queue>
#include <unordered_set>
#include <algorithm>

namespace robot
{

PlannerCore::PlannerCore(const rclcpp::Logger& logger)
  : logger_(logger) {}

//meters -> grid cell
CellIndex PlannerCore::worldToGrid(const nav_msgs::msg::OccupancyGrid& map, double wx, double wy) const {
  int gx = static_cast<int>((wx - map.info.origin.position.x) / map.info.resolution);
  int gy = static_cast<int>((wy - map.info.origin.position.y) / map.info.resolution);
  return CellIndex(gx, gy);
}

//grid cell -> meters (center of cell)
void PlannerCore::gridToWorld(const nav_msgs::msg::OccupancyGrid& map, const CellIndex& cell, double& wx, double& wy) const {
  wx = map.info.origin.position.x + (cell.x + 0.5) * map.info.resolution;
  wy = map.info.origin.position.y + (cell.y + 0.5) * map.info.resolution;
}

// blocked = out of bounds or cost above walkable_limit_. unknown (-1) is ok to drive through
bool PlannerCore::isValid(const nav_msgs::msg::OccupancyGrid& map, const CellIndex& cell) const {
  if (cell.x < 0 || cell.x >= static_cast<int>(map.info.width) ||
      cell.y < 0 || cell.y >= static_cast<int>(map.info.height)) {
    return false;
  }

  int idx = cell.y * map.info.width + cell.x;
  int cost = map.data[idx];

  if (cost > walkable_limit_) return false;

  return true;
}

//just euclidean distance, using it as the heuristic
double PlannerCore::heuristic(const CellIndex& a, const CellIndex& b) const {
  double dx = a.x - b.x;
  double dy = a.y - b.y;
  return std::sqrt(dx * dx + dy * dy);
}

// first try to stay out of the pink zone completely (limit 20 = ~1.2m from stuff)
// if there is no way to do that, fall back to a looser limit so we can still get out
bool PlannerCore::planPath(const nav_msgs::msg::OccupancyGrid& map,
                            double start_x, double start_y,
                            double goal_x, double goal_y,
                            nav_msgs::msg::Path& path) {
  walkable_limit_ = 20;
  if (searchPath(map, start_x, start_y, goal_x, goal_y, path)) {
    return true;
  }

  path.poses.clear();
  walkable_limit_ = 80;
  if (searchPath(map, start_x, start_y, goal_x, goal_y, path)) {
    return true;
  }

  RCLCPP_WARN(logger_, "No path found to goal");
  return false;
}

bool PlannerCore::searchPath(const nav_msgs::msg::OccupancyGrid& map,
                              double start_x, double start_y,
                              double goal_x, double goal_y,
                              nav_msgs::msg::Path& path) {
  CellIndex start = worldToGrid(map, start_x, start_y);
  CellIndex goal = worldToGrid(map, goal_x, goal_y);

  // robot is already standing on the start cell so we never block it, just keep it in bounds
  if (start.x < 0 || start.x >= static_cast<int>(map.info.width) ||
      start.y < 0 || start.y >= static_cast<int>(map.info.height)) {
    return false;
  }

  // goal has to be an ok cell for the current limit
  if (!isValid(map, goal)) {
    return false;
  }

  //priority queue, lowest f_score comes out first
  std::priority_queue<AStarNode, std::vector<AStarNode>, CompareF> open_set;

  //best cost found so far to reach each cell
  std::unordered_map<CellIndex, double, CellIndexHash> g_score;

  // so we can trace the path back once we hit the goal
  std::unordered_map<CellIndex, CellIndex, CellIndexHash> came_from;

  //cells we're done checking
  std::unordered_set<CellIndex, CellIndexHash> closed_set;

  g_score[start] = 0.0;
  open_set.push(AStarNode(start, heuristic(start, goal)));

  //checking all 8 directions around a cell
  std::vector<CellIndex> directions = {
    CellIndex(1, 0), CellIndex(-1, 0), CellIndex(0, 1), CellIndex(0, -1),
    CellIndex(1, 1), CellIndex(1, -1), CellIndex(-1, 1), CellIndex(-1, -1)
  };

  while (!open_set.empty()) {
    CellIndex current = open_set.top().index;
    open_set.pop();

    if (current == goal) {
      // found it, trace back through came_from to get the path
      std::vector<CellIndex> cell_path;
      CellIndex c = current;
      while (!(c == start)) {
        cell_path.push_back(c);
        c = came_from[c];
      }
      cell_path.push_back(start);
      std::reverse(cell_path.begin(), cell_path.end());

      //turn the grid cells into a Path message
      for (const auto& cell : cell_path) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = "sim_world";
        double wx, wy;
        gridToWorld(map, cell, wx, wy);
        pose.pose.position.x = wx;
        pose.pose.position.y = wy;
        pose.pose.orientation.w = 1.0;
        path.poses.push_back(pose);
      }

      return true;
    }

    if (closed_set.count(current)) continue;
    closed_set.insert(current);

    for (const auto& dir : directions) {
      CellIndex neighbor(current.x + dir.x, current.y + dir.y);

      if (!isValid(map, neighbor)) continue;
      if (closed_set.count(neighbor)) continue;

      double move_cost = (dir.x != 0 && dir.y != 0) ? std::sqrt(2.0) : 1.0;

      // cells closer to obstacles cost more so paths stay in open space
      int neighbor_cost = map.data[neighbor.y * map.info.width + neighbor.x];
      double penalty = (neighbor_cost > 0) ? neighbor_cost * 0.5 : 0.0;

      double tentative_g = g_score[current] + move_cost + penalty;

      if (!g_score.count(neighbor) || tentative_g < g_score[neighbor]) {
        came_from[neighbor] = current;
        g_score[neighbor] = tentative_g;
        double f = tentative_g + heuristic(neighbor, goal);
        open_set.push(AStarNode(neighbor, f));
      }
    }
  }

  return false;
}

}