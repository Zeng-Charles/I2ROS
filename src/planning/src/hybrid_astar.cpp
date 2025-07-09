#include "planning/hybrid_astar.h"
#include <cmath>
#include <sstream>

HybridAStar::HybridAStar(double step_size, double max_steer_angle,
                         double vehicle_length, double vehicle_width,
                         double w_steer, double w_steer_change, double w_obs)
  : step_size_(step_size),
    max_steer_angle_(max_steer_angle),
    vehicle_length_(vehicle_length),
    vehicle_width_(vehicle_width),
    w_steer_(w_steer),
    w_steer_change_(w_steer_change),
    w_obs_(w_obs) {}

nav_msgs::Path HybridAStar::plan(const geometry_msgs::PoseStamped& start,
                                 const geometry_msgs::PoseStamped& goal,
                                 const nav_msgs::OccupancyGrid& occ_map) {
  std::priority_queue<HybridAStarNode*, std::vector<HybridAStarNode*>, NodeCompare> open_list;
  std::unordered_map<std::string, double> visited;

  double h_start = heuristic(start.pose.position.x, start.pose.position.y,
                             tf::getYaw(start.pose.orientation), goal);

  HybridAStarNode* start_node = new HybridAStarNode(
    start.pose.position.x,
    start.pose.position.y,
    tf::getYaw(start.pose.orientation),
    0.0, h_start, 0.0, nullptr
  );

  open_list.push(start_node);

  while (!open_list.empty()) {
    HybridAStarNode* current = open_list.top();
    open_list.pop();

    if (reachedGoal(*current, goal)) {
      return reconstructPath(current);
    }

    std::string key = getGridKey(current->x, current->y, current->yaw);
    if (visited.find(key) != visited.end() && visited[key] <= current->g) {
      continue;
    }
    visited[key] = current->g;

    for (double delta : {-max_steer_angle_, 0.0, max_steer_angle_}) {
      HybridAStarNode* next = simulateMotion(*current, delta);
      if (collision(*next, occ_map)) {
        delete next;
        continue;
      }

      double g = next->g;

      double steer_penalty = w_steer_ * std::abs(delta);
      double steer_change = w_steer_change_ * std::abs(delta - current->steer);
      g += steer_penalty + steer_change;

      // Soft obstacle cost
      double map_x = next->x - occ_map.info.origin.position.x;
      double map_y = next->y - occ_map.info.origin.position.y;
      int x_idx = static_cast<int>(map_x / occ_map.info.resolution);
      int y_idx = static_cast<int>(map_y / occ_map.info.resolution);
      int idx = x_idx + y_idx * occ_map.info.width;

      if (idx >= 0 && idx < occ_map.data.size()) {
        double cell_cost = occ_map.data[idx] / 100.0; // normalized 0~1
        g += w_obs_ * cell_cost;
      }

      double h = heuristic(next->x, next->y, next->yaw, goal);

      next->g = g;
      next->h = h;
      next->f = g + h;
      next->steer = delta;
      next->parent = current;

      open_list.push(next);
    }
  }

  return nav_msgs::Path(); // fail
}

bool HybridAStar::reachedGoal(const HybridAStarNode& node,
                              const geometry_msgs::PoseStamped& goal) {
  double dx = goal.pose.position.x - node.x;
  double dy = goal.pose.position.y - node.y;
  return std::hypot(dx, dy) < 1.0;  // tolerance 可调
}

HybridAStarNode* HybridAStar::simulateMotion(const HybridAStarNode& current, double steer) {
  double L = vehicle_length_;
  double dt = step_size_;
  double next_x = current.x + std::cos(current.yaw) * dt;
  double next_y = current.y + std::sin(current.yaw) * dt;
  double next_yaw = current.yaw + (dt / L) * std::tan(steer);
  double next_g = current.g + dt;

  return new HybridAStarNode(next_x, next_y, next_yaw, next_g, 0.0, steer, nullptr);
}

bool HybridAStar::collision(const HybridAStarNode& node, const nav_msgs::OccupancyGrid& map) {
  auto corners = computeVehicleCorners(node.x, node.y, node.yaw);

  int steps = 4; // sampling density
  for (int i = 0; i <= steps; ++i) {
    double ratio = i / static_cast<double>(steps);
    double x1 = corners[0].first + ratio * (corners[1].first - corners[0].first);
    double y1 = corners[0].second + ratio * (corners[1].second - corners[0].second);
    double x2 = corners[3].first + ratio * (corners[2].first - corners[3].first);
    double y2 = corners[3].second + ratio * (corners[2].second - corners[3].second);

    for (int j = 0; j <= steps; ++j) {
      double r2 = j / static_cast<double>(steps);
      double xi = x1 + r2 * (x2 - x1);
      double yi = y1 + r2 * (y2 - y1);

      double map_x = xi - map.info.origin.position.x;
      double map_y = yi - map.info.origin.position.y;

      int x_idx = static_cast<int>(map_x / map.info.resolution);
      int y_idx = static_cast<int>(map_y / map.info.resolution);

      if (x_idx < 0 || y_idx < 0 || x_idx >= map.info.width || y_idx >= map.info.height)
        return true; // out of map

      int idx = x_idx + y_idx * map.info.width;
      if (map.data[idx] > 50)  // Hard collision
        return true;
    }
  }
  return false;
}

std::vector<std::pair<double,double>> HybridAStar::computeVehicleCorners(double x, double y, double yaw) {
  double L = vehicle_length_;
  double W = vehicle_width_;
  double half_L = L / 2.0;
  double half_W = W / 2.0;

  double cos_yaw = std::cos(yaw);
  double sin_yaw = std::sin(yaw);

  std::vector<std::pair<double,double>> corners(4);

  corners[0] = {x + cos_yaw * half_L - sin_yaw * half_W, y + sin_yaw * half_L + cos_yaw * half_W}; // FL
  corners[1] = {x + cos_yaw * half_L + sin_yaw * half_W, y + sin_yaw * half_L - cos_yaw * half_W}; // FR
  corners[2] = {x - cos_yaw * half_L + sin_yaw * half_W, y - sin_yaw * half_L - cos_yaw * half_W}; // RR
  corners[3] = {x - cos_yaw * half_L - sin_yaw * half_W, y - sin_yaw * half_L + cos_yaw * half_W}; // RL

  return corners;
}

double HybridAStar::heuristic(double x, double y, double yaw,
                              const geometry_msgs::PoseStamped& goal) {
  double dx = goal.pose.position.x - x;
  double dy = goal.pose.position.y - y;
  return std::hypot(dx, dy);
}

nav_msgs::Path HybridAStar::reconstructPath(const HybridAStarNode* node) {
  nav_msgs::Path path;
  path.header.frame_id = "world";

  const HybridAStarNode* current = node;
  while (current) {
    geometry_msgs::PoseStamped pose;
    pose.pose.position.x = current->x;
    pose.pose.position.y = current->y;
    pose.pose.orientation = tf::createQuaternionMsgFromYaw(current->yaw);
    path.poses.insert(path.poses.begin(), pose);
    current = current->parent;
  }
  return path;
}

std::string HybridAStar::getGridKey(double x, double y, double yaw) {
  int xi = static_cast<int>(x * 10.0);
  int yi = static_cast<int>(y * 10.0);
  int yawi = static_cast<int>(yaw * 10.0);
  std::ostringstream oss;
  oss << xi << "_" << yi << "_" << yawi;
  return oss.str();
}
