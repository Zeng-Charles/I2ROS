#pragma once

#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <queue>
#include <unordered_map>
#include <tf/tf.h>

// ============ 节点定义 =============
struct HybridAStarNode {
  double x, y, yaw;   // 位置 + 航向
  double g;           // 已走 cost
  double h;           // 启发式
  double f;           // 总 cost
  double steer;       // 这步使用的转向角
  HybridAStarNode* parent; // 回溯父节点

  HybridAStarNode(double x_, double y_, double yaw_,
                  double g_, double h_, double steer_,
                  HybridAStarNode* p = nullptr)
    : x(x_), y(y_), yaw(yaw_), g(g_), h(h_), f(g_ + h_), steer(steer_), parent(p) {}
};

// ============ 小根堆比较器 ============
struct NodeCompare {
  bool operator()(const HybridAStarNode* a, const HybridAStarNode* b) {
    return a->f > b->f;
  }
};

// ============ HybridAStar 核心类 ============
class HybridAStar {
public:
  HybridAStar(double step_size, double max_steer_angle,
              double vehicle_length, double vehicle_width,
              double w_steer, double w_steer_change, double w_obs);

  // 主入口：给起点、终点、占据栅格，返回 Path
  nav_msgs::Path plan(const geometry_msgs::PoseStamped& start,
                      const geometry_msgs::PoseStamped& goal,
                      const nav_msgs::OccupancyGrid& occ_map);

private:
  // 核心参数
  double step_size_;
  double max_steer_angle_;
  double vehicle_length_;
  double vehicle_width_;
  double w_steer_;
  double w_steer_change_;
  double w_obs_;

  // 判断是否到达目标
  bool reachedGoal(const HybridAStarNode& node, const geometry_msgs::PoseStamped& goal);

  // 单轨运动模型生成 next node
  HybridAStarNode* simulateMotion(const HybridAStarNode& current, double steer);

  // Footprint 矩形碰撞检测
  bool collision(const HybridAStarNode& node, const nav_msgs::OccupancyGrid& map);

  // 计算 4 个车身角点
  std::vector<std::pair<double,double>> computeVehicleCorners(double x, double y, double yaw);

  // 启发式：欧几里得距离
  double heuristic(double x, double y, double yaw, const geometry_msgs::PoseStamped& goal);

  // 回溯路径
  nav_msgs::Path reconstructPath(const HybridAStarNode* node);

  // 生成离散化 key 用于去重
  std::string getGridKey(double x, double y, double yaw);
};
