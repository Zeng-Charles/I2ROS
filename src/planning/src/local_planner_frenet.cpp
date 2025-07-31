#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/OccupancyGrid.h>
#include <geometry_msgs/PoseStamped.h>
#include <vector>
#include <tf/tf.h>
#include <std_msgs/UInt8.h>
#include <cmath>
#include <algorithm>
#include <eigen3/Eigen/Dense>
#include <angles/angles.h>
#include <planning/trajectory.h>
#include <planning/trajectoryPoint.h>
#include <std_msgs/Float32MultiArray.h>

// Frenet坐标系下的路径点
struct FrenetPoint {
    double s;  // 沿参考线的距离
    double d;  // 垂直于参考线的距离
    double s_dot;  // 纵向速度
    double d_dot;  // 横向速度
    double s_ddot; // 纵向加速度
    double d_ddot; // 横向加速度
};

// 笛卡尔坐标系下的轨迹点
struct CartesianPoint {
    double x, y, yaw;
    double velocity;
    double acceleration;
    double curvature;
    double relative_time;
};

// 多项式轨迹
struct PolynomialTrajectory {
    std::vector<double> s_coeffs;  // 纵向多项式系数
    std::vector<double> d_coeffs;  // 横向多项式系数
    double duration;
    double cost{0.0};
};

class FrenetLocalPlanner {
    ros::NodeHandle nh_;
    ros::Subscriber pose_sub_, path_sub_, behavior_sub_, costmap_sub_, twist_sub_;
    ros::Publisher trajectory_pub_, path_pub_, speed_pub_;

    geometry_msgs::PoseStamped current_pose_;
    geometry_msgs::PoseStamped short_term_goal_, nearest_;
    nav_msgs::Path global_path_;
    std_msgs::UInt8 behavior_code_;

    planning::trajectory local_trajectory_;
    nav_msgs::OccupancyGrid local_costmap_;

    bool path_get_{false}, pose_get_{false}, behavior_get_{true};

    int nearest_idx_{0}, short_term_goal_idx_{0};
    double current_speed_{0.0};
    int last_nearest_idx_{0}; 
    bool first_search_{true};

    // Frenet规划参数
    double dt_;              // 时间步长
    double max_speed_;       // 最大速度
    double max_accel_;       // 最大加速度
    double lane_width_;      // 车道宽度
    double desired_speed_;  // 可动态调整的巡航目标

    /// 
    double vehicle_length_;  // 车辆长度
    double vehicle_width_;   // 车辆宽度
    double safe_distance_;   // 安全距离

    // ===== 新增：规划频率控制和平滑相关变量 =====
    double planning_frequency_;        // 规划频率 (Hz)
    ros::Time last_planning_time_;     // 上次规划时间
    bool has_valid_trajectory_;        // 是否有有效轨迹
    double trajectory_execution_time_; // 当前轨迹的执行时间
    PolynomialTrajectory current_trajectory_; // 当前正在执行的轨迹
    
    // 平滑参数
    double max_lateral_deviation_;     // 最大横向偏差阈值
    double max_speed_change_;          // 最大速度变化阈值
    double smoothing_weight_;          // 平滑权重

public:
    FrenetLocalPlanner() : nh_("~") {
        nh_.param("dt_", dt_, 0.1);
        nh_.param("max_speed_", max_speed_, 20.0);
        nh_.param("max_accel_", max_accel_, 5.0);
        nh_.param("lane_width_", lane_width_, 3.5);
        nh_.param("desired_speed", desired_speed_, 5.0);
        nh_.param("vehicle_length_", vehicle_length_, 4.5);
        nh_.param("vehicle_width_", vehicle_width_, 2.0);
        nh_.param("safe_distance_", safe_distance_, 1.0);
        
        // ===== 新增参数 =====
        nh_.param("planning_frequency_", planning_frequency_, 5.0);  // 默认5Hz规划频率
        nh_.param("max_lateral_deviation_", max_lateral_deviation_, 1.0);  // 最大1米横向偏差
        nh_.param("max_speed_change_", max_speed_change_, 3.0);  // 最大3m/s速度变化
        nh_.param("smoothing_weight_", smoothing_weight_, 0.3);  // 平滑权重

        pose_sub_ = nh_.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/pose", 1, &FrenetLocalPlanner::poseCallback, this);
        path_sub_ = nh_.subscribe("/planning/global_path", 1, &FrenetLocalPlanner::pathCallback, this);
        behavior_sub_ = nh_.subscribe("/behavior_command", 1, &FrenetLocalPlanner::behaviorCallback, this);
        costmap_sub_ = nh_.subscribe("/perception/octomap/projected_map", 1, &FrenetLocalPlanner::costmapCallback, this);
        twist_sub_ = nh_.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/twist", 1, &FrenetLocalPlanner::twistCallback, this);

        trajectory_pub_ = nh_.advertise<planning::trajectory>("/planning/local_trajectory", 1);
        path_pub_ = nh_.advertise<nav_msgs::Path>("/planning/local_path", 1);
        speed_pub_ = nh_.advertise<std_msgs::Float32MultiArray>("/planningfrenet_planner/planned_speed", 1);

        // behavior_code_.data = 1;
        
        // ===== 初始化新增变量 =====
        has_valid_trajectory_ = false;
        trajectory_execution_time_ = 0.0;
        last_planning_time_ = ros::Time(0);
    };

    void spin(){
        ros::Rate rate(20);
        while (ros::ok())
        {
            ros::spinOnce();

            if(pose_get_ && path_get_ && behavior_get_){
                // selectShortTermGoal();
                selectShortTermGoalProgressive();
                
                // ===== 修改：添加规划频率控制 =====
                if (shouldReplan()) {
                    frenetTrajectoryPlanner();
                    last_planning_time_ = ros::Time::now();
                } else if (has_valid_trajectory_) {
                    // 继续执行当前轨迹
                    executeCurrentTrajectory();
                }
                
                publishLocalPathFromTrajectory();
            }
            
            rate.sleep();
        }
    }

private:
    // ===== 新增：判断是否需要重新规划 =====
    bool shouldReplan() {
        ros::Time current_time = ros::Time::now();
        
        // 检查规划频率
        double time_since_last_planning = (current_time - last_planning_time_).toSec();
        if (time_since_last_planning < (1.0 / planning_frequency_)) {
            return false;
        }
        
        // 如果没有有效轨迹，必须规划
        if (!has_valid_trajectory_) {
            return true;
        }
        
        // 检查是否需要紧急重规划
        if (needEmergencyReplan()) {
            ROS_WARN("Emergency replanning triggered!");
            return true;
        }
        
        return true;  // 达到规划频率时进行规划
    }
    
    // ===== 新增：检查是否需要紧急重规划 =====
    bool needEmergencyReplan() {
        // 行为状态改变（紧急制动等）
        static uint8_t last_behavior = behavior_code_.data;
        if (behavior_code_.data != last_behavior && 
            (behavior_code_.data == 4 || behavior_code_.data == 2)) {  // 紧急制动或停车
            last_behavior = behavior_code_.data;
            return true;
        }
        last_behavior = behavior_code_.data;
        
        // 检查横向偏差
        if (has_valid_trajectory_) {
            double current_yaw = tf::getYaw(current_pose_.pose.orientation);
            FrenetPoint current_frenet = cartesianToFrenet(
                current_pose_.pose.position.x, 
                current_pose_.pose.position.y, 
                current_yaw, 
                current_speed_
            );
            
            if (std::abs(current_frenet.d) > max_lateral_deviation_) {
                return true;
            }
        }
        
        return false;
    }
    
    // ===== 新增：执行当前轨迹 =====
    void executeCurrentTrajectory() {
        if (!has_valid_trajectory_) return;
        
        // 更新轨迹执行时间
        trajectory_execution_time_ += dt_;
        
        // 如果轨迹执行完毕，标记为无效
        if (trajectory_execution_time_ >= current_trajectory_.duration) {
            has_valid_trajectory_ = false;
            return;
        }
        
        // 重新生成当前轨迹的ROS消息
        convertTrajectoryToMsg(current_trajectory_);
    }

    void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg){
        current_pose_ = *msg;
        pose_get_ = true;
    };

    void pathCallback(const nav_msgs::Path::ConstPtr& msg){
        global_path_ = *msg;
        path_get_ = true;
    }

    void behaviorCallback(const std_msgs::UInt8::ConstPtr& msg){
        behavior_code_ = *msg;
        behavior_get_ = true;
    }

    void costmapCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg){
        local_costmap_ = *msg;
    }

    void twistCallback(const geometry_msgs::TwistStamped::ConstPtr& msg) {
        current_speed_ = std::hypot(msg->twist.linear.x, msg->twist.linear.y);
    }

    void selectShortTermGoalProgressive() {
        double yaw = tf::getYaw(current_pose_.pose.orientation);
        
        if (first_search_) {
            // 第一次搜索，使用全局搜索但加入方向检查
            findInitialNearestPoint(yaw);
            first_search_ = false;
        } else {
            // 后续搜索，使用渐进式搜索
            findProgressiveNearestPoint(yaw);
        }
        
        // 选择短期目标点
        selectShortTermGoalFromNearest();
    }
    void findInitialNearestPoint(double vehicle_yaw) {
        double min_cost = 1e6;
        nearest_idx_ = 0;
        
        double vehicle_x = current_pose_.pose.position.x;
        double vehicle_y = current_pose_.pose.position.y;
        double vehicle_heading_x = std::cos(vehicle_yaw);
        double vehicle_heading_y = std::sin(vehicle_yaw);
        
        for (size_t i = 0; i < global_path_.poses.size(); ++i) {
            double path_x = global_path_.poses[i].pose.position.x;
            double path_y = global_path_.poses[i].pose.position.y;
            
            double dx = path_x - vehicle_x;
            double dy = path_y - vehicle_y;
            double dist = std::sqrt(dx*dx + dy*dy);
            
            // 计算路径方向
            double path_tangent_x = 0.0, path_tangent_y = 0.0;
            if (i < global_path_.poses.size() - 1) {
                double next_x = global_path_.poses[i + 1].pose.position.x;
                double next_y = global_path_.poses[i + 1].pose.position.y;
                path_tangent_x = next_x - path_x;
                path_tangent_y = next_y - path_y;
                double norm = std::sqrt(path_tangent_x*path_tangent_x + path_tangent_y*path_tangent_y);
                if (norm > 1e-6) {
                    path_tangent_x /= norm;
                    path_tangent_y /= norm;
                }
            }
            
            // 方向一致性检查
            double alignment = vehicle_heading_x * path_tangent_x + vehicle_heading_y * path_tangent_y;
            if (alignment < 0.5) continue;  // 夹角大于60度则跳过
            
            // 综合成本：距离 + 方向不一致惩罚
            double cost = dist + (1.0 - alignment) * 10.0;
            
            if (cost < min_cost) {
                min_cost = cost;
                nearest_idx_ = i;
            }
        }
        
        last_nearest_idx_ = nearest_idx_;
    }
    
    void findProgressiveNearestPoint(double vehicle_yaw) {
        double vehicle_x = current_pose_.pose.position.x;
        double vehicle_y = current_pose_.pose.position.y;
        
        // 定义搜索窗口：向前看更多，向后看较少
        int search_window_back = 10;   // 向后搜索10个点
        int search_window_forward = 50; // 向前搜索50个点
        
        int search_start = std::max(0, last_nearest_idx_ - search_window_back);
        int search_end = std::min(static_cast<int>(global_path_.poses.size()), 
                                 last_nearest_idx_ + search_window_forward);
        
        double min_dist = 1e6;
        int best_idx = last_nearest_idx_;
        
        for (int i = search_start; i < search_end; ++i) {
            double path_x = global_path_.poses[i].pose.position.x;
            double path_y = global_path_.poses[i].pose.position.y;
            
            double dx = path_x - vehicle_x;
            double dy = path_y - vehicle_y;
            double dist = std::sqrt(dx*dx + dy*dy);
            
            // 确保选择的点在车辆前方或侧方
            double to_vehicle_x = vehicle_x - path_x;
            double to_vehicle_y = vehicle_y - path_y;
            
            // 计算路径在该点的切线方向
            double path_tangent_x = 0.0, path_tangent_y = 0.0;
            if (i < global_path_.poses.size() - 1) {
                double next_x = global_path_.poses[i + 1].pose.position.x;
                double next_y = global_path_.poses[i + 1].pose.position.y;
                path_tangent_x = next_x - path_x;
                path_tangent_y = next_y - path_y;
                double norm = std::sqrt(path_tangent_x*path_tangent_x + path_tangent_y*path_tangent_y);
                if (norm > 1e-6) {
                    path_tangent_x /= norm;
                    path_tangent_y /= norm;
                }
            }
            
            // 检查车辆相对于路径点的位置：不应该在路径点的后方太远
            double behind_distance = -to_vehicle_x * path_tangent_x - to_vehicle_y * path_tangent_y;
            if (behind_distance > 5.0) continue;  // 车辆在路径点后方5米以上则跳过
            
            if (dist < min_dist) {
                min_dist = dist;
                best_idx = i;
            }
        }
        
        // 平滑更新：如果新找到的点与上次相差太大，进行限制
        int max_jump = 20;  // 最大跳跃距离
        if (std::abs(best_idx - last_nearest_idx_) > max_jump) {
            if (best_idx > last_nearest_idx_) {
                best_idx = last_nearest_idx_ + max_jump;
            } else {
                best_idx = last_nearest_idx_ - max_jump;
            }
        }
        
        nearest_idx_ = std::clamp(best_idx, 0, static_cast<int>(global_path_.poses.size()) - 1);
        last_nearest_idx_ = nearest_idx_;
    }
    
    void selectShortTermGoalFromNearest() {
        double look_ahead = 30.0;
        double accumulated_dist = 0.0;
        short_term_goal_idx_ = nearest_idx_;
        
        for (int i = nearest_idx_; i < global_path_.poses.size() - 1; ++i) {
            double dx = global_path_.poses[i+1].pose.position.x - global_path_.poses[i].pose.position.x;
            double dy = global_path_.poses[i+1].pose.position.y - global_path_.poses[i].pose.position.y;
            double ds = std::sqrt(dx * dx + dy * dy);
            
            accumulated_dist += ds;
            if (accumulated_dist >= look_ahead) {
                short_term_goal_idx_ = i + 1;
                break;
            }
        }
        
        short_term_goal_idx_ = std::min(short_term_goal_idx_, static_cast<int>(global_path_.poses.size()) - 1);
        short_term_goal_ = global_path_.poses[short_term_goal_idx_];
        nearest_ = global_path_.poses[nearest_idx_];
    }

    void selectShortTermGoal(){
        double yaw = tf::getYaw(current_pose_.pose.orientation);
        nearest_idx_ = 0;
        double min_dist = 1e6;
        
        //find nearest point
        for (size_t i = 0; i < global_path_.poses.size(); ++i) {
            double dx = global_path_.poses[i].pose.position.x - current_pose_.pose.position.x;
            double dy = global_path_.poses[i].pose.position.y - current_pose_.pose.position.y;
            double dist = std::sqrt(dx*dx + dy*dy);

            double heading_x = std::cos(yaw);
            double heading_y = std::sin(yaw);
            double dot = dx * heading_x + dy * heading_y; 
            if (dot < 0) {
                continue; 
            }

            if (dist < min_dist) {
                min_dist = dist;
                nearest_idx_ = i;
            }
        }

        //select short-term goal
        double look_ahead = 30; // 增加预瞄距离
        double dist = 0.0;
        short_term_goal_idx_ = nearest_idx_;

        for (size_t i = nearest_idx_; i < global_path_.poses.size() -1; ++i){
            double dx = global_path_.poses[i+1].pose.position.x - global_path_.poses[i].pose.position.x;
            double dy = global_path_.poses[i+1].pose.position.y - global_path_.poses[i].pose.position.y;
            double ds = std::sqrt(dx * dx + dy * dy);

            dist += ds;
            if(dist >= look_ahead){
                short_term_goal_idx_ = i+1;
                break;
            }
        }

        short_term_goal_idx_ = std::min(short_term_goal_idx_, static_cast<int>(global_path_.poses.size()) - 1);
        short_term_goal_ = global_path_.poses[short_term_goal_idx_];
        nearest_ = global_path_.poses[nearest_idx_];
    };

    // 转换到Frenet坐标系
    FrenetPoint cartesianToFrenet(double x, double y, double yaw, double v) {
        FrenetPoint frenet_point;
        
        // 直接使用已经找到的最近点索引
        int closest_idx = nearest_idx_;
        
        // 步骤1：计算从路径起点(index=0)到最近点的累积弧长s
        frenet_point.s = 0.0;
        for (int i = 0; i < closest_idx && i < global_path_.poses.size() - 1; ++i) {
            double dx = global_path_.poses[i+1].pose.position.x - global_path_.poses[i].pose.position.x;
            double dy = global_path_.poses[i+1].pose.position.y - global_path_.poses[i].pose.position.y;
            frenet_point.s += std::sqrt(dx*dx + dy*dy);
        }
        
        // 步骤2：获取参考点信息
        double ref_x = 0.0, ref_y = 0.0, ref_yaw = 0.0;

        if (closest_idx < global_path_.poses.size() - 1) {
            // 正常情况：有下一点，可以计算切线方向
            ref_x = global_path_.poses[closest_idx].pose.position.x;
            ref_y = global_path_.poses[closest_idx].pose.position.y;

            double next_x = global_path_.poses[closest_idx + 1].pose.position.x;
            double next_y = global_path_.poses[closest_idx + 1].pose.position.y;
            ref_yaw = std::atan2(next_y - ref_y, next_x - ref_x);
        }
        else if (closest_idx > 0) {
            // 边界情况：已是最后一点，用前一段的方向
            double prev_x = global_path_.poses[closest_idx - 1].pose.position.x;
            double prev_y = global_path_.poses[closest_idx - 1].pose.position.y;

            ref_x = global_path_.poses[closest_idx].pose.position.x;
            ref_y = global_path_.poses[closest_idx].pose.position.y;
            ref_yaw = std::atan2(ref_y - prev_y, ref_x - prev_x);
        }
        else {
            // 退化情况：只有一个点，使用车辆朝向
            ref_x = global_path_.poses[closest_idx].pose.position.x;
            ref_y = global_path_.poses[closest_idx].pose.position.y;
            ref_yaw = yaw;
        }

        // 步骤3：计算到最近点的投影，进一步精确s值
        double dx_to_closest = x - ref_x;
        double dy_to_closest = y - ref_y;
        
        // 在切线方向上的投影距离
        double tangent_projection = dx_to_closest * std::cos(ref_yaw) + dy_to_closest * std::sin(ref_yaw);
        
        // 更新s值：加上投影距离（可能为负，表示在参考点之前）
        frenet_point.s += tangent_projection;

        // 步骤4：计算横向偏移d（右侧为正）
        frenet_point.d = -dx_to_closest * std::sin(ref_yaw) + dy_to_closest * std::cos(ref_yaw);

        // 步骤5：计算速度分量
        double heading_error = angles::shortest_angular_distance(ref_yaw, yaw);
        frenet_point.s_dot = v * std::cos(heading_error);
        frenet_point.d_dot = v * std::sin(heading_error);
        frenet_point.s_ddot = 0.0;
        frenet_point.d_ddot = 0.0;

        // 调试输出（可选）
        ROS_DEBUG("Frenet conversion: closest_idx=%d, s=%.2f, d=%.3f, ref_yaw=%.3f", 
                 closest_idx, frenet_point.s, frenet_point.d, ref_yaw);

        return frenet_point;
    }

    // 从Frenet坐标系转换回笛卡尔坐标系
    CartesianPoint frenetToCartesian(const FrenetPoint& frenet_point) {
        CartesianPoint cartesian_point;
        
        // 在参考路径上找到对应s位置的点
        double accumulated_s = 0.0;
        int ref_idx = 0;
        
        // 从路径起点开始累积，找到对应s值的位置
        for (int i = 0; i < global_path_.poses.size() - 1; ++i) {
            double dx = global_path_.poses[i+1].pose.position.x - global_path_.poses[i].pose.position.x;
            double dy = global_path_.poses[i+1].pose.position.y - global_path_.poses[i].pose.position.y;
            double ds = std::sqrt(dx*dx + dy*dy);
            
            if (accumulated_s + ds >= frenet_point.s) {
                ref_idx = i;
                break;
            }
            accumulated_s += ds;
            
            // 如果到了最后一段，使用最后一个点
            if (i == global_path_.poses.size() - 2) {
                ref_idx = i + 1;
                break;
            }
        }
        
        // 参考点位置和航向
        double ref_x = global_path_.poses[ref_idx].pose.position.x;
        double ref_y = global_path_.poses[ref_idx].pose.position.y;
        double ref_yaw = 0.0;
        
        if (ref_idx < global_path_.poses.size() - 1) {
            double next_x = global_path_.poses[ref_idx + 1].pose.position.x;
            double next_y = global_path_.poses[ref_idx + 1].pose.position.y;
            double seg_dx  = next_x - ref_x;
            double seg_dy  = next_y - ref_y;
            double seg_len = std::hypot(seg_dx, seg_dy);

            if (seg_len > 1e-6) {
                // 将剩余弧长投影到本段切线方向
                double remaining_s = frenet_point.s - accumulated_s;
                double ratio = remaining_s / seg_len;
                ratio = std::clamp(ratio, 0.0, 1.0);  // 防止越界
                ref_x += ratio * seg_dx;
                ref_y += ratio * seg_dy;
            }
            // 用段向量计算切向航向角
            ref_yaw = std::atan2(seg_dy, seg_dx);
        }
        else if (ref_idx > 0) {
            // 最后一个点，用前一段的方向
            double prev_x = global_path_.poses[ref_idx - 1].pose.position.x;
            double prev_y = global_path_.poses[ref_idx - 1].pose.position.y;
            ref_yaw = std::atan2(ref_y - prev_y, ref_x - prev_x);
        }
        else {
            // 只有一个点的退化情况
            ref_yaw = 0.0;
        }
        
        // 转换到笛卡尔坐标系
        cartesian_point.x = ref_x - frenet_point.d * std::sin(ref_yaw);
        cartesian_point.y = ref_y + frenet_point.d * std::cos(ref_yaw);
        cartesian_point.yaw = ref_yaw;
        cartesian_point.velocity = std::sqrt(frenet_point.s_dot * frenet_point.s_dot + 
                                           frenet_point.d_dot * frenet_point.d_dot);
        cartesian_point.acceleration = 0.0;
        cartesian_point.curvature = 0.0;
        
        return cartesian_point;
    }

    // 生成多项式轨迹
    PolynomialTrajectory generatePolynomialTrajectory(const FrenetPoint& start, 
                                                     const FrenetPoint& end, 
                                                     double duration) {
        PolynomialTrajectory traj;
        traj.duration = duration;
        
        // 纵向轨迹（s方向）- 5次多项式
        Eigen::Matrix<double, 6, 6> A_s;
        Eigen::Matrix<double, 6, 1> b_s;
        
        double t = duration;
        double t2 = t * t;
        double t3 = t2 * t;
        double t4 = t3 * t;
        double t5 = t4 * t;
        
        // 构建系数矩阵
        A_s << 1, 0, 0, 0, 0, 0,
               0, 1, 0, 0, 0, 0,
               0, 0, 2, 0, 0, 0,
               1, t, t2, t3, t4, t5,
               0, 1, 2*t, 3*t2, 4*t3, 5*t4,
               0, 0, 2, 6*t, 12*t2, 20*t3;
        
        b_s << start.s, start.s_dot, start.s_ddot, end.s, end.s_dot, end.s_ddot;
        
        Eigen::Matrix<double, 6, 1> coeffs_s = A_s.inverse() * b_s;
        traj.s_coeffs = {coeffs_s(0), coeffs_s(1), coeffs_s(2), coeffs_s(3), coeffs_s(4), coeffs_s(5)};
        
        // 横向轨迹（d方向）- 5次多项式
        Eigen::Matrix<double, 6, 1> b_d;
        b_d << start.d, start.d_dot, start.d_ddot, end.d, end.d_dot, end.d_ddot;
        
        Eigen::Matrix<double, 6, 1> coeffs_d = A_s.inverse() * b_d;
        traj.d_coeffs = {coeffs_d(0), coeffs_d(1), coeffs_d(2), coeffs_d(3), coeffs_d(4), coeffs_d(5)};
        
        return traj;
    }

    // ===== 修改：添加平滑成本评估 =====
    double evaluateTrajectory(const PolynomialTrajectory& traj) {
        double cost = 0.0;
        // 分项成本
        double comfort_cost   = 0.0;
        double efficiency_cost = 0.0;
        double safety_cost    = 0.0;
        double obstacle_cost  = 0.0;
        double behavior_cost  = 0.0;
        double smoothing_cost = 0.0;  // 新增平滑成本
        
        // 根据行为模式调整成本权重
        double comfort_weight = 1.0;
        double efficiency_weight = 0.5;
        double safety_weight = 2.0;
        double obstacle_weight = 10.0;
        
        switch(behavior_code_.data) {
            case 0: 
                break;

            case 1: // IDLE - 均衡各项成本
                break;
                
            case 2: // STOP - 强调安全性和舒适性
                comfort_weight = 2.0;
                efficiency_weight = 0.1;  // 不在乎效率
                safety_weight = 3.0;
                obstacle_weight = 15.0;
                break;
                
            case 3: // SLOW DOWN - 强调安全性
                comfort_weight = 1.5;
                efficiency_weight = 0.3;
                safety_weight = 3.0;
                obstacle_weight = 12.0;
                break;
                
            case 4: // EMERGENCY BRAKE - 安全性最高优先级
                comfort_weight = 0.5;  // 紧急情况可以不舒适
                efficiency_weight = 0.1;
                safety_weight = 5.0;
                obstacle_weight = 20.0;
                break;
        }
        
        const double w = dt_; 

        // ===== 新增：计算与当前轨迹的平滑成本 =====
        if (has_valid_trajectory_) {
            // 比较新轨迹与当前轨迹在初始时刻的差异
            FrenetPoint new_start, current_start;
            
            // 新轨迹的起始状态
            new_start.s = evaluatePolynomial(traj.s_coeffs, 0);
            new_start.d = evaluatePolynomial(traj.d_coeffs, 0);
            new_start.s_dot = evaluatePolynomialDerivative(traj.s_coeffs, 0, 1);
            new_start.d_dot = evaluatePolynomialDerivative(traj.d_coeffs, 0, 1);
            
            // 当前轨迹在执行时间点的状态
            double current_time = std::min(trajectory_execution_time_, current_trajectory_.duration);
            current_start.s = evaluatePolynomial(current_trajectory_.s_coeffs, current_time);
            current_start.d = evaluatePolynomial(current_trajectory_.d_coeffs, current_time);
            current_start.s_dot = evaluatePolynomialDerivative(current_trajectory_.s_coeffs, current_time, 1);
            current_start.d_dot = evaluatePolynomialDerivative(current_trajectory_.d_coeffs, current_time, 1);
            
            // 计算状态差异
            double lateral_diff = std::abs(new_start.d - current_start.d);
            double speed_diff = std::abs(new_start.s_dot - current_start.s_dot);
            
            // 平滑成本：鼓励与当前轨迹的连续性
            smoothing_cost = smoothing_weight_ * (lateral_diff * 100.0 + speed_diff * 50.0);
            
            // 如果差异过大，给予重罚
            if (lateral_diff > max_lateral_deviation_) {
                smoothing_cost += 500.0;
            }
            if (speed_diff > max_speed_change_) {
                smoothing_cost += 300.0;
            }
        }

        for (double t = 0; t <= traj.duration; t += dt_) {
            // 计算当前时刻的状态
            FrenetPoint fp;
            fp.s = evaluatePolynomial(traj.s_coeffs, t);
            fp.d = evaluatePolynomial(traj.d_coeffs, t);
            fp.s_dot = evaluatePolynomialDerivative(traj.s_coeffs, t, 1);
            fp.d_dot = evaluatePolynomialDerivative(traj.d_coeffs, t, 1);
            fp.s_ddot = evaluatePolynomialDerivative(traj.s_coeffs, t, 2);
            fp.d_ddot = evaluatePolynomialDerivative(traj.d_coeffs, t, 2);
            
            // 检查约束
            if (fp.s_dot > max_speed_ || fp.s_dot < 0)           cost += 1000.0; // 速度约束
            if (std::abs(fp.s_ddot) > max_accel_)                cost += 1000.0; // 纵向加速度过大
            if (std::abs(fp.d) > lane_width_ / 2)                cost += 1000.0; // 横向偏离车道过大
            
            // 舒适性成本
            comfort_cost += (fp.s_ddot * fp.s_ddot + fp.d_ddot * fp.d_ddot) * w;
            
            // 效率成本 - 根据行为模式调整目标速度
            double target_speed = getTargetSpeedForBehavior();
            efficiency_cost += ((target_speed - fp.s_dot) * (target_speed - fp.s_dot)) * w;
            
            // 安全性成本
            safety_cost += fp.d * fp.d * w;
            
            // 障碍物检测成本
            CartesianPoint cp = frenetToCartesian(fp);
            if (isOccupied(cp.x, cp.y)) {
                obstacle_cost += 1000.0;
            }
            
            // 行为特定成本
            behavior_cost += evaluateBehaviorSpecificCost(fp, t) * w;
        }
        
        cost = comfort_weight * comfort_cost + 
               efficiency_weight * efficiency_cost + 
               safety_weight * safety_cost + 
               obstacle_weight * obstacle_cost +
               behavior_cost + 
               smoothing_cost;  // 新增平滑成本
        
        return cost;
    }

    // 根据行为模式获取目标速度
    double getTargetSpeedForBehavior() {
        switch(behavior_code_.data) {
            case 0:
                return 0.0;
            case 1: // IDLE
                return std::min(desired_speed_, max_speed_);
                
            case 2: // STOP
                return 0.0;
                
            case 3: // SLOW DOWN
                return std::min(current_speed_ * 0.7, max_speed_ * 0.5);
                
            case 4: // EMERGENCY BRAKE
                return 0.0;
                
            default:
                return 0.0;
        }
    }

    // 行为特定成本评估
    double evaluateBehaviorSpecificCost(const FrenetPoint& fp, double t) {
        double cost = 0.0;
        
        switch(behavior_code_.data) {
            case 0: 
                break;
            case 1: // Drive - 无额外成本
                break;
                
            case 2: // STOP - 鼓励平滑停车
                // if (t < 0.8 * traj_duration)
                // {
                //     constexpr double target_decel = 1.5;
                //     double decel = std::max(0.0, -fp.s_ddot);
                //     cost += std::abs(decel - target_decel) * 8.0;
                // }
                break;
                
            case 3: // SLOW DOWN - 鼓励逐渐减速
                // {
                //     double expected_speed = current_speed_ * (1.0 - t / traj.duration * 0.5);
                //     cost += std::abs(fp.s_dot - expected_speed) * 5.0;
                // }
                break;
                
            case 4: // EMERGENCY BRAKE - 鼓励快速停车
                // {
                //     // 强烈鼓励减速
                //     if (fp.s_dot > 1.0) {
                //         cost += fp.s_dot * fp.s_dot * 50.0;
                //     }
                    
                //     // 允许较大的减速度
                //     double max_emergency_decel = 5.0; // m/s^2
                //     if (fp.s_ddot < -max_emergency_decel) {
                //         cost += 100.0;
                //     }
                // }
                break;
        }
        
        return cost;
    }

    // 检查栅格地图中的点是否被占用
    bool isOccupied(double x, double y) {
        if (local_costmap_.data.empty()) return false;
        
        // 将世界坐标转换为栅格坐标
        int grid_x = static_cast<int>((x - local_costmap_.info.origin.position.x) / local_costmap_.info.resolution);
        int grid_y = static_cast<int>((y - local_costmap_.info.origin.position.y) / local_costmap_.info.resolution);
        
        if (grid_x < 0 || grid_x >= local_costmap_.info.width || 
            grid_y < 0 || grid_y >= local_costmap_.info.height) {
            return false;
        }
        
        int index = grid_y * local_costmap_.info.width + grid_x;
        return local_costmap_.data[index] > 50; // 占用阈值
    }

    // 计算多项式值
    double evaluatePolynomial(const std::vector<double>& coeffs, double t) {
        double result = 0.0;
        double t_power = 1.0;
        
        for (const auto& coeff : coeffs) {
            result += coeff * t_power;
            t_power *= t;
        }
        
        return result;
    }

    // 计算多项式导数
    double evaluatePolynomialDerivative(const std::vector<double>& coeffs, double t, int order) {
        if (order == 0) {
            return evaluatePolynomial(coeffs, t);
        }
        
        std::vector<double> deriv_coeffs;
        for (int i = order; i < coeffs.size(); ++i) {
            double coeff = coeffs[i];
            for (int j = 0; j < order; ++j) {
                coeff *= (i - j);
            }
            deriv_coeffs.push_back(coeff);
        }
        
        return evaluatePolynomial(deriv_coeffs, t);
    }

    // 根据行为模式获取速度目标
    std::vector<double> getBehaviorBasedVelocityTargets() {
        std::vector<double> v_targets;
        
        switch(behavior_code_.data) {
            case 0:
                v_targets = {0.0};
                break;
            case 1: // Drive - 正常行驶
                v_targets = {1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, desired_speed_};
                break;
                
            case 2: // STOP - 停车
                v_targets = {0.0};
                break;
                
            case 3: // SLOW DOWN - 减速
                {
                    double reduced_speed = std::min(current_speed_ * 0.7, max_speed_ * 0.5);
                    v_targets = {reduced_speed * 0.5, reduced_speed * 0.8, reduced_speed};
                    // 确保至少有一个非零速度选项
                    if (v_targets.back() < 1.0) {
                        v_targets.push_back(1.0);
                    }
                }
                break;
                
            case 4: // EMERGENCY BRAKE - 紧急制动
                {
                    double emergency_speed = std::min(current_speed_ * 0.3, 2.0);
                    v_targets = {0.0, emergency_speed * 0.5, emergency_speed};
                }
                break;
                
            default:
                v_targets = {0.0};
                break;
        }
        
        // 移除超过最大速度的目标
        v_targets.erase(std::remove_if(v_targets.begin(), v_targets.end(),
                                      [this](double v) { return v > max_speed_; }),
                       v_targets.end());
        
        // 确保至少有一个速度目标
        if (v_targets.empty()) {
            v_targets.push_back(0.0);
        }
        
        return v_targets;
    }

    // 根据行为模式调整横向位置目标
    std::vector<double> getBehaviorBasedLateralTargets() {
        std::vector<double> d_targets;
        
        switch(behavior_code_.data) {
            case 0:
                d_targets = {0.0};
                break; 
            case 1: // Drive - 正常行驶，允许变道
                d_targets = {-0.2, -0.1, 0.0, 0.1, 0.2};
                break;
                
            case 2: // STOP - 停车，保持当前车道
                d_targets = {-0.2, 0.0, 0.2};
                break;
                
            case 3: // SLOW DOWN - 减速，轻微避让
                d_targets = {-1.0, -0.5, 0.0, 0.5, 1.0};
                break;
                
            case 4: // EMERGENCY BRAKE - 紧急制动，保持车道
                d_targets = {-0.5, 0.0, 0.5};
                break;
                
            default:
                d_targets = {0.0};
                break;
        }
        
        return d_targets;
    }

    // 根据行为模式调整时间视野
    std::vector<double> getBehaviorBasedTimeHorizons() {
        std::vector<double> time_horizons;
        
        switch(behavior_code_.data) {
            case 0:
                time_horizons = {1.0, 2.0};
                break;
            case 1: // Drive - 正常规划视野
                time_horizons = {2.0, 3.0, 4.0, 5.0, 6.0};
                break;
                
            case 2: // STOP - 较长时间完成停车
                time_horizons = {3.0, 4.0, 5.0, 6.0};
                break;
                
            case 3: // SLOW DOWN - 中等时间视野
                time_horizons = {2.0, 3.0, 4.0};
                break;
                
            case 4: // EMERGENCY BRAKE - 短时间快速反应
                time_horizons = {1.0, 1.5, 2.0};
                break;
                
            default:
                time_horizons = {0.0};
                break;
        }
        
        return time_horizons;
    }

    // ===== 修改：获取平滑的初始状态 =====
    FrenetPoint getSmoothedInitialState() {
        double current_yaw = tf::getYaw(current_pose_.pose.orientation);
        FrenetPoint current_frenet = cartesianToFrenet(
            current_pose_.pose.position.x, 
            current_pose_.pose.position.y, 
            current_yaw, 
            current_speed_
        );
        
        // 如果有当前轨迹，则使用轨迹上的状态作为起始点
        if (has_valid_trajectory_ && trajectory_execution_time_ < current_trajectory_.duration) {
            FrenetPoint trajectory_state;
            double t = trajectory_execution_time_;
            
            trajectory_state.s = evaluatePolynomial(current_trajectory_.s_coeffs, t);
            trajectory_state.d = evaluatePolynomial(current_trajectory_.d_coeffs, t);
            trajectory_state.s_dot = evaluatePolynomialDerivative(current_trajectory_.s_coeffs, t, 1);
            trajectory_state.d_dot = evaluatePolynomialDerivative(current_trajectory_.d_coeffs, t, 1);
            trajectory_state.s_ddot = evaluatePolynomialDerivative(current_trajectory_.s_coeffs, t, 2);
            trajectory_state.d_ddot = evaluatePolynomialDerivative(current_trajectory_.d_coeffs, t, 2);
            
            // 混合当前状态和轨迹状态，以实现平滑过渡
            double blend_factor = 0.7;  // 70%使用轨迹状态，30%使用实际状态
            FrenetPoint blended_state;
            blended_state.s = blend_factor * trajectory_state.s + (1.0 - blend_factor) * current_frenet.s;
            blended_state.d = blend_factor * trajectory_state.d + (1.0 - blend_factor) * current_frenet.d;
            blended_state.s_dot = blend_factor * trajectory_state.s_dot + (1.0 - blend_factor) * current_frenet.s_dot;
            blended_state.d_dot = blend_factor * trajectory_state.d_dot + (1.0 - blend_factor) * current_frenet.d_dot;
            blended_state.s_ddot = trajectory_state.s_ddot;  // 加速度主要依赖轨迹
            blended_state.d_ddot = trajectory_state.d_ddot;
            
            return blended_state;
        }
        
        return current_frenet;
    }

    // ===== 修改：主要的Frenet轨迹规划函数 =====
    void frenetTrajectoryPlanner() {
        // 获取平滑的初始状态
        FrenetPoint current_frenet = getSmoothedInitialState();
        
        std::vector<PolynomialTrajectory> candidate_trajectories;
        
        // 根据行为模式生成候选轨迹参数
        std::vector<double> d_targets = getBehaviorBasedLateralTargets();
        std::vector<double> v_targets = getBehaviorBasedVelocityTargets();
        std::vector<double> time_horizons = getBehaviorBasedTimeHorizons();
        
        for (double d_target : d_targets) {
            for (double v_target : v_targets) {
                for (double T : time_horizons) {
                    // 目标状态
                    FrenetPoint target_frenet;
                    target_frenet.s = current_frenet.s + v_target * T;
                    target_frenet.d = d_target;
                    target_frenet.s_dot = v_target;
                    target_frenet.d_dot = 0.0;
                    target_frenet.s_ddot = 0.0;
                    target_frenet.d_ddot = 0.0;
                    
                    // ROS_INFO("[TRAJ] d_target=%.2f  v_target=%.2f  T=%.1f  s_dot(0)=%.2f", d_target, v_target, T, target_frenet.s_dot);

                    // 生成多项式轨迹
                    PolynomialTrajectory traj = generatePolynomialTrajectory(current_frenet, target_frenet, T);
                    
                    // 评估轨迹
                    traj.cost = evaluateTrajectory(traj);
                    
                    candidate_trajectories.push_back(traj);
                }
            }
        }
        
        // 选择最优轨迹
        auto best_traj = std::min_element(candidate_trajectories.begin(), candidate_trajectories.end(),
                                         [](const PolynomialTrajectory& a, const PolynomialTrajectory& b) {
                                             return a.cost < b.cost;
                                         });
        
        // 如果没有找到合适的轨迹，使用应急轨迹
        if (best_traj == candidate_trajectories.end() || best_traj->cost > 5000.0) {
            ROS_WARN("No suitable trajectory found, using emergency trajectory");
            generateEmergencyTrajectory();
        } else {
            // ===== 新增：更新当前轨迹和状态 =====
            current_trajectory_ = *best_traj;
            has_valid_trajectory_ = true;
            trajectory_execution_time_ = 0.0;  // 重置执行时间
            
            // 转换为ROS消息格式
            convertTrajectoryToMsg(*best_traj);
        }
    }

    // 生成应急轨迹
    void generateEmergencyTrajectory() {
        local_trajectory_.header.stamp = ros::Time::now();
        local_trajectory_.header.frame_id = "world";
        local_trajectory_.trajectoryPoint.clear();
        
        // 简单的应急轨迹：在当前位置逐渐停车
        double emergency_duration = 3.0;
        double current_yaw = tf::getYaw(current_pose_.pose.orientation);
        
        for (double t = 0; t <= emergency_duration; t += dt_) {
            planning::trajectoryPoint traj_point;
            
            // 在当前位置附近停车
            double progress = t / emergency_duration;
            double decel_speed = current_speed_ * (1.0 - progress);
            
            traj_point.x = current_pose_.pose.position.x + decel_speed * std::cos(current_yaw) * t;
            traj_point.y = current_pose_.pose.position.y + decel_speed * std::sin(current_yaw) * t;
            traj_point.z = current_pose_.pose.position.z;
            traj_point.yaw = current_yaw;
            traj_point.velocity = decel_speed;
            traj_point.acceleration = -current_speed_ / emergency_duration;
            traj_point.relative_time = t;
            
            local_trajectory_.trajectoryPoint.push_back(traj_point);
        }
        
        // ===== 新增：更新应急轨迹状态 =====
        has_valid_trajectory_ = false;  // 应急轨迹不算有效轨迹
        
        trajectory_pub_.publish(local_trajectory_);
    }

    // 将轨迹转换为ROS消息
    void convertTrajectoryToMsg(const PolynomialTrajectory& traj) {
        local_trajectory_.header.stamp = ros::Time::now();
        local_trajectory_.header.frame_id = "world";
        local_trajectory_.trajectoryPoint.clear();
        
        // std_msgs::Float32MultiArray speed_msg;          
        // speed_msg.layout.dim.resize(1);                 // 填 layout 让 rqt_multiplot 自动解析
        // speed_msg.layout.dim[0].label  = "samples";
        // speed_msg.layout.dim[0].stride =
        // speed_msg.layout.dim[0].size   = static_cast<uint32_t>(traj.duration / dt_) + 1;
        // speed_msg.data.reserve(speed_msg.layout.dim[0].size);
        
        for (double t = 0; t <= traj.duration; t += dt_) {
            FrenetPoint fp;
            fp.s = evaluatePolynomial(traj.s_coeffs, t);
            fp.d = evaluatePolynomial(traj.d_coeffs, t);
            fp.s_dot = evaluatePolynomialDerivative(traj.s_coeffs, t, 1);
            fp.d_dot = evaluatePolynomialDerivative(traj.d_coeffs, t, 1);
            fp.s_ddot = evaluatePolynomialDerivative(traj.s_coeffs, t, 2);
            fp.d_ddot = evaluatePolynomialDerivative(traj.d_coeffs, t, 2);
            
            CartesianPoint cp = frenetToCartesian(fp);
            
            planning::trajectoryPoint traj_point;
            traj_point.x = cp.x;
            traj_point.y = cp.y;
            traj_point.z = 0.0;
            traj_point.yaw = cp.yaw;
            traj_point.velocity = cp.velocity;
            traj_point.acceleration = cp.acceleration;
            traj_point.relative_time = t;
            
            local_trajectory_.trajectoryPoint.push_back(traj_point);
            // speed_msg.data.push_back(fp.s_dot);
        }
        
        trajectory_pub_.publish(local_trajectory_);
        // speed_pub_.publish(speed_msg);
    }

    void publishLocalPathFromTrajectory() {
        nav_msgs::Path local_path;
        local_path.header = local_trajectory_.header;

        for (const auto& point : local_trajectory_.trajectoryPoint) {
            geometry_msgs::PoseStamped pose;
            pose.header = local_path.header;
            pose.pose.position.x = point.x;
            pose.pose.position.y = point.y;
            pose.pose.position.z = point.z;

            tf::Quaternion q;
            q.setRPY(0, 0, point.yaw);
            tf::quaternionTFToMsg(q, pose.pose.orientation);

            local_path.poses.push_back(pose);
        }

        path_pub_.publish(local_path);
    }
};

int main(int argc, char** argv){
    ros::init(argc, argv, "frenet_local_planner");
    FrenetLocalPlanner planner;
    planner.spin();

    return 0;
}