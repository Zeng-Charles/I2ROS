#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <std_msgs/UInt8.h>
#include <simulation/VehicleControl.h>
#include <nav_msgs/Path.h>
#include <tf/tf.h>

#include <planning/trajectory.h>
#include <planning/trajectoryPoint.h>

#include "dummy_controller/mpc_controller.h"

geometry_msgs::PoseStamped current_pose;
geometry_msgs::TwistStamped current_twist;
planning::trajectory latest_trajectory;
uint8_t behavior_code = 0;

bool pose_received = false;
bool twist_received = false;
bool traj_received = false;
ros::Time traj_start_time;

Eigen::Vector2d last_control(0.0, 0.0);

// 添加转弯状态跟踪变量
bool was_in_turn = false;
ros::Time turn_exit_time;
const double TURN_RECOVERY_TIME = 4.0;  // 转弯后恢复时间：增加到4.0秒
const double CONSERVATIVE_RECOVERY_TIME = 7.0;  // 保守恢复时间：如果前方有转弯则7秒
const double ULTRA_CONSERVATIVE_RECOVERY_TIME = 8.0;  // 超保守恢复时间：连续急转弯8秒

// 新增：连续转弯区域状态跟踪
bool in_consecutive_turn_zone = false;
ros::Time consecutive_turn_start_time;

// Stable PID Controller with proper constraints
struct StablePID {
    double kp, ki, kd;
    double integral, prev_error;
    double min_out, max_out;
    double max_integral;
    
    StablePID(double kp_, double ki_, double kd_, double min_o, double max_o)
        : kp(kp_), ki(ki_), kd(kd_), integral(0.0), prev_error(0.0),
          min_out(min_o), max_out(max_o), max_integral(2.0) {}

    double compute(double error, double dt) {
        integral += error * dt;
        integral = std::clamp(integral, -max_integral, max_integral);
        
        double deriv = (dt > 0) ? (error - prev_error) / dt : 0.0;
        deriv = std::clamp(deriv, -10.0, 10.0);
        
        double out = kp * error + ki * integral + kd * deriv;
        prev_error = error;
        return std::clamp(out, min_out, max_out);
    }
    
    void reset() {
        integral = 0.0;
        prev_error = 0.0;
    }
};

// Enhanced turn detection for very early warning - 进一步增加检测范围
bool isVeryEarlyTurn(const planning::trajectory& traj, double current_time, double lookahead_time = 8.0) {  // 大幅增加到8.0秒
    const auto& pts = traj.trajectoryPoint;
    if (pts.size() < 3) return false;
    
    double max_yaw_change = 0.0;
    double start_time = current_time;
    double end_time = current_time + lookahead_time;
    
    for (size_t i = 1; i < pts.size(); ++i) {
        if (pts[i].relative_time >= start_time && pts[i].relative_time <= end_time) {
            double yaw_diff = std::abs(normalizeAngle(pts[i].yaw - pts[i-1].yaw));
            max_yaw_change += yaw_diff;
        }
    }
    
    return max_yaw_change > 0.06;  // 进一步降低阈值，超早检测
}

// Enhanced turn detection with multiple lookahead distances
bool isUpcomingTurn(const planning::trajectory& traj, double current_time, double lookahead_time = 3.5) {  // 增加到3.5秒
    const auto& pts = traj.trajectoryPoint;
    if (pts.size() < 3) return false;
    
    // Check trajectory curvature within lookahead time window
    double max_yaw_change = 0.0;
    double start_time = current_time;
    double end_time = current_time + lookahead_time;
    
    for (size_t i = 1; i < pts.size(); ++i) {
        if (pts[i].relative_time >= start_time && pts[i].relative_time <= end_time) {
            double yaw_diff = std::abs(normalizeAngle(pts[i].yaw - pts[i-1].yaw));
            max_yaw_change += yaw_diff;
        }
    }
    
    return max_yaw_change > 0.15;  // 降低阈值，更早检测
}

// 新增：检测连续急转弯
bool isConsecutiveSharpTurns(const planning::trajectory& traj, double current_time, double lookahead_time = 6.0) {  // 增加检测范围
    const auto& pts = traj.trajectoryPoint;
    if (pts.size() < 5) return false;
    
    double total_curvature = 0.0;
    int sharp_turn_count = 0;
    double start_time = current_time;
    double end_time = current_time + lookahead_time;
    
    for (size_t i = 2; i < pts.size() - 2; ++i) {
        if (pts[i].relative_time >= start_time && pts[i].relative_time <= end_time) {
            // 计算局部曲率
            double yaw_diff1 = normalizeAngle(pts[i].yaw - pts[i-1].yaw);
            double yaw_diff2 = normalizeAngle(pts[i+1].yaw - pts[i].yaw);
            double local_curvature = std::abs(yaw_diff2 - yaw_diff1);
            total_curvature += local_curvature;
            
            if (local_curvature > 0.12) {  // 降低阈值，更敏感检测
                sharp_turn_count++;
            }
        }
    }
    
    // 如果总曲率大且有多个急转弯点，认为是连续急转弯
    return (total_curvature > 0.3 && sharp_turn_count >= 2);  // 降低阈值
}

// 新增：检测是否在连续转弯区域（整个区域保持低速）
bool isInConsecutiveTurnZone(const planning::trajectory& traj, double current_time) {
    // 检测前方8秒内是否有多个转弯
    double lookahead_time = 8.0;
    const auto& pts = traj.trajectoryPoint;
    if (pts.size() < 10) return false;
    
    std::vector<double> turn_positions;
    double start_time = current_time;
    double end_time = current_time + lookahead_time;
    
    // 寻找所有转弯位置
    for (size_t i = 1; i < pts.size() - 1; ++i) {
        if (pts[i].relative_time >= start_time && pts[i].relative_time <= end_time) {
            double yaw_diff = std::abs(normalizeAngle(pts[i+1].yaw - pts[i-1].yaw));
            if (yaw_diff > 0.1) {  // 检测到转弯
                turn_positions.push_back(pts[i].relative_time);
            }
        }
    }
    
    // 如果找到多个转弯且间隔较短，认为是连续转弯区域
    if (turn_positions.size() >= 2) {
        for (size_t i = 1; i < turn_positions.size(); ++i) {
            if (turn_positions[i] - turn_positions[i-1] < 4.0) {  // 转弯间隔小于4秒
                return true;
            }
        }
    }
    
    return false;
}

// Calculate path curvature for turn severity assessment
double calculatePathCurvature(const planning::trajectory& traj, double current_time, double window = 0.4) {
    const auto& pts = traj.trajectoryPoint;
    if (pts.size() < 3) return 0.0;
    
    double total_curvature = 0.0;
    int count = 0;
    
    for (size_t i = 1; i < pts.size() - 1; ++i) {
        if (pts[i].relative_time >= current_time && pts[i].relative_time <= current_time + window) {
            double yaw_diff1 = normalizeAngle(pts[i].yaw - pts[i-1].yaw);
            double yaw_diff2 = normalizeAngle(pts[i+1].yaw - pts[i].yaw);
            double curvature = std::abs(yaw_diff2 - yaw_diff1);
            total_curvature += curvature;
            count++;
        }
    }
    
    return count > 0 ? total_curvature / count : 0.0;
}

// 新增：检测是否在转弯恢复期
bool isInTurnRecovery(ros::Time current_time, bool has_upcoming_turns, bool has_consecutive_sharp_turns) {
    if (!was_in_turn) return false;
    
    double time_since_turn = (current_time - turn_exit_time).toSec();
    
    // 根据前方路况选择恢复时间
    double recovery_time;
    if (has_consecutive_sharp_turns) {
        recovery_time = ULTRA_CONSERVATIVE_RECOVERY_TIME;  // 连续急转弯：6秒
    } else if (has_upcoming_turns) {
        recovery_time = CONSERVATIVE_RECOVERY_TIME;        // 有转弯：5秒
    } else {
        recovery_time = TURN_RECOVERY_TIME;                // 普通情况：3秒
    }
    
    return time_since_turn < recovery_time;
}

// Stable target point finding
const planning::trajectoryPoint* findTargetPoint(const planning::trajectory& traj, 
                                                double current_time, 
                                                double lookahead_time = 0.12) {  // Slightly longer lookahead
    const auto& pts = traj.trajectoryPoint;
    if (pts.empty()) return nullptr;
    
    double target_time = current_time + lookahead_time;
    
    if (target_time <= pts[0].relative_time) {
        return &pts[0];
    }
    if (target_time >= pts.back().relative_time) {
        return &pts.back();
    }
    
    for (size_t i = 0; i < pts.size() - 1; ++i) {
        if (pts[i].relative_time <= target_time && target_time <= pts[i+1].relative_time) {
            double dt = pts[i+1].relative_time - pts[i].relative_time;
            if (dt < 1e-6) return &pts[i];
            
            double alpha = (target_time - pts[i].relative_time) / dt;
            return (alpha < 0.5) ? &pts[i] : &pts[i+1];
        }
    }
    
    return &pts[0];
}

// Enhanced turn-aware steering control with CORRECTED direction logic
double computeTurnAwareSteeringControl(const planning::trajectoryPoint* target,
                                     double current_x, double current_y, double current_yaw,
                                     StablePID& steer_pid, double dt,
                                     bool is_turning, double curvature) {
    if (!target) return 0.0;
    
    // CORRECTED: Heading angle error calculation
    double yaw_error = normalizeAngle(current_yaw - target->yaw);  // current - target for correct direction
    
    // Calculate direction to target point for cross-track error
    double dx = target->x - current_x;
    double dy = target->y - current_y;
    
    // CORRECTED: Cross-track error calculation
    double cos_current_yaw = std::cos(current_yaw);
    double sin_current_yaw = std::sin(current_yaw);
    double cross_track_error = dx * sin_current_yaw - dy * cos_current_yaw;  // Standard formula
    
    // Debug output to verify direction logic
    static int debug_counter = 0;
    if (++debug_counter % 25 == 0) {
        double target_bearing = std::atan2(dy, dx);
        double bearing_error = normalizeAngle(target_bearing - current_yaw);
        
        ROS_INFO("STEERING DEBUG: YawErr=%.1f°, CTE=%.2f, BearingErr=%.1f°, Target=(%.1f,%.1f), Current=(%.1f,%.1f)", 
                 yaw_error*180/M_PI, cross_track_error, bearing_error*180/M_PI,
                 target->x, target->y, current_x, current_y);
    }
    
    // Adaptive lateral gain based on turning state
    double lateral_gain = is_turning ? 0.4 : 0.3;  // Reduced for stability
    double combined_error = yaw_error + lateral_gain * cross_track_error;
    
    // Conservative curvature feedforward control
    if (is_turning && curvature > 0.1) {
        double feedforward = curvature * 0.15;  // Further reduced feedforward gain
        // Apply feedforward in the direction of the yaw error
        if (yaw_error > 0) {
            combined_error += feedforward;
        } else {
            combined_error -= feedforward;
        }
    }
    
    return steer_pid.compute(combined_error, dt);
}

void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    current_pose = *msg;
    pose_received = true;
    ROS_INFO_ONCE("[MPC] Pose stream connected.");
}

void twistCallback(const geometry_msgs::TwistStamped::ConstPtr& msg) {
    current_twist = *msg;
    twist_received = true;
    ROS_INFO_ONCE("[MPC] Twist stream connected.");
}

void trajectoryCallback(const planning::trajectory::ConstPtr& msg) {
    latest_trajectory = *msg;
    traj_received = true;
    traj_start_time = ros::Time::now();
    ROS_INFO_THROTTLE(3.0, "[MPC] Trajectory updated: %lu points", msg->trajectoryPoint.size());
}

void behaviorCallback(const std_msgs::UInt8::ConstPtr& msg) {
    behavior_code = msg->data;
}

int main(int argc, char **argv) {
    ros::init(argc, argv, "mpc_controller_node");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    int N;
    double dt;
    std::vector<double> Q_vec, R_vec;

    pnh.param("N", N, 8);
    pnh.param("dt", dt, 0.05);

    // FIXED: Proper constraint-compliant PID parameters - 进一步降低增益
    StablePID speed_pid(1.0, 0.08, 0.02, -1.89, 1.89);     // 进一步降低增益，避免激进控制
    StablePID steer_pid(1.8, 0.06, 0.08, -0.349, 0.349);   // STRICT 20-degree limit

    ros::Subscriber pose_sub = nh.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/pose", 1, poseCallback);
    ros::Subscriber twist_sub = nh.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/twist", 1, twistCallback);
    ros::Subscriber traj_sub = nh.subscribe("/local_trajectory", 1, trajectoryCallback);
    ros::Subscriber behavior_sub = nh.subscribe("/behavior_code", 1, behaviorCallback);

    ros::Publisher cmd_pub = nh.advertise<simulation::VehicleControl>("/car_command", 1);
    ros::Publisher path_pub = nh.advertise<nav_msgs::Path>("/mpc_ref_traj", 1);

    ros::Rate rate(1.0 / dt);
    
    double last_steer_output = 0.0;

    while (ros::ok()) {
        simulation::VehicleControl cmd;

        if (pose_received && twist_received && traj_received && 
            !latest_trajectory.trajectoryPoint.empty()) {
            
            double x = current_pose.pose.position.x;
            double y = current_pose.pose.position.y;
            double yaw = tf::getYaw(current_pose.pose.orientation);
            double v = std::hypot(current_twist.twist.linear.x, current_twist.twist.linear.y);

            double current_time = (ros::Time::now() - traj_start_time).toSec();
            const planning::trajectoryPoint* target = findTargetPoint(latest_trajectory, current_time, 0.12);
            
            if (!target) {
                cmd.Throttle = 0.0;
                cmd.Brake = 0.5;
                cmd.Steering = 0.0;
                cmd_pub.publish(cmd);
                ros::spinOnce(); rate.sleep(); continue;
            }

            // Enhanced multi-level turn detection
            bool very_early_turn = isVeryEarlyTurn(latest_trajectory, current_time, 8.0);  // 大幅增加到8.0s lookahead
            bool upcoming_turn = isUpcomingTurn(latest_trajectory, current_time, 3.5);      // 增加到3.5s lookahead
            bool consecutive_sharp_turns = isConsecutiveSharpTurns(latest_trajectory, current_time, 6.0);  // 连续急转弯检测
            bool consecutive_turn_zone = isInConsecutiveTurnZone(latest_trajectory, current_time);  // 新增：连续转弯区域检测
            double curvature = calculatePathCurvature(latest_trajectory, current_time, 0.4);
            bool in_turn = curvature > 0.05;  // 进一步降低阈值，超敏感的转弯检测
            
            // 更新转弯状态跟踪
            ros::Time current_ros_time = ros::Time::now();
            if (in_turn && !was_in_turn) {
                // 进入转弯
                was_in_turn = true;
                ROS_INFO("[TURN_STATE] Entering turn");
            } else if (!in_turn && was_in_turn) {
                // 退出转弯，开始恢复期
                was_in_turn = false;
                turn_exit_time = current_ros_time;
                ROS_INFO("[TURN_STATE] Exiting turn, starting recovery period");
            }
            
            // 更新连续转弯区域状态
            if (consecutive_turn_zone && !in_consecutive_turn_zone) {
                in_consecutive_turn_zone = true;
                consecutive_turn_start_time = current_ros_time;
                ROS_INFO("[CONSECUTIVE_ZONE] Entering consecutive turn zone");
            } else if (!consecutive_turn_zone && !very_early_turn && !upcoming_turn && in_consecutive_turn_zone) {
                // 只有在没有任何转弯预警时才退出连续转弯区域
                in_consecutive_turn_zone = false;
                ROS_INFO("[CONSECUTIVE_ZONE] Exiting consecutive turn zone");
            }
            
            bool in_recovery = isInTurnRecovery(current_ros_time, very_early_turn || upcoming_turn, consecutive_sharp_turns);
            
            // Calculate error metrics for logging with CORRECTED formulas
            double position_error = std::hypot(target->x - x, target->y - y);
            double yaw_error = normalizeAngle(yaw - target->yaw);  // current - target for consistency
            double dx = target->x - x;
            double dy = target->y - y;
            double cross_track_error = dx * std::sin(yaw) - dy * std::cos(yaw);  // Standard CTE formula
            
            // Determine control mode - 更新模式判断
            std::string mode = "STRAIGHT";
            if (in_consecutive_turn_zone) mode = "CONSECUTIVE_TURN_ZONE";  // 最高优先级
            else if (in_turn) mode = "IN_TURN";
            else if (in_recovery) mode = "TURN_RECOVERY";
            else if (consecutive_sharp_turns) mode = "CONSECUTIVE_SHARP_TURNS";
            else if (upcoming_turn) mode = "APPROACHING_TURN";
            else if (very_early_turn) mode = "EARLY_TURN_WARNING";
            
            ROS_INFO_STREAM_THROTTLE(0.5, "[MPC] Mode=" << mode
                                    << ", VEarly=" << (very_early_turn ? "YES" : "NO")
                                    << ", UpTurn=" << (upcoming_turn ? "YES" : "NO")
                                    << ", InTurn=" << (in_turn ? "YES" : "NO")
                                    << ", Recovery=" << (in_recovery ? "YES" : "NO")
                                    << ", ConsecSharp=" << (consecutive_sharp_turns ? "YES" : "NO")
                                    << ", ConsecZone=" << (consecutive_turn_zone ? "YES" : "NO")
                                    << ", InConsecZone=" << (in_consecutive_turn_zone ? "YES" : "NO")
                                    << ", Curv=" << std::fixed << std::setprecision(2) << curvature
                                    << ", CTE=" << cross_track_error
                                    << ", YawErr=" << yaw_error * 180.0/M_PI << "°"
                                    << ", V=" << v);

            // Build visualization trajectory
            nav_msgs::Path vis_path;
            vis_path.header.stamp = ros::Time::now();
            vis_path.header.frame_id = "map";
            
            for (int i = 0; i < N; ++i) {
                double ref_time = current_time + 0.12 + i * dt;
                const planning::trajectoryPoint* ref_pt = findTargetPoint(latest_trajectory, ref_time, 0.0);
                
                if (ref_pt) {
                    geometry_msgs::PoseStamped vis;
                    vis.pose.position.x = ref_pt->x;
                    vis.pose.position.y = ref_pt->y;
                    vis.pose.orientation = tf::createQuaternionMsgFromYaw(ref_pt->yaw);
                    vis_path.poses.push_back(vis);
                }
            }
            path_pub.publish(vis_path);

            // ENHANCED: 超级保守的多阶段速度控制策略
            double target_speed = target->velocity;
            
            // Maximum speed constraint
            target_speed = std::min(target_speed, 8.5);
            
            // 最高优先级：连续转弯区域 - 整个区域保持低速
            if (in_consecutive_turn_zone) {
                double time_in_zone = (current_ros_time - consecutive_turn_start_time).toSec();
                // 在连续转弯区域内始终保持极低速度
                target_speed = std::min(target_speed, 1.5);
                ROS_INFO_THROTTLE(1.0, "[CONSECUTIVE_ZONE] In consecutive turn zone for %.1fs, maintaining ultra-low speed %.1fm/s", 
                                 time_in_zone, target_speed);
            }
            // 第二优先级：连续急转弯检测
            else if (consecutive_sharp_turns) {
                target_speed = std::min(target_speed, 1.0);  // 连续急转弯：极低速度
                ROS_INFO_THROTTLE(1.0, "[CONSECUTIVE_SHARP] Consecutive sharp turns ahead, emergency speed reduction to %.1fm/s", target_speed);
            }
            // 改进的多阶段减速策略 - 更激进的参数
            else if (very_early_turn) {
                // 超早期警告：极早极保守的减速（8秒预警）
                if (curvature > 0.3) {
                    target_speed = std::min(target_speed, 0.8);  // 急转弯极早减速
                } else {
                    target_speed = std::min(target_speed, 1.5);  // 普通转弯提前减速
                }
                ROS_INFO_THROTTLE(1.0, "[EARLY_WARNING] Turn detected 8s ahead, ultra-early speed reduction to %.1fm/s", target_speed);
            }
            else if (upcoming_turn) {
                // 接近转弯：极激进的减速（3.5秒预警）
                if (curvature > 0.25) {
                    target_speed = std::min(target_speed, 0.6);  // 急转弯接近
                } else {
                    target_speed = std::min(target_speed, 1.2);  // 普通转弯接近
                }
                ROS_INFO_THROTTLE(1.0, "[APPROACHING] Turn 3.5s ahead, aggressive speed reduction to %.1fm/s", target_speed);
            }
            
            if (in_turn) {
                // 转弯中：极度保守的速度
                if (curvature > 0.4) {
                    target_speed = std::min(target_speed, 0.5);  // 极急转弯
                } else if (curvature > 0.25) {
                    target_speed = std::min(target_speed, 0.7);  // 急转弯
                } else {
                    target_speed = std::min(target_speed, 1.0);  // 普通转弯
                }
                ROS_INFO_THROTTLE(1.0, "[IN_TURN] Currently turning, speed=%.1fm/s, curvature=%.2f", target_speed, curvature);
            }
            
            // 极度保守的转弯恢复期速度控制
            if (in_recovery) {
                double time_since_turn = (current_ros_time - turn_exit_time).toSec();
                double recovery_time;
                
                if (consecutive_sharp_turns) {
                    recovery_time = ULTRA_CONSERVATIVE_RECOVERY_TIME;  // 8秒
                } else if (very_early_turn || upcoming_turn) {
                    recovery_time = CONSERVATIVE_RECOVERY_TIME;        // 7秒
                } else {
                    recovery_time = TURN_RECOVERY_TIME;                // 4秒
                }
                
                double recovery_progress = time_since_turn / recovery_time;
                
                if (consecutive_sharp_turns) {
                    // 连续急转弯恢复期：极度保守
                    if (time_since_turn < 4.0) {
                        target_speed = std::min(target_speed, 1.2);  // 前4秒极低速
                    } else {
                        target_speed = std::min(target_speed, 2.0);  // 之后仍然很保守
                    }
                    ROS_INFO_THROTTLE(1.0, "[RECOVERY] Consecutive sharp turns mode, ultra-conservative speed %.1fm/s (%.1fs since turn)", 
                                     target_speed, time_since_turn);
                }
                else if (very_early_turn || upcoming_turn) {
                    // 如果前方还有转弯，极度保守恢复
                    if (time_since_turn < 3.5) {
                        // 前3.5秒保持很低速度
                        target_speed = std::min(target_speed, 1.5);
                    } else {
                        // 之后缓慢增加，但仍然极保守
                        target_speed = std::min(target_speed, 2.2);
                    }
                    ROS_INFO_THROTTLE(1.0, "[RECOVERY] Another turn ahead, maintaining ultra-conservative speed %.1fm/s (%.1fs since turn)", 
                                     target_speed, time_since_turn);
                } else {
                    // 没有前方转弯时，仍然保守恢复
                    if (time_since_turn < 2.5) {
                        target_speed = std::min(target_speed, 2.0);
                    } else {
                        double recovery_speed = 2.0 + (target_speed - 2.0) * std::min(1.0, (recovery_progress - 0.6) / 0.4);
                        recovery_speed = std::min(recovery_speed, 3.0);  // 恢复期最大速度进一步限制到3.0m/s
                        target_speed = std::min(target_speed, recovery_speed);
                    }
                    ROS_INFO_THROTTLE(1.0, "[RECOVERY] Gradually increasing speed to %.1fm/s (%.1fs since turn, progress: %.1f%%)", 
                                     target_speed, time_since_turn, recovery_progress * 100);
                }
            }
            
            double speed_error = target_speed - v;
            double throttle_cmd = speed_pid.compute(speed_error, dt);
            
            // Turn-aware steering control
            double steer_cmd = computeTurnAwareSteeringControl(target, x, y, yaw, steer_pid, dt, in_turn, curvature);
            
            // Conservative steering rate limiting
            double max_steer_change = 0.03;  // Base rate: 1.7 degrees/step
            if (in_turn || in_recovery) {
                max_steer_change = 0.05;  // Turn rate: 2.9 degrees/step
            }
            
            steer_cmd = std::clamp(steer_cmd, 
                                  last_steer_output - max_steer_change, 
                                  last_steer_output + max_steer_change);
            last_steer_output = steer_cmd;
            
            // FIXED: Output control commands with STRICT constraints
            cmd.Throttle = std::clamp(std::max(0.0, throttle_cmd), 0.0, 1.0);
            cmd.Brake = std::clamp(std::max(0.0, -throttle_cmd), 0.0, 1.0);
            cmd.Steering = std::clamp(steer_cmd, -0.349, 0.349);  // STRICT 20-degree constraint

            cmd.Reserved = 0.0f;
            
        } else {
            ROS_WARN_THROTTLE(3.0, "[MPC] Waiting for data...");
            cmd.Throttle = 0.0;
            cmd.Brake = 0.5;
            cmd.Steering = 0.0;
        }

        cmd_pub.publish(cmd);
        ros::spinOnce();
        rate.sleep();
    }

    return 0;
}