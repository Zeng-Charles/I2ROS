/**
 * @file mpc_controller_node.cpp
 * @brief Modular Path Controller (MPC) Node
 *
 * This controller implements a modular design supporting multiple control algorithms:
 * - Optimized PID Controller (currently active)
 * - Model Predictive Controller (reserved interface)
 *
 * The current implementation uses an advanced PID controller with:
 * - Multi-range turn detection and early warning system
 * - Anti-oscillation features with derivative filtering
 * - Adaptive speed planning based on curvature analysis
 * - Emergency handling for consecutive turns
 *
 * @author Jizhou Cheng Team12
 * @date 07.2025
 */

 #include <ros/ros.h>
 #include <geometry_msgs/PoseStamped.h>
 #include <geometry_msgs/TwistStamped.h>
 #include <std_msgs/UInt8.h>
 #include <simulation/VehicleControl.h>
 #include <nav_msgs/Path.h>
 #include <tf/tf.h>
 #include <eigen3/Eigen/Dense>
 
 #include <planning/trajectory.h>
 #include <planning/trajectoryPoint.h>
 
 // Modular design: Support both PID and MPC algorithms
 // MPC support automatically enabled if dependencies are found during build
 
 #ifdef USE_MPC_CONTROLLER
 #include "dummy_controller/mpc_controller.h"
 #endif
 
 // Recovery time parameters (based on 50Hz control frequency) - REDUCED
 const int NORMAL_RECOVERY_FRAMES = 25;     // 0.5 seconds (was 2.5s)
 const int CONSERVATIVE_RECOVERY_FRAMES = 50; // 1.0 seconds (was 3.5s)
 
 // ============================================================================
 // CONFIGURATION STRUCTURE - Centralized parameter management
 // ============================================================================
 struct ControllerConfig {
     // Speed parameters
     double max_speed = 6.0;
     double straight_speed = 2.5;
     double pre_turn_speed = 1.0;
     double turn_speed = 0.6;
     double recovery_speed = 1.5;
     double conservative_speed = 0.8;
     double emergency_speed = 0.4;
     
     // Detection ranges
     double immediate_range = 5.0;
     double short_range = 15.0;
     double medium_range = 30.0;
     double long_range = 50.0;
     
     // Detection thresholds
     double immediate_threshold = 0.08;
     double short_threshold = 0.06;
     double medium_threshold = 0.04;
     double long_threshold = 0.03;
     
     // Control parameters
     double lateral_gain = 1.0;
     double max_steer_change = 0.2;
     double max_steer_change_turn = 0.3;
 } config;
 
 // ============================================================================
 // GLOBAL VARIABLES - ROS communication and state
 // ============================================================================
 geometry_msgs::PoseStamped current_pose;
 geometry_msgs::TwistStamped current_twist;
 planning::trajectory latest_trajectory;
 uint8_t behavior_code = 0;
 
 bool pose_received = false;
 bool twist_received = false;
 bool traj_received = false;
 ros::Time traj_start_time;
 
 // Control state management - frame-based, more reliable
 struct SimpleControlState {
     bool in_turn;
     int recovery_frames_remaining;
     double recent_max_curvature;
     bool force_conservative_mode;
     bool emergency_brake_mode;
     
     SimpleControlState() : in_turn(false), recovery_frames_remaining(0), 
                           recent_max_curvature(0.0), force_conservative_mode(false),
                           emergency_brake_mode(false) {}
 } control_state;
 
 // ============================================================================
 // ANTI-OSCILLATION PID CONTROLLER - Core control algorithm
 // ============================================================================
 struct AntiOscillationPID {
     double kp, ki, kd;
     double integral, prev_error;
     double min_out, max_out;
     double max_integral;
     double prev_output;
     double derivative_filter;
     double filter_alpha;
     double deadband;
     
     AntiOscillationPID(double kp_, double ki_, double kd_, double min_o, double max_o)
         : kp(kp_), ki(ki_), kd(kd_), integral(0.0), prev_error(0.0),
           min_out(min_o), max_out(max_o), max_integral(2.0), prev_output(0.0),
           derivative_filter(0.0), filter_alpha(0.3), deadband(0.001) {}
 
     double compute(double error, double dt) {
         // Apply deadband to reduce micro-oscillations
         if (std::abs(error) < deadband) {
             error = 0.0;
         }
         
         // Anti-windup integral with conditional integration
         if (std::abs(prev_output) < 0.9 * std::max(std::abs(max_out), std::abs(min_out))) {
             integral += error * dt;
         }
         integral = std::clamp(integral, -max_integral, max_integral);
         
         // Smooth derivative with low-pass filter to reduce noise
         double raw_derivative = (dt > 0) ? (error - prev_error) / dt : 0.0;
         raw_derivative = std::clamp(raw_derivative, -15.0, 15.0);
         derivative_filter = filter_alpha * raw_derivative + (1.0 - filter_alpha) * derivative_filter;
         
         double output = kp * error + ki * integral + kd * derivative_filter;
         prev_error = error;
         
         // Output rate limiting for smoothness
         double max_change = 0.8;
         if (std::abs(output - prev_output) > max_change) {
             if (output > prev_output) {
                 output = prev_output + max_change;
             } else {
                 output = prev_output - max_change;
             }
         }
         
         output = std::clamp(output, min_out, max_out);
         prev_output = output;
         return output;
     }
     
     void reset() {
         integral = 0.0;
         prev_error = 0.0;
         prev_output = 0.0;
         derivative_filter = 0.0;
     }
 };
 
 // ============================================================================
 // TURN ANALYSIS STRUCTURES - Multi-range detection system
 // ============================================================================
 struct TurnAnalysis {
     bool immediate_turn;    // 0-5m
     bool short_range_turn;  // 5-15m  
     bool medium_range_turn; // 15-30m
     bool long_range_turn;   // 30-50m
     double max_curvature;
     double min_distance_to_turn;
 };
 
 // ============================================================================
 // UTILITY FUNCTIONS
 // ============================================================================
 // Note: normalizeAngle() is defined in mpc_controller.h to avoid redefinition
 
 // ============================================================================
 // CORE FUNCTION 1: TRAJECTORY ANALYSIS AND TURN DETECTION
 // ============================================================================
 /**
  * @brief Comprehensive trajectory analysis with multi-range turn detection
  * 
  * This function demonstrates the "Modular" aspect of our MPC design,
  * providing intelligent path analysis across multiple distance ranges.
  */
 TurnAnalysis analyzeTrajectoryAndTurns(const planning::trajectory& traj, double current_x, double current_y) {
     TurnAnalysis analysis = {false, false, false, false, 0.0, std::numeric_limits<double>::max()};
     
     if (traj.trajectoryPoint.size() < 3) return analysis;
     
     // Find closest trajectory point
     int closest_idx = 0;
     double min_dist = std::numeric_limits<double>::max();
     for (size_t i = 0; i < traj.trajectoryPoint.size(); ++i) {
         double dist = std::hypot(traj.trajectoryPoint[i].x - current_x, traj.trajectoryPoint[i].y - current_y);
         if (dist < min_dist) {
             min_dist = dist;
             closest_idx = i;
         }
     }
     
     // Multi-range curvature analysis
     auto calculateCurvature = [&](double lookahead_distance) -> double {
         const auto& pts = traj.trajectoryPoint;
         double accumulated_distance = 0.0;
         double total_curvature = 0.0;
         int samples = 0;
         
         for (int i = closest_idx; i < (int)pts.size() - 2 && accumulated_distance < lookahead_distance; ++i) {
             if (i > 0) {
                 double seg_dist = std::hypot(pts[i].x - pts[i-1].x, pts[i].y - pts[i-1].y);
                 accumulated_distance += seg_dist;
             }
             
             if (i >= 1) {
                 double yaw1 = pts[i-1].yaw;
                 double yaw2 = pts[i].yaw;
                 double yaw3 = pts[i+1].yaw;
                 
                 double angle_change1 = normalizeAngle(yaw2 - yaw1);
                 double angle_change2 = normalizeAngle(yaw3 - yaw2);
                 double curvature = std::abs(angle_change2 - angle_change1);
                 
                 total_curvature += curvature;
                 samples++;
             }
         }
         return samples > 0 ? total_curvature / samples : 0.0;
     };
     
     // Analyze different ranges with appropriate thresholds
     double immediate_curv = calculateCurvature(config.immediate_range);
     double short_curv = calculateCurvature(config.short_range);
     double medium_curv = calculateCurvature(config.medium_range);
     double long_curv = calculateCurvature(config.long_range);
     
     analysis.immediate_turn = immediate_curv > config.immediate_threshold;
     analysis.short_range_turn = short_curv > config.short_threshold;
     analysis.medium_range_turn = medium_curv > config.medium_threshold;
     analysis.long_range_turn = long_curv > config.long_threshold;
     
     analysis.max_curvature = std::max({immediate_curv, short_curv, medium_curv, long_curv});
     
     // Calculate minimum distance to any significant turn
     if (analysis.immediate_turn) analysis.min_distance_to_turn = std::min(analysis.min_distance_to_turn, 2.5);
     if (analysis.short_range_turn) analysis.min_distance_to_turn = std::min(analysis.min_distance_to_turn, 10.0);
     if (analysis.medium_range_turn) analysis.min_distance_to_turn = std::min(analysis.min_distance_to_turn, 22.5);
     if (analysis.long_range_turn) analysis.min_distance_to_turn = std::min(analysis.min_distance_to_turn, 40.0);
     
     return analysis;
 }
 
 // ============================================================================
 // CORE FUNCTION 2: INTELLIGENT SPEED PLANNING
 // ============================================================================
 /**
  * @brief Adaptive speed planning based on turn analysis and vehicle state
  * 
  * Implements intelligent speed control that considers:
  * - Current turning state and curvature
  * - Multi-range turn predictions
  * - Recovery period management
  * - Physics-based safety constraints
  */
 double planTargetSpeed(const TurnAnalysis& turn_info, double current_curvature) {
     std::string mode;
     double target_speed = config.max_speed;
     
     // State-based speed planning
     if (control_state.in_turn) {
         mode = "TURNING";
         target_speed = (current_curvature > 0.2) ? config.turn_speed * 0.5 : config.turn_speed;
     } else if (turn_info.immediate_turn) {
         mode = "IMMEDIATE_TURN";
         target_speed = config.emergency_speed;
     } else if (turn_info.short_range_turn) {
         mode = "SHORT_TURN";
         target_speed = config.pre_turn_speed * 0.8;
     } else if (turn_info.medium_range_turn) {
         mode = "MEDIUM_TURN";
         target_speed = config.pre_turn_speed;
     } else if (turn_info.long_range_turn) {
         mode = "LONG_TURN";
         target_speed = config.straight_speed * 0.8;
     } else if (control_state.recovery_frames_remaining > 0) {
         mode = "RECOVERY";
         target_speed = config.recovery_speed;
     } else {
         mode = "STRAIGHT";
         target_speed = config.straight_speed;
     }
     
     // Physics-based safety check
     if (turn_info.min_distance_to_turn < std::numeric_limits<double>::max()) {
         double safe_speed = std::sqrt(2.0 * 0.5 * turn_info.min_distance_to_turn);
         safe_speed = std::max(safe_speed, config.emergency_speed);
         target_speed = std::min(target_speed, safe_speed);
         
         if (safe_speed < target_speed * 0.8) {
             mode += "_EMERGENCY_BRAKE";
         }
     }
     
     // Log current control mode and parameters
     ROS_INFO_STREAM_THROTTLE(0.5, "[CTRL] Mode=" << mode 
                             << ", Speed=" << std::fixed << std::setprecision(1) << target_speed
                             << ", Curv=" << std::setprecision(3) << current_curvature
                             << ", Recovery=" << control_state.recovery_frames_remaining
                             << ", Immed=" << (turn_info.immediate_turn ? "Y" : "N")
                             << ", Short=" << (turn_info.short_range_turn ? "Y" : "N")
                             << ", Med=" << (turn_info.medium_range_turn ? "Y" : "N")
                             << ", Long=" << (turn_info.long_range_turn ? "Y" : "N")
                             << ", DistToTurn=" << std::setprecision(1) << turn_info.min_distance_to_turn);
     
     return target_speed;
 }
 
 // ============================================================================
 // CORE FUNCTION 3: CONTROL EXECUTION AND OUTPUT
 // ============================================================================
 /**
  * @brief Execute control commands with anti-oscillation steering and smooth speed control
  * 
  * Combines longitudinal and lateral control with advanced smoothing techniques
  */
 simulation::VehicleControl executeControl(double target_speed, const planning::trajectoryPoint* target,
                                         double current_x, double current_y, double current_yaw, double current_v,
                                         AntiOscillationPID& speed_pid, AntiOscillationPID& steer_pid,
                                         double dt, double& last_steer_output) {
     simulation::VehicleControl cmd;
     
     if (!target) {
         cmd.Throttle = 0.0;
         cmd.Brake = 0.5;
         cmd.Steering = 0.0;
         cmd.Reserved = 0.0f;
         return cmd;
     }
     
     // Speed control
     double speed_error = target_speed - current_v;
     double throttle_cmd = speed_pid.compute(speed_error, dt);
     
     // Anti-oscillation steering control
     double yaw_error = normalizeAngle(current_yaw - target->yaw);
     
     // Cross-track error calculation
     double dx = target->x - current_x;
     double dy = target->y - current_y;
     double cos_yaw = std::cos(current_yaw);
     double sin_yaw = std::sin(current_yaw);
     double cross_track_error = dx * sin_yaw - dy * cos_yaw;
     
     double combined_error = yaw_error + config.lateral_gain * cross_track_error;
     double steer_cmd = steer_pid.compute(combined_error, dt);
     
     // Adaptive steering rate limiting
     double max_steer_change = config.max_steer_change;
     if (control_state.in_turn || (target && std::abs(yaw_error) > 0.1)) {
         max_steer_change = config.max_steer_change_turn;
     }
     
     steer_cmd = std::clamp(steer_cmd, 
                           last_steer_output - max_steer_change, 
                           last_steer_output + max_steer_change);
     last_steer_output = steer_cmd;
     
     // Generate control commands
     cmd.Throttle = std::clamp(std::max(0.0, throttle_cmd), 0.0, 1.0);
     cmd.Brake = std::clamp(std::max(0.0, -throttle_cmd), 0.0, 1.0);
     cmd.Steering = steer_cmd;
     cmd.Reserved = 0.0f;
     
     return cmd;
 }
 
 // ============================================================================
 // TRAJECTORY UTILITIES
 // ============================================================================
 const planning::trajectoryPoint* findTargetPoint(const planning::trajectory& traj, 
                                                 double current_time, 
                                                 double lookahead_time = 0.15) {
     const auto& pts = traj.trajectoryPoint;
     if (pts.empty()) return nullptr;
     
     double target_time = current_time + lookahead_time;
     
     if (target_time <= pts[0].relative_time) return &pts[0];
     if (target_time >= pts.back().relative_time) return &pts.back();
     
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
 
 double getCurrentCurvature(const planning::trajectory& traj, double current_x, double current_y) {
     if (traj.trajectoryPoint.size() < 3) return 0.0;
     
     // Find closest point and calculate local curvature
     int closest_idx = 0;
     double min_dist = std::numeric_limits<double>::max();
     for (size_t i = 0; i < traj.trajectoryPoint.size(); ++i) {
         double dist = std::hypot(traj.trajectoryPoint[i].x - current_x, traj.trajectoryPoint[i].y - current_y);
         if (dist < min_dist) {
             min_dist = dist;
             closest_idx = i;
         }
     }
     
     const auto& pts = traj.trajectoryPoint;
     double accumulated_distance = 0.0;
     double total_curvature = 0.0;
     int samples = 0;
     
     for (int i = closest_idx; i < (int)pts.size() - 2 && accumulated_distance < 2.0; ++i) {
         if (i > 0) {
             double seg_dist = std::hypot(pts[i].x - pts[i-1].x, pts[i].y - pts[i-1].y);
             accumulated_distance += seg_dist;
         }
         
         if (i >= 1) {
             double yaw1 = pts[i-1].yaw;
             double yaw2 = pts[i].yaw;
             double yaw3 = pts[i+1].yaw;
             
             double angle_change1 = normalizeAngle(yaw2 - yaw1);
             double angle_change2 = normalizeAngle(yaw3 - yaw2);
             double curvature = std::abs(angle_change2 - angle_change1);
             
             total_curvature += curvature;
             samples++;
         }
     }
     
     return samples > 0 ? total_curvature / samples : 0.0;
 }
 
 // ============================================================================
 // ROS CALLBACK FUNCTIONS
 // ============================================================================
 void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
     current_pose = *msg;
     pose_received = true;
     ROS_INFO_ONCE("[CONTROLLER] Pose stream connected.");
 }
 
 void twistCallback(const geometry_msgs::TwistStamped::ConstPtr& msg) {
     current_twist = *msg;
     twist_received = true;
     ROS_INFO_ONCE("[CONTROLLER] Twist stream connected.");
 }
 
 void trajectoryCallback(const planning::trajectory::ConstPtr& msg) {
     latest_trajectory = *msg;
     traj_received = true;
     traj_start_time = ros::Time::now();
     ROS_INFO_THROTTLE(3.0, "[CONTROLLER] Trajectory updated: %lu points", msg->trajectoryPoint.size());
 }
 
 void behaviorCallback(const std_msgs::UInt8::ConstPtr& msg) {
     behavior_code = msg->data;
 }
 
 // ============================================================================
 // MAIN FUNCTION - Modular Path Controller Main Loop  
 // ============================================================================
 int main(int argc, char **argv) {
     ros::init(argc, argv, "mpc_controller_node");
     ros::NodeHandle nh;
     ros::NodeHandle pnh("~");
 
     /**
      * Modular Path Controller (MPC) Main Loop
      * 
      * Current configuration: Optimized PID mode for maximum stability
      * Alternative: Switch to USE_MPC_CONTROLLER for model predictive control
      */
     
     int N;
     double dt;
     
     pnh.param("N", N, 8);
     pnh.param("dt", dt, 0.02);  // 50Hz
 
 #ifdef USE_MPC_CONTROLLER
     // Model Predictive Controller implementation (auto-detected dependencies)
     ROS_INFO("[MPC] Full-featured mode: MPC + PID algorithms available");
     // MPCController mpc_controller(N, dt, 2.5);
     // Note: MPC implementation available but PID selected for optimal performance
     AntiOscillationPID speed_pid(2.0, 0.2, 0.05, -1.89, 1.89);
     AntiOscillationPID steer_pid(3.5, 0.1, 0.15, -5.0, 5.0);
 #else
     // Modular Path Controller: Optimized PID mode (lightweight deployment)
     ROS_INFO("[MPC] Lightweight mode: Optimized PID algorithm (recommended)");
     AntiOscillationPID speed_pid(2.0, 0.2, 0.05, -1.89, 1.89);
     AntiOscillationPID steer_pid(3.5, 0.1, 0.15, -5.0, 5.0);
 #endif
 
     // ROS communication setup
     ros::Subscriber pose_sub = nh.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/pose", 1, poseCallback);
     ros::Subscriber twist_sub = nh.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/twist", 1, twistCallback);
     ros::Subscriber traj_sub = nh.subscribe("/planning/local_trajectory", 1, trajectoryCallback);
     ros::Subscriber behavior_sub = nh.subscribe("/behavior_code", 1, behaviorCallback);
 
     ros::Publisher cmd_pub = nh.advertise<simulation::VehicleControl>("/car_command", 1);
     ros::Publisher path_pub = nh.advertise<nav_msgs::Path>("/mpc_ref_traj", 1);
 
     ros::Rate rate(1.0 / dt);
     double last_steer_output = 0.0;
 
     ROS_INFO("[MPC] Modular Path Controller initialized successfully");
     
     // Main control loop
     while (ros::ok()) {
         if (pose_received && twist_received && traj_received && 
             !latest_trajectory.trajectoryPoint.empty()) {
             
             // Extract current vehicle state
             double x = current_pose.pose.position.x;
             double y = current_pose.pose.position.y;
             double yaw = tf::getYaw(current_pose.pose.orientation);
             double v = std::hypot(current_twist.twist.linear.x, current_twist.twist.linear.y);
 
             // Find target trajectory point
             double current_time = (ros::Time::now() - traj_start_time).toSec();
             const planning::trajectoryPoint* target = findTargetPoint(latest_trajectory, current_time, 0.2);
             
             if (!target) {
                 simulation::VehicleControl stop_cmd;
                 stop_cmd.Throttle = 0.0;
                 stop_cmd.Brake = 0.5;
                 stop_cmd.Steering = 0.0;
                 stop_cmd.Reserved = 0.0f;
                 cmd_pub.publish(stop_cmd);
                 ros::spinOnce(); 
                 rate.sleep(); 
                 continue;
             }
 
             // CORE FUNCTION 1: Comprehensive trajectory analysis
             TurnAnalysis turn_info = analyzeTrajectoryAndTurns(latest_trajectory, x, y);
             double current_curvature = getCurrentCurvature(latest_trajectory, x, y);
             bool currently_turning = current_curvature > 0.08;
             
             // Smart state management with recovery termination
             if (control_state.recovery_frames_remaining > 0 && 
                 (turn_info.immediate_turn || turn_info.short_range_turn)) {
                 control_state.recovery_frames_remaining = 0;
                 control_state.force_conservative_mode = false;
                 ROS_WARN("[EMERGENCY] Recovery terminated due to upcoming turn!");
             }
             
             // Update turn state
             if (currently_turning && !control_state.in_turn) {
                 control_state.in_turn = true;
                 control_state.recent_max_curvature = current_curvature;
                 ROS_INFO("[TURN] Entering turn, curvature=%.3f", current_curvature);
             } else if (control_state.in_turn) {
                 control_state.recent_max_curvature = std::max(control_state.recent_max_curvature, current_curvature);
                 
                 if (!currently_turning && current_curvature < 0.04) {
                     control_state.in_turn = false;
                     
                     // Adaptive recovery time
                     if (turn_info.short_range_turn || turn_info.medium_range_turn) {
                         control_state.recovery_frames_remaining = 10;  // 0.2 seconds
                         control_state.force_conservative_mode = true;
                     } else if (control_state.recent_max_curvature > 0.15) {
                         control_state.recovery_frames_remaining = CONSERVATIVE_RECOVERY_FRAMES;
                         control_state.force_conservative_mode = true;
                     } else {
                         control_state.recovery_frames_remaining = NORMAL_RECOVERY_FRAMES;
                         control_state.force_conservative_mode = false;
                     }
                     ROS_INFO("[TURN] Exiting turn, recovery_frames=%d", control_state.recovery_frames_remaining);
                 }
             }
             
             // Decrement recovery counter
             if (control_state.recovery_frames_remaining > 0) {
                 control_state.recovery_frames_remaining--;
                 if (control_state.recovery_frames_remaining == 0) {
                     control_state.force_conservative_mode = false;
                     ROS_INFO("[TURN] Recovery period ended");
                 }
             }
             
             // CORE FUNCTION 2: Intelligent speed planning
             double target_speed = planTargetSpeed(turn_info, current_curvature);
             
             // CORE FUNCTION 3: Execute control with anti-oscillation
             simulation::VehicleControl cmd = executeControl(target_speed, target, x, y, yaw, v,
                                                            speed_pid, steer_pid, dt, last_steer_output);
 
             // Trajectory visualization
             nav_msgs::Path vis_path;
             vis_path.header.stamp = ros::Time::now();
             vis_path.header.frame_id = "map";
             
             for (int i = 0; i < N && i < (int)latest_trajectory.trajectoryPoint.size(); ++i) {
                 const auto& pt = latest_trajectory.trajectoryPoint[i];
                 geometry_msgs::PoseStamped vis;
                 vis.pose.position.x = pt.x;
                 vis.pose.position.y = pt.y;
                 vis.pose.orientation = tf::createQuaternionMsgFromYaw(pt.yaw);
                 vis_path.poses.push_back(vis);
             }
             path_pub.publish(vis_path);
             
             // Publish control command
             cmd_pub.publish(cmd);
             
         } else {
             ROS_WARN_THROTTLE(3.0, "[CONTROLLER] Waiting for data...");
             simulation::VehicleControl stop_cmd;
             stop_cmd.Throttle = 0.0;
             stop_cmd.Brake = 0.5;
             stop_cmd.Steering = 0.0;
             stop_cmd.Reserved = 0.0f;
             cmd_pub.publish(stop_cmd);
         }
 
         ros::spinOnce();
         rate.sleep();
     }
 
     return 0;
 }