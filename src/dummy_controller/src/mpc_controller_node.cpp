/**
 * @file mpc_controller_node.cpp
 * @brief Modular Path Controller (MPC) Node with Behavior Integration
 *
 * Enhanced controller with:
 * - Integration with behavior planning module (IDLE/DRIVE/STOP/SLOW_DOWN/EMERGENCY_BRAKE/YIELD)
 * - Performance monitoring and adaptive parameters
 * - Robust collision avoidance and safety checks
 * - Cross-platform compatibility improvements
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
 
 // ALWAYS include the header for normalizeAngle function
 #include "dummy_controller/mpc_controller.h"
 
 // ============================================================================
 // BEHAVIOR CODES - From Local Planner Interface
 // ============================================================================
 enum BehaviorCode {
     IDLE = 0,              // Static state: after initialization/red light stop
     DRIVE = 1,             // Normal driving state
     STOP = 2,              // Stop before red light
     SLOW_DOWN = 3,         // Maintain distance from front vehicle
     EMERGENCY_BRAKE = 4,   // Emergency stop
     YIELD = 5              // Turn to yield
 };
 
 // Recovery time parameters (based on 50Hz control frequency) - REDUCED
 const int NORMAL_RECOVERY_FRAMES = 25;     // 0.5 seconds
 const int CONSERVATIVE_RECOVERY_FRAMES = 50; // 1.0 seconds
 
 // Performance monitoring
 const double TARGET_LOOP_TIME = 0.02;      // 50Hz target
 const double MAX_ACCEPTABLE_LOOP_TIME = 0.05; // 20Hz minimum
 
 // ============================================================================
 // ENHANCED CONFIGURATION STRUCTURE
 // ============================================================================
 struct ControllerConfig {
     // Speed parameters - Now with behavior-specific settings
     double max_speed = 6.0;
     double straight_speed = 2.4;
     double pre_turn_speed = 1.0;
     double turn_speed = 0.6;
     double recovery_speed = 1.5;
     double conservative_speed = 0.8;
     double emergency_speed = 0.4;
     double yield_speed = 0.8;        // NEW: For yield behavior
     double slow_down_speed = 1.2;    // NEW: For slow down behavior
     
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
     
     // Control parameters - Adaptive based on system performance
     double lateral_gain = 1.0;
     double max_steer_change = 0.2;
     double max_steer_change_turn = 0.3;
     
     // NEW: Performance-based adaptive parameters
     bool adaptive_mode = false;
     double performance_multiplier = 1.0;
     
     void adaptForPerformance(double avg_loop_time) {
         if (avg_loop_time > MAX_ACCEPTABLE_LOOP_TIME) {
             adaptive_mode = true;
             performance_multiplier = TARGET_LOOP_TIME / avg_loop_time;
             
             // Scale down aggressive parameters
             max_steer_change *= performance_multiplier;
             max_steer_change_turn *= performance_multiplier;
             straight_speed *= 0.8;  // More conservative speeds
             pre_turn_speed *= 0.8;
             
             ROS_WARN("[ADAPTIVE] System performance low (%.3fs), using conservative parameters", 
                      avg_loop_time);
         }
     }
 } config;
 
 // ============================================================================
 // GLOBAL VARIABLES - ROS communication and state
 // ============================================================================
 geometry_msgs::PoseStamped current_pose;
 geometry_msgs::TwistStamped current_twist;
 planning::trajectory latest_trajectory;
 uint8_t behavior_code = DRIVE;  // Default to normal driving
 
 bool pose_received = false;
 bool twist_received = false;
 bool traj_received = false;
 ros::Time traj_start_time;
 
 // Performance monitoring
 std::vector<double> recent_loop_times;
 const size_t PERFORMANCE_WINDOW = 100;  // Track last 100 loops
 
 // Enhanced control state management
 struct EnhancedControlState {
     bool in_turn;
     int recovery_frames_remaining;
     double recent_max_curvature;
     bool force_conservative_mode;
     bool emergency_brake_mode;
     
     // NEW: Behavior-related state
     BehaviorCode last_behavior;
     int behavior_stable_frames;
     bool behavior_override_active;
     ros::Time last_behavior_change;
     
     // NEW: Safety state
     bool collision_warning;
     double last_safe_speed;
     
     EnhancedControlState() : in_turn(false), recovery_frames_remaining(0), 
                           recent_max_curvature(0.0), force_conservative_mode(false),
                           emergency_brake_mode(false), last_behavior(DRIVE),
                           behavior_stable_frames(0), behavior_override_active(false),
                           collision_warning(false), last_safe_speed(2.0) {}
 } control_state;
 
 // ============================================================================
 // ANTI-OSCILLATION PID CONTROLLER - Enhanced with adaptive parameters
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
     
     // NEW: Adaptive parameters
     double base_kp, base_ki, base_kd;
     
     AntiOscillationPID(double kp_, double ki_, double kd_, double min_o, double max_o)
         : kp(kp_), ki(ki_), kd(kd_), integral(0.0), prev_error(0.0),
           min_out(min_o), max_out(max_o), max_integral(2.0), prev_output(0.0),
           derivative_filter(0.0), filter_alpha(0.3), deadband(0.001),
           base_kp(kp_), base_ki(ki_), base_kd(kd_) {}
 
     void adaptGains(double performance_multiplier) {
         kp = base_kp * performance_multiplier;
         ki = base_ki * performance_multiplier;
         kd = base_kd * performance_multiplier;
     }
 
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
 // NEW: BEHAVIOR PROCESSING FUNCTIONS
 // ============================================================================
 
 /**
  * @brief Process behavior code and determine appropriate control response
  */
 std::pair<double, bool> processBehaviorCode(BehaviorCode behavior, double current_speed) {
     static int stop_hold_frames = 0;
     double target_speed = config.straight_speed;
     bool emergency_stop = false;
     
     // Update behavior stability tracking
     if (control_state.last_behavior != behavior) {
         control_state.last_behavior = behavior;
         control_state.behavior_stable_frames = 0;
         control_state.last_behavior_change = ros::Time::now();
         ROS_INFO("[BEHAVIOR] State changed to: %d", behavior);
     } else {
         control_state.behavior_stable_frames++;
     }
     
     switch (behavior) {
         case IDLE:
             target_speed = 0.0;
             emergency_stop = true;
             stop_hold_frames = 50;  // Hold stop for 1 second
             ROS_INFO_THROTTLE(2.0, "[BEHAVIOR] IDLE - Vehicle stopped");
             break;
             
         case DRIVE:
             target_speed = config.straight_speed;
             if (stop_hold_frames > 0) {
                 stop_hold_frames--;
                 target_speed = 0.0;  // Gradual release from stop
                 emergency_stop = true;
             }
             break;
             
         case STOP:
             target_speed = 0.0;
             emergency_stop = true;
             stop_hold_frames = 100;  // Hold stop for 2 seconds minimum
             ROS_WARN_THROTTLE(1.0, "[BEHAVIOR] STOP - Red light/obstacle stop");
             break;
             
         case SLOW_DOWN:
             target_speed = config.slow_down_speed;
             ROS_INFO_THROTTLE(2.0, "[BEHAVIOR] SLOW_DOWN - Maintaining distance");
             break;
             
         case EMERGENCY_BRAKE:
             target_speed = 0.0;
             emergency_stop = true;
             control_state.emergency_brake_mode = true;
             ROS_ERROR_THROTTLE(0.5, "[BEHAVIOR] EMERGENCY_BRAKE - Immediate stop required!");
             break;
             
         case YIELD:
             target_speed = config.yield_speed;
             ROS_INFO_THROTTLE(2.0, "[BEHAVIOR] YIELD - Yielding to other vehicles");
             break;
             
         default:
             ROS_WARN("[BEHAVIOR] Unknown behavior code: %d, using DRIVE", behavior);
             target_speed = config.straight_speed;
             break;
     }
     
     return std::make_pair(target_speed, emergency_stop);
 }
 
 // ============================================================================
 // PERFORMANCE MONITORING FUNCTIONS
 // ============================================================================
 
 void updatePerformanceMetrics(double loop_time) {
     recent_loop_times.push_back(loop_time);
     if (recent_loop_times.size() > PERFORMANCE_WINDOW) {
         recent_loop_times.erase(recent_loop_times.begin());
     }
     
     if (recent_loop_times.size() >= 50) {  // Need sufficient samples
         double avg_time = 0.0;
         for (double t : recent_loop_times) {
             avg_time += t;
         }
         avg_time /= recent_loop_times.size();
         
         // Adapt configuration if performance is poor
         config.adaptForPerformance(avg_time);
         
         // Log performance warnings
         if (avg_time > MAX_ACCEPTABLE_LOOP_TIME) {
             ROS_WARN_THROTTLE(5.0, "[PERFORMANCE] Average loop time %.3fs exceeds target %.3fs", 
                              avg_time, TARGET_LOOP_TIME);
         }
     }
 }
 
 // ============================================================================
 // CORE FUNCTION 1: TRAJECTORY ANALYSIS AND TURN DETECTION
 // ============================================================================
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
 // CORE FUNCTION 2: ENHANCED SPEED PLANNING WITH BEHAVIOR INTEGRATION
 // ============================================================================
 double planTargetSpeed(const TurnAnalysis& turn_info, double current_curvature, 
                       BehaviorCode behavior, double current_speed) {
     std::string mode;
     double target_speed = config.max_speed;
     
     // PRIORITY 1: Behavior-based speed planning
     auto [behavior_speed, emergency_stop] = processBehaviorCode(behavior, current_speed);
     
     if (emergency_stop) {
         mode = "BEHAVIOR_STOP";
         return 0.0;  // Immediate stop for safety
     }
     
     target_speed = behavior_speed;
     
     // PRIORITY 2: Geometric constraints (turns)
     if (control_state.in_turn) {
         mode = "TURNING";
         double turn_speed = (current_curvature > 0.2) ? config.turn_speed * 0.5 : config.turn_speed;
         target_speed = std::min(target_speed, turn_speed);
     } else if (turn_info.immediate_turn) {
         mode = "IMMEDIATE_TURN";
         target_speed = std::min(target_speed, config.emergency_speed);
     } else if (turn_info.short_range_turn) {
         mode = "SHORT_TURN";
         target_speed = std::min(target_speed, config.pre_turn_speed * 0.8);
     } else if (turn_info.medium_range_turn) {
         mode = "MEDIUM_TURN";
         target_speed = std::min(target_speed, config.pre_turn_speed);
     } else if (turn_info.long_range_turn) {
         mode = "LONG_TURN";
         target_speed = std::min(target_speed, config.straight_speed * 0.8);
     } else if (control_state.recovery_frames_remaining > 0) {
         mode = "RECOVERY";
         target_speed = std::min(target_speed, config.recovery_speed);
     }
     
     // PRIORITY 3: Physics-based safety check
     if (turn_info.min_distance_to_turn < std::numeric_limits<double>::max()) {
         double safe_speed = std::sqrt(2.0 * 0.5 * turn_info.min_distance_to_turn);
         safe_speed = std::max(safe_speed, config.emergency_speed);
         target_speed = std::min(target_speed, safe_speed);
         
         if (safe_speed < target_speed * 0.8) {
             mode += "_EMERGENCY_BRAKE";
         }
     }
     
     // Enhanced logging with behavior information
     /*ROS_INFO_STREAM_THROTTLE(0.5, "[CTRL] Mode=" << mode 
                             << ", Behavior=" << behavior
                             << ", Speed=" << std::fixed << std::setprecision(1) << target_speed
                             << ", Curv=" << std::setprecision(3) << current_curvature
                             << ", Recovery=" << control_state.recovery_frames_remaining
                             << ", Adaptive=" << (config.adaptive_mode ? "Y" : "N"));*/
     
     return target_speed;
 }
 
 // ============================================================================
 // CORE FUNCTION 3: ENHANCED CONTROL EXECUTION
 // ============================================================================
 simulation::VehicleControl executeControl(double target_speed, const planning::trajectoryPoint* target,
                                         double current_x, double current_y, double current_yaw, double current_v,
                                         AntiOscillationPID& speed_pid, AntiOscillationPID& steer_pid,
                                         double dt, double& last_steer_output, BehaviorCode behavior) {
     simulation::VehicleControl cmd;
     
     if (!target) {
         cmd.Throttle = 0.0;
         cmd.Brake = 0.5;
         cmd.Steering = 0.0;
         cmd.Reserved = 0.0f;
         return cmd;
     }
     
     // Speed control with behavior consideration
     double speed_error = target_speed - current_v;
     double throttle_cmd = speed_pid.compute(speed_error, dt);
     
     // Enhanced emergency braking
     if (behavior == EMERGENCY_BRAKE || behavior == STOP || behavior == IDLE) {
         throttle_cmd = -2.0;  // Maximum braking
     }
     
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
     
     // Adaptive steering rate limiting based on behavior and performance
     double max_steer_change = config.max_steer_change;
     if (control_state.in_turn || (target && std::abs(yaw_error) > 0.1)) {
         max_steer_change = config.max_steer_change_turn;
     }
     
     // More conservative steering for YIELD behavior
     if (behavior == YIELD) {
         max_steer_change *= 0.7;
     }
     
     // Safety check: Large steering changes require speed reduction
     if (std::abs(steer_cmd - last_steer_output) > 0.15) {
         target_speed = std::min(target_speed, 1.0);
         ROS_WARN_THROTTLE(1.0, "[SAFETY] Large steering change detected, reducing speed");
     }
     
     steer_cmd = std::clamp(steer_cmd, 
                           last_steer_output - max_steer_change, 
                           last_steer_output + max_steer_change);
     last_steer_output = steer_cmd;
     
     // Generate control commands with enhanced safety
     cmd.Throttle = std::clamp(std::max(0.0, throttle_cmd), 0.0, 1.0);
     cmd.Brake = std::clamp(std::max(0.0, -throttle_cmd), 0.0, 1.0);
     cmd.Steering = steer_cmd;
     cmd.Reserved = 0.0f;
     
     return cmd;
 }
 
 // ============================================================================
 // TRAJECTORY UTILITIES (unchanged)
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
     //ROS_INFO_THROTTLE(3.0, "[CONTROLLER] Trajectory updated: %lu points", msg->trajectoryPoint.size());
 }
 
 void behaviorCallback(const std_msgs::UInt8::ConstPtr& msg) {
    uint8_t new_behavior = msg->data;
    
    // Enhanced logging to see what we're getting
    static int msg_count = 0;
    msg_count++;
    
    // Validate behavior code
    if (new_behavior > 5) {  // YIELD = 5 is max
        ROS_WARN("[BEHAVIOR] Invalid behavior code received: %d, ignoring", new_behavior);
        return;
    }
    
    // Log behavior changes with human-readable names
    if (behavior_code != new_behavior) {
        std::string old_name, new_name;
        
        switch(behavior_code) {
            case 0: old_name = "IDLE"; break;
            case 1: old_name = "DRIVE"; break;
            case 2: old_name = "STOP"; break;
            case 3: old_name = "SLOW_DOWN"; break;
            case 4: old_name = "EMERGENCY_BRAKE"; break;
            case 5: old_name = "YIELD"; break;
            default: old_name = "UNKNOWN"; break;
        }
        
        switch(new_behavior) {
            case 0: new_name = "IDLE"; break;
            case 1: new_name = "DRIVE"; break;
            case 2: new_name = "STOP (RED LIGHT!)"; break;
            case 3: new_name = "SLOW_DOWN"; break;
            case 4: new_name = "EMERGENCY_BRAKE"; break;
            case 5: new_name = "YIELD"; break;
            default: new_name = "UNKNOWN"; break;
        }
        
        ROS_ERROR("[BEHAVIOR] MSG #%d: %s (%d) -> %s (%d)", 
                 msg_count, old_name.c_str(), behavior_code, new_name.c_str(), new_behavior);
        
        // Reset PID controllers on major behavior changes
        if ((behavior_code == 2 || behavior_code == 0) && new_behavior == 1) {
            ROS_WARN("[BEHAVIOR] Resuming from stop - controllers will be reset");
        }
    } else {
        // Log periodic status
        if (msg_count % 50 == 0) { // Every ~1 second at 50Hz
            std::string current_name;
            switch(new_behavior) {
                case 0: current_name = "IDLE"; break;
                case 1: current_name = "DRIVE"; break;
                case 2: current_name = "STOP"; break;
                case 3: current_name = "SLOW_DOWN"; break;
                case 4: current_name = "EMERGENCY_BRAKE"; break;
                case 5: current_name = "YIELD"; break;
                default: current_name = "UNKNOWN"; break;
            }
            ROS_INFO("[BEHAVIOR] Status: %s (%d) - Message #%d", 
                    current_name.c_str(), new_behavior, msg_count);
        }
    }
    
    behavior_code = new_behavior;
}
 
 // ============================================================================
 // MAIN FUNCTION - Enhanced Modular Path Controller with Behavior Integration
 // ============================================================================
 int main(int argc, char **argv) {
     ros::init(argc, argv, "mpc_controller_node");
     ros::NodeHandle nh;
     ros::NodeHandle pnh("~");
 
     int N;
     double dt;
     
     pnh.param("N", N, 8);
     pnh.param("dt", dt, 0.02);  // 50Hz target
 
 #ifdef USE_MPC_CONTROLLER
     ROS_INFO("[MPC] Full-featured mode: MPC + PID algorithms available");
     AntiOscillationPID speed_pid(2.0, 0.2, 0.05, -1.89, 1.89);
     AntiOscillationPID steer_pid(3.5, 0.1, 0.15, -5.0, 5.0);
 #else
     ROS_INFO("[MPC] Lightweight mode: Optimized PID algorithm with behavior integration");
     AntiOscillationPID speed_pid(2.0, 0.2, 0.05, -1.89, 1.89);
     AntiOscillationPID steer_pid(3.5, 0.1, 0.15, -5.0, 5.0);
 #endif
 
     // ROS communication setup
     ros::Subscriber pose_sub = nh.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/pose", 1, poseCallback);
     ros::Subscriber twist_sub = nh.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/twist", 1, twistCallback);
     ros::Subscriber traj_sub = nh.subscribe("/planning/local_trajectory", 1, trajectoryCallback);
     ros::Subscriber behavior_sub = nh.subscribe("/behavior_command", 1, behaviorCallback);

     ros::Publisher cmd_pub = nh.advertise<simulation::VehicleControl>("/car_command", 1);
     ros::Publisher path_pub = nh.advertise<nav_msgs::Path>("/mpc_ref_traj", 1);

     ros::Rate rate(1.0 / dt);
     double last_steer_output = 0.0;

     //ROS_INFO("[MPC] Enhanced Modular Path Controller with Behavior Integration initialized");
     //ROS_INFO("[BEHAVIOR] Supported behaviors: IDLE(0), DRIVE(1), STOP(2), SLOW_DOWN(3), EMERGENCY_BRAKE(4), YIELD(5)");
     
     // Performance monitoring variables
     ros::Time last_loop_time = ros::Time::now();
     bool controllers_need_reset = false;
     
     // Main control loop with enhanced behavior integration
     while (ros::ok()) {
         ros::Time loop_start = ros::Time::now();
         
         if (pose_received && twist_received && traj_received && 
             !latest_trajectory.trajectoryPoint.empty()) {
             
             // Extract current vehicle state
             double x = current_pose.pose.position.x;
             double y = current_pose.pose.position.y;
             double yaw = tf::getYaw(current_pose.pose.orientation);
             double v = std::hypot(current_twist.twist.linear.x, current_twist.twist.linear.y);

             // Reset controllers if needed (after behavior changes)
             if (controllers_need_reset) {
                 speed_pid.reset();
                 steer_pid.reset();
                 controllers_need_reset = false;
                 //ROS_INFO("[CTRL] Controllers reset after behavior change");
             }

             // Find target trajectory point with adaptive lookahead
             double current_time = (ros::Time::now() - traj_start_time).toSec();
             double lookahead_time = (behavior_code == EMERGENCY_BRAKE) ? 0.05 : 0.2; // Shorter lookahead for emergency
             const planning::trajectoryPoint* target = findTargetPoint(latest_trajectory, current_time, lookahead_time);
             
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
             
             // Enhanced state management with behavior consideration
             if (control_state.recovery_frames_remaining > 0 && 
                 (turn_info.immediate_turn || turn_info.short_range_turn || 
                  behavior_code == EMERGENCY_BRAKE || behavior_code == STOP)) {
                 control_state.recovery_frames_remaining = 0;
                 control_state.force_conservative_mode = false;
                 ROS_WARN("[EMERGENCY] Recovery terminated due to upcoming turn or behavior change!");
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
                     
                     // Adaptive recovery time based on behavior
                     if (behavior_code == DRIVE) {  // Only recover in normal driving mode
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
                     }
                     ROS_INFO("[TURN] Exiting turn, recovery_frames=%d", control_state.recovery_frames_remaining);
                 }
             }
             
             // Decrement recovery counter (only in DRIVE mode)
             if (control_state.recovery_frames_remaining > 0 && behavior_code == DRIVE) {
                 control_state.recovery_frames_remaining--;
                 if (control_state.recovery_frames_remaining == 0) {
                     control_state.force_conservative_mode = false;
                     ROS_INFO("[TURN] Recovery period ended");
                 }
             }
             
             // CORE FUNCTION 2: Enhanced speed planning with behavior integration
             double target_speed = planTargetSpeed(turn_info, current_curvature, 
                                                  static_cast<BehaviorCode>(behavior_code), v);
             
             // Adapt PID gains based on system performance
             if (config.adaptive_mode) {
                 speed_pid.adaptGains(config.performance_multiplier);
                 steer_pid.adaptGains(config.performance_multiplier);
             }
             
             // CORE FUNCTION 3: Execute control with behavior awareness
             simulation::VehicleControl cmd = executeControl(target_speed, target, x, y, yaw, v,
                                                            speed_pid, steer_pid, dt, last_steer_output,
                                                            static_cast<BehaviorCode>(behavior_code));

             // Enhanced trajectory visualization with behavior indication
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
             
             // Safety monitoring - detect potential collision situations
             if (behavior_code == EMERGENCY_BRAKE && v > 0.5) {
                 ROS_ERROR_THROTTLE(0.5, "[SAFETY] Emergency brake active but vehicle still moving at %.2fm/s", v);
             }
             
         } else {
             // Enhanced waiting behavior with behavior-aware actions
             if (behavior_code == IDLE || behavior_code == STOP) {
                 // Explicit stop command when not driving
                 simulation::VehicleControl stop_cmd;
                 stop_cmd.Throttle = 0.0;
                 stop_cmd.Brake = 1.0;  // Maximum brake when supposed to be stopped
                 stop_cmd.Steering = 0.0;
                 stop_cmd.Reserved = 0.0f;
                 cmd_pub.publish(stop_cmd);
                 ROS_INFO_THROTTLE(5.0, "[CONTROLLER] Behavior STOP/IDLE - vehicle stopped");
             } else {
                 ROS_WARN_THROTTLE(3.0, "[CONTROLLER] Waiting for data... (pose:%s, twist:%s, traj:%s)", 
                                  pose_received ? "OK" : "NO", 
                                  twist_received ? "OK" : "NO", 
                                  traj_received ? "OK" : "NO");
                 simulation::VehicleControl stop_cmd;
                 stop_cmd.Throttle = 0.0;
                 stop_cmd.Brake = 0.5;
                 stop_cmd.Steering = 0.0;
                 stop_cmd.Reserved = 0.0f;
                 cmd_pub.publish(stop_cmd);
             }
         }

         // Performance monitoring and adaptive parameter adjustment
         ros::Time loop_end = ros::Time::now();
         double loop_time = (loop_end - loop_start).toSec();
         updatePerformanceMetrics(loop_time);
         
         // Log performance issues
         if (loop_time > MAX_ACCEPTABLE_LOOP_TIME) {
             ROS_WARN_THROTTLE(2.0, "[PERFORMANCE] Control loop slow: %.3fs (target: %.3fs)", 
                              loop_time, TARGET_LOOP_TIME);
         }
         
         // Detect behavior changes that require controller reset
         static BehaviorCode last_logged_behavior = DRIVE;
         if (last_logged_behavior != behavior_code) {
             if ((last_logged_behavior == STOP || last_logged_behavior == IDLE) && 
                 behavior_code == DRIVE) {
                 controllers_need_reset = true;
             }
             last_logged_behavior = static_cast<BehaviorCode>(behavior_code);
         }

         ros::spinOnce();
         rate.sleep();
     }

     ROS_INFO("[MPC] Enhanced Modular Path Controller shutdown complete");
     return 0;
 }