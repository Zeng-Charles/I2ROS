#include <ros/ros.h>
#include <simulation/VehicleControl.h>
#include <planning/trajectory.h> 
#include <planning/trajectoryPoint.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <tf/transform_datatypes.h>
#include <algorithm>
#include <cmath>

struct PID {
  double kp, ki, kd;
  double integral, prev_error;
  double min_out, max_out;
  double max_integral;  // 防止积分饱和
  
  PID(double kp_, double ki_, double kd_, double min_o, double max_o, double max_int = 5.0)
      : kp(kp_), ki(ki_), kd(kd_), integral(0.0), prev_error(0.0),
        min_out(min_o), max_out(max_o), max_integral(max_int) {}

  double compute(double error, double dt) {
    // 积分项防饱和
    integral += error * dt;
    integral = std::clamp(integral, -max_integral, max_integral);
    
    double deriv = (dt > 0) ? (error - prev_error) / dt : 0.0;
    double out = kp * error + ki * integral + kd * deriv;
    prev_error = error;
    return std::clamp(out, min_out, max_out);
  }
  
  void reset() {
    integral = 0.0;
    prev_error = 0.0;
  }
};

class TrajectoryPIDNode {
public:
  TrajectoryPIDNode() : nh_("~"),
                        speed_pid_(nh_.param("kp_speed", 1.5),
                                    nh_.param("ki_speed", 0.2),
                                    nh_.param("kd_speed", 0.05),
                                    -1.0, 1.0),
                        steer_pid_(nh_.param("kp_steer", 2.0),
                                    nh_.param("ki_steer", 0.1),
                                    nh_.param("kd_steer", 0.1),
                                    -1.0, 1.0),
                        traj_received_(false),
                        loop_dt_(nh_.param("loop_dt", 0.02)),
                        lookahead_time_(nh_.param("lookahead_time", 0.1)) {
    
    cmd_pub_  = nh_.advertise<simulation::VehicleControl>("/car_command", 1);
    traj_sub_ = nh_.subscribe("/local_trajectory", 1, &TrajectoryPIDNode::trajCallback, this);
    twist_sub_ = nh_.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/twist", 1, &TrajectoryPIDNode::twistCallback, this);
    pose_sub_ = nh_.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/pose", 1, &TrajectoryPIDNode::poseCallback, this);
    
    current_x_ = current_y_ = current_speed_ = current_yaw_ = 0.0;
    data_ready_ = false;
    
    ROS_INFO("Simplified TrajectoryPIDNode initialized - focusing on precise trajectory following");
  }

  void spin() {
    ros::Rate r(1.0 / loop_dt_);
    while (ros::ok()) {
      if (traj_received_ && data_ready_) {
        computeAndPublish();
      }
      ros::spinOnce();
      r.sleep();
    }
  }

private:
    ros::NodeHandle nh_;
    ros::Publisher  cmd_pub_;
    ros::Subscriber traj_sub_;
    ros::Subscriber twist_sub_;
    ros::Subscriber pose_sub_;

    planning::trajectory trajectory_;
    bool traj_received_;
    bool data_ready_;
    ros::Time traj_start_time_;

    PID speed_pid_;
    PID steer_pid_;

    double current_speed_{0.0};
    double current_yaw_{0.0};
    double current_x_{0.0};
    double current_y_{0.0};
    double loop_dt_;
    double lookahead_time_;

    // ============== Callbacks ==============
    void trajCallback(const planning::trajectory::ConstPtr& msg) {
        if (msg->trajectoryPoint.empty()) {
            ROS_WARN("Received empty trajectory");
            return;
        }
        trajectory_ = *msg;
        traj_received_ = true;
        traj_start_time_ = ros::Time::now();
        
        // 新轨迹时重置PID
        speed_pid_.reset();
        steer_pid_.reset();
    }

    void twistCallback(const geometry_msgs::TwistStamped::ConstPtr& msg) {
        current_speed_ = std::hypot(msg->twist.linear.x, msg->twist.linear.y);
        data_ready_ = true;
    }

    void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
        current_x_ = msg->pose.position.x;
        current_y_ = msg->pose.position.y;
        
        tf::Quaternion q(msg->pose.orientation.x,
                        msg->pose.orientation.y,
                        msg->pose.orientation.z,
                        msg->pose.orientation.w);
        double roll, pitch, yaw;
        tf::Matrix3x3(q).getRPY(roll, pitch, yaw);
        current_yaw_ = yaw;
        data_ready_ = true;
    }

    // ============== 改进的轨迹点选择 ==============
    const planning::trajectoryPoint* findTargetPoint(double current_time) {
        const auto& pts = trajectory_.trajectoryPoint;
        if (pts.empty()) return nullptr;
        
        // 使用插值找到精确的目标点
        double target_time = current_time + lookahead_time_;
        
        // 处理边界情况
        if (target_time <= pts[0].relative_time) {
            return &pts[0];
        }
        if (target_time >= pts.back().relative_time) {
            return &pts.back();
        }
        
        // 找到时间区间并插值
        for (size_t i = 0; i < pts.size() - 1; ++i) {
            if (pts[i].relative_time <= target_time && target_time <= pts[i+1].relative_time) {
                // 线性插值权重
                double dt = pts[i+1].relative_time - pts[i].relative_time;
                if (dt < 1e-6) return &pts[i];  // 避免除零
                
                double alpha = (target_time - pts[i].relative_time) / dt;
                
                // 为了简化，这里返回较近的点
                // 如果需要精确插值，可以创建临时插值点
                return (alpha < 0.5) ? &pts[i] : &pts[i+1];
            }
        }
        
        return &pts[0];
    }

    // ============== 位置误差控制 ==============
    double computeSteeringWithCrossTrackError(const planning::trajectoryPoint* target) {
        if (!target) return 0.0;
        
        // 1. 航向角误差 - 修正符号
        double yaw_error = current_yaw_ - target->yaw;  // 注意：改为 current - target
        while (yaw_error >  M_PI) yaw_error -= 2 * M_PI;
        while (yaw_error < -M_PI) yaw_error += 2 * M_PI;
        
        // 2. 横向位置误差 (Cross Track Error)
        double dx = target->x - current_x_;
        double dy = target->y - current_y_;
        
        // 计算车辆到轨迹点的横向距离
        // 使用当前车辆的航向角作为参考系
        double cos_current_yaw = std::cos(current_yaw_);
        double sin_current_yaw = std::sin(current_yaw_);
        double cross_track_error = dx * sin_current_yaw - dy * cos_current_yaw;
        
        // 组合控制：航向角误差 + 横向误差修正
        double lateral_gain = 0.5;  // 降低横向增益
        double combined_error = yaw_error + lateral_gain * cross_track_error;
        
        return steer_pid_.compute(combined_error, loop_dt_);
    }

    // ============== Control Core ==============
    void computeAndPublish() {
        double t = (ros::Time::now() - traj_start_time_).toSec();
        
        const planning::trajectoryPoint* target = findTargetPoint(t);
        if (!target) {
            ROS_WARN("No valid target point found");
            publishStopCommand();
            return;
        }

        // ---------- 纵向控制：简单直接的速度跟踪 ----------
        double speed_error = target->velocity - current_speed_;
        double throttle_cmd = speed_pid_.compute(speed_error, loop_dt_);
        
        double throttle = 0.0, brake = 0.0;
        if (throttle_cmd >= 0.0) {
            throttle = throttle_cmd;
        } else {
            brake = -throttle_cmd;
        }

        // ---------- 横向控制：精确的轨迹跟踪 ----------
        double steer = computeSteeringWithCrossTrackError(target);

        // ---------- 发布控制指令 ----------
        simulation::VehicleControl cmd;
        cmd.Throttle = std::clamp(throttle, 0.0, 1.0);
        cmd.Brake    = std::clamp(brake, 0.0, 1.0);
        cmd.Steering = std::clamp(steer, -1.0, 1.0);
        cmd.Reserved = 0.0f;
        cmd_pub_.publish(cmd);
        
        // 简化的调试信息
        static int debug_counter = 0;
        if (++debug_counter % 25 == 0) {  // 0.5秒打印一次
            double position_error = std::hypot(target->x - current_x_, target->y - current_y_);
            double yaw_error = current_yaw_ - target->yaw;
            while (yaw_error >  M_PI) yaw_error -= 2 * M_PI;
            while (yaw_error < -M_PI) yaw_error += 2 * M_PI;
            
            ROS_INFO("Following: pos_err=%.3f, speed_err=%.2f, yaw_err=%.3f° | Cmd: T=%.2f, B=%.2f, S=%.2f",
                     position_error, speed_error, yaw_error*180/M_PI, throttle, brake, steer);
        }
    }
    
    void publishStopCommand() {
        simulation::VehicleControl cmd;
        cmd.Throttle = 0.0;
        cmd.Brake    = 0.3;
        cmd.Steering = 0.0;
        cmd.Reserved = 0.0f;
        cmd_pub_.publish(cmd);
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "trajectory_pid_controller_node");
    TrajectoryPIDNode node;
    node.spin();
    return 0;
}