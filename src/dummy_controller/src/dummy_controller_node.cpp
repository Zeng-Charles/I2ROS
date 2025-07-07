#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>
#include <simulation/VehicleControl.h>
#include <tf/tf.h>
#include <cmath>

// control frequency and parameters
constexpr float loop_interval = 0.05;
double kp = 1.2;
double ki = 0.0;
double kd = 0.2;

double integral = 0.0;
double prev_error = 0.0;

// received path and pose)
nav_msgs::Path current_path;
geometry_msgs::PoseStamped current_pose;

// path callback
void pathCallback(const nav_msgs::Path::ConstPtr& msg) {
    current_path = *msg;
}

// pose callback
void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    current_pose = *msg;
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "dummy_controller_node");
    ros::NodeHandle nh;

    ros::Publisher pub = nh.advertise<simulation::VehicleControl>("car_command", 1);
    ros::Subscriber path_sub = nh.subscribe("/local_replanned_path", 1, pathCallback);
    ros::Subscriber pose_sub = nh.subscribe("/ins/pose", 1, poseCallback);

    ros::Rate loop_rate(1 / loop_interval);

    while (ros::ok())
    {
        simulation::VehicleControl msg;

        if (!current_path.poses.empty()) {
            // Get target point (first point)
            geometry_msgs::PoseStamped target = current_path.poses[0];

            double dx = target.pose.position.x - current_pose.pose.position.x;
            double dy = target.pose.position.y - current_pose.pose.position.y;
            double target_yaw = atan2(dy, dx);

            // Current orientation (yaw from quaternion)
            tf::Quaternion q(
                current_pose.pose.orientation.x,
                current_pose.pose.orientation.y,
                current_pose.pose.orientation.z,
                current_pose.pose.orientation.w
            );
            tf::Matrix3x3 m(q);
            double roll, pitch, yaw;
            m.getRPY(roll, pitch, yaw);

            // Calculate yaw error (normalized to [-\pi, \pi])
            double error = target_yaw - yaw;
            while (error > M_PI) error -= 2 * M_PI;
            while (error < -M_PI) error += 2 * M_PI;

            // PID 
            integral += error * loop_interval;
            double derivative = (error - prev_error) / loop_interval;
            double steering_cmd = kp * error + ki * integral + kd * derivative;
            prev_error = error;

            // steering [-1, 1]
            steering_cmd = std::max(-1.0, std::min(1.0, steering_cmd));

            msg.Throttle = 0.4;    // Fixed throttle
            msg.Steering = steering_cmd;
            msg.Brake = 0.0;
            msg.Reserved = 0.0;

        } else {
            // no path: brake and stop
            msg.Throttle = 0.0;
            msg.Steering = 0.0;
            msg.Brake = 1.0;
            msg.Reserved = 0.0;
        }

        pub.publish(msg);
        ros::spinOnce();
        loop_rate.sleep();
    }

    return 0;
}
