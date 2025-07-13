#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>
#include <std_msgs/UInt8.h>
#include <simulation/VehicleControl.h>
#include "dummy_controller/mpc_controller.h"
#include <tf/tf.h>


// Global variables
nav_msgs::Path current_path;
geometry_msgs::PoseStamped current_pose;
uint8_t behavior_code = 0; //idle

bool pose_received = false;
bool path_received = false;

// Callback function
void pathCallback(const nav_msgs::Path::ConstPtr& msg) {
    current_path = *msg;
    path_received = true;
    ROS_INFO("[MPC] Path received with %lu poses", current_path.poses.size());
}

void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    current_pose = *msg;
    pose_received = true;
    ROS_INFO_ONCE("[MPC] Pose data stream connected.");
}

void behaviorCallback(const std_msgs::UInt8::ConstPtr& msg) {
    behavior_code = msg->data;
    ROS_INFO("[MPC] Behavior Code: %d", behavior_code);
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "mpc_controller_node");
    ros::NodeHandle nh;

    // Subscribe topic
    ros::Subscriber path_sub = nh.subscribe("/local_replanned_path", 1, pathCallback);
    ros::Subscriber pose_sub = nh.subscribe("/ins/pose", 1, poseCallback);
    ros::Subscriber behavior_sub = nh.subscribe("/behavior_code", 1, behaviorCallback);

    // Publish control commands
    ros::Publisher cmd_pub = nh.advertise<simulation::VehicleControl>("/command_vel", 1);

    // Add this line to create your controller
    MPCController mpc;
    ros::Rate rate(20); // Control f: 20Hz

    bool test_mode = true; //////////////////////////////////////////////////////////////////////// TEST CODE(if test ended, = false)

    while (ros::ok())
    {
        simulation::VehicleControl cmd;
        
        //////////////////////////=======TEST CODE=======///////

        if (test_mode) {
            Eigen::VectorXd x0(4);
            x0 << 0.0, 0.0, 1.0, 0.0;

            std::vector<Eigen::VectorXd> ref_traj;
            int N = 10;
            for (int i = 0; i < N; ++i) {
                Eigen::VectorXd ref(4);
                ref << 0.5 * i, 0.0, 1.0, 0.0;
                /*ref(0) = i * 0.5;
                ref(1) = 0.0;
                ref(2) = 1.0;
                ref(3) = 0.0; */
                ref_traj.push_back(ref);
            }
            
            /*for (int i = 0; i < mpc.getPredictionHorizon(); ++i) {
                Eigen::VectorXd ref(4);
                ref << i * 0.5, 0.0, 1.0, 0.0;
                ref_traj.push_back(ref);
            }*/

            Eigen::Vector2d control = mpc.solve(x0, ref_traj);
            double steer = control(0);
            double accel = control(1);
            std::cout << "[MPC TEST] steer = " << steer << ", accel = " << accel << std::endl;

            cmd.Steering = steer;
            cmd.Throttle = std::max(0.0, accel);
            cmd.Brake = std::max(0.0, -accel);
            cmd_pub.publish(cmd);

            //test_mode = false;
        } else if (pose_received && path_received && current_path.poses.size() > 5) {
            double x = current_pose.pose.position.x;
            double y = current_pose.pose.position.y;
            double yaw = tf::getYaw(current_pose.pose.orientation);
            double v = 1.0;

            Eigen::VectorXd x0(4);
            x0 << x, y, v, yaw;

            int closest_idx = 0;
            double min_dist = 1e9;
            for (int i = 0; i < current_path.poses.size(); ++i) {
                double dx = x - current_path.poses[i].pose.position.x;
                double dy = y - current_path.poses[i].pose.position.y;
                double dist = std::sqrt(dx * dx + dy * dy);
                if (dist < min_dist) {
                    min_dist = dist;
                    closest_idx = i;
                }
            }

            std::vector<Eigen::VectorXd> ref_traj;
            int N = 10;
            for (int i = 0; i < N; ++i) {
                int idx = std::min(closest_idx + i, (int)current_path.poses.size() - 1);
                const auto& pose = current_path.poses[idx].pose;
                double rx = pose.position.x;
                double ry = pose.position.y;
                double ryaw = tf::getYaw(pose.orientation);
                double rv = 1.0;

                Eigen::VectorXd ref(4);
                ref << rx, ry, rv, ryaw;
                ref_traj.push_back(ref);
            }

            Eigen::Vector2d control = mpc.solve(x0, ref_traj);
            double steer = control(0);
            double accel = control(1);

            cmd.Steering = steer;
            cmd.Throttle = std::max(0.0, accel);
            cmd.Brake = std::max(0.0, -accel);
        } else {
            if (behavior_code == 3) {
                cmd.Throttle = 0.0;
                cmd.Brake = 1.0;
                cmd.Steering = 0.0;
            } else {
                cmd.Throttle = 0.0;
                cmd.Brake = 0.5;
                cmd.Steering = 0.0;
            }
        }

        //////////////////////////=======TEST CODE END=======///////

        /*
        if (pose_received && path_received && current_path.poses.size() > 5) {
            // 1. x0
            double x = current_pose.pose.position.x;
            double y = current_pose.pose.position.y;
            double yaw = tf::getYaw(current_pose.pose.orientation);
            double v = 1.0;  // Placeholder speed

            Eigen::VectorXd x0(4);
            x0 << x, y, v, yaw;

            // 2. ref_traj
            int closest_idx = 0;
            double min_dist = 1e9;
            for (int i = 0; i < current_path.poses.size(); ++i) {
                double dx = x - current_path.poses[i].pose.position.x;
                double dy = y - current_path.poses[i].pose.position.y;
                double dist = std::sqrt(dx * dx + dy * dy);
                if (dist < min_dist) {
                    min_dist = dist;
                    closest_idx = i;
                }
            }

            std::vector<Eigen::VectorXd> ref_traj;
            int N = mpc.getPredictionHorizon();
            for (int i = 0; i < N; ++i) {
                int idx = std::min(closest_idx + i, (int)current_path.poses.size() - 1);
                const auto& pose = current_path.poses[idx].pose;
                double rx = pose.position.x;
                double ry = pose.position.y;
                double ryaw = tf::getYaw(pose.orientation);
                double rv = 1.0;

                Eigen::VectorXd ref(4);
                ref << rx, ry, rv, ryaw;
                ref_traj.push_back(ref);
            }

            auto [steer, accel] = mpc.solve(x0, ref_traj);

            cmd.Steering = steer;
            cmd.Throttle = std::max(0.0, accel);
            cmd.Brake = std::max(0.0, -accel);
        } else {
            // fallback
            if (behavior_code == 3) {
                cmd.Throttle = 0.0;
                cmd.Brake = 1.0;
                cmd.Steering = 0.0;
            } else {
                cmd.Throttle = 0.0;
                cmd.Brake = 0.5;
                cmd.Steering = 0.0;
            }
        }

        */

        //cmd_pub.publish(cmd);
        ros::spinOnce();
        rate.sleep();
    }

    return 0;
}
