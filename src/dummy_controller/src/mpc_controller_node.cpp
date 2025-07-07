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
uint8_t behavior_code = 0; // 默认 idle

// Callback function
void pathCallback(const nav_msgs::Path::ConstPtr& msg) {
    current_path = *msg;
    ROS_INFO("[MPC] Path received with %lu poses", current_path.poses.size());
}

void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    current_pose = *msg;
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



    ros::Rate rate(20); // Control f: 20Hz

    while (ros::ok())
    {
        simulation::VehicleControl cmd;


        // Temporary control logic: Default to braking and holding position
        if (behavior_code == 3) {  // emergency brake
            cmd.Throttle = 0.0;
            cmd.Brake = 1.0;
            cmd.Steering = 0.0;
        } else {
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
