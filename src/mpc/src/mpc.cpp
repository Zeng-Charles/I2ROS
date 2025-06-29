#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>
#include <std_msgs/Float64.h>
#include <simulation/VehicleControl.h>


class MPC{
    
    ros::NodeHandle nh_;
    ros::Subscriber pose_sub_;
    ros::Subscriber path_sub_;
    ros::Publisher commond_pub_;

    geometry_msgs::PoseStamped current_pose_;
    nav_msgs::Path path_;

    double L_ = 2.63; // wheelbase
    int N_ = 10;     // prediction horizon
    double dt_ = 0.1;

public:
    MPC(){
    pose_sub_ = nh_.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/pose",1 ,MPC::poseCallback, this);
    path_sub_ = nh_.subscribe("/path", 1, MPC::pathCallback, this);
    
    commond_pub_ = nh_.advertise<simulation::VehicleControl>("car_command", 1);

    }

private:
    void poseCallback(const geometry_msgs::PoseStamped::ConstPtr & msg){
        current_pose_ = * msg;
    }

    void pathCallback(const nav_msgs::Path::ConstPtr & msg){
        path_= * msg;
    }

}