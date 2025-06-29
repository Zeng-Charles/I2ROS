#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/OccupancyGrid.h>
#include <geometry_msgs/PoseStamped.h>
#include <vector>

class PathPlanner{
    ros::NodeHandle nh_;
    ros::Subscriber map_sub_, pose_sub_, goal_sub_;
    ros::Publisher path_pub_;
    nav_msgs::OccupancyGrid current_map_;
    geometry_msgs::PoseStamped current_pose_;
    bool map_received_ = false;
    bool pose_receiver_ = false;

    public:

    PathPlanner(){
        map_sub_ = nh_.subscribe("/map", 1, &PathPlanner::mapCallback, this);
        pose_sub_ = nh_.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/pose",1 ,PathPlanner::poseCallback, this);
        goal_sub_ = nh_.subscribe("/goal", 1, PathPlanner::goalCallback, this);
        path_pub_ = nh_.advertise<nav_msgs::Path>("/planned_path", 1 );

    };

    private:

    void mapCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg){
        current_map_ = *msg;
        map_received_ = true;
    };

    void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg){
        current_pose_ = *msg;
        pose_receiver_  = true;
    };
    
    void goalCallback(const geometry_msgs::PoseStamped::ConstPtr& msg){};

    void ;

};
