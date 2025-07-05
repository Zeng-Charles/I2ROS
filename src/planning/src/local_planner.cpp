#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <vector>
#include <tf/tf.h>
#include <std_msgs/UInt8.h>

class LocalPlanner {
    ros::NodeHandle nh_;
    ros::Subscriber pose_sub_, path_sub_, behavior_sub_;
    ros::Publisher trajectory_pub_;

    geometry_msgs::PoseStamped current_pose_;
    geometry_msgs::PoseStamped short_term_goal_;
    nav_msgs::Path global_path_;
    std_msgs::UInt8 behavior_code_;

    bool path_get_{false}, pose_get_{false}, behavior_get_{false};

public:
    LocalPlanner(){
        pose_sub_ = nh_.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/pose", 1, &LocalPlanner::poseCallback, this);
        path_sub_ = nh_.subscribe("/global_path", 1, &LocalPlanner::pathCallback, this);
        behavior_sub_ = nh_.subscribe("/behavior_command", 1, &LocalPlanner::behaviorCallback, this);

        trajectory_pub_ = nh_.advertise<nav_msgs::Path>("/local_trajectory", 1);
    };

    void spin(){
        ros::Rate rate(20);
        while (ros::ok())
        {
            ros::spinOnce();

            if(pose_get_ && path_get_ && behavior_get_){
                selectShortTermGoal();
                trajectoryPlanner();
            }
            
            rate.sleep();
        }
    }

private:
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

    void selectShortTermGoal(){
        double yaw = tf::getYaw(current_pose_.pose.orientation);
        int nearest_idx = 0;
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
                nearest_idx = i;
            }
        }

        //select short-term goal
        double look_ahead = 5; //set local distance 5m
        double dist = 0.0;
        int short_term_goal_idx = 0;

        for (size_t i = nearest_idx; i < global_path_.poses.size() -1; ++i){
            double dx = global_path_.poses[i+1].pose.position.x - global_path_.poses[i].pose.position.x;
            double dy = global_path_.poses[i+1].pose.position.y - global_path_.poses[i].pose.position.y;
            double ds = std::sqrt(dx * dx + dy * dy);

            dist += ds;
            if(dist >= look_ahead){
                short_term_goal_idx = i+1;
                break;
            }
        }

        short_term_goal_idx = std::min(short_term_goal_idx, static_cast<int>(global_path_.poses.size()));
        short_term_goal_ = global_path_.poses[short_term_goal_idx];
    };

    void trajectoryPlanner(){
        switch(behavior_code_.data){
            case 0: //IDLE
            

            case 1: //STOP


            case 2: //SLOW DOWN


            case 3: //EMERGENCY BRAKE

        }
    }
};

int main(int argc, char** argv){
    ros::init(argc, argv, "local_planner");
    LocalPlanner planner;
    planner.spin();

    return 0;
}
