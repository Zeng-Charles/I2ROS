#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/OccupancyGrid.h>
#include <geometry_msgs/PoseStamped.h>
#include <vector>
#include "planning/spline.h"

class PathPlanner{
    ros::NodeHandle nh_;
    ros::Subscriber desired_path_sub_;
    ros::Publisher path_pub_;

    nav_msgs::Path desired_path_;
    nav_msgs::Path smoothed_path_;

    public:

    PathPlanner(){
        desired_path_sub_  = nh_.subscribe("/planning/desired_path",1 , &PathPlanner::pathCallback, this);
        path_pub_ = nh_.advertise<nav_msgs::Path>("/planning/global_path", 1 );

    };

    private:

    void pathCallback(const nav_msgs::Path::ConstPtr& msg){
        desired_path_ = *msg;
        smoothed_path_ = smoothPath(desired_path_);
        path_pub_.publish(smoothed_path_);
        ROS_INFO_ONCE("Smoothed path published with %zu points.", smoothed_path_.poses.size());
    };
    
    nav_msgs::Path smoothPath (const nav_msgs::Path& raw){

        std::vector<double> s;
        std::vector<double> x, y;

        double acc_len = 0.0;
        s.push_back(acc_len);

        for (size_t i = 0; i < raw.poses.size(); ++i) {
            double xi = raw.poses[i].pose.position.x;
            double yi = raw.poses[i].pose.position.y;
            x.push_back(xi);
            y.push_back(yi);
            
            if(i > 0){
                double dx = xi - raw.poses[i-1].pose.position.x;
                double dy = yi - raw.poses[i-1].pose.position.y;
                acc_len += std::sqrt(dx*dx + dy*dy);
                s.push_back(acc_len);
            }
        
        }

        tk::spline sx, sy;
        sx.set_points(s, x);
        sy.set_points(s, y);

        nav_msgs::Path path_out;
        path_out.header = raw.header;

        double step = 0.5; 
        for (double si = s.front(); si <= s.back(); si += step) {
            double xi = sx(si);
            double yi = sy(si);

            geometry_msgs::PoseStamped pose;
            pose.header = raw.header;
            pose.pose.position.x = xi;
            pose.pose.position.y = yi;
            pose.pose.position.z = 0.0;
            pose.pose.orientation.w = 1.0;

            path_out.poses.push_back(pose);
            }

        return path_out;
    }
};

int main(int argc, char** argv){
    ros::init(argc, argv, "path_planner");
    PathPlanner Pathplanner;
    ros::spin();
    return 0;
}
