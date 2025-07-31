#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <vector>

class PathLoader {

    ros::NodeHandle nh_; // global
    ros::NodeHandle pnh_; // private "~"

    ros::Publisher path_pub_;
    nav_msgs::Path path_;
    std::string yaml_file_;

public:
    PathLoader() : pnh_("~") {
        pnh_.param<std::string>("yaml_file", yaml_file_, "waypoints.yaml");
        ROS_INFO_STREAM("yaml_file_: " << yaml_file_);

        path_pub_ = nh_.advertise<nav_msgs::Path>("/planning/desired_path", 1, true);

        loadPath();

        ros::Rate rate(1); 
        while (ros::ok()) {
            path_pub_.publish(path_);
            ros::spinOnce();
            rate.sleep();
        }
    }

private:
    void loadPath() {
        YAML::Node config = YAML::LoadFile(yaml_file_);
        if (!config["waypoints"]) {
            ROS_ERROR("No 'waypoints' field in YAML file!");
            return;
        }

        for (size_t i = 0; i < config["waypoints"].size(); ++i) {
            geometry_msgs::PoseStamped pose;
            pose.header.frame_id = "world"; 

            pose.pose.position.x = config["waypoints"][i]["x"].as<double>();
            pose.pose.position.y = config["waypoints"][i]["y"].as<double>();
            pose.pose.position.z = config["waypoints"][i]["z"].as<double>();

            pose.pose.orientation.x = config["waypoints"][i]["qx"].as<double>();
            pose.pose.orientation.y = config["waypoints"][i]["qy"].as<double>();
            pose.pose.orientation.z = config["waypoints"][i]["qz"].as<double>();
            pose.pose.orientation.w = config["waypoints"][i]["qw"].as<double>();

            path_.poses.push_back(pose);
        }

        path_.header.frame_id = "world";
        ROS_INFO("Loaded %zu waypoints.", path_.poses.size());
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "path_loader");
    PathLoader pl;
    return 0;
}
