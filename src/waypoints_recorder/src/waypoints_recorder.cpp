#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <vector>
#include <cmath>

class WaypointRecorder {
private:
    ros::NodeHandle nh_;
    ros::Subscriber pose_sub_;

    std::vector<geometry_msgs::PoseStamped> waypoints_;
    geometry_msgs::PoseStamped last_pose_;
    bool has_last_pose_ = false;

    std::string output_file_ = "waypoints.yaml";
    double min_distance_ = 5.0;

public:
    WaypointRecorder() {
        std::string pose_topic = "/Unity_ROS_message_Rx/OurCar/CoM/pose";

        pose_sub_ = nh_.subscribe(pose_topic, 1, &WaypointRecorder::poseCallback, this);

        ROS_INFO_STREAM("Recording from topic: " << pose_topic);
        ROS_INFO_STREAM("Output file: " << output_file_);
        ROS_INFO_STREAM("Min distance between waypoints: " << min_distance_ << " m");
    }

    void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
        if (!has_last_pose_ || distance(last_pose_, *msg) >= min_distance_) {
            waypoints_.push_back(*msg);
            last_pose_ = *msg;
            has_last_pose_ = true;
            ROS_INFO_STREAM("Recorded waypoint #" << waypoints_.size());
        }
    }

    void saveToYaml() {
        YAML::Emitter out;
        out << YAML::BeginMap;
        out << YAML::Key << "waypoints" << YAML::Value << YAML::BeginSeq;

        for (const auto& pose : waypoints_) {
            out << YAML::BeginMap;
            out << YAML::Key << "x" << YAML::Value << pose.pose.position.x;
            out << YAML::Key << "y" << YAML::Value << pose.pose.position.y;
            out << YAML::Key << "z" << YAML::Value << pose.pose.position.z;
            out << YAML::Key << "qx" << YAML::Value << pose.pose.orientation.x;
            out << YAML::Key << "qy" << YAML::Value << pose.pose.orientation.y;
            out << YAML::Key << "qz" << YAML::Value << pose.pose.orientation.z;
            out << YAML::Key << "qw" << YAML::Value << pose.pose.orientation.w;
            out << YAML::EndMap;
        }

        out << YAML::EndSeq;
        out << YAML::EndMap;

        std::ofstream fout(output_file_);
        fout << out.c_str();
        fout.close();

        ROS_INFO_STREAM("Saved " << waypoints_.size() << " waypoints to " << output_file_);
    }

    double distance(const geometry_msgs::PoseStamped& p1, const geometry_msgs::PoseStamped& p2) {
        double dx = p1.pose.position.x - p2.pose.position.x;
        double dy = p1.pose.position.y - p2.pose.position.y;
        double dz = p1.pose.position.z - p2.pose.position.z;
        return std::sqrt(dx*dx + dy*dy + dz*dz);
    }

    void spin() {
        ros::spin();
        saveToYaml();
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "waypoint_recorder");
    WaypointRecorder recorder;
    recorder.spin();
    return 0;
}
