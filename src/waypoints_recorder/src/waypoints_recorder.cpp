#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <vector>
#include <termios.h>
#include <unistd.h>

class WaypointRecorder {
    ros::NodeHandle nh_;
    ros::Subscriber pose_sub_;
    geometry_msgs::PoseStamped current_pose_;
    std::vector<geometry_msgs::PoseStamped> waypoints_;
    std::string output_path_;

public:
    WaypointRecorder() {
        pose_sub_ = nh_.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/pose", 1, &WaypointRecorder::poseCallback, this);
        nh_.param<std::string>("output_path", output_path_, "waypoints.yaml");
    }

    void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
        current_pose_ = *msg;
    }

    void spin() {
        ROS_INFO("Press SPACE to record a waypoint, CTRL+C to exit.");
        setRawMode(true);

        while (ros::ok()) {
            ros::spinOnce();
            if (kbhit()) {
                char c = getchar();
                if (c == ' ') {
                    waypoints_.push_back(current_pose_);
                    ROS_INFO("Waypoint recorded: x=%.2f, y=%.2f", current_pose_.pose.position.x, current_pose_.pose.position.y);
                }
            }
        }

        setRawMode(false);
        saveWaypoints();
    }

private:
    void saveWaypoints() {
        YAML::Emitter out;
        out << YAML::BeginSeq;
        for (const auto& pose : waypoints_) {
            out << YAML::BeginMap;
            out << YAML::Key << "header" << YAML::Value << YAML::BeginMap;
            out << YAML::Key << "frame_id" << YAML::Value << pose.header.frame_id;
            out << YAML::Key << "stamp" << YAML::Value << pose.header.stamp.toSec();
            out << YAML::EndMap;

            out << YAML::Key << "pose" << YAML::Value << YAML::BeginMap;
            out << YAML::Key << "position" << YAML::Value << YAML::Flow 
                << YAML::BeginSeq << pose.pose.position.x << pose.pose.position.y << pose.pose.position.z << YAML::EndSeq;
            out << YAML::Key << "orientation" << YAML::Value << YAML::Flow 
                << YAML::BeginSeq << pose.pose.orientation.x << pose.pose.orientation.y 
                << pose.pose.orientation.z << pose.pose.orientation.w << YAML::EndSeq;
            out << YAML::EndMap;

            out << YAML::EndMap;
        }
        out << YAML::EndSeq;

        std::ofstream fout(output_path_);
        fout << out.c_str();
        fout.close();
        ROS_INFO("Waypoints saved to %s", output_path_.c_str());
    }

    void setRawMode(bool enable) {
        static struct termios oldt, newt;
        if (enable) {
            tcgetattr(STDIN_FILENO, &oldt);
            newt = oldt;
            newt.c_lflag &= ~(ICANON | ECHO);
            tcsetattr(STDIN_FILENO, TCSANOW, &newt);
        } else {
            tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
        }
    }

    bool kbhit() {
        struct timeval tv = {0L, 0L};
        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(0, &fds);
        return select(1, &fds, NULL, NULL, &tv);
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "waypoint_recorder");
    WaypointRecorder recorder;
    recorder.spin();
    return 0;
}
