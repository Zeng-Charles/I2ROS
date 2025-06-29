#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <vector>
#include <termios.h>
#include <unistd.h>
#include <string>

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

    void spin() {
        ROS_INFO("Press SPACE to record a waypoint, CTRL+C to exit.");
        setRawMode(true);

        while (ros::ok()) {
            ros::spinOnce();
            if (kbhit()) {
                char c = getchar();
                if (c == ' ') {
                    recordCurrentPose();
                }
            }
            usleep(10000);
        }

        setRawMode(false);
        saveToYAML();
    }

private:
    void recordCurrentPose() {
        waypoints_.push_back(current_pose_);

        double yaw = 2 * std::atan2(current_pose_.pose.orientation.z, current_pose_.pose.orientation.w);
        ROS_INFO("Recorded pose: x=%.3f y=%.3f θ=%.2f°",
                 current_pose_.pose.position.x,
                 current_pose_.pose.position.y,
                 yaw * 180.0 / M_PI);
    }

    void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
        current_pose_ = *msg;
    }

    void saveToYAML() {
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

        std::ofstream fout(output_path_);
        fout << out.c_str();

        ROS_INFO("Saved %zu full pose waypoints to %s", waypoints_.size(), output_path_.c_str());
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
        return select(1, &fds, NULL, NULL, &tv) > 0;
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "waypoint_recorder");
    WaypointRecorder waypointrecorder;
    waypointrecorder.spin();
    return 0;
}
