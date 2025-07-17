#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <std_msgs/UInt8.h>
#include <simulation/VehicleControl.h>
#include <nav_msgs/Path.h>
#include <tf/tf.h>

#include <planning/trajectory.h>         // 新轨迹消息
#include <planning/trajectoryPoint.h>

#include "dummy_controller/mpc_controller.h"

// Global variables
// nav_msgs::Path current_path;
geometry_msgs::PoseStamped current_pose;
planning::trajectory latest_trajectory;

uint8_t behavior_code = 0; //idle

bool pose_received = false;
bool path_received = false;

Eigen::Vector2d last_control(0.0, 0.0); // fallback control
const double alpha = 0.8; // smoothing factor

// Callback function
/*
void pathCallback(const nav_msgs::Path::ConstPtr& msg) {
    current_path = *msg;
    path_received = true;
    ROS_INFO("[MPC] Path received with %lu poses", current_path.poses.size());
}
*/

void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    current_pose = *msg;
    pose_received = true;
    ROS_INFO_ONCE("[MPC] Pose data stream connected.");
}

void behaviorCallback(const std_msgs::UInt8::ConstPtr& msg) {
    behavior_code = msg->data;
    ROS_INFO("[MPC] Behavior Code: %d", behavior_code);
}

void trajectoryCallback(const planning::trajectory::ConstPtr& msg) {
    latest_trajectory = *msg;
    path_received = true;
    ROS_INFO("[MPC] Trajectory received with %lu points", msg->trajectoryPoint.size());
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "mpc_controller_node");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    // === Load MPC Parameters from rosparam ===
    int N;
    double dt;
    std::vector<double> Q_vec, R_vec;
    pnh.param("N", N, 10);
    pnh.param("dt", dt, 0.05);
    pnh.getParam("/mpc/Q", Q_vec);
    pnh.getParam("/mpc/R", R_vec);

    MPCController mpc(N, dt, 2.5);
    mpc.setWeights(Q_vec, R_vec);

    // Subscribe topic
    // ros::Subscriber path_sub = nh.subscribe("/local_replanned_path", 1, pathCallback);
    ros::Subscriber traj_sub = nh.subscribe("/local_replanned_path", 1, trajectoryCallback);
    ros::Subscriber pose_sub = nh.subscribe("/ins/pose", 1, poseCallback);
    ros::Subscriber behavior_sub = nh.subscribe("/behavior_code", 1, behaviorCallback);

    // Publish control commands
    ros::Publisher cmd_pub = nh.advertise<simulation::VehicleControl>("/command_vel", 1);
    ros::Publisher path_pub = nh.advertise<nav_msgs::Path>("/mpc_ref_traj", 1);

    // Add this line to create your controller
    // MPCController mpc;
    ros::Rate rate(20); // Control f: 20Hz

    //bool test_mode = true; //////////////////////////////////////////////////////////////////////// TEST CODE(if test ended, = false)

    while (ros::ok())
    {
        simulation::VehicleControl cmd;
        
/*
        //////////////////////////=======TEST CODE=======///////

        if (test_mode) {
            Eigen::VectorXd x0(4);
            x0 << 0.0, 0.0, 1.0, 0.0;

            std::vector<Eigen::VectorXd> ref_traj;
            int N = 10;
            for (int i = 0; i < N; ++i) {
                Eigen::VectorXd ref(4);
                ref << 0.5 * i, 0.0, 1.0, 0.0;
                //ref(0) = i * 0.5;
                //ref(1) = 0.0;
                //ref(2) = 1.0;
                //ref(3) = 0.0; 
                //ref_traj.push_back(ref);
            }
            
          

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

*/

        
        // if (pose_received && path_received && current_path.poses.size() > 5) {
        if (pose_received && path_received && latest_trajectory.trajectoryPoint.size() >= N) {
            // === Construct current state vector x0 ===
            double x = current_pose.pose.position.x;
            double y = current_pose.pose.position.y;
            double yaw = tf::getYaw(current_pose.pose.orientation);
            double v = 1.0;  // Placeholder speed

            Eigen::VectorXd x0(4);
            x0 << x, y, v, yaw;

            // === Find closest path point ===
            int closest_idx = 0;
            double min_dist = 1e9;
            // for (int i = 0; i < current_path.poses.size(); ++i) {
                // double dx = x - current_path.poses[i].pose.position.x;
                // double dy = y - current_path.poses[i].pose.position.y;
                // double dist = std::sqrt(dx * dx + dy * dy);
            for (int i = 0; i < latest_trajectory.trajectoryPoint.size(); ++i) {
                double dx = x - latest_trajectory.trajectoryPoint[i].x;
                double dy = y - latest_trajectory.trajectoryPoint[i].y;
                double dist = std::sqrt(dx*dx + dy*dy);
                if (dist < min_dist) {
                    min_dist = dist;
                    closest_idx = i;
                }
            }

            // === Build reference trajectory ===
            std::vector<Eigen::VectorXd> ref_traj;
            nav_msgs::Path ref_path;
            ref_path.header.stamp = ros::Time::now();
            ref_path.header.frame_id = "map";
            // int N = mpc.getPredictionHorizon();

            /*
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

                geometry_msgs::PoseStamped vis;
                vis.pose.position.x = rx;
                vis.pose.position.y = ry;
                vis.pose.orientation = tf::createQuaternionMsgFromYaw(ryaw);
                ref_path.poses.push_back(vis);
            }

            */

            for (int i = 0; i < N; ++i) {
                int idx = std::min(closest_idx + i, (int)latest_trajectory.trajectoryPoint.size() - 1);
                const auto& pt = latest_trajectory.trajectoryPoint[idx];

                Eigen::VectorXd ref(4);
                ref << pt.x, pt.y, pt.velocity, pt.yaw;
                ref_traj.push_back(ref);

                geometry_msgs::PoseStamped vis;
                vis.pose.position.x = pt.x;
                vis.pose.position.y = pt.y;
                vis.pose.orientation = tf::createQuaternionMsgFromYaw(pt.yaw);
                ref_path.poses.push_back(vis);
            }
            // === Solve MPC ===
            Eigen::Vector2d control = mpc.solve(x0, ref_traj);
            if (control.isZero(0)) {
                ROS_WARN("[MPC] Invalid control output, using previous");
                control = last_control;
            }
            control = alpha * last_control + (1 - alpha) * control;
            last_control = control;

            double steer = control(0);
            double accel = control(1);

            cmd.Steering = steer;
            cmd.Throttle = std::max(0.0, accel);
            cmd.Brake = std::max(0.0, -accel);

            path_pub.publish(ref_path);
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

        

        cmd_pub.publish(cmd);
        ros::spinOnce();
        rate.sleep();
    }

    return 0;
}
