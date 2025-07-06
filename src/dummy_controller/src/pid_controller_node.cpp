#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <nav_msgs/Path.h>
#include <simulation/VehicleControl.h>
#include <tf/tf.h>
#include <cmath>

geometry_msgs::PoseStamped current_pose;
geometry_msgs::TwistStamped current_twist;
nav_msgs::Path current_path;
bool has_pose = false;
bool has_path = false;
bool has_twist = false; // need make sure

void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    current_pose = *msg;
    has_pose = true;
}

void twistCallback(const geometry_msgs::TwistStamped::ConstPtr& msg) {
    current_twist = *msg;
    has_twist = true;
}

void pathCallback(const nav_msgs::Path::ConstPtr& msg) {
    current_path = *msg;
    has_path = true;
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "pid_controller_node");
    ros::NodeHandle nh;

    ros::Subscriber pose_sub = nh.subscribe("/ins/pose", 1, poseCallback);
    ros::Subscriber twist_sub = nh.subscribe("/ins/twist", 1, twistCallback);  // Vehicle velocity from INS
    ros::Subscriber path_sub = nh.subscribe("/local_replanned_path", 1, pathCallback);
    ros::Publisher control_pub = nh.advertise<simulation::VehicleControl>("/command_vel", 1);

    ros::Rate rate(20);  // Control f: 20Hz

    // PID controller parameters (lateral + longitudinal)
    const double Kp_y = 1.5;   // Lateral error gain
    const double Kp_psi = 1.0; // Heading error gain
    const double Kp_v = 0.8;   // Speed error gain

    const double target_speed = 2.0;  // Desired forward speed (m/s)

    while (ros::ok()) {
        if (has_pose && has_path && has_twist && !current_path.poses.empty()) {
            geometry_msgs::PoseStamped target = current_path.poses[0];

            double dx = target.pose.position.x - current_pose.pose.position.x;
            double dy = target.pose.position.y - current_pose.pose.position.y;
            double target_yaw = atan2(dy, dx);

            tf::Quaternion q(
                current_pose.pose.orientation.x,
                current_pose.pose.orientation.y,
                current_pose.pose.orientation.z,
                current_pose.pose.orientation.w
            );
            tf::Matrix3x3 m(q);
            double roll, pitch, yaw;
            m.getRPY(roll, pitch, yaw);

            double e_psi = target_yaw - yaw;
            while (e_psi > M_PI) e_psi -= 2 * M_PI;
            while (e_psi < -M_PI) e_psi += 2 * M_PI;

            double e_y = -dx * sin(yaw) + dy * cos(yaw);

            double v_meas = current_twist.twist.linear.x;
            double v_error = target_speed - v_meas;

            // PID control outputs
            double steering_cmd = Kp_y * e_y + Kp_psi * e_psi;
            steering_cmd = std::max(-1.0, std::min(1.0, steering_cmd));

            double throttle_cmd = std::max(0.0, std::min(1.0, Kp_v * v_error));
            double brake_cmd = std::max(0.0, std::min(1.0, -Kp_v * v_error));

            simulation::VehicleControl cmd;
            cmd.Steering = steering_cmd;
            cmd.Throttle = throttle_cmd;
            cmd.Brake = brake_cmd;
            cmd.Reserved = 0.0;

            control_pub.publish(cmd);
        }

        ros::spinOnce();
        rate.sleep();
    }

    return 0;
}

/*
  Reminders and Assumptions:

  - This node subscribes to:
      /ins/pose    (geometry_msgs/PoseStamped)
      /ins/twist   (geometry_msgs/TwistStamped) ← must be published with valid linear.x speed
      /local_replanned_path (nav_msgs/Path) ← should contain at least one target pose

  - Output is published to:
      /command_vel (simulation/VehicleControl)

  - Assumes the first point in path is the current tracking target
  - Assumes simple P-only controller, no integral or derivative term
  - Uses constant desired speed: 2.0 m/s

  If /ins/twist is unavailable, you must modify the code to use fixed velocity or estimate it

  /ins/twist is a topic that provides real-time vehicle velocity and angular velocity.
  The expected message type is: geometry_msgs/TwistStamped

  Message structure:
  -------------------------------------
  std_msgs/Header header
  geometry_msgs/Twist twist

  twist includes:
    geometry_msgs/Vector3 linear   → linear velocity (m/s)
    geometry_msgs/Vector3 angular  → angular velocity (rad/s)

  Example usage in code:
    double v_meas = current_twist.twist.linear.x;  // forward speed in m/s

  Typical echo output:
  -------------------------------------
  header:
    frame_id: "base_link"
  twist:
    linear:
      x: 1.84
      y: 0.0
      z: 0.0
    angular:
      x: 0.0
      y: 0.0
      z: 0.05

  INS publishes /ins/twist?

  if /ins/twist is NOT available:
  - Option 1: Replace velocity with a fixed default value:
      double v_meas = 2.0;
  - Option 2: Use velocity field from planned trajectory, if available.
  - Option 3: Estimate velocity from pose difference over time.

  You can check if /ins/twist exists with:
      rostopic list | grep twist
      rostopic info /ins/twist
*/



