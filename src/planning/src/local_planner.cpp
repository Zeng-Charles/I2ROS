#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/OccupancyGrid.h>
#include <geometry_msgs/PoseStamped.h>
#include <vector>
#include <tf/tf.h>
#include <std_msgs/UInt8.h>

#include <planning/trajectory.h>
#include <planning/trajectoryPoint.h>

#include <planning/hybrid_astar.h>
class LocalPlanner {
    ros::NodeHandle nh_;
    ros::Subscriber pose_sub_, path_sub_, behavior_sub_, costmap_sub_, twist_sub_;;
    ros::Publisher trajectory_pub_, path_pub_;

    geometry_msgs::PoseStamped current_pose_;
    geometry_msgs::PoseStamped short_term_goal_, nearest_;
    nav_msgs::Path global_path_;
    std_msgs::UInt8 behavior_code_;

    planning::trajectory local_trajectory_;
    nav_msgs::OccupancyGrid local_costmap_;

    HybridAStar hybrid_astar_{0.5, 0.5, 2.5, 1.5, 0.5, 0.2, 1.0}; // step, steer, size, weights;

    bool path_get_{false}, pose_get_{false}, behavior_get_{true};

    int nearest_idx_{0}, short_term_goal_idx_{0};
    double current_speed_{0.0};

public:
    LocalPlanner(){
        pose_sub_ = nh_.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/pose", 1, &LocalPlanner::poseCallback, this);
        path_sub_ = nh_.subscribe("/global_path", 1, &LocalPlanner::pathCallback, this);
        behavior_sub_ = nh_.subscribe("/behavior_command", 1, &LocalPlanner::behaviorCallback, this);
        costmap_sub_ = nh_.subscribe("/projected_map", 1, &LocalPlanner::costmapCallback, this);
        twist_sub_ = nh_.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/twist", 1, &LocalPlanner::twistCallback, this);

        trajectory_pub_ = nh_.advertise<planning::trajectory>("/local_trajectory", 1);
        path_pub_ = nh_.advertise<nav_msgs::Path>("/local_path", 1);

        behavior_code_.data = 0;
    };

    void spin(){
        ros::Rate rate(20);
        while (ros::ok())
        {
            ros::spinOnce();

            if(pose_get_ && path_get_ && behavior_get_){
                selectShortTermGoal();
                trajectoryPlanner();
                publishLocalPathFromTrajectory();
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

    void costmapCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg){
        local_costmap_ = *msg;
    }

    void twistCallback(const geometry_msgs::TwistStamped::ConstPtr& msg) {
        current_speed_ = std::hypot(msg->twist.linear.x, msg->twist.linear.y);
    }

    void selectShortTermGoal(){
        double yaw = tf::getYaw(current_pose_.pose.orientation);
        nearest_idx_ = 0;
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
                nearest_idx_ = i;
            }
        }

        //select short-term goal
        double look_ahead = 20; //set local distance 5m
        double dist = 0.0;
        short_term_goal_idx_ = 0;

        for (size_t i = nearest_idx_; i < global_path_.poses.size() -1; ++i){
            double dx = global_path_.poses[i+1].pose.position.x - global_path_.poses[i].pose.position.x;
            double dy = global_path_.poses[i+1].pose.position.y - global_path_.poses[i].pose.position.y;
            double ds = std::sqrt(dx * dx + dy * dy);

            dist += ds;
            if(dist >= look_ahead){
                short_term_goal_idx_ = i+1;
                break;
            }
        }

        short_term_goal_idx_ = std::min(short_term_goal_idx_, static_cast<int>(global_path_.poses.size()));
        short_term_goal_ = global_path_.poses[short_term_goal_idx_];
        nearest_ = global_path_.poses[nearest_idx_];
    };

    void trajectoryPlanner(){
        switch(behavior_code_.data){
            case 0: //IDLE
                generate_trajectory_IDLE();
                break;
            case 1: //STOP
                generate_trajectory_STOP();
                break;
            case 2: //SLOW DOWN

                break;
            case 3: //EMERGENCY BRAKE

                break;
        }
    }

    void generate_trajectory_IDLE(){
        const double desired_velocity = 5.0;
        // nav_msgs::Path astar_path = hybrid_astar_.plan(current_pose_, short_term_goal_, local_costmap_);
        // astar_path.header.frame_id = "world";

        local_trajectory_.header.stamp = ros::Time::now();
        local_trajectory_.header.frame_id = "world";
        local_trajectory_.trajectoryPoint.clear();

        double dist = 0.0;
        double rel_time = 0.0;
        planning::trajectoryPoint last_point;
        bool first = true;

        for(int i = nearest_idx_; i <= short_term_goal_idx_; ++i){
            planning::trajectoryPoint traj_point;

            const auto& p = global_path_.poses[i].pose;
            traj_point.x = p.position.x;
            traj_point.y = p.position.y;
            traj_point.z = p.position.z;

            if (i < global_path_.poses.size() - 1){
                const auto& next = global_path_.poses[i + 1].pose;
                traj_point.yaw = std::atan2(next.position.y - p.position.y, next.position.x - p.position.x);
            }

            else{
                traj_point.yaw = tf::getYaw(p.orientation);
            }

            traj_point.velocity = desired_velocity;
            traj_point.acceleration = 0.0;

            if (first) {
                traj_point.relative_time = 0.0;
                first = false;
            } else {
                double ds = std::hypot(traj_point.x - last_point.x, traj_point.y - last_point.y);
                dist += ds;
                traj_point.relative_time = dist / desired_velocity;
            }

            last_point = traj_point;
            local_trajectory_.trajectoryPoint.push_back(traj_point);
        }

        trajectory_pub_.publish(local_trajectory_);
        // path_pub_.publish(astar_path);
    }

    void generate_trajectory_STOP() {
        const double stop_distance = 5.0;   // 在5米内停止
        const double max_velocity = std::min(0.1, current_speed_);    // 初始速度

        if (global_path_.poses.empty()) {
            ROS_WARN("Global path is empty, cannot generate STOP trajectory.");
            return;
        }

        local_trajectory_.header.stamp = ros::Time::now();
        local_trajectory_.header.frame_id = "world";
        local_trajectory_.trajectoryPoint.clear();

        planning::trajectoryPoint last_point;
        double accumulated_dist = 0.0;
        bool first = true;

        for (int i = nearest_idx_; i < static_cast<int>(global_path_.poses.size()) - 1; ++i) {
            const auto& pose = global_path_.poses[i].pose;
            const auto& next_pose = global_path_.poses[i + 1].pose;

            planning::trajectoryPoint traj_point;
            traj_point.x = pose.position.x;
            traj_point.y = pose.position.y;
            traj_point.z = pose.position.z;
            traj_point.yaw = std::atan2(next_pose.position.y - pose.position.y,
                                        next_pose.position.x - pose.position.x);

            double segment_dist = std::hypot(next_pose.position.x - pose.position.x,
                                            next_pose.position.y - pose.position.y);

            accumulated_dist += segment_dist;

            // 若已超出停止距离，终止
            if (accumulated_dist > stop_distance) {
                break;
            }

            // 根据已行驶距离计算速度：线性减速
            double ratio = std::max(0.0, 1.0 - accumulated_dist / stop_distance);
            traj_point.velocity = ratio * max_velocity;
            traj_point.acceleration = 0.0;

            if (first) {
                traj_point.relative_time = 0.0;
                first = false;
            } else {
                double ds = std::hypot(traj_point.x - last_point.x, traj_point.y - last_point.y);
                traj_point.relative_time = local_trajectory_.trajectoryPoint.back().relative_time + ds / max_velocity;
            }

            last_point = traj_point;
            local_trajectory_.trajectoryPoint.push_back(traj_point);
        }

        if (local_trajectory_.trajectoryPoint.empty()) {
            ROS_WARN("STOP trajectory is empty.");
            return;
        }

        trajectory_pub_.publish(local_trajectory_);
    }


    void publishLocalPathFromTrajectory() {
    nav_msgs::Path local_path;
    local_path.header = local_trajectory_.header;

        for (const auto& point : local_trajectory_.trajectoryPoint) {
            geometry_msgs::PoseStamped pose;
            pose.header = local_path.header;
            pose.pose.position.x = point.x;
            pose.pose.position.y = point.y;
            pose.pose.position.z = point.z;

            tf::Quaternion q;
            q.setRPY(0, 0, point.yaw);
            tf::quaternionTFToMsg(q, pose.pose.orientation);

            local_path.poses.push_back(pose);
        }

    path_pub_.publish(local_path);
    }

};



int main(int argc, char** argv){
    ros::init(argc, argv, "local_planner");
    LocalPlanner planner;
    planner.spin();

    return 0;
}
