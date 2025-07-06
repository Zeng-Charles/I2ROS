#include <ros/ros.h>
#include <octomap/octomap.h>
#include <octomap_msgs/Octomap.h>
#include <tf/transform_listener.h>
#include <sensor_msgs/PointCloud2.h>
#include <octomap_ros/conversions.h>
#include <octomap_msgs/conversions.h>

class OctomapBuilder {
public:
    OctomapBuilder(double resolution) : tree(resolution) {
        octomap_publisher_ = nh_.advertise<octomap_msgs::Octomap>("/Perception/octomap/octomap_binary", 1, true);

        point_subscriber_ = nh_.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/points", 1, &OctomapBuilder::pointCallback, this);
        tree.setProbHit(0.7);
        tree.setProbMiss(0.4);
        tree.setClampingThresMin(0.12);
        tree.setClampingThresMax(0.97);
    }

    void pointCallback(const sensor_msgs::PointCloud2ConstPtr& pose_msg){
        octomap::Pointcloud octo_cloud;
        octomap::point3d sensor_origin;

        tf::StampedTransform transform;

        //send the map information, which received by camera, to world frame, to draw the map
        try {
            tf_listener_.waitForTransform("world", "OurCar/Sensors/DepthCamera", pose_msg->header.stamp, ros::Duration(0.5));
            tf_listener_.lookupTransform("world", "OurCar/Sensors/DepthCamera", pose_msg->header.stamp, transform);
            sensor_origin = octomap::point3d(
                transform.getOrigin().x(),
                transform.getOrigin().y(),
                transform.getOrigin().z()
            );
        } catch(tf::TransformException& ex) {
            ROS_WARN("Transform to world unavailable: %s", ex.what());
            return;
        }

        octomap::pointCloud2ToOctomap(*pose_msg, octo_cloud);
        tree.insertPointCloud(octo_cloud, sensor_origin); //any point of octo_cloud, let's set it as P, connect P and origin
                                                          //the vocel betwwen P and origin will be set to free, while P will be set to occupied

        octomap_msgs::Octomap map_msg;
        map_msg.header.frame_id = "world";
        map_msg.header.stamp = pose_msg -> header.stamp;
        if(octomap_msgs::fullMapToMsg(tree, map_msg)) {
            octomap_publisher_.publish(map_msg);
        }
    }

private:
    ros::NodeHandle nh_;
    ros::Publisher octomap_publisher_;
    ros::Subscriber point_subscriber_;
    tf::TransformListener tf_listener_;
    octomap::OcTree tree;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "octomap_node");
    double resolution = 0.1;
    OctomapBuilder builder(resolution);
    ros::spin();
    return 0;
}