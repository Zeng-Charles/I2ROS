#pragma once

#include <unordered_map>
#include <ros/ros.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>
#include <opencv2/imgproc/imgproc.hpp>
#include "unity_stream_parser.h"
#include "TCPImageServer.h"

#include <iostream>

class RGBCameraParser : public UnityStreamParser {
public:
  RGBCameraParser() : nh_("~") { };

  virtual bool ParseMessage(const UnityHeader& header, 
                            TCPStreamReader& stream_reader,
                            double time_offset) override {
    auto img = ParseImage(stream_reader);
    PublishImage(header, img, time_offset);
    ParseState(header);
    return true;
  }

  float GetFieldOfView() const {
    return fov_;
  }

  float GetMaxRange() const {
    return clip_plane_;
  }

protected: 

  virtual void PublishImage(const UnityHeader& header, const ImageData& img, double time_offset) {
    if(image_publishers_.find(header.name) == image_publishers_.end()) {
      image_publishers_.insert(std::make_pair(header.name, nh_.advertise<sensor_msgs::Image>(header.name + "/image_raw", 10)));
      info_publishers_.insert(std::make_pair(header.name, nh_.advertise<sensor_msgs::CameraInfo>(header.name + "/camera_info", 10)));
    }

    sensor_msgs::Image img_msg;
    sensor_msgs::CameraInfo info_msg;
    ImageToRos(img, header.name, &img_msg);
    img_msg.header.stamp = ros::Time(header.timestamp + time_offset);
    BuildCameraInfoMessage(img_msg, info_msg);

    image_publishers_[header.name].publish(img_msg);
    info_publishers_[header.name].publish(info_msg);
  }

  virtual void ImageToRos(const ImageData& img, 
                  const std::string& frame, 
                  sensor_msgs::Image* img_msg) const {
    img_msg->width = img.width;
    img_msg->height = img.height;
    img_msg->header.stamp = ros::Time(img.time_sec, img.time_nsec);
    img_msg->header.frame_id = frame;
    img_msg->encoding = "rgb8";
    img_msg->step = img.width * 3;
    img_msg->data = std::vector<uint8_t>(img.data.get(), img.data.get() + img.height * img_msg->step);

    if(monochrome_) {
      cv_bridge::CvImagePtr cv_ptr;
      cv_ptr = cv_bridge::toCvCopy(*img_msg, sensor_msgs::image_encodings::MONO8);
      *img_msg = *cv_ptr->toImageMsg();
    }
  }

  virtual void BuildCameraInfoMessage(sensor_msgs::Image const& img_msg,
                                 sensor_msgs::CameraInfo & info_msg) {

    info_msg.width = img_msg.width;
    info_msg.height = img_msg.height;
    info_msg.distortion_model = "plumb_bob";
    info_msg.header.frame_id = img_msg.header.frame_id;
    info_msg.header.stamp = img_msg.header.stamp;

    double cx = img_msg.width * 0.5;
    double cy = img_msg.height * 0.5;
    double fx = 0.5 * img_msg.height / tan(fov_ * M_PI_2 / 180.0);
    double fy = fx;

    info_msg.K = {fx, 0, cx, 0, fy, cy, 0, 0, 1};
    info_msg.R = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    info_msg.D = {0, 0, 0, 0, 0};
    info_msg.P = {fx, 0, cx, 0, 0, fy, cy, 0, 0, 0, 1};
  }

  ImageData ParseImage(TCPStreamReader& stream_reader) {
    if(!image_server_) {
      image_server_ = std::unique_ptr<TCPImageServer>(new TCPImageServer(&stream_reader, true));
    }
    monochrome_ = stream_reader.ReadInt() == 1;
    fov_ = stream_reader.ReadFloat();
    std::cout << "FOV: " << fov_ << ", Clip Plane: " << clip_plane_ << std::endl;    //print just for test
    clip_plane_ = stream_reader.ReadFloat();
    return image_server_->GetImage();
  }

  void ParseState(const UnityHeader& header){
    ROS_INFO_STREAM("Subscribing to topic: " << header.name << "/pose");
    pose_subscribers_[header.name]= nh_.subscribe("OurCar/CoM/pose", 10, &RGBCameraParser::PoseCallback, this);
    twist_subscribers_[header.name] = nh_.subscribe("OurCar/CoM/twist", 10, &RGBCameraParser::TwistCallback, this);
  }

  virtual void PoseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg){
    ROS_INFO("PoseCallBack called");
    ParseCoordSysRGBLeft(msg);
    ParseCoordSysRGBRight(msg);
  }

  virtual void TwistCallback(const geometry_msgs::TwistStamped::ConstPtr& msg){
    return;  //this function has not been used, if we need the twist info, 
             //come back here and implement it 
  }

  void ParseCoordSysRGBLeft(const geometry_msgs::PoseStamped::ConstPtr& pose_msg){

  geometry_msgs::TransformStamped::Ptr tf(new geometry_msgs::TransformStamped);
  tf->header.stamp = pose_msg->header.stamp;
  tf->header.frame_id = "OurCar/CoM";
  tf->child_frame_id = "RGB_Left";

  tf->transform.translation.x = 0.82;
  tf->transform.translation.y = -0.2;
  tf->transform.translation.z = 0.56;

  tf2::Quaternion q_yaw, q_pitch, q_final;
  q_pitch.setRPY(0, M_PI/2, 0);
  q_yaw.setRPY(0, 0, -M_PI/2);
  q_final = q_pitch * q_yaw;
  q_final.normalize();

  tf->transform.rotation.x = q_final.x();
  tf->transform.rotation.y = q_final.y();
  tf->transform.rotation.z = q_final.z();
  tf->transform.rotation.w = q_final.w();

  tf_broadcaster.sendTransform(*tf);
  }

  void ParseCoordSysRGBRight(const geometry_msgs::PoseStamped::ConstPtr& pose_msg){

  geometry_msgs::TransformStamped::Ptr tf(new geometry_msgs::TransformStamped);
  tf->header.stamp = pose_msg->header.stamp;
  tf->header.frame_id = "OurCar/CoM";
  tf->child_frame_id = "RGB_Right";

  tf->transform.translation.x = 0.82;
  tf->transform.translation.y = 0.2;
  tf->transform.translation.z = 0.56;

  tf2::Quaternion q_yaw, q_pitch, q_final;
  q_pitch.setRPY(0, M_PI/2, 0);
  q_yaw.setRPY(0, 0, -M_PI/2);
  q_final = q_pitch * q_yaw;
  q_final.normalize();

  tf->transform.rotation.x = q_final.x();
  tf->transform.rotation.y = q_final.y();
  tf->transform.rotation.z = q_final.z();
  tf->transform.rotation.w = q_final.w();

  tf_broadcaster.sendTransform(*tf);
  }

  std::unique_ptr<TCPImageServer> image_server_;
  tf2_ros::TransformBroadcaster tf_broadcaster;
private:
  float fov_;
  float clip_plane_;
  bool monochrome_;
  std::unordered_map<std::string, ros::Publisher> image_publishers_;
  std::unordered_map<std::string, ros::Publisher> info_publishers_;
  ros::NodeHandle nh_;

  std::unordered_map<std::string, ros::Subscriber> pose_subscribers_;
  std::unordered_map<std::string, ros::Subscriber> twist_subscribers_;
};
