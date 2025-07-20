#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <std_msgs/String.h>
#include <std_msgs/Float32.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/core.hpp>
#include <image_transport/image_transport.h>

class SemanticRec {
public:
  SemanticRec() : traffic_light_color_bgr8(cv::Vec3b(4,235,255)){
    //traffic_light_color_bgr8 = cv::Vec3b(4,235,255);
    image_transport::ImageTransport it(nh_);
    trafficLightState_publisher_ = nh_.advertise<std_msgs::String>("/traffic_light/state", 1);
    trafficLightDistance_publisher_ = nh_.advertise<std_msgs::Float32>("/traffic_light/distance", 1);
    image_publisher_ = it.advertise("/processed_image", 1);
    rgb_subscriber_ = it.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/image_raw", 1, &SemanticRec::rgbCallBack, this);
    depth_subscriber_ = it.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/image_raw", 1, &SemanticRec::depthCallBack, this);
    label_subscriber_ = it.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/SemanticCamera/image_raw", 1, &SemanticRec::labelCallBack, this);
}

private:
  void rgbCallBack(const sensor_msgs::ImageConstPtr& msg) {
    std::lock_guard<std::mutex> lock(rgb_mtx);
    try {
      last_rgb = cv_bridge::toCvShare(msg, "bgr8")->image.clone();
    } catch (const cv_bridge::Exception& e){
      ROS_ERROR_THROTTLE(5.0, "cv_bridge RGB exception: %s", e.what());
    }
  }

  void depthCallBack(const sensor_msgs::ImageConstPtr& msg) {
    std::lock_guard<std::mutex> lock(depth_mtx);
    try {
      last_depth = cv_bridge::toCvShare(msg, msg->encoding)->image.clone();
    } catch (const cv_bridge::Exception& e) {
      ROS_ERROR_THROTTLE(5.0, "cv_bridge Depth exception: %s", e.what());
    }
  }

  void labelCallBack(const sensor_msgs::ImageConstPtr& msg) {
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, "bgr8"); //keep original encoding, if not right, edit here with other format
    } catch (cv_bridge::Exception& e) {
      ROS_ERROR_STREAM("cv_bridge exception: "<<e.what());
      return;
    }

    cv::Mat seg_img_bgr8 = cv_ptr->image;
    int W = seg_img_bgr8.cols, H = seg_img_bgr8.rows;

    //cv::Mat traffic_light_mask_3d = (seg_img_bgr8 == traffic_light_color_bgr8);
    cv::Mat traffic_light_mask_1d;
    //ROS_INFO_STREAM_ONCE("TL CLR " <<traffic_light_color_bgr8);
    //cv::reduce(traffic_light_mask_3d, traffic_light_mask_1d, 2, cv::REDUCE_MIN); //0-dimension: rows, 1-dimension: column, 2-dimension: bgr
    cv::inRange(seg_img_bgr8, traffic_light_color_bgr8, traffic_light_color_bgr8, traffic_light_mask_1d);

    cv::Mat roi_mask = cv::Mat::zeros(traffic_light_mask_1d.size(), CV_8UC1);
    roi_mask(cv::Range((int)(roi_ymin*H), (int)(roi_ymax*H)),
             cv::Range((int)(roi_xmin*W), (int)(roi_xmax*W))) = 255;
    cv:bitwise_and(traffic_light_mask_1d, roi_mask, traffic_light_mask_1d);

    //cv::morphologyEx(traffic_light_mask_1d, traffic_light_mask_1d, cv::MORPH_OPEN, cv::getStructuringElement(cv::MORPH_ELLIPSE, {3,3}));
    
    cv::Mat labels, stats, centroids;  //these three are "output" of next function
    //ROS_INFO_THROTTLE(2.0, "mask non-zero pixels: %d", cv::countNonZero(traffic_light_mask_1d));
    int n = cv::connectedComponentsWithStats(traffic_light_mask_1d, labels, stats, centroids, 8, CV_32S);

    std_msgs::Float32 distance_msg;
    std_msgs::String state_msg;
    state_msg.data = "none";
    
    for (int i = 1; i < n; ++i) {
      int area = stats.at<int>(i, cv::CC_STAT_AREA); //pixel amount of each label
      //ROS_INFO_THROTTLE(1.0, "blob %d area %d", i, area);
      if (area < 30) continue;
      cv::Rect box(stats.at<int>(i, cv::CC_STAT_LEFT),
                   stats.at<int>(i, cv::CC_STAT_TOP),
                   stats.at<int>(i, cv::CC_STAT_WIDTH),
                   stats.at<int>(i, cv::CC_STAT_HEIGHT));

      ROS_INFO_STREAM_THROTTLE(1.0, "RGB empty="<<(last_rgb.empty()?"yes":"no")
                               <<" size="<<last_rgb.cols<<"x"<<last_rgb.rows
                               <<" box="<<box.x<<","<<box.y<<","<<box.width<<","<<box.height
                               <<" area="<<area);
      cv::Mat rgb_roi;
      {
        std::lock_guard<std::mutex> lock(rgb_mtx);
        if(last_rgb.empty()) continue;
        //ROS_INFO("W:%d H:%d", W, H);
        if(last_rgb.cols != W || last_rgb.rows != H) {
          cv::resize(last_rgb,last_rgb,cv::Size(W,H));
        }

        box &= cv::Rect(0,0,W,H);
        if(box.width<=0 || box.height<=0) continue;
        rgb_roi = last_rgb(box).clone();
      }

      cv::Mat hsv;
      cv::cvtColor(rgb_roi, hsv, cv::COLOR_BGR2HSV);
      cv::Mat red1, red2, yellow, green;
      cv::inRange(hsv, cv::Scalar(0, 120, 120), cv::Scalar(10, 255, 255), red1);
      cv::inRange(hsv, cv::Scalar(160, 120, 120), cv::Scalar(179, 255, 255), red2);
      //cv::inRange(hsv, cv::Scalar(20, 150, 150), cv::Scalar(30, 255, 255), yellow);
      cv::inRange(hsv, cv::Scalar(40, 70, 120), cv::Scalar(90, 255, 255), green);
      int red_px = cv::countNonZero(red1|red2);
      //int yellow_px = cv::countNonZero(yellow);
      int green_px = cv::countNonZero(green);
      //ROS_INFO_STREAM_THROTTLE(1.0, "box "<<box<<" R:"<<red_px<<" G:"<<green_px);
      if (red_px > pixel_threshold) {
        state_msg.data = "red"; 
        float depth = queryDepth(box, W, H);
        distance_msg.data = depth;
        break;
      }
      //if (yellow_px > pixel_threshold) {state_msg.data = "yellow"; break;}
      if (green_px > pixel_threshold) {
        state_msg.data = "green"; 
        float depth = queryDepth(box, W, H);
        distance_msg.data = depth;
        break;
      }
    }

    trafficLightState_publisher_.publish(state_msg);
    trafficLightDistance_publisher_.publish(distance_msg);
  }

  float queryDepth(const cv::Rect& box, int W, int H, int window=3) {
    std::lock_guard<std::mutex> lock(depth_mtx);
    if(last_depth.empty()) return -1.f;
    if(last_depth.cols != W || last_depth.rows != H) cv::resize(last_depth,last_depth,cv::Size(W,H));

    int cx = box.x + box.width/2;
    int cy = box.y + box.height/2;

    cv::Rect winRect(cx-window/2, cy-window/2, window, window);
    winRect &= cv::Rect(0,0,W,H);
    if (winRect.area()==0) return NAN;

    cv::Mat roi = last_depth(winRect); if(roi.empty()) return -2.f;
    if(roi.type()==CV_16UC1) roi.convertTo(roi, CV_32F, 0.001);

    cv::Mat mask=roi; if(cv::countNonZero(mask)==0) return -3.f;

    //cv::Mat valid = roi.reshape(1,1);
    //valid = valid(cv::Mat(valid != 0));
    //if (valid.empty()) return NAN;

    double d_min;
    cv::minMaxLoc(roi, &d_min, nullptr, nullptr, nullptr, (roi != 0));
    if(std::isinf(d_min)) return -4.f;
    //cv::minMaxLoc(valid, &d_min, nullptr);
    return static_cast<float>(d_min);
  }

  int pixel_threshold=1;
  double roi_xmin=0.35, roi_xmax=0.65, roi_ymin=0.0, roi_ymax=1.0;
  const cv::Vec3b traffic_light_color_bgr8;
  image_transport::Subscriber rgb_subscriber_;
  image_transport::Subscriber label_subscriber_;
  image_transport::Subscriber depth_subscriber_;
  //ros::Subscriber image_subscriber_;
  image_transport::Publisher image_publisher_;
  ros::NodeHandle nh_;
  ros::Publisher trafficLightState_publisher_;
  ros::Publisher trafficLightDistance_publisher_;
  cv::Mat last_rgb, last_depth;
  std::mutex rgb_mtx, depth_mtx;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "recognition");
  SemanticRec semanticRec;
  ros::spin();
  return 0;
}