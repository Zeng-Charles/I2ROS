#include <image_transport/image_transport.h>
#include <ros/ros.h>
#include <std_msgs/String.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/Image.h>
#include <opencv2/opencv.hpp>

class TraficLightRecognizer {
public:
    TraficLightRecognizer() {
        image_transport::ImageTransport it(nh_);
        trafficLightState_publisher_ = nh_.advertise<std_msgs::String>("/traffic_light/state", 1);
        image_publishers_ = it.advertise("/processed_image", 1);
        image_subscriber_ = it.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraRight/image_raw", 1, &TraficLightRecognizer::imageCallBack, this);
    }
    
protected:
    void imageCallBack(const sensor_msgs::ImageConstPtr& image_msg) {
        cv_bridge::CvImagePtr cv_ptr;
        try {
            cv_ptr = cv_bridge::toCvCopy(image_msg, "bgr8");
        } catch (cv_bridge::Exception& error) {
            ROS_ERROR("cv_bridge exception: %s", error.what());
            return;
        }

        cv::Mat hsv;
        cv::cvtColor(cv_ptr->image, hsv, cv::COLOR_BGR2HSV);

        cv::Mat mask_red1, mask_red2, mask_red, mask_yellow, mask_green;

        cv::inRange(hsv, cv::Scalar(0,100,100), cv::Scalar(10,255,255), mask_red1);
        cv::inRange(hsv, cv::Scalar(160,100,100), cv::Scalar(179,255,255), mask_red2);
        mask_red = mask_red1 | mask_red2;
        
        cv::inRange(hsv, cv::Scalar(20,100,100), cv::Scalar(30,255,255), mask_yellow);
        cv::inRange(hsv, cv::Scalar(40,50,50), cv::Scalar(90,255,255), mask_green);

        int red_circles = 0, yellow_circles = 0, green_circles = 0;

        detectAndMarkCircles(mask_red, cv_ptr->image, "Red", cv::Scalar(0,0,255),red_circles);
        detectAndMarkCircles(mask_yellow, cv_ptr->image, "Yellow", cv::Scalar(0,255,255),yellow_circles);
        detectAndMarkCircles(mask_green, cv_ptr->image, "Green", cv::Scalar(0,255,0),green_circles);

        std_msgs::String state_msg;
        if (red_circles > 0) {
            state_msg.data = "red";
        } else if (yellow_circles > 0) {
            state_msg.data = "yellow";
        } else if (green_circles > 0) {
            state_msg.data = "green";
        } else {
            state_msg.data = "none";
        }

        ROS_INFO_STREAM("Publishing light state: " << state_msg.data);
        trafficLightState_publisher_.publish(state_msg);
        image_publishers_.publish(cv_bridge::CvImage(std_msgs::Header(), "bgr8", cv_ptr->image).toImageMsg());
    }

    void detectAndMarkCircles(cv::Mat& mask, cv::Mat& frame, const std::string& label, const cv::Scalar& color, int& total_count) {
        std::vector<cv::Vec3f> circles; //stores three float numbers, x and y of center of circle, as well as radius, to represent a circle
        cv::HoughCircles(mask, circles, cv::HOUGH_GRADIENT, 1, 20, 100, 15, 5, 50);//(input_image: always binary or grayscale image, output: output list of
                                                                                   //circles been detected, method: detect circle, dp: ratio of resolution,
                                                                                   //minDist: minimal distance between two circles, avoid repeated detection,
                                                                                   //param1: the high threshold of Canny edge detection,
                                                                                   //param2: threshold of center of circle/ the smaller/ the easier to detect circle,
                                                                                   //minRadius: minimal radius for detecting, maxRadius
        for(size_t i=0; i<circles.size(); i++) {                                   //traverse all circles to deal with every circle 
            cv::Point center(cvRound(circles[i][0]), cvRound(circles[i][1]));      //extract the center coordinate of circle and the radius, cvRound is uesd to
            int radius = cvRound(circles[i][2]);                                   //transform the float to integer
            
            cv::circle(frame, center, radius, color, 2);                           //draw the circle, frame is the image to be drawn, normally is the BRG image
                                                                                   //2 is the line width, pixel
            cv::putText(frame, label, center + cv::Point(-10, -radius-10), cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 2); //text label
            total_count++;
        }
    }
private:
    ros::NodeHandle nh_;
    image_transport::Subscriber image_subscriber_;
    //ros::Subscriber image_subscriber_;
    ros::Publisher trafficLightState_publisher_;
    image_transport::Publisher image_publishers_;
};

int main(int argc, char **argv) {
    ros::init(argc, argv, "recog_node");
    TraficLightRecognizer recognizer;
    ros::spin();
    return 0;
}