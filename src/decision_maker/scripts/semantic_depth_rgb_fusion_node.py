#!/usr/bin/env python3

import rospy
from sensor_msgs.msg import Image
from std_msgs.msg import Header
from cv_bridge import CvBridge
import numpy as np
from message_filters import Subscriber, ApproximateTimeSynchronizer
from decision_maker.msg import SemanticDepthInfo

bridge = CvBridge()
pub = None

def fusion_callback(semantic_msg, depth_msg):
    try:
        sem_img = bridge.imgmsg_to_cv2(semantic_msg, desired_encoding="rgb8")
        depth_img = bridge.imgmsg_to_cv2(depth_msg, desired_encoding="32FC1")
    except Exception as e:
        rospy.logerr("Failed to convert images: %s", str(e))
        return

    info_msg = SemanticDepthInfo()
    info_msg.header = Header()
    info_msg.header.stamp = rospy.Time.now()

    red_mask = (sem_img[:, :, 0] > 200) & (sem_img[:, :, 1] < 80) & (sem_img[:, :, 2] < 80)
    red_pixels = np.where(red_mask)
    if red_pixels[0].size > 0:
        red_depth = depth_img[red_pixels]
        valid_red = red_depth[np.isfinite(red_depth)]
        if valid_red.size > 0:
            info_msg.red_light_detected = True
            info_msg.red_light_distance = float(np.mean(valid_red))

    gray_mask = (sem_img[:, :, 0] > 90) & (sem_img[:, :, 0] < 160) & \
                (sem_img[:, :, 1] > 90) & (sem_img[:, :, 1] < 160) & \
                (sem_img[:, :, 2] > 90) & (sem_img[:, :, 2] < 160)
    gray_pixels = np.where(gray_mask)
    if gray_pixels[0].size > 0:
        gray_depth = depth_img[gray_pixels]
        valid_gray = gray_depth[np.isfinite(gray_depth)]
        if valid_gray.size > 0:
            info_msg.vehicle_detected = True
            info_msg.vehicle_distance = float(np.min(valid_gray))

    pub.publish(info_msg)

def main():
    global pub
    rospy.init_node("semantic_depth_fusion_node")
    pub = rospy.Publisher("/semantic_depth_info", SemanticDepthInfo, queue_size=10)

    semantic_sub = Subscriber("/Unity_ROS_message_Rx/OurCar/Sensors/SemanticCamera/image_raw", Image)
    depth_sub = Subscriber("/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/image_raw", Image)

    ats = ApproximateTimeSynchronizer([semantic_sub, depth_sub], queue_size=10, slop=0.3)
    ats.registerCallback(fusion_callback)

    rospy.loginfo("Semantic-Depth Fusion Node started.")
    rospy.spin()

if __name__ == "__main__":
    main()


