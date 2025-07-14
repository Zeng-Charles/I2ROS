#!/usr/bin/env python3
import rospy
import numpy as np
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String, Float32
from cv_bridge import CvBridge
import cv2

class SemanticDepthRGBFusion:
    def __init__(self):
        rospy.init_node("semantic_depth_rgb_fusion_node")

        self.bridge = CvBridge()

        self.semantic_img = None
        self.depth_img = None
        self.rgb_img = None

        rospy.Subscriber("/Unity_ROS_message_Rx/OurCar/Sensors/SemanticCamera/image_raw", Image, self.semantic_callback)
        rospy.Subscriber("/Unity_ROS_message_Rx/OurCar/Sensors/DepthCamera/image_raw", Image, self.depth_callback)
        rospy.Subscriber("/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/image_raw", Image, self.rgb_callback)

        self.traffic_light_detected_pub = rospy.Publisher("/perception/traffic_light_detected", Bool, queue_size=1)
        self.traffic_light_color_pub = rospy.Publisher("/perception/traffic_light_color", String, queue_size=1)
        self.traffic_light_distance_pub = rospy.Publisher("/perception/traffic_light_distance", Float32, queue_size=1)

        self.vehicle_detected_pub = rospy.Publisher("/perception/vehicle_detected", Bool, queue_size=1)
        self.vehicle_distance_pub = rospy.Publisher("/perception/vehicle_distance", Float32, queue_size=1)

        rospy.Timer(rospy.Duration(0.1), self.process)

    def semantic_callback(self, msg):
        self.semantic_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")

    def depth_callback(self, msg):
        self.depth_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")

    def rgb_callback(self, msg):
        self.rgb_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

    def process(self, event):
        if self.semantic_img is None or self.depth_img is None or self.rgb_img is None:
            return

        sem = self.semantic_img
        dep = self.depth_img
        rgb = self.rgb_img

        mask_traffic = cv2.inRange(sem, (0, 250, 250), (10, 255, 255))
        traffic_pixels = cv2.findNonZero(mask_traffic)

        if traffic_pixels is not None:
            self.traffic_light_detected_pub.publish(True)
            distances = []

            for pt in traffic_pixels:
                x, y = pt[0]
                if 0 <= y < dep.shape[0] and 0 <= x < dep.shape[1]:
                    d = dep[y, x]
                    if 0.1 < d < 100.0:
                        distances.append(d)

            if distances:
                avg_dist = float(np.mean(distances))
                self.traffic_light_distance_pub.publish(avg_dist)

            color_sample = []
            for pt in traffic_pixels:
                x, y = pt[0]
                if 0 <= y < rgb.shape[0] and 0 <= x < rgb.shape[1]:
                    color_sample.append(rgb[y, x])
            if color_sample:
                avg_color = np.mean(color_sample, axis=0)
                r, g, b = avg_color[2], avg_color[1], avg_color[0]
                if r > 200 and g < 100:
                    self.traffic_light_color_pub.publish("red")
                elif g > 200 and r < 100:
                    self.traffic_light_color_pub.publish("green")
                elif r > 180 and g > 180:
                    self.traffic_light_color_pub.publish("yellow")
                else:
                    self.traffic_light_color_pub.publish("unknown")
        else:
            self.traffic_light_detected_pub.publish(False)

        mask_vehicle = cv2.inRange(sem, (0, 0, 250), (10, 10, 255))
        vehicle_pixels = cv2.findNonZero(mask_vehicle)

        if vehicle_pixels is not None:
            self.vehicle_detected_pub.publish(True)
            distances = []

            for pt in vehicle_pixels:
                x, y = pt[0]
                if 0 <= y < dep.shape[0] and 0 <= x < dep.shape[1]:
                    d = dep[y, x]
                    if 0.1 < d < 100.0:
                        distances.append(d)

            if distances:
                avg_dist = float(np.mean(distances))
                self.vehicle_distance_pub.publish(avg_dist)
        else:
            self.vehicle_detected_pub.publish(False)

if __name__ == "__main__":
    try:
        SemanticDepthRGBFusion()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
