#!/usr/bin/env python3
import rospy
from decision_maker.msg import TrafficLightStatus
import random

def publisher():
    rospy.init_node('test_light_publisher')
    pub = rospy.Publisher('/traffic_light/status', TrafficLightStatus, queue_size=1)
    rate = rospy.Rate(1)  # 1 Hz

    while not rospy.is_shutdown():
        msg = TrafficLightStatus()
        msg.is_red_light = random.choice([True, False])
        msg.distance_to_light = random.uniform(5.0, 30.0)
        pub.publish(msg)
        rospy.loginfo(f"Publishing red={msg.is_red_light}, dist={msg.distance_to_light:.2f}")
        rate.sleep()

if __name__ == '__main__':
    publisher()
