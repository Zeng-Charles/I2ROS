#!/usr/bin/env python3
import rospy
from decision_maker.msg import FrontVehicleStatus

def publisher():
    rospy.init_node('test_front_vehicle_publisher')
    pub = rospy.Publisher('/front_vehicle/status', FrontVehicleStatus, queue_size=1)
    rate = rospy.Rate(1)  # 1 Hz

    distances = [15, 12, 9, 7, 6, 5, 6, 8, 10, 12, 15]  # 模拟前车慢慢靠近又远离

    while not rospy.is_shutdown():
        for d in distances:
            msg = FrontVehicleStatus()
            msg.front_vehicle_detected = True
            msg.distance_to_vehicle = d
            pub.publish(msg)
            rospy.loginfo(f"[Test] Publishing distance_to_vehicle = {d:.2f} m")
            rate.sleep()

if __name__ == '__main__':
    publisher()

