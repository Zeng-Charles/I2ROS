#!/usr/bin/env python
import rospy
from decision_maker.msg import BehaviorCommand

def publisher():
    pub = rospy.Publisher('behavior_command', BehaviorCommand, queue_size=10)
    rospy.init_node('decision_maker_node', anonymous=True)
    rate = rospy.Rate(1)  # 1 Hz

    while not rospy.is_shutdown():
        msg = BehaviorCommand()
        msg.behavior_code = BehaviorCommand.SLOW_DOWN
        msg.reason = "Obstacle detected ahead"
        rospy.loginfo(f"Publishing: behavior_code={msg.behavior_code}, reason='{msg.reason}'")
        pub.publish(msg)
        rate.sleep()

if __name__ == '__main__':
    try:
        publisher()
    except rospy.ROSInterruptException:
        pass
