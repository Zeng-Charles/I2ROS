#!/usr/bin/env python3
import rospy
from enum import IntEnum
from std_msgs.msg import String, UInt8

class State(IntEnum):
    IDLE            = 0
    DRIVE           = 1
    STOP            = 2

class SimpleDecisionNode:
    def __init__(self):
        rospy.init_node('simple_decision_node')

        self.state_pub = rospy.Publisher(
            '/behavior_command', UInt8, queue_size=1, latch=True)  # 改成这个话题名

        rospy.Subscriber('/traffic_light/state', String, self.tl_cb)

        self.state = State.IDLE
        rospy.loginfo('SimpleDecisionNode running — initial state IDLE')
        self.publish_state()

    def tl_cb(self, msg: String):
        light = msg.data.lower()

        if self.state == State.IDLE:
            if light == 'red':
                self.set_state(State.STOP)
            elif light == 'green':
                self.set_state(State.DRIVE)

        elif self.state == State.DRIVE and light == 'red':
            self.set_state(State.STOP)

        elif self.state == State.STOP  and light == 'green':
            self.set_state(State.DRIVE)

    def set_state(self, new_state: State):
        if new_state == self.state:
            return
        rospy.loginfo(f'[FSM] {self.state.name} → {new_state.name}')
        self.state = new_state
        self.publish_state()

    def publish_state(self):
        self.state_pub.publish(self.state.value)

if __name__ == '__main__':
    try:
        SimpleDecisionNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
