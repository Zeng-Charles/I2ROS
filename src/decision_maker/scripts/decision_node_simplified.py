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

        # Publisher --------------------------------------------------------
        self.cmd_pub = rospy.Publisher(
            '/behavior_command', UInt8, queue_size=1, latch=True)

        # Subscriber -------------------------------------------------------
        rospy.Subscriber('/traffic_light/state', String, self.tl_cb)

        # Internal State ----------------------------------------------------
        self.state = State.IDLE
        self.red_counter = 0
        self.green_counter = 0
        self.none_counter = 0

        # Thresholds to filter noise
        self.red_threshold = 10
        self.green_threshold = 5
        self.none_threshold = 100

        rospy.loginfo('SimpleDecisionNode running — initial state IDLE')
        self.publish_state()

    def tl_cb(self, msg: String):
        light = msg.data.lower().strip()  # "red" | "green" | "none" | ...

        if light == 'red':
            self.red_counter += 1
            self.green_counter = 0
            self.none_counter = 0
        elif light == 'green':
            self.green_counter += 1
            self.red_counter = 0
            self.none_counter = 0
        else:
            self.none_counter += 1
            self.red_counter = 0
            self.green_counter = 0

        # FSM transitions
        if self.state == State.IDLE:
            if self.red_counter >= self.red_threshold:
                self.set_state(State.STOP)
            elif self.green_counter >= self.green_threshold:
                self.set_state(State.DRIVE)
            elif self.none_counter >= self.none_threshold:
                self.set_state(State.DRIVE)

        elif self.state == State.DRIVE:
            if self.red_counter >= self.red_threshold:
                self.set_state(State.STOP)

        elif self.state == State.STOP:
            if self.green_counter >= self.green_threshold:
                self.set_state(State.DRIVE)
            elif self.none_counter >= self.none_threshold:
                self.set_state(State.IDLE)

    def set_state(self, new_state: State):
        if new_state == self.state:
            return
        rospy.loginfo(f'[FSM] {self.state.name} → {new_state.name}')
        self.state = new_state
        self.publish_state()

        # reset all counters to avoid flip-flop
        self.red_counter = 0
        self.green_counter = 0
        self.none_counter = 0

    def publish_state(self):
        self.cmd_pub.publish(self.state.value)

# --------------------------------------------------------------------------
if __name__ == '__main__':
    try:
        SimpleDecisionNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass


