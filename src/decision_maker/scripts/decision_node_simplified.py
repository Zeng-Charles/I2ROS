#!/usr/bin/env python3
import rospy
from enum import IntEnum
from std_msgs.msg import String, UInt8
from decision_maker.msg import BehaviorCommand   

class State(IntEnum):
    IDLE            = 0
    DRIVE           = 1
    STOP            = 2


class SimpleDecisionNode:
    def __init__(self):
        rospy.init_node('simple_decision_node')

        # Publishers --------------------------------------------------------
        self.state_pub = rospy.Publisher(
            '/behavior_state', UInt8, queue_size=1, latch=True)

        self.cmd_pub = rospy.Publisher(
            '/behavior_command', BehaviorCommand, queue_size=1, latch=True)

        # Subscribers -------------------------------------------------------
        rospy.Subscriber('/traffic_light/state', String, self.tl_cb)

        # Internal State ----------------------------------------------------
        self.state = State.IDLE
        self.red_counter = 0
        self.green_counter = 0
        self.none_counter = 0

        # Thresholds to filter noise
        self.red_threshold = 10
        self.green_threshold = 5
        self.none_threshold = 200

        rospy.loginfo('SimpleDecisionNode running — initial state IDLE')
        self.publish_state('startup')

    # ----------------------------------------------------------------------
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
                self.set_state(State.STOP, f'Red light ({self.red_counter}) while IDLE')
            elif self.green_counter >= self.green_threshold:
                self.set_state(State.DRIVE, f'Green light ({self.green_counter}) while IDLE')
            elif self.none_counter >= self.none_threshold:
                self.set_state(State.DRIVE, f'No traffic light detected ({self.none_counter}) while IDLE — assume safe to start')

        elif self.state == State.DRIVE:
            if self.red_counter >= self.red_threshold:
                self.set_state(State.STOP, f'Red light ({self.red_counter}) while DRIVING')

        elif self.state == State.STOP:
            if self.green_counter >= self.green_threshold:
                self.set_state(State.DRIVE, f'Green light ({self.green_counter}) while STOPPED')
            elif self.none_counter >= self.none_threshold:
                self.set_state(State.IDLE, f'No traffic light detected ({self.none_counter}) while STOPPED — reset to IDLE')

    # ----------------------------------------------------------------------
    def set_state(self, new_state: State, reason: str):
        if new_state == self.state:
            return
        rospy.loginfo(f'[FSM] {self.state.name} → {new_state.name}  ({reason})')
        self.state = new_state
        self.publish_state(reason)

        # reset all counters to avoid flip-flop
        self.red_counter = 0
        self.green_counter = 0
        self.none_counter = 0

    def publish_state(self, reason: str):
        self.state_pub.publish(self.state.value)

        cmd = BehaviorCommand()
        cmd.behavior_code = self.state.value
        cmd.reason        = reason
        self.cmd_pub.publish(cmd)

# --------------------------------------------------------------------------
if __name__ == '__main__':
    try:
        SimpleDecisionNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
