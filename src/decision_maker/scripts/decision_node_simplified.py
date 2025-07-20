#!/usr/bin/env python3
import rospy
from enum import IntEnum
from std_msgs.msg import String, UInt8
from decision_maker.msg import BehaviorCommand   

class State(IntEnum):
    IDLE            = 0
    DRIVE           = 1
    STOP            = 2
    SLOW_DOWN       = 3
    EMERGENCY_BRAKE = 4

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

        # Internal ----------------------------------------------------------
        self.state = State.IDLE
        rospy.loginfo('SimpleDecisionNode running — initial state IDLE')
        self.publish_state('startup')

    # ----------------------------------------------------------------------
    def tl_cb(self, msg: String):
        light = msg.data.lower()  # "red" | "green" | ...

        if self.state == State.IDLE:
            if light == 'red':
                self.set_state(State.STOP,  'Red light while IDLE')
            elif light == 'green':
                self.set_state(State.DRIVE, 'Green light while IDLE')

        elif self.state == State.DRIVE and light == 'red':
            self.set_state(State.STOP,  'Red light while DRIVING')

        elif self.state == State.STOP  and light == 'green':
            self.set_state(State.DRIVE, 'Green light while STOPPED')

    # ----------------------------------------------------------------------
    def set_state(self, new_state: State, reason: str):
        if new_state == self.state:
            return
        rospy.loginfo(f'[FSM] {self.state.name} → {new_state.name}  ({reason})')
        self.state = new_state
        self.publish_state(reason)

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
