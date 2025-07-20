#!/usr/bin/env python3
import rospy
from enum import IntEnum
from std_msgs.msg import String, UInt8

class State(IntEnum):
    IDLE  = 0
    DRIVE = 1
    STOP  = 2

class SimpleDecisionNode:
    def __init__(self):
        self.state = State.IDLE
        self.behavior_pub = rospy.Publisher("/behavior_state", UInt8, queue_size=1)

        rospy.Subscriber("/traffic_light/state", String, self.tl_cb)
        rospy.loginfo("SimpleDecisionNode running — initial state IDLE")

    # --- callback ----------------------------------------------------------
    def tl_cb(self, msg: String):
        light = msg.data.lower()         # "red", "green", ...
        if   self.state == State.IDLE:
            if light == "red":
                self.set_state(State.STOP,  "Red light while IDLE")
            elif light == "green":
                self.set_state(State.DRIVE, "Green light while IDLE")

        elif self.state == State.DRIVE:
            if light == "red":
                self.set_state(State.STOP,  "Red light while DRIVING")

        elif self.state == State.STOP:
            if light == "green":
                self.set_state(State.DRIVE, "Green light while STOPPED")

    # --- helper ------------------------------------------------------------
    def set_state(self, new_state: State, reason: str):
        if new_state != self.state:
            rospy.loginfo(f"[FSM] {self.state.name} → {new_state.name}  ({reason})")
            self.state = new_state
            self.behavior_pub.publish(self.state.value)

# --------------------------------------------------------------------------
if __name__ == "__main__":
    rospy.init_node("simple_decision_node")
    SimpleDecisionNode()
    rospy.spin()
