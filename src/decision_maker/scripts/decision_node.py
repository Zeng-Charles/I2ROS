#!/usr/bin/env python3
import rospy
from enum import IntEnum
from std_msgs.msg import UInt8
from decision_maker.msg import TrafficLightStatus
from decision_maker.msg import FrontVehicleStatus

class State(IntEnum):
    IDLE = 0
    DRIVE = 1
    STOP = 2
    SLOW_DOWN = 3
    EMERGENCY_BRAKE = 4

class DecisionMaker:
    def __init__(self):
        self.state = State.IDLE
        self.behavior_pub = rospy.Publisher("/behavior_state", UInt8, queue_size=1)
        rospy.Subscriber("/traffic_light/status", TrafficLightStatus, self.traffic_light_callback)
        rospy.loginfo("Decision Maker initialized.")
        rospy.Subscriber("/front_vehicle/status", FrontVehicleStatus, self.front_vehicle_callback)

        self.safe_distance = 10.0
        self.emergency_distance = 3.0

    def traffic_light_callback(self, msg):
        is_red = msg.is_red_light
        dist = msg.distance_to_light

        if self.state in [State.IDLE, State.DRIVE] and is_red and dist < 12.0:
            self.set_state(State.STOP, "Red light within braking range")
        elif self.state == State.STOP and not is_red:
            self.set_state(State.DRIVE, "Green light detected")

    def front_vehicle_callback(self, msg):
        rospy.loginfo(f"[Callback] front_vehicle_detected={msg.front_vehicle_detected}, dist={msg.distance_to_vehicle:.2f}")
        
        if msg.front_vehicle_detected:
            if msg.distance_to_vehicle < self.emergency_distance:
                self.set_state(State.EMERGENCY_BRAKE, "Danger! Too close to front vehicle")
            elif self.state == State.EMERGENCY_BRAKE and msg.distance_to_vehicle >= self.safe_distance:
                self.set_state(State.IDLE, "Emergency cleared → back to IDLE")
            elif self.state == State.IDLE and msg.distance_to_vehicle >= self.safe_distance:
                self.set_state(State.DRIVE, "No vehicle close ahead → start driving")
            elif self.state == State.DRIVE and msg.distance_to_vehicle < self.safe_distance:
                self.set_state(State.SLOW_DOWN, "Too close to front vehicle")
            elif self.state == State.SLOW_DOWN and msg.distance_to_vehicle >= self.safe_distance:
                self.set_state(State.DRIVE, "Safe distance restored")
        else:
            if self.state == State.EMERGENCY_BRAKE or self.state == State.IDLE:
                self.set_state(State.IDLE, "No vehicle ahead → return to IDLE")
            elif self.state == State.SLOW_DOWN:
                self.set_state(State.DRIVE, "No vehicle ahead → resume driving")


    def set_state(self, new_state: State, reason: str = ""):
        if self.state != new_state:
            rospy.loginfo(f"State change: {self.state.name} → {new_state.name}. Reason: {reason}")
            self.state = new_state
            self.behavior_pub.publish(self.state.value)

if __name__ == "__main__":
    rospy.init_node("decision_maker_node")
    dm = DecisionMaker()
    rospy.spin()
