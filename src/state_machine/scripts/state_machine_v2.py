#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
State machine for vehicle control with traffic‑light handling.
All logging messages and comments are in English.
"""

import math
import rospy
import smach
from std_msgs.msg import Float64, String
from geometry_msgs.msg import PoseStamped
from perception_msgs.msg import TrafficState

# ---------------------------- Runtime data ---------------------------- #
class Runtime:
    """Container for global runtime state used by the SMACH state machine."""

    # Debounced red‑light state (True ⇒ red light detected)
    light_red: bool = False
    # Distance from the vehicle to the traffic light, in metres
    distance_to_light: float = float("inf")
    # Current position (PoseStamped.position)
    current_pos = None
    # Starting position recorded at node start‑up (x, y)
    start_pos = None
    # Flag indicating the vehicle has moved more than 6 m from the start
    started: bool = False
    # Publisher for state strings ("DRIVE" / "STOP" / "FINAL")
    state_pub = None


# ---------------------------- Subscribers ---------------------------- #

def distance_cb(msg: Float64):
    """Callback for the /traffic_light_distance topic."""
    Runtime.distance_to_light = msg.data
    rospy.logdebug(f"[DIST] {Runtime.distance_to_light:.2f} m")


def pose_cb(msg: PoseStamped):
    """Callback for the vehicle pose topic."""
    Runtime.current_pos = msg.pose.position
    if Runtime.start_pos and not Runtime.started:
        dx = Runtime.current_pos.x - Runtime.start_pos[0]
        dy = Runtime.current_pos.y - Runtime.start_pos[1]
        # The vehicle is considered to have started once it has moved > 6 m
        if math.hypot(dx, dy) > 6.0:
            Runtime.started = True


# -------------------- Debounce traffic‑light signal ------------------- #
class TrafficLightFilter:
    """Debounces /traffic_light_state.is_red to avoid chatter."""

    # Number of identical messages required for the signal to be considered stable
    STABLE_COUNT = 3

    def __init__(self):
        self._prev_value = False
        self._counter = 0
        self._sub = rospy.Subscriber(
            "/traffic_light_state", TrafficState, self._tl_cb, queue_size=10
        )

    def _tl_cb(self, msg: TrafficState):
        current = msg.is_red
        if current == self._prev_value:
            self._counter += 1
        else:
            self._counter = 1
            self._prev_value = current

        # Update the global flag once the signal is stable
        if self._counter >= self.STABLE_COUNT:
            Runtime.light_red = current
            self._counter = 0
            rospy.loginfo(f"[TL] debounced red‑light state updated to {Runtime.light_red}")


# ---------------------------- Helper --------------------------------- #

def distance_from_start() -> float:
    """Return the planar distance from the starting point, or ∞ if unknown."""
    if not (Runtime.current_pos and Runtime.start_pos):
        return float("inf")
    dx = Runtime.current_pos.x - Runtime.start_pos[0]
    dy = Runtime.current_pos.y - Runtime.start_pos[1]
    return math.hypot(dx, dy)


# ---------------------------- SMACH states --------------------------- #
class DriveState(smach.State):
    """Normal driving; switches to STOP when a red light is detected."""

    STOP_DIST = 20.0  # metres
    PASS_DIST = 5.0  # metres # distance to the light to pass it without stopping

    def __init__(self):
        smach.State.__init__(self, outcomes=["stop", "final"])

    def execute(self, userdata):
        rospy.loginfo("[SM] entered DRIVE")
        rate = rospy.Rate(100)
        while not rospy.is_shutdown():
            Runtime.state_pub.publish(String("DRIVE"))

            # Condition 1: reached the final destination
            if Runtime.started and distance_from_start() < 15.0:
                rospy.loginfo("[SM] destination reached → FINAL")
                return "final"

            # Condition 2: red light within threshold
            # Distance check disabled during debugging; re‑enable if required:
            # if Runtime.light_red and Runtime.distance_to_light < self.STOP_DIST:
            if Runtime.light_red and Runtime.distance_to_light < self.STOP_DIST and Runtime.distance_to_light > self.PASS_DIST:
                rospy.loginfo("[SM] red light detected → STOP")
                return "stop"

            rate.sleep()


class StopState(smach.State):
    """Wait until the traffic light turns green."""

    def __init__(self):
        smach.State.__init__(self, outcomes=["drive"])

    def execute(self, userdata):
        rospy.loginfo("[SM] entered STOP")
        rate = rospy.Rate(100)
        while not rospy.is_shutdown():
            Runtime.state_pub.publish(String("STOP"))

            if not Runtime.light_red:
                rospy.loginfo("[SM] green light → DRIVE")
                return "drive"

            rate.sleep()


class FinalState(smach.State):
    """Terminal state – the vehicle has reached its destination."""

    def __init__(self):
        smach.State.__init__(self, outcomes=[])

    def execute(self, userdata):
        rospy.loginfo("[SM] entered FINAL – destination reached")
        Runtime.state_pub.publish(String("FINAL"))
        rospy.spin()  # keep the node alive


# ---------------------------- Main ----------------------------------- #

def main():
    rospy.init_node("state_machine")

    # 1. Wait for the first pose message to record the starting point
    pose_msg = rospy.wait_for_message(
        "/Unity_ROS_message_Rx/OurCar/CoM/pose", PoseStamped
    )
    Runtime.start_pos = (pose_msg.pose.position.x, pose_msg.pose.position.y)
    rospy.loginfo(f"[INIT] start position {Runtime.start_pos}")

    # 2. Set up subscriptions and publishers
    rospy.Subscriber(
        "/Unity_ROS_message_Rx/OurCar/CoM/pose", PoseStamped, pose_cb, queue_size=30
    )
    rospy.Subscriber("/traffic_light_distance", Float64, distance_cb, queue_size=30)
    Runtime.state_pub = rospy.Publisher(
        "/state_machine/status", String, queue_size=5, latch=True
    )

    # 3. Instantiate the traffic‑light debounce filter (creates its own subscriber)
    TrafficLightFilter()

    # 4. Build and run the SMACH state machine
    sm = smach.StateMachine(outcomes=[])
    with sm:
        smach.StateMachine.add("DRIVE", DriveState(), transitions={"stop": "STOP", "final": "FINAL"})
        smach.StateMachine.add("STOP", StopState(), transitions={"drive": "DRIVE"})
        smach.StateMachine.add("FINAL", FinalState())

    sm.execute()


if __name__ == "__main__":
    main()
