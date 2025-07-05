#!/usr/bin/env python3

import rospy
import math
import smach
import smach_ros

from std_msgs.msg import Float64, Bool, String
from geometry_msgs.msg import PoseStamped

light_red = False
distance_to_light = float('inf')
current_pos = None
start_pos = None
final_pos = None
started = False

def light_red_callback(msg):
	global light_red
	light_red = msg.data
	
def light_distance_callback(msg):
	global distance_to_light
	distance_to_light = msg.data

def pose_callback(msg):
	global current_pos, started
	current_pos = msg.pose.position
	if start_pos is not None:
        dx = current_pos.x - start_pos[0]
        dy = current_pos.y - start_pos[1]
        distance = math.sqrt(dx**2 + dy**2)
        if distance > 6.0:
            has_started = True

def distance_to_final():
	if current_pos is None:
        return float('inf')
    dx = current_pos.x - final_pos[0]
    dy = current_pos.y - final_pos[1]
    return math.sqrt(dx**2 + dy**2)
	
 
class drive_state(smach.State):
	def __init__(self):
		smach.State.__init__(self, outcomes=["stop", "final", "drive"])
	
	def execute(self, userdata):
		rospy.loginfo("State: DRIVE")
		rate = rospy.Rate(10)
		
		while not rospy.is_shutdown():
			
			state_pub.publish("DRIVE")

            if light_red and distance_to_light < 10:
                return "stop"
            if has_started and distance_to_final() < 2.0:
                return "final"
            rate.sleep()
        return "drive"
		
		
class stop_state(smach.State):
	def __init__(self):
        smach.State.__init__(self, outcomes=["drive", "stop"])

    def execute(self, userdata):
        rospy.loginfo("State: STOP")
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
			state_pub.publish("STOP")
            if not light_red:
                return "drive"
            rate.sleep()
        return "stop"


class final_state(smach.State):
	def __init__(self):
        smach.State.__init__(self, outcomes=["final"])

    def execute(self, userdata):
        rospy.loginfo("State: FINAL - Reached Destination")
		state_pub.publish("FINAL")
        rospy.sleep(2)
        return "final"



def main():
	global start_pos final_pos

	rospy.init_node('state_machine')

	rospy.loginfo("waiting for first /pose message...")
	pose_msg = rospy.wait_for_meddage("/Unity_ROS_message_Rx/OurCar/CoM/pose", PoseStamped)
	pos = pose_msg.pose.position
	start_pos = (pos.x, pos.y)
	final_pos = (pos.x, pos.y)

	rospy.loginfo(f"Start position set to: {start_pos}")
    rospy.loginfo(f"Final position set to: {final_pos}")

	rospy.Subscriber("/Unity_ROS_message_Rx/OurCar/CoM/pose", PoseStamped, pose_callback)
    rospy.Subscriber("/traffic_light_state", Bool, light_red_callback)
    rospy.Subscriber("/traffic_light_distance", Float64, light_distance_callback)

	state_pub = rospy.Publisher('/state_machine/status', String, queue_size=1)

	# SMACH StateMachine
    sm = smach.StateMachine(outcomes=[])
    with sm:
        smach.StateMachine.add("DRIVE", drive_state(),
                               transitions={"stop": "STOP",
                                            "final": "FINAL",
                                            "drive": "DRIVE"})
        smach.StateMachine.add("STOP", stop_state(),
                               transitions={"drive": "DRIVE",
                                            "stop": "STOP"})
        smach.StateMachine.add("FINAL", final_state(),
                               transitions={"final": "FINAL"})
		
	outcome = sm.execute()

if __name__ = "__main__":
	main()
