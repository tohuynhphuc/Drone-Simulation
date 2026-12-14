#!/usr/bin/env python2

import os
import sys

import rospy

# catkin's devel-space relay may not put the source script directory on sys.path.
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import ros_topics as topics
from geometry_msgs.msg import Twist, TwistStamped


class KeyboardBridge:
    """Relays keyboard Twist messages to the drone's movement command topic."""

    def __init__(self):
        self.publisher = rospy.Publisher(topics.COMMAND_VELOCITY, TwistStamped, queue_size=10)
        self.subscriber = rospy.Subscriber(
            topics.KEYBOARD_VELOCITY, Twist, self.callback
        )
        rospy.loginfo(
            "Keyboard bridge started: " + topics.KEYBOARD_VELOCITY + " -> " + topics.COMMAND_VELOCITY
        )

    def callback(self, msg):
        """Forward the received command with a timestamp."""
        command = TwistStamped()
        command.header.stamp = rospy.Time.now()
        command.header.frame_id = "base_link"
        command.twist = msg
        self.publisher.publish(command)


if __name__ == "__main__":
    rospy.init_node("keyboard_bridge")
    KeyboardBridge()
    rospy.spin()
