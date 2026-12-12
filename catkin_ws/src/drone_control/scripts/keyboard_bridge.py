#!/usr/bin/env python2

import rospy
from geometry_msgs.msg import Twist


class KeyboardBridge:
    """Relays keyboard Twist messages to the drone's movement command topic."""

    def __init__(self):
        self.publisher = rospy.Publisher("/drone/velocity", Twist, queue_size=10)
        self.subscriber = rospy.Subscriber(
            "/drone/cmd_keyboard_vel", Twist, self.callback
        )
        rospy.loginfo(
            "Keyboard bridge started: /drone/cmd_keyboard_vel -> /drone/velocity"
        )

    def callback(self, msg):
        """Forward the received command unchanged."""
        self.publisher.publish(msg)


if __name__ == "__main__":
    rospy.init_node("keyboard_bridge")
    KeyboardBridge()
    rospy.spin()
