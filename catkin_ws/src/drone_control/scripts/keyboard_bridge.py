#!/usr/bin/env python2

import rospy
from geometry_msgs.msg import Twist


class KeyboardBridge:
    # <chatgpt>
    """Relays keyboard Twist messages to the drone's movement command topic."""
    # </chatgpt>
    def __init__(self):
        self.publisher = rospy.Publisher("/drone/cmd_vel", Twist, queue_size=10)

        self.subscriber = rospy.Subscriber("/drone/cmd_keyboard_vel", Twist, self.callback)

        rospy.loginfo("Keyboard bridge started: " "/drone/cmd_keyboard_vel -> /drone/cmd_vel")

    def callback(self, msg):
        # <chatgpt>
        """Forward the received command unchanged, including zero commands."""
        # Review: this relay does not arbitrate between manual and autonomous commands.
        # Running it with another /drone/cmd_vel publisher can cause conflicting commands.
        # </chatgpt>
        self.publisher.publish(msg)


if __name__ == "__main__":
    rospy.init_node("keyboard_bridge")
    KeyboardBridge()
    rospy.spin()
