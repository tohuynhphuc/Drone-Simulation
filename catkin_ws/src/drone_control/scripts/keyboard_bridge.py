#!/usr/bin/env python2

import rospy
from geometry_msgs.msg import Twist


class KeyboardBridge:
    def __init__(self):
        self.publisher = rospy.Publisher(
            "/drone/cmd_vel",
            Twist,
            queue_size=10
        )

        self.subscriber = rospy.Subscriber(
            "/drone/cmd_keyboard_vel",
            Twist,
            self.callback
        )

        rospy.loginfo(
            "Keyboard bridge started: "
            "/drone/cmd_keyboard_vel -> /drone/cmd_vel"
        )

    def callback(self, msg):
        self.publisher.publish(msg)


if __name__ == "__main__":
    rospy.init_node("keyboard_bridge")
    KeyboardBridge()
    rospy.spin()
