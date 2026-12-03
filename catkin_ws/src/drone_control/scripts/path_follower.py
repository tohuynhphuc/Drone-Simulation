#!/usr/bin/env python3

import math
import rospy

from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Bool


class PathFollower:
    def __init__(self):
        self.path = []
        self.pose = None

        self.current_waypoint = 0
        self.active = False
        self.state = "IDLE"

        self.cruise_altitude = rospy.get_param(
            "~cruise_altitude",
            2.0
        )

        # Intermediate waypoint tolerance
        self.waypoint_threshold = rospy.get_param(
            "~waypoint_threshold",
            0.5
        )

        # Final waypoint should be reached more accurately
        self.final_threshold = rospy.get_param(
            "~final_threshold",
            0.30
        )

        self.altitude_threshold = rospy.get_param(
            "~altitude_threshold",
            0.10
        )

        self.goal_pub = rospy.Publisher(
            "/drone/goal",
            Point,
            queue_size=1
        )

        self.path_done_pub = rospy.Publisher(
            "/drone/path_done",
            Bool,
            queue_size=1,
            latch=True
        )

        rospy.Subscriber(
            "/drone/astar_path",
            Path,
            self.path_callback,
            queue_size=1
        )

        rospy.Subscriber(
            "/drone/pose",
            PoseStamped,
            self.pose_callback,
            queue_size=1
        )

        rospy.Timer(
            rospy.Duration(0.1),
            self.update
        )

        self.publish_path_done(False)

        rospy.loginfo("Path follower started.")


    def publish_path_done(self, value):
        msg = Bool()
        msg.data = value
        self.path_done_pub.publish(msg)


    def pose_callback(self, msg):
        self.pose = msg


    def path_callback(self, msg):
        if len(msg.poses) < 2:
            rospy.logwarn(
                "Path follower received an invalid path."
            )
            return

        self.path = msg.poses

        # First A* point is approximately where the drone
        # already is.
        self.current_waypoint = 1

        self.active = True
        self.state = "ASCEND"

        self.publish_path_done(False)

        rospy.loginfo(
            "New A* path received: %d waypoints",
            len(self.path)
        )


    def publish_goal(self, x, y, z):
        msg = Point()

        msg.x = x
        msg.y = y
        msg.z = z

        self.goal_pub.publish(msg)


    def update(self, _event):
        if not self.active:
            return

        if self.pose is None:
            return

        current = self.pose.pose.position

        # --------------------------------------------------
        # FIRST: rise vertically to cruise altitude
        # --------------------------------------------------

        if self.state == "ASCEND":

            self.publish_goal(
                current.x,
                current.y,
                self.cruise_altitude
            )

            altitude_error = abs(
                current.z - self.cruise_altitude
            )

            if altitude_error <= self.altitude_threshold:

                rospy.loginfo(
                    "Cruise altitude reached: %.2f m",
                    current.z
                )

                self.state = "FOLLOW_PATH"

            return

        # --------------------------------------------------
        # FOLLOW A* PATH
        # --------------------------------------------------

        if self.current_waypoint >= len(self.path):
            self.finish_path()
            return

        target = (
            self.path[self.current_waypoint]
            .pose.position
        )

        distance = math.hypot(
            target.x - current.x,
            target.y - current.y
        )

        altitude_error = abs(
            current.z - self.cruise_altitude
        )

        is_final = (
            self.current_waypoint
            == len(self.path) - 1
        )

        if is_final:

            # Final waypoint needs tighter accuracy.
            if (
                distance <= self.final_threshold
                and altitude_error <= self.altitude_threshold
            ):
                rospy.loginfo(
                    "Final A* waypoint reached."
                )

                self.finish_path()
                return

        else:

            if distance <= self.waypoint_threshold:

                rospy.loginfo(
                    "Reached waypoint %d/%d",
                    self.current_waypoint,
                    len(self.path) - 1
                )

                self.current_waypoint += 1

                target = (
                    self.path[self.current_waypoint]
                    .pose.position
                )

        self.publish_goal(
            target.x,
            target.y,
            self.cruise_altitude
        )


    def finish_path(self):
        self.active = False
        self.state = "IDLE"

        self.publish_path_done(True)

        rospy.loginfo(
            "A* PATH COMPLETE — destination reached."
        )


if __name__ == "__main__":
    rospy.init_node("path_follower")

    PathFollower()

    rospy.spin()
