#!/usr/bin/env python3

import threading

import rospy
import ros_topics as topics
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Bool
from navigation_utils import DroneFeedback, has_arrived, xyz


class PathFollower:

    def __init__(self):
        self.path = []
        self.current_waypoint = 0
        self.state = "IDLE"
        self.segment_start = None
        self.segment_end = None
        self.segment_stamp = None
        self.lock = threading.Lock()

        self.cruise_altitude = rospy.get_param("~cruise_altitude", 2.0)

        self.segment_pub = rospy.Publisher(topics.PATH_SEGMENT, Path, queue_size=1)
        self.path_done_pub = rospy.Publisher(topics.PATH_DONE, Bool, queue_size=1, latch=True)
        self.feedback = DroneFeedback()

        rospy.Subscriber(topics.ASTAR_PATH, Path, self.path_callback, queue_size=1)
        self.publish_path_done(False)
        rospy.Timer(rospy.Duration(0.1), self.update)

        rospy.loginfo("Segment path follower started.")

    def publish_path_done(self, value):
        self.path_done_pub.publish(Bool(data=value))

    def path_callback(self, msg):
        if len(msg.poses) < 2:
            rospy.logwarn("Path follower received an invalid path.")
            return

        with self.lock:
            self.path = [(p.pose.position.x, p.pose.position.y, self.cruise_altitude)
                         for p in msg.poses]
            self.current_waypoint = 0
            self.state = "ASCEND"
            self.segment_start = None
            self.segment_end = None
            self.segment_stamp = None
            self.publish_path_done(False)
            rospy.loginfo("New A* path: " + str(len(self.path)) + " waypoints")

    def set_segment(self, start, end):
        self.segment_start = start
        self.segment_end = end
        self.segment_stamp = rospy.Time.now()

    def publish_segment(self):
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = self.segment_stamp

        for point in (self.segment_start, self.segment_end):
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = point
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)

        self.segment_pub.publish(msg)

    def update(self, _event):
        with self.lock:
            self.follow_path()

    def follow_path(self):
        if self.state == "IDLE":
            return

        feedback = self.feedback.read()
        if feedback is None:
            return

        pose, velocity = feedback
        position = xyz(pose.position)

        # Rise at a fixed XY position instead of moving the ascent goal with the drone.
        if self.segment_end is None:
            ascent = (position[0], position[1], self.cruise_altitude)
            self.set_segment(ascent, ascent)

        # Every segment must finish with both position and velocity in tolerance.
        if has_arrived(position, self.segment_end, velocity):
            if self.state == "ASCEND":
                self.state = "JOIN_PATH"
                self.set_segment(self.segment_end, self.path[0])
                rospy.loginfo("Cruise altitude reached; joining the planned path.")
            elif self.state == "JOIN_PATH":
                self.state = "FOLLOW_PATH"
                self.current_waypoint = 1
                self.set_segment(self.path[0], self.path[1])
            else:
                rospy.loginfo("Reached waypoint " + str(self.current_waypoint)
                              + "/" + str(len(self.path) - 1))
                self.current_waypoint += 1
                if self.current_waypoint >= len(self.path):
                    self.finish_path()
                    return

                self.set_segment(self.path[self.current_waypoint - 1],
                                 self.path[self.current_waypoint])

        self.publish_segment()

    def finish_path(self):
        self.state = "IDLE"
        self.publish_path_done(True)
        rospy.loginfo("A* path complete; drone has settled at the destination.")


if __name__ == "__main__":
    rospy.init_node("path_follower")
    PathFollower()
    rospy.spin()
