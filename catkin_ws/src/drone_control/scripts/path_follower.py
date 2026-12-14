#!/usr/bin/env python3

import math
import threading

import rospy
import ros_topics as topics
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import PointCloud
from std_msgs.msg import Bool
from drone_control.srv import ReplanSegment
from navigation_utils import (DroneFeedback, STOP_HORIZONTAL_SPEED, STOP_VERTICAL_SPEED,
                              has_arrived, xyz)


class PathFollower:

    def __init__(self):
        self.path = []
        self.current_waypoint = 0
        self.state = "IDLE"
        self.segment_start = None
        self.segment_end = None
        self.segment_stamp = None
        self.lock = threading.Lock()
        self.blocked_cloud = None
        self.blocked_index = None
        self.blocked_target = None
        self.stopped_since = None
        self.replan_attempted = False

        self.cruise_altitude = rospy.get_param("~cruise_altitude", 2.0)

        self.segment_pub = rospy.Publisher(topics.PATH_SEGMENT, Path, queue_size=1)
        self.active_path_pub = rospy.Publisher(topics.ACTIVE_PATH, Path, queue_size=1, latch=True)
        self.path_done_pub = rospy.Publisher(topics.PATH_DONE, Bool, queue_size=1, latch=True)
        self.feedback = DroneFeedback()

        self.replan = rospy.ServiceProxy(topics.REPLAN_SEGMENT, ReplanSegment)
        rospy.Subscriber(topics.ASTAR_PATH, Path, self.path_callback, queue_size=1)
        rospy.Subscriber(topics.OBSTACLE_POINTS, PointCloud, self.obstacle_callback, queue_size=1)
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
            if self.state == "BLOCKED":
                rospy.logwarn("Ignoring new mission path while obstacle recovery is blocked.")
                return
            self.path = [(p.pose.position.x, p.pose.position.y, self.cruise_altitude)
                         for p in msg.poses]
            self.current_waypoint = 0
            self.state = "ASCEND"
            self.segment_start = None
            self.segment_end = None
            self.segment_stamp = None
            self.publish_path_done(False)
            self.publish_active_path()
            rospy.loginfo("New A* path: " + str(len(self.path)) + " waypoints")

    def set_segment(self, start, end):
        self.segment_start = start
        self.segment_end = end
        self.segment_stamp = rospy.Time.now()

    def publish_segment(self):
        self.segment_pub.publish(self.make_path((self.segment_start, self.segment_end),
                                                self.segment_stamp))

    def publish_active_path(self):
        self.active_path_pub.publish(self.make_path(self.path, rospy.Time.now()))

    @staticmethod
    def make_path(points, stamp):
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = stamp

        for point in points:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = point
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)

        return msg

    def obstacle_callback(self, msg):
        with self.lock:
            if self.state == "BLOCKED":
                return

            self.blocked_cloud = msg
            self.blocked_target = None
            self.blocked_index = None
            if self.state in ("JOIN_PATH", "FOLLOW_PATH"):
                self.blocked_index = self.current_waypoint
                self.blocked_target = self.segment_end

            self.state = "BLOCKED"
            self.stopped_since = None
            self.replan_attempted = False
            self.publish_pause()
            rospy.logwarn("Path follower blocked by an obstacle.")

    def publish_pause(self):
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = rospy.Time.now()
        self.segment_pub.publish(msg)

    def recover_path(self):
        self.publish_pause()
        if self.replan_attempted:
            return

        if self.blocked_target is None:
            self.replan_attempted = True
            rospy.logwarn("Obstacle blocked a direct or vertical movement; remaining stopped.")
            return

        feedback = self.feedback.read()
        if feedback is None:
            self.stopped_since = None
            return

        pose, velocity = feedback
        if (math.hypot(velocity[0], velocity[1]) > STOP_HORIZONTAL_SPEED
                or abs(velocity[2]) > STOP_VERTICAL_SPEED):
            self.stopped_since = None
            return

        now = rospy.get_time()
        if self.stopped_since is None:
            self.stopped_since = now
            return
        if now - self.stopped_since < 0.2:
            return

        self.replan_attempted = True
        index = self.blocked_index
        target = self.blocked_target
        try:
            rospy.wait_for_service(topics.REPLAN_SEGMENT, timeout=1.0)
            while True:
                response = self.replan(pose.position, Point(*target), self.blocked_cloud)
                if response.success or response.message != "Current waypoint is obstructed.":
                    break

                rospy.logwarn("Skipping obstructed waypoint " + str(index))
                index += 1
                if index >= len(self.path):
                    # End navigation at the stopped position and release the brake without
                    # moving toward the blocked destination.
                    position = xyz(pose.position)
                    self.path = self.path[:self.blocked_index] + [position]
                    self.current_waypoint = len(self.path) - 1
                    self.set_segment(position, position)
                    self.publish_active_path()
                    self.publish_segment()
                    self.finish_path("Obstructed final waypoint accepted at the stopped position.")
                    return

                target = self.path[index]
        except (rospy.ROSException, rospy.ServiceException) as error:
            rospy.logwarn("Replanning service failed: " + str(error))
            return

        if not response.success or len(response.path.poses) < 2:
            rospy.logwarn("Remaining stopped: " + response.message)
            return

        detour = [xyz(p.pose.position) for p in response.path.poses]
        self.path = self.path[:self.blocked_index] + detour + self.path[index + 1:]
        self.current_waypoint = self.blocked_index + 1
        self.state = "FOLLOW_PATH"
        self.set_segment(detour[0], detour[1])
        self.publish_active_path()
        self.publish_segment()
        rospy.loginfo("Detour inserted; resuming toward the original waypoint.")

    def update(self, _event):
        with self.lock:
            if self.state == "BLOCKED":
                self.recover_path()
            else:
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

    def finish_path(self, message="A* path complete; drone has settled at the destination."):
        self.state = "IDLE"
        self.publish_path_done(True)
        rospy.loginfo(message)


if __name__ == "__main__":
    rospy.init_node("path_follower")
    PathFollower()
    rospy.spin()
