#!/usr/bin/env python3

import math
import threading

import rospy
import ros_topics as topics
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Path
from std_msgs.msg import Bool
from tf.transformations import euler_from_quaternion
from navigation_utils import (DroneFeedback, STOP_HORIZONTAL_TOLERANCE,
                              STOP_VERTICAL_TOLERANCE, has_arrived, lookahead_point, xyz)


DISTANCE_TO_SLOW_DOWN = 3.0
FINAL_APPROACH_DISTANCE = 1.0
YAW_GAIN = 0.8
VERTICAL_GAIN = 0.8


class MoveToPoint:

    def __init__(self):
        self.goal = None
        self.segment_start = None
        self.last_segment_key = None
        self.arrived = False
        self.last_arrived_goal = None
        self.last_arrived_time = 0.0
        self.lock = threading.Lock()

        self.lookahead_distance = max(0.01, rospy.get_param("~lookahead_distance", 0.75))
        self.face_travel_direction = rospy.get_param("~face_travel_direction", True)

        self.cmd_pub = rospy.Publisher(topics.COMMAND_VELOCITY, Twist, queue_size=1)
        self.arrived_pub = rospy.Publisher(topics.ARRIVED, Bool, queue_size=1, latch=True)
        self.feedback = DroneFeedback()

        rospy.Subscriber(topics.MOVEMENT_GOAL, Point, self.goal_callback, queue_size=1)
        rospy.Subscriber(topics.PATH_SEGMENT, Path, self.segment_callback, queue_size=1)
        self.arrived_pub.publish(Bool(data=False))
        rospy.Timer(rospy.Duration(0.05), self.update)

        rospy.loginfo("Omnidirectional move_to_point controller started.")

    def goal_callback(self, msg):
        new_goal = xyz(msg)
        with self.lock:
            if self.segment_start is None:
                if self.goal is not None and self.goal_distance(self.goal, new_goal) < 0.01:
                    return
                if (self.last_arrived_goal is not None
                        and rospy.get_time() - self.last_arrived_time < 0.5
                        and self.goal_distance(self.last_arrived_goal, new_goal) < 0.01):
                    return

            self.set_goal(new_goal, None)

    def segment_callback(self, msg):
        if len(msg.poses) != 2:
            rospy.logwarn("Expected exactly two poses in the active path segment.")
            return

        start = xyz(msg.poses[0].pose.position)
        end = xyz(msg.poses[1].pose.position)
        key = (msg.header.stamp.to_nsec(), start, end)
        with self.lock:
            # Repeated segment messages keep delivery reliable without rearming an old goal.
            if key == self.last_segment_key:
                return
            self.last_segment_key = key
            self.set_goal(end, start)

    def set_goal(self, goal, segment_start):
        self.goal = goal
        self.segment_start = segment_start
        self.arrived = False
        self.arrived_pub.publish(Bool(data=False))
        rospy.loginfo("New goal: " + str(goal))

    def update(self, _event):
        with self.lock:
            self.update_command()

    def update_command(self):
        feedback = self.feedback.read()
        if self.goal is None or feedback is None:
            self.publish_stop()
            return

        pose, velocity = feedback
        position = xyz(pose.position)
        dx = self.goal[0] - position[0]
        dy = self.goal[1] - position[1]
        dz = self.goal[2] - position[2]
        horizontal_distance = math.hypot(dx, dy)

        if has_arrived(position, self.goal, velocity):
            self.publish_stop()
            if not self.arrived:
                self.arrived = True
                self.arrived_pub.publish(Bool(data=True))
                rospy.loginfo("Arrived and settled at " + str(self.goal))

            # Hold an active segment endpoint until the follower sends the next segment.
            # Direct goals keep their original completion behavior.
            if self.segment_start is None:
                self.last_arrived_goal = self.goal
                self.last_arrived_time = rospy.get_time()
                self.goal = None
            return

        if self.arrived:
            self.arrived = False
            self.arrived_pub.publish(Bool(data=False))

        cmd = Twist()
        if horizontal_distance > STOP_HORIZONTAL_TOLERANCE:
            self.control_horizontal(cmd, pose, position, horizontal_distance)

        if abs(dz) > STOP_VERTICAL_TOLERANCE:
            cmd.linear.z = self.clamp(VERTICAL_GAIN * dz)

        self.cmd_pub.publish(cmd)

    def control_horizontal(self, cmd, pose, position, horizontal_distance):
        target = self.goal
        if self.segment_start is not None:
            target = lookahead_point(position, self.segment_start, self.goal,
                                     self.lookahead_distance)

        move_dx = target[0] - position[0]
        move_dy = target[1] - position[1]
        if math.hypot(move_dx, move_dy) < 1e-6:
            return

        orientation = pose.orientation
        _, _, current_yaw = euler_from_quaternion(
            [orientation.x, orientation.y, orientation.z, orientation.w])
        movement_yaw = math.atan2(move_dy, move_dx)
        movement_angle = self.normalize_angle(movement_yaw - current_yaw)

        # Slow down for the real endpoint, not the temporary lookahead target.
        # A gentler linear cap near the endpoint helps the drone settle in tolerance.
        speed_scale = min(1.0, math.sqrt(horizontal_distance / DISTANCE_TO_SLOW_DOWN),
                          horizontal_distance / FINAL_APPROACH_DISTANCE)

        # FLU: positive x is forward, positive y is left.
        cmd.linear.x = speed_scale * math.cos(movement_angle)
        cmd.linear.y = speed_scale * math.sin(movement_angle)

        # Follow the segment heading without rotating toward every lateral correction.
        # Direct pickup/drop goals deliberately keep their existing orientation.
        if self.face_travel_direction and self.segment_start is not None:
            segment_dx = self.goal[0] - self.segment_start[0]
            segment_dy = self.goal[1] - self.segment_start[1]
            if math.hypot(segment_dx, segment_dy) > 1e-6:
                desired_yaw = math.atan2(segment_dy, segment_dx)
                yaw_error = self.normalize_angle(desired_yaw - current_yaw)
                cmd.angular.z = self.clamp(YAW_GAIN * yaw_error)

    def publish_stop(self):
        self.cmd_pub.publish(Twist())

    @staticmethod
    def normalize_angle(angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def clamp(value):
        return max(-1.0, min(1.0, value))

    @staticmethod
    def goal_distance(a, b):
        return math.sqrt(sum((x - y)**2 for x, y in zip(a, b)))


if __name__ == "__main__":
    rospy.init_node("move_to_point")
    MoveToPoint()
    rospy.spin()
