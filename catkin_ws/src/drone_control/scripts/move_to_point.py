#!/usr/bin/env python3

import math
import threading

import rospy
import ros_topics as topics
from geometry_msgs.msg import Point, Twist, TwistStamped
from nav_msgs.msg import Path
from tf.transformations import euler_from_quaternion
from navigation_utils import (DroneFeedback, STOP_HORIZONTAL_TOLERANCE,
                              STOP_VERTICAL_TOLERANCE, has_arrived,
                              lookahead_point, xyz)

DISTANCE_TO_SLOW_DOWN = 5.0
FINAL_APPROACH_DISTANCE = 3.0
YAW_GAIN = 0.8
VERTICAL_GAIN = 0.8

BRAKE_DISTANCE = 0.5
BRAKE_MIN_SPEED = 0.4
BRAKE_RELEASE_SPEED = 0.15
BRAKE_DURATION = 0.2
BRAKE_COOLDOWN = 0.5
BRAKE_GAIN = 1.0
# Must match maxHorizontalSpeed in DroneFlightController (m/s).
MAX_HORIZONTAL_SPEED = 3.0


class MoveToPoint:

    def __init__(self):
        self.goal = None
        self.segment_start = None
        self.last_segment_key = None
        self.arrived = False
        self.last_arrived_goal = None
        self.last_arrived_time = 0.0
        self.brake_until = 0.0
        self.next_brake_time = 0.0
        self.lock = threading.Lock()
        self.paused = False
        self.resume_pending = False

        self.lookahead_distance = max(
            0.01, rospy.get_param("~lookahead_distance", 0.75))
        self.face_travel_direction = rospy.get_param("~face_travel_direction",
                                                     True)
        self.enable_counter_braking = rospy.get_param(
            "~enable_counter_braking", False)

        self.cmd_pub = rospy.Publisher(topics.COMMAND_VELOCITY,
                                       TwistStamped,
                                       queue_size=1)
        self.resume_pub = rospy.Publisher(topics.RESUME, TwistStamped, queue_size=1)
        self.feedback = DroneFeedback()

        rospy.Subscriber(topics.MOVEMENT_GOAL,
                         Point,
                         self.goal_callback,
                         queue_size=1)
        rospy.Subscriber(topics.PATH_SEGMENT,
                         Path,
                         self.segment_callback,
                         queue_size=1)
        rospy.Timer(rospy.Duration(0.05), self.update)

        rospy.loginfo("Omnidirectional move_to_point controller started.")

    def goal_callback(self, msg):
        new_goal = xyz(msg)
        with self.lock:
            if self.paused or self.resume_pending:
                return
            if self.segment_start is None:
                if self.goal is not None and self.goal_distance(
                        self.goal, new_goal) < 0.01:
                    return
                if (self.last_arrived_goal is not None
                        and rospy.get_time() - self.last_arrived_time < 0.5
                        and self.goal_distance(self.last_arrived_goal,
                                               new_goal) < 0.01):
                    return

            self.set_goal(new_goal, None)

    def segment_callback(self, msg):
        if not msg.poses:
            with self.lock:
                self.paused = True
                self.resume_pending = False
                self.goal = None
                self.segment_start = None
                self.brake_until = 0.0
                self.publish_stop()
            return

        if len(msg.poses) != 2:
            rospy.logwarn(
                "Expected exactly two poses in the active path segment.")
            return

        start = xyz(msg.poses[0].pose.position)
        end = xyz(msg.poses[1].pose.position)
        key = (msg.header.stamp.to_nsec(), start, end)
        with self.lock:
            # Repeated segment messages keep delivery reliable without rearming an old goal.
            if key == self.last_segment_key:
                return
            self.last_segment_key = key
            if self.paused:
                self.resume_pending = True
                self.paused = False
            self.set_goal(end, start)

    def set_goal(self, goal, segment_start):
        self.goal = goal
        self.segment_start = segment_start
        self.arrived = False
        self.brake_until = 0.0
        self.next_brake_time = 0.0
        rospy.loginfo("New goal: " + str(goal))

    def update(self, _event):
        with self.lock:
            self.update_command()

    def update_command(self):
        feedback = self.feedback.read()
        if self.paused or self.goal is None or feedback is None:
            self.brake_until = 0.0
            self.publish_stop()
            return

        pose, velocity = feedback
        position = xyz(pose.position)
        dx = self.goal[0] - position[0]
        dy = self.goal[1] - position[1]
        dz = self.goal[2] - position[2]
        horizontal_distance = math.hypot(dx, dy)

        if has_arrived(position, self.goal, velocity):
            self.brake_until = 0.0
            self.publish_command(Twist())
            if not self.arrived:
                self.arrived = True
                rospy.loginfo("Arrived and settled at " + str(self.goal))

            # Hold an active segment endpoint until the follower sends the next segment. Direct
            # goals keep their original completion behavior.
            if self.segment_start is None:
                self.last_arrived_goal = self.goal
                self.last_arrived_time = rospy.get_time()
                self.goal = None
            return

        if self.arrived:
            self.arrived = False

        cmd = Twist()
        if horizontal_distance > STOP_HORIZONTAL_TOLERANCE:
            self.control_horizontal(cmd, pose, position, horizontal_distance)

        if abs(dz) > STOP_VERTICAL_TOLERANCE:
            cmd.linear.z = self.clamp(VERTICAL_GAIN * dz)

        # Unity now handles braking and position holding for zero horizontal commands.
        if self.enable_counter_braking:
            self.control_braking(cmd, pose, velocity, horizontal_distance)
        self.publish_command(cmd)

    def control_braking(self, cmd, pose, velocity, horizontal_distance):
        now = rospy.get_time()
        horizontal_speed = math.hypot(velocity[0], velocity[1])

        # Start a short braking interval only when close and moving quickly enough.
        if (horizontal_distance <= BRAKE_DISTANCE
                and horizontal_speed >= BRAKE_MIN_SPEED
                and now >= self.next_brake_time):
            self.brake_until = now + BRAKE_DURATION
            self.next_brake_time = self.brake_until + BRAKE_COOLDOWN
            rospy.loginfo("Active braking: speed=" +
                          str(round(horizontal_speed, 2)) + " m/s")

        if now < self.brake_until:
            if horizontal_speed <= BRAKE_RELEASE_SPEED:
                self.brake_until = now
            else:
                self.apply_braking(cmd, pose, velocity)

    def apply_braking(self, cmd, pose, velocity):
        orientation = pose.orientation
        _, _, current_yaw = euler_from_quaternion(
            [orientation.x, orientation.y, orientation.z, orientation.w])

        # Brake opposite the measured world-space velocity, not the goal direction.
        braking_yaw = math.atan2(-velocity[1], -velocity[0])
        braking_angle = self.normalize_angle(braking_yaw - current_yaw)
        horizontal_speed = math.hypot(velocity[0], velocity[1])
        braking_scale = min(
            1.0, BRAKE_GAIN * horizontal_speed / MAX_HORIZONTAL_SPEED)

        cmd.linear.x = braking_scale * math.cos(braking_angle)
        cmd.linear.y = braking_scale * math.sin(braking_angle)
        cmd.angular.z = 0.0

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

        # Slow down for the real endpoint, not the temporary lookahead target. A gentler linear cap
        # near the endpoint helps the drone settle in tolerance.
        speed_scale = min(
            1.0, math.sqrt(horizontal_distance / DISTANCE_TO_SLOW_DOWN),
            horizontal_distance / FINAL_APPROACH_DISTANCE)

        # FLU: positive x is forward, positive y is left.
        cmd.linear.x = speed_scale * math.cos(movement_angle)
        cmd.linear.y = speed_scale * math.sin(movement_angle)

        # Follow the segment heading without rotating toward every lateral correction. Direct
        # pickup/drop goals deliberately keep their existing orientation.
        if self.face_travel_direction and self.segment_start is not None:
            segment_dx = self.goal[0] - self.segment_start[0]
            segment_dy = self.goal[1] - self.segment_start[1]
            if math.hypot(segment_dx, segment_dy) > 1e-6:
                desired_yaw = math.atan2(segment_dy, segment_dx)
                yaw_error = self.normalize_angle(desired_yaw - current_yaw)
                cmd.angular.z = self.clamp(YAW_GAIN * yaw_error)

    def publish_command(self, cmd, allow_resume=True):
        msg = TwistStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "base_link"
        msg.twist = cmd

        if allow_resume and self.resume_pending:
            # Send the first valid detour command together with the release.
            self.resume_pub.publish(msg)
            self.resume_pending = False
            rospy.loginfo("Sent emergency brake release with detour command.")
        else:
            self.cmd_pub.publish(msg)

    def publish_stop(self):
        self.publish_command(Twist(), allow_resume=False)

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
