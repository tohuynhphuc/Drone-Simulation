#!/usr/bin/env python2

import math
import rospy

from geometry_msgs.msg import Point, PoseStamped, Twist
from std_msgs.msg import Bool
from tf.transformations import euler_from_quaternion


# ================================================================
# POSITION TOLERANCES
# ================================================================

STOP_HORIZONTAL = 0.12
STOP_VERTICAL = 0.08


# ================================================================
# SPEED
# ================================================================

SLOW_DISTANCE = 1.25

MAX_HORIZONTAL_SPEED = 0.8
MAX_VERTICAL_SPEED = 0.45
MAX_YAW_COMMAND = 0.7


# ================================================================
# GAINS
# ================================================================

YAW_GAIN = 0.8
VERTICAL_GAIN = 0.8

YAW_TOLERANCE = math.radians(5.0)


class MoveToPoint:
    def __init__(self):

        self.goal = None
        self.pose = None

        self.last_arrived_goal = None
        self.last_arrived_time = rospy.Time(0)


        self.cmd_pub = rospy.Publisher(
            "/drone/cmd_vel",
            Twist,
            queue_size=1
        )


        self.arrived_pub = rospy.Publisher(
            "/drone/arrived",
            Bool,
            queue_size=1,
            latch=True
        )


        rospy.Subscriber(
            "/drone/goal",
            Point,
            self.goal_callback,
            queue_size=1
        )


        rospy.Subscriber(
            "/drone/pose",
            PoseStamped,
            self.pose_callback,
            queue_size=1
        )


        rospy.Timer(
            rospy.Duration(0.05),
            self.update
        )


        self.arrived_pub.publish(
            Bool(data=False)
        )


        rospy.loginfo(
            "Hard-turn move_to_point controller started."
        )


    # ============================================================
    # CALLBACKS
    # ============================================================

    def pose_callback(self, msg):
        self.pose = msg


    def goal_callback(self, msg):

        new_goal = (
            msg.x,
            msg.y,
            msg.z
        )


        # Ignore repeated persistent goal.
        if self.goal is not None:

            if self.goal_distance(
                self.goal,
                new_goal
            ) < 0.01:

                return


        # Avoid immediately rearming the exact same goal
        # after arrival.
        if self.last_arrived_goal is not None:

            since_arrival = (
                rospy.Time.now()
                - self.last_arrived_time
            ).to_sec()


            if (
                since_arrival < 0.5
                and
                self.goal_distance(
                    self.last_arrived_goal,
                    new_goal
                ) < 0.01
            ):
                return


        self.goal = new_goal


        self.arrived_pub.publish(
            Bool(data=False)
        )


        rospy.loginfo(
            "New goal: x=%.2f y=%.2f z=%.2f",
            self.goal[0],
            self.goal[1],
            self.goal[2]
        )


    # ============================================================
    # MAIN CONTROLLER
    # ============================================================

    def update(self, _event):

        if self.goal is None:

            self.publish_stop()

            return


        if self.pose is None:

            self.publish_stop()

            return


        current = self.pose.pose.position


        goal_x = self.goal[0]
        goal_y = self.goal[1]
        goal_z = self.goal[2]


        dx = goal_x - current.x
        dy = goal_y - current.y
        dz = goal_z - current.z


        horizontal_distance = math.hypot(
            dx,
            dy
        )


        vertical_distance = abs(
            dz
        )


        cmd = Twist()


        # ========================================================
        # ARRIVED
        # ========================================================

        if (
            horizontal_distance <= STOP_HORIZONTAL
            and
            vertical_distance <= STOP_VERTICAL
        ):

            self.publish_stop()


            self.arrived_pub.publish(
                Bool(data=True)
            )


            rospy.loginfo(
                "ARRIVED "
                "(horizontal=%.3f vertical=%.3f)",
                horizontal_distance,
                vertical_distance
            )


            self.last_arrived_goal = (
                goal_x,
                goal_y,
                goal_z
            )


            self.last_arrived_time = (
                rospy.Time.now()
            )


            self.goal = None

            return


        # ========================================================
        # VERTICAL-ONLY MOVEMENT
        #
        # Important for pickup / rise.
        # ========================================================

        if horizontal_distance <= STOP_HORIZONTAL:

            cmd.linear.x = 0.0
            cmd.linear.y = 0.0

            cmd.angular.z = 0.0


            cmd.linear.z = self.clamp(
                VERTICAL_GAIN * dz,
                -MAX_VERTICAL_SPEED,
                MAX_VERTICAL_SPEED
            )


            self.cmd_pub.publish(
                cmd
            )


            rospy.loginfo_throttle(
                1.0,
                "Vertical-only move: "
                "current_z=%.2f target_z=%.2f",
                current.z,
                goal_z
            )


            return


        # ========================================================
        # CALCULATE HEADING
        # ========================================================

        desired_yaw = math.atan2(
            dy,
            dx
        )


        current_yaw = self.get_current_yaw()


        yaw_error = self.normalize_angle(
            desired_yaw
            - current_yaw
        )


        # ========================================================
        # HARD TURN FIRST
        # ========================================================

        if abs(yaw_error) > YAW_TOLERANCE:

            cmd.linear.x = 0.0
            cmd.linear.y = 0.0
            cmd.linear.z = 0.0


            cmd.angular.z = self.clamp(
                YAW_GAIN * yaw_error,
                -MAX_YAW_COMMAND,
                MAX_YAW_COMMAND
            )


            self.cmd_pub.publish(
                cmd
            )


            return


        # ========================================================
        # MOVE FORWARD AFTER ALIGNMENT
        # ========================================================

        speed_scale = min(
            1.0,
            horizontal_distance
            / SLOW_DISTANCE
        )


        cmd.linear.x = (
            MAX_HORIZONTAL_SPEED
            * speed_scale
        )


        cmd.linear.y = 0.0
        cmd.angular.z = 0.0


        # ========================================================
        # ALTITUDE WHILE MOVING
        # ========================================================

        if vertical_distance > STOP_VERTICAL:

            cmd.linear.z = self.clamp(
                VERTICAL_GAIN * dz,
                -MAX_VERTICAL_SPEED,
                MAX_VERTICAL_SPEED
            )

        else:

            cmd.linear.z = 0.0


        self.cmd_pub.publish(
            cmd
        )


    # ============================================================
    # STOP
    # ============================================================

    def publish_stop(self):

        cmd = Twist()

        cmd.linear.x = 0.0
        cmd.linear.y = 0.0
        cmd.linear.z = 0.0

        cmd.angular.x = 0.0
        cmd.angular.y = 0.0
        cmd.angular.z = 0.0


        self.cmd_pub.publish(
            cmd
        )


    # ============================================================
    # HELPERS
    # ============================================================

    def get_current_yaw(self):

        orientation = (
            self.pose.pose.orientation
        )


        quaternion = [
            orientation.x,
            orientation.y,
            orientation.z,
            orientation.w
        ]


        _, _, yaw = euler_from_quaternion(
            quaternion
        )


        return yaw


    @staticmethod
    def normalize_angle(angle):

        return math.atan2(
            math.sin(angle),
            math.cos(angle)
        )


    @staticmethod
    def clamp(
        value,
        minimum,
        maximum
    ):

        return max(
            minimum,
            min(
                maximum,
                value
            )
        )


    @staticmethod
    def goal_distance(a, b):

        return math.sqrt(
            (a[0] - b[0]) ** 2
            +
            (a[1] - b[1]) ** 2
            +
            (a[2] - b[2]) ** 2
        )


if __name__ == "__main__":

    rospy.init_node(
        "move_to_point"
    )

    MoveToPoint()

    rospy.spin()
