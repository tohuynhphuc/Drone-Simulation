import math

import rospy
import ros_topics as topics
from geometry_msgs.msg import PoseStamped, Vector3Stamped


STOP_HORIZONTAL_TOLERANCE = 0.12
STOP_VERTICAL_TOLERANCE = 0.08
STOP_HORIZONTAL_SPEED = 0.10
STOP_VERTICAL_SPEED = 0.10
FEEDBACK_TIMEOUT = 0.5


def xyz(point):
    return (point.x, point.y, point.z)


def has_arrived(position, goal, velocity):
    return (math.hypot(goal[0] - position[0], goal[1] - position[1]) <= STOP_HORIZONTAL_TOLERANCE
            and abs(goal[2] - position[2]) <= STOP_VERTICAL_TOLERANCE
            and math.hypot(velocity[0], velocity[1]) <= STOP_HORIZONTAL_SPEED
            and abs(velocity[2]) <= STOP_VERTICAL_SPEED)


def lookahead_point(position, start, end, distance):
    """Project onto the finite XY segment and advance along it, never beyond its end."""
    dx = end[0] - start[0]
    dy = end[1] - start[1]
    length = math.hypot(dx, dy)

    if length < 1e-6:
        return end

    ux = dx / length
    uy = dy / length
    projection = (position[0] - start[0]) * ux + (position[1] - start[1]) * uy
    progress = max(0.0, min(length, projection))
    target_progress = min(length, progress + distance)

    return (start[0] + ux * target_progress, start[1] + uy * target_progress, end[2])


class DroneFeedback:
    """Provide pose and measured map-frame velocity only while both are fresh."""

    def __init__(self):
        self.pose = None
        self.velocity = None
        rospy.Subscriber(topics.DRONE_POSE, PoseStamped, self.pose_callback, queue_size=1)
        rospy.Subscriber(topics.ACTUAL_VELOCITY, Vector3Stamped, self.velocity_callback, queue_size=1)

    def pose_callback(self, msg):
        self.pose = (msg.pose, rospy.get_time())

    def velocity_callback(self, msg):
        self.velocity = (xyz(msg.vector), rospy.get_time())

    def read(self):
        pose = self.pose
        velocity = self.velocity
        if pose is None or velocity is None:
            return None

        now = rospy.get_time()
        if now - pose[1] > FEEDBACK_TIMEOUT or now - velocity[1] > FEEDBACK_TIMEOUT:
            return None

        return pose[0], velocity[0]
