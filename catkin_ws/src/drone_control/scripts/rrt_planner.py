#!/usr/bin/env python3

import math
import random

import rospy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path


class RRTNode:
    def __init__(self):
        self.map_msg = None
        self.pose_msg = None
        self.path = []
        self.current_waypoint_index = 0
        self.goal = None
        self.path_ready = False

        self.max_iterations = rospy.get_param("~max_iterations", 5000)
        self.step_size = rospy.get_param("~step_size", 1.0)
        self.goal_threshold = rospy.get_param("~goal_threshold", 1.0)
        self.goal_sample_rate = rospy.get_param(
            "~goal_sample_rate",
            0.15,
        )
        self.waypoint_threshold = rospy.get_param(
            "~waypoint_threshold",
            0.4,
        )

        rospy.Subscriber(
            "/map",
            OccupancyGrid,
            self.map_callback,
            queue_size=1,
        )

        rospy.Subscriber(
            "/drone/pose",
            PoseStamped,
            self.pose_callback,
            queue_size=1,
        )

        # RViz's "2D Nav Goal" publishes this topic.
        rospy.Subscriber(
            "/move_base_simple/goal",
            PoseStamped,
            self.goal_callback,
            queue_size=1,
        )

        # Existing move_to_point.py subscribes to this topic.
        self.waypoint_pub = rospy.Publisher(
            "/drone/goal",
            Point,
            queue_size=1,
        )

        self.path_pub = rospy.Publisher(
            "/drone/rrt_path",
            Path,
            queue_size=1,
            latch=True,
        )

        rospy.Timer(
            rospy.Duration(0.1),
            self.follow_path,
        )

        rospy.loginfo("ROS RRT planner started.")

    def map_callback(self, msg):
        self.map_msg = msg

    def pose_callback(self, msg):
        self.pose_msg = msg

    def goal_callback(self, msg):
        if self.map_msg is None:
            rospy.logwarn("Cannot plan yet: no map received.")
            return

        if self.pose_msg is None:
            rospy.logwarn("Cannot plan yet: no drone pose received.")
            return

        self.goal = (
            msg.pose.position.x,
            msg.pose.position.y,
        )

        start = (
            self.pose_msg.pose.position.x,
            self.pose_msg.pose.position.y,
        )

        rospy.loginfo(
            "Planning RRT path from %s to %s",
            start,
            self.goal,
        )

        self.path = self.plan(start, self.goal)

        if not self.path:
            self.path_ready = False
            rospy.logwarn("RRT could not find a path.")
            return

        self.path_ready = True
        self.current_waypoint_index = 0

        self.publish_path(self.path)

        rospy.loginfo(
            "RRT found a path with %d waypoints.",
            len(self.path),
        )

    def plan(self, start, goal):
        if not self.is_free_world(start[0], start[1]):
            rospy.logwarn("RRT start position is occupied.")
            return []

        if not self.is_free_world(goal[0], goal[1]):
            rospy.logwarn("RRT goal position is occupied.")
            return []

        nodes = [
            {
                "x": start[0],
                "y": start[1],
                "parent": -1,
            }
        ]

        for _ in range(self.max_iterations):
            sample = self.sample_position(goal)

            nearest_index = self.nearest_node(nodes, sample)
            nearest = nodes[nearest_index]

            new_point = self.steer(
                (nearest["x"], nearest["y"]),
                sample,
            )

            if not self.is_free_world(
                new_point[0],
                new_point[1],
            ):
                continue

            if not self.segment_is_free(
                (nearest["x"], nearest["y"]),
                new_point,
            ):
                continue

            nodes.append(
                {
                    "x": new_point[0],
                    "y": new_point[1],
                    "parent": nearest_index,
                }
            )

            new_index = len(nodes) - 1

            if (
                self.distance(new_point, goal)
                <= self.goal_threshold
                and self.segment_is_free(new_point, goal)
            ):
                nodes.append(
                    {
                        "x": goal[0],
                        "y": goal[1],
                        "parent": new_index,
                    }
                )

                return self.build_path(
                    nodes,
                    len(nodes) - 1,
                )

        return []

    def sample_position(self, goal):
        if random.random() < self.goal_sample_rate:
            return goal

        info = self.map_msg.info

        map_width = info.width * info.resolution
        map_height = info.height * info.resolution

        x = random.uniform(
            info.origin.position.x,
            info.origin.position.x + map_width,
        )

        y = random.uniform(
            info.origin.position.y,
            info.origin.position.y + map_height,
        )

        return x, y

    def nearest_node(self, nodes, point):
        nearest_index = 0
        nearest_distance = float("inf")

        for index, node in enumerate(nodes):
            distance = self.distance(
                (node["x"], node["y"]),
                point,
            )

            if distance < nearest_distance:
                nearest_distance = distance
                nearest_index = index

        return nearest_index

    def steer(self, source, target):
        dx = target[0] - source[0]
        dy = target[1] - source[1]

        distance = math.sqrt(dx * dx + dy * dy)

        if distance <= self.step_size:
            return target

        scale = self.step_size / distance

        return (
            source[0] + dx * scale,
            source[1] + dy * scale,
        )

    def distance(self, a, b):
        return math.hypot(
            b[0] - a[0],
            b[1] - a[1],
        )

    def world_to_grid(self, x, y):
        info = self.map_msg.info

        grid_x = int(
            math.floor(
                (x - info.origin.position.x)
                / info.resolution
            )
        )

        grid_y = int(
            math.floor(
                (y - info.origin.position.y)
                / info.resolution
            )
        )

        return grid_x, grid_y

    def is_free_grid(self, grid_x, grid_y):
        info = self.map_msg.info

        if grid_x < 0 or grid_x >= info.width:
            return False

        if grid_y < 0 or grid_y >= info.height:
            return False

        index = grid_y * info.width + grid_x
        occupancy = self.map_msg.data[index]

        # Treat unknown cells as occupied for safety.
        if occupancy < 0:
            return False

        return occupancy < 50

    def is_free_world(self, x, y):
        grid_x, grid_y = self.world_to_grid(x, y)
        return self.is_free_grid(grid_x, grid_y)

    def segment_is_free(self, start, end):
        distance = self.distance(start, end)

        resolution = self.map_msg.info.resolution
        sample_spacing = max(resolution * 0.5, 0.05)

        samples = max(
            1,
            int(math.ceil(distance / sample_spacing)),
        )

        for index in range(samples + 1):
            ratio = float(index) / float(samples)

            x = start[0] + ratio * (end[0] - start[0])
            y = start[1] + ratio * (end[1] - start[1])

            if not self.is_free_world(x, y):
                return False

        return True

    def build_path(self, nodes, goal_index):
        reverse_path = []
        current_index = goal_index

        while current_index >= 0:
            node = nodes[current_index]

            reverse_path.append(
                (
                    node["x"],
                    node["y"],
                )
            )

            current_index = node["parent"]

        reverse_path.reverse()

        # Remove unnecessary intermediate points.
        path = [reverse_path[0]]

        for index in range(1, len(reverse_path) - 1):
            previous = path[-1]
            next_point = reverse_path[index + 1]

            if not self.segment_is_free(previous, next_point):
                path.append(reverse_path[index])

        path.append(reverse_path[-1])

        return path

    def publish_path(self, path):
        msg = Path()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = self.map_msg.header.frame_id or "map"

        for x, y in path:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = self.pose_msg.pose.position.z
            pose.pose.orientation.w = 1.0

            msg.poses.append(pose)

        self.path_pub.publish(msg)

    def follow_path(self, _event):
        if not self.path_ready:
            return

        if self.pose_msg is None:
            return

        if self.current_waypoint_index >= len(self.path):
            self.path_ready = False
            rospy.loginfo("RRT path completed.")
            return

        waypoint = self.path[self.current_waypoint_index]

        current_position = (
            self.pose_msg.pose.position.x,
            self.pose_msg.pose.position.y,
        )

        if (
            self.distance(current_position, waypoint)
            <= self.waypoint_threshold
        ):
            rospy.loginfo(
                "Reached waypoint %d/%d",
                self.current_waypoint_index + 1,
                len(self.path),
            )

            self.current_waypoint_index += 1

            if self.current_waypoint_index >= len(self.path):
                self.path_ready = False
                rospy.loginfo("RRT path completed.")
                return

            waypoint = self.path[self.current_waypoint_index]

        msg = Point()
        msg.x = waypoint[0]
        msg.y = waypoint[1]
        msg.z = self.pose_msg.pose.position.z

        self.waypoint_pub.publish(msg)


if __name__ == "__main__":
    rospy.init_node("rrt_planner")
    RRTNode()
    rospy.spin()