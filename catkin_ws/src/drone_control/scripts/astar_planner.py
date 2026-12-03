#!/usr/bin/env python2

import heapq
import math

import rospy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path


class AStarPlanner:
    def __init__(self):
        self.map_msg = None
        self.pose_msg = None

        self.path = []
        self.path_ready = False
        self.current_waypoint_index = 0

        self.max_occupancy = rospy.get_param(
            "~max_occupancy",
            50,
        )

        self.unknown_is_free = rospy.get_param(
            "~unknown_is_free",
            False,
        )

        self.waypoint_threshold = rospy.get_param(
            "~waypoint_threshold",
            0.5,
        )

        self.map_sub = rospy.Subscriber(
            "/map",
            OccupancyGrid,
            self.map_callback,
            queue_size=1,
        )

        self.pose_sub = rospy.Subscriber(
            "/drone/pose",
            PoseStamped,
            self.pose_callback,
            queue_size=1,
        )

        self.goal_sub = rospy.Subscriber(
            "/move_base_simple/goal",
            PoseStamped,
            self.goal_callback,
            queue_size=1,
        )

        # This is consumed by the existing move_to_point.py node.
        self.waypoint_pub = rospy.Publisher(
            "/drone/goal",
            Point,
            queue_size=1,
        )

        # Separate from the RRT visualization topic.
        self.path_pub = rospy.Publisher(
            "/drone/astar_path",
            Path,
            queue_size=1,
            latch=True,
        )

        rospy.Timer(
            rospy.Duration(0.1),
            self.follow_path,
        )

        rospy.loginfo("A* planner started.")

    def map_callback(self, msg):
        self.map_msg = msg

    def pose_callback(self, msg):
        self.pose_msg = msg

    def goal_callback(self, msg):
        if self.map_msg is None:
            rospy.logwarn("A*: waiting for /map.")
            return

        if self.pose_msg is None:
            rospy.logwarn("A*: waiting for /drone/pose.")
            return

        start_world = (
            self.pose_msg.pose.position.x,
            self.pose_msg.pose.position.y,
        )

        goal_world = (
            msg.pose.position.x,
            msg.pose.position.y,
        )

        start_grid = self.world_to_grid(*start_world)
        goal_grid = self.world_to_grid(*goal_world)

        if start_grid is None:
            rospy.logwarn("A*: start is outside the map.")
            return

        if goal_grid is None:
            rospy.logwarn("A*: goal is outside the map.")
            return

        # Snap the start and goal to nearby free cells if necessary.
        start_grid = self.find_nearest_free_cell(start_grid)
        goal_grid = self.find_nearest_free_cell(goal_grid)

        if start_grid is None:
            rospy.logwarn("A*: no free cell near the start.")
            return

        if goal_grid is None:
            rospy.logwarn("A*: no free cell near the goal.")
            return

        rospy.loginfo(
            "A*: planning from grid %s to %s.",
            start_grid,
            goal_grid,
        )

        grid_path = self.plan(start_grid, goal_grid)

        if not grid_path:
            self.path = []
            self.path_ready = False
            rospy.logwarn("A*: no path found.")
            return

        self.path = self.simplify_path(
            [self.grid_to_world(x, y) for x, y in grid_path]
        )

        self.path_ready = True

        # The first point is the current drone location.
        self.current_waypoint_index = 1

        self.publish_path(self.path)

        rospy.loginfo(
            "A*: found a path with %d waypoints.",
            len(self.path),
        )

    def plan(self, start, goal):
        open_set = []
        heapq.heappush(open_set, (0.0, start))

        came_from = {}
        g_score = {
            start: 0.0,
        }

        closed_set = set()

        while open_set:
            _, current = heapq.heappop(open_set)

            if current in closed_set:
                continue

            if current == goal:
                return self.reconstruct_path(
                    came_from,
                    current,
                )

            closed_set.add(current)

            for neighbor, movement_cost in self.neighbors(current):
                if neighbor in closed_set:
                    continue

                tentative_g_score = (
                    g_score[current] + movement_cost
                )

                if tentative_g_score < g_score.get(
                    neighbor,
                    float("inf"),
                ):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g_score

                    priority = (
                        tentative_g_score
                        + self.heuristic(neighbor, goal)
                    )

                    heapq.heappush(
                        open_set,
                        (priority, neighbor),
                    )

        return []

    def neighbors(self, cell):
        x, y = cell

        directions = [
            (-1, 0, 1.0),
            (1, 0, 1.0),
            (0, -1, 1.0),
            (0, 1, 1.0),
            (-1, -1, math.sqrt(2.0)),
            (-1, 1, math.sqrt(2.0)),
            (1, -1, math.sqrt(2.0)),
            (1, 1, math.sqrt(2.0)),
        ]

        for dx, dy, cost in directions:
            next_cell = (x + dx, y + dy)

            if not self.is_free_grid(*next_cell):
                continue

            # Prevent diagonal corner-cutting through two obstacles.
            if dx != 0 and dy != 0:
                if not self.is_free_grid(x + dx, y):
                    continue

                if not self.is_free_grid(x, y + dy):
                    continue

            yield next_cell, cost

    def heuristic(self, a, b):
        return math.hypot(
            b[0] - a[0],
            b[1] - a[1],
        )

    def reconstruct_path(self, came_from, current):
        path = [current]

        while current in came_from:
            current = came_from[current]
            path.append(current)

        path.reverse()
        return path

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

        if grid_x < 0 or grid_x >= info.width:
            return None

        if grid_y < 0 or grid_y >= info.height:
            return None

        return grid_x, grid_y

    def grid_to_world(self, x, y):
        info = self.map_msg.info

        return (
            info.origin.position.x
            + (x + 0.5) * info.resolution,

            info.origin.position.y
            + (y + 0.5) * info.resolution,
        )

    def is_free_grid(self, x, y):
        info = self.map_msg.info

        if x < 0 or x >= info.width:
            return False

        if y < 0 or y >= info.height:
            return False

        index = y * info.width + x
        occupancy = self.map_msg.data[index]

        if occupancy < 0:
            return self.unknown_is_free

        return occupancy < self.max_occupancy

    def find_nearest_free_cell(self, cell, max_radius=20):
        if self.is_free_grid(*cell):
            return cell

        origin_x, origin_y = cell

        for radius in range(1, max_radius + 1):
            for dx in range(-radius, radius + 1):
                for dy in range(-radius, radius + 1):
                    candidate = (
                        origin_x + dx,
                        origin_y + dy,
                    )

                    if self.is_free_grid(*candidate):
                        return candidate

        return None

    def segment_is_free(self, start, end):
        distance = math.hypot(
            end[0] - start[0],
            end[1] - start[1],
        )

        resolution = self.map_msg.info.resolution
        samples = max(
            1,
            int(math.ceil(distance / max(resolution * 0.5, 0.05))),
        )

        for index in range(samples + 1):
            ratio = float(index) / float(samples)

            x = start[0] + ratio * (end[0] - start[0])
            y = start[1] + ratio * (end[1] - start[1])

            cell = self.world_to_grid(x, y)

            if cell is None or not self.is_free_grid(*cell):
                return False

        return True

    def simplify_path(self, path):
        if len(path) <= 2:
            return path

        simplified = [path[0]]
        anchor_index = 0

        while anchor_index < len(path) - 1:
            farthest_index = anchor_index + 1

            for candidate_index in range(
                anchor_index + 1,
                len(path),
            ):
                if self.segment_is_free(
                    path[anchor_index],
                    path[candidate_index],
                ):
                    farthest_index = candidate_index
                else:
                    break

            simplified.append(path[farthest_index])
            anchor_index = farthest_index

        return simplified

    def publish_path(self, path):
        msg = Path()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = (
            self.map_msg.header.frame_id or "map"
        )

        altitude = self.pose_msg.pose.position.z

        for x, y in path:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = altitude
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
            rospy.loginfo("A*: path completed.")
            return

        waypoint = self.path[self.current_waypoint_index]

        current_position = (
            self.pose_msg.pose.position.x,
            self.pose_msg.pose.position.y,
        )

        distance = math.hypot(
            waypoint[0] - current_position[0],
            waypoint[1] - current_position[1],
        )

        if distance <= self.waypoint_threshold:
            self.current_waypoint_index += 1

            if self.current_waypoint_index >= len(self.path):
                self.path_ready = False
                rospy.loginfo("A*: path completed.")
                return

            waypoint = self.path[self.current_waypoint_index]

        msg = Point()
        msg.x = waypoint[0]
        msg.y = waypoint[1]
        msg.z = self.pose_msg.pose.position.z

        self.waypoint_pub.publish(msg)


if __name__ == "__main__":
    rospy.init_node("astar_planner")
    AStarPlanner()
    rospy.spin()