#!/usr/bin/env python2

import heapq
import math
import threading
import rospy
import ros_topics as topics

from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import PointCloud
from visualization_msgs.msg import Marker
from temporary_obstacle_map import TemporaryObstacleMap
from drone_control.srv import ReplanSegment, ReplanSegmentResponse


class AStarPlanner:

    def __init__(self):
        self.map_msg = None
        self.pose_msg = None
        self.safe_grid = None
        self.planning_obstacles = frozenset()
        self.max_occupancy = rospy.get_param("~max_occupancy", 50)
        self.unknown_is_free = rospy.get_param("~unknown_is_free", False)
        self.clearance_m = rospy.get_param("~clearance_m", 0.25)
        self.enable_simplification = rospy.get_param("~simplify_path", True)
        self.cruise_altitude = rospy.get_param("~cruise_altitude", 2.0)

        self.obstacle_lock = threading.Lock()
        self.temporary_map = TemporaryObstacleMap(
            rospy.get_param("~obstacle_lifetime", 10.0),
            self.cruise_altitude,
            rospy.get_param("~obstacle_height_tolerance", 0.5),
            rospy.get_param("~obstacle_clearance", 0.5),
        )
        self.temporary_map_pub = rospy.Publisher(
            topics.TEMPORARY_OBSTACLE_MAP, Marker, queue_size=1, latch=True
        )

        self.map_sub = rospy.Subscriber(
            topics.MAP, OccupancyGrid, self.map_callback, queue_size=1
        )
        self.obstacle_sub = rospy.Subscriber(
            topics.OBSTACLE_POINTS, PointCloud, self.obstacle_callback, queue_size=1
        )
        self.obstacle_timer = rospy.Timer(rospy.Duration(0.25), self.expire_obstacles)
        self.pose_sub = rospy.Subscriber(
            topics.DRONE_POSE, PoseStamped, self.pose_callback, queue_size=1
        )
        self.goal_sub = rospy.Subscriber(
            topics.RVIZ_GOAL, PoseStamped, self.goal_callback, queue_size=1
        )
        self.nav_goal_sub = rospy.Subscriber(
            topics.NAVIGATION_GOAL,
            PoseStamped,
            self.goal_callback,
            queue_size=1,
        )
        self.path_pub = rospy.Publisher(
            topics.ASTAR_PATH, Path, queue_size=1, latch=True
        )

        self.replan_service = rospy.Service(
            topics.REPLAN_SEGMENT, ReplanSegment, self.replan_segment
        )

        rospy.loginfo(
            "A* planner started. clearance=" + format(self.clearance_m, ".2f")
            + "m simplify=" + str(self.enable_simplification)
        )

    def map_callback(self, msg):
        with self.obstacle_lock:
            self.map_msg = msg
            self.build_safe_grid()
            self.temporary_map.clear()
            self.publish_temporary_map()

    def obstacle_callback(self, msg):
        with self.obstacle_lock:
            if self.map_msg is None:
                rospy.logwarn("Obstacle points received before the map is ready.")
                return

            if msg.header.frame_id != self.map_msg.header.frame_id:
                rospy.logwarn("Obstacle point cloud frame does not match the map.")
                return

            self.record_obstacle_cloud(msg)

    def record_obstacle_cloud(self, msg):
        now = rospy.get_time()
        self.temporary_map.expire(now)
        observed_at = msg.header.stamp.to_sec() or now
        count = 0
        if observed_at <= now + 1.0 and observed_at + self.temporary_map.lifetime > now:
            count = self.temporary_map.observe(msg.points, observed_at, self.world_to_grid)

        self.publish_temporary_map()
        rospy.loginfo(
            "Temporary obstacles: " + str(count) + " observed cells, "
            + str(len(self.temporary_map.cells)) + " remembered cells."
        )
        return count

    def expire_obstacles(self, _event):
        with self.obstacle_lock:
            if self.map_msg is None:
                return

            count = self.temporary_map.expire(rospy.get_time())
            if count > 0:
                self.publish_temporary_map()
                rospy.loginfo("Temporary obstacle cells expired: " + str(count))

    def publish_temporary_map(self):
        info = self.map_msg.info
        msg = Marker()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = self.map_msg.header.frame_id
        msg.ns = "temporary_obstacles"
        msg.id = 0
        msg.type = Marker.CUBE_LIST
        msg.pose.orientation.w = 1.0
        msg.scale.x = info.resolution
        msg.scale.y = info.resolution
        msg.scale.z = 0.05
        msg.color.r = 1.0
        msg.color.g = 100.0 / 255.0
        msg.color.a = 0.8

        for x, y in sorted(self.temporary_map.occupied_cells(info)):
            world_x, world_y = self.grid_to_world(x, y)
            msg.points.append(Point(x=world_x, y=world_y, z=info.origin.position.z + 0.05))

        msg.action = Marker.ADD if msg.points else Marker.DELETE

        self.temporary_map_pub.publish(msg)

    def pose_callback(self, msg):
        self.pose_msg = msg

    def snapshot_obstacles(self):
        if self.temporary_map.expire(rospy.get_time()) > 0:
            self.publish_temporary_map()
        self.planning_obstacles = frozenset(
            self.temporary_map.occupied_cells(self.map_msg.info)
        )

    def goal_callback(self, msg):
        # Serialize planning with map updates and other goals.
        with self.obstacle_lock:
            if self.map_msg is not None:
                self.snapshot_obstacles()

            try:
                self.plan_goal(msg)
            finally:
                self.planning_obstacles = frozenset()

    def replan_segment(self, request):
        with self.obstacle_lock:
            if self.map_msg is None or self.safe_grid is None:
                return ReplanSegmentResponse(False, Path(), "Map is not ready.")

            if request.obstacles.header.frame_id != self.map_msg.header.frame_id:
                return ReplanSegmentResponse(False, Path(), "Obstacle frame mismatch.")

            if self.record_obstacle_cloud(request.obstacles) == 0:
                return ReplanSegmentResponse(False, Path(), "No fresh flight-height obstacle cells.")

            self.snapshot_obstacles()
            try:
                return self.plan_detour(request.start, request.goal)
            finally:
                self.planning_obstacles = frozenset()

    def plan_detour(self, start, goal):
        if (abs(start.z - self.cruise_altitude) > self.temporary_map.height_tolerance
                or abs(goal.z - self.cruise_altitude) > 0.08):
            return ReplanSegmentResponse(False, Path(), "Vertical recovery is not supported.")

        start_xy = (start.x, start.y)
        goal_xy = (goal.x, goal.y)
        start_cell = self.world_to_grid(*start_xy)
        goal_cell = self.world_to_grid(*goal_xy)

        if start_cell is None or goal_cell is None:
            return ReplanSegmentResponse(False, Path(), "Start or waypoint is outside the map.")
        if not self.is_safe_grid(*goal_cell):
            return ReplanSegmentResponse(False, Path(), "Current waypoint is obstructed.")

        if self.is_safe_grid(*start_cell):
            departures = [start_cell]
        else:
            departures = self.safe_departures(start_xy, start_cell)

        rospy.loginfo("A*: recovery start=" + str(start_cell) + ", target=" + str(goal_cell)
                      + ", candidate departures=" + str(departures))
        if not departures:
            x, y = start_cell
            if start_cell in self.temporary_map.cells:
                reason = "Drone is inside a measured temporary obstacle cell."
            elif not self.safe_grid[y * self.map_msg.info.width + x]:
                reason = "Drone is inside the blocked static safety grid."
            else:
                reason = "No acceptable cardinal neighboring cell."
            return ReplanSegmentResponse(False, Path(), "No safe departure: " + reason)

        for departure in departures:
            cells = self.plan(departure, goal_cell)
            if not cells:
                continue

            points = [self.grid_to_world(*cell) for cell in cells]
            points.append(goal_xy)
            if departure == start_cell:
                points.insert(0, start_xy)

            if self.enable_simplification:
                points = self.simplify_path(points)

            if departure != start_cell:
                points.insert(0, start_xy)

            # Keep the exact requested waypoint rather than snapping it to a cell center.
            path = self.make_path(points)
            path.poses[0].pose.position.z = start.z
            rospy.loginfo("A*: detour contains " + str(len(points)) + " waypoints.")
            return ReplanSegmentResponse(True, path, "")

        return ReplanSegmentResponse(False, Path(), "No safe detour: A* could not reach the waypoint.")

    def safe_departures(self, start_xy, start_cell):
        # Only leave an inflated-only start cell through a safe cardinal neighbor.
        # Never escape through a measured obstacle or a blocked static cell.
        x, y = start_cell
        info = self.map_msg.info
        if not self.safe_grid[y * info.width + x] or start_cell in self.temporary_map.cells:
            return []

        radius = int(math.ceil(self.temporary_map.clearance / info.resolution))
        nearby = [self.grid_to_world(*cell) for cell in self.temporary_map.cells
                  if (cell[0] - x) ** 2 + (cell[1] - y) ** 2 <= radius ** 2]
        departures = []
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            cell = (x + dx, y + dy)
            if not self.is_safe_grid(*cell):
                continue
            wx, wy = self.grid_to_world(*cell)
            if all((wx - start_xy[0]) * (start_xy[0] - ox)
                   + (wy - start_xy[1]) * (start_xy[1] - oy) >= 0
                   for ox, oy in nearby):
                departures.append(cell)
        return departures

    def plan_goal(self, msg):
        if self.map_msg is None:
            rospy.logwarn("A*: waiting for " + topics.MAP + ".")
            return
        if self.safe_grid is None:
            rospy.logwarn("A*: safety grid is not ready.")
            return
        if self.pose_msg is None:
            rospy.logwarn("A*: waiting for " + topics.DRONE_POSE + ".")
            return

        position = self.pose_msg.pose.position
        start_world_pos = (position.x, position.y)
        goal_world_pos = (msg.pose.position.x, msg.pose.position.y)

        start_grid_pos = self.world_to_grid(*start_world_pos)
        goal_grid_pos = self.world_to_grid(*goal_world_pos)

        if start_grid_pos is None:
            rospy.logwarn("A*: drone position is outside the map.")
            return
        if goal_grid_pos is None:
            rospy.logwarn("A*: requested goal is outside the map.")
            return

        original_start = start_grid_pos
        original_goal = goal_grid_pos

        start_grid_pos = self.find_nearest_safe_cell(start_grid_pos)
        goal_grid_pos = self.find_nearest_safe_cell(goal_grid_pos)

        if start_grid_pos is None:
            rospy.logwarn("A*: unable to find a safe start cell.")
            return
        if goal_grid_pos is None:
            rospy.logwarn("A*: unable to find a safe goal cell.")
            return

        if start_grid_pos != original_start:
            rospy.logwarn(
                "A*: start moved from " + str(original_start)
                + " to safe cell " + str(start_grid_pos) + "."
            )
        if goal_grid_pos != original_goal:
            rospy.logwarn(
                "A*: goal moved from " + str(original_goal)
                + " to safe cell " + str(goal_grid_pos) + "."
            )

        rospy.loginfo(
            "A*: planning from " + str(start_grid_pos) + " to " + str(goal_grid_pos)
            + " with " + str(len(self.planning_obstacles)) + " temporary blocked cells."
        )

        # Run A*
        path_grid = self.plan(start_grid_pos, goal_grid_pos)
        if not path_grid:
            rospy.logwarn("A*: no safe path found.")
            return

        path_world = [self.grid_to_world(x, y) for x, y in path_grid]
        final_path = (
            self.simplify_path(path_world) if self.enable_simplification else path_world
        )

        self.publish_path(final_path)
        rospy.loginfo(
            "A*: raw=" + str(len(path_world))
            + " waypoints -> final=" + str(len(final_path)) + " waypoints."
        )

    def build_safe_grid(self):
        if self.map_msg is None:
            return

        info = self.map_msg.info

        width = info.width
        height = info.height
        resolution = info.resolution

        blocked = [False for _ in range(width * height)]

        # First determine the actual occupied cells.
        for y in range(height):
            for x in range(width):
                index = y * width + x

                occupancy = self.map_msg.data[index]

                if occupancy < 0:
                    is_blocked = not self.unknown_is_free
                else:
                    is_blocked = occupancy >= self.max_occupancy

                blocked[index] = is_blocked

        # Convert safety distance into grid cells.
        clearance_cells = int(math.ceil(self.clearance_m / resolution))

        inflated = blocked[:]

        # Precompute circular offsets.
        offsets = []

        for dx in range(-clearance_cells, clearance_cells + 1):
            for dy in range(-clearance_cells, clearance_cells + 1):
                if dx * dx + dy * dy <= clearance_cells * clearance_cells:
                    offsets.append((dx, dy))

        # Inflate every blocked cell.
        if clearance_cells > 0:
            for y in range(height):
                for x in range(width):
                    index = y * width + x

                    if not blocked[index]:
                        continue

                    for dx, dy in offsets:
                        nx = x + dx
                        ny = y + dy

                        if 0 <= nx < width and 0 <= ny < height:
                            inflated[ny * width + nx] = True

        # True means the drone is allowed to navigate there.
        self.safe_grid = [not value for value in inflated]

        blocked_count = sum(1 for value in inflated if value)

        rospy.loginfo(
            "A*: safety grid ready. clearance=" + format(self.clearance_m, ".2f")
            + "m (" + str(clearance_cells) + " cells), blocked="
            + str(blocked_count) + "/" + str(width * height) + "."
        )

    # ---------------------------------------------------------
    # A*
    # ---------------------------------------------------------

    def plan(self, start, goal):
        open_set = []
        heapq.heappush(open_set, (self.heuristic(start, goal), 0.0, start))

        came_from = {}
        g_score = {start: 0.0}
        closed_set = set()

        while open_set:
            _, current_g, current = heapq.heappop(open_set)

            if current in closed_set:
                continue

            if current == goal:
                return self.reconstruct_path(came_from, current)

            closed_set.add(current)

            for neighbor, movement_cost in self.neighbors(current):
                if neighbor in closed_set:
                    continue

                tentative_g = current_g + movement_cost

                if tentative_g < g_score.get(neighbor, float("inf")):
                    came_from[neighbor] = current

                    g_score[neighbor] = tentative_g

                    f_score = tentative_g + self.heuristic(neighbor, goal)

                    heapq.heappush(open_set, (f_score, tentative_g, neighbor))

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
            nx = x + dx
            ny = y + dy

            if not self.is_safe_grid(nx, ny):
                continue

            # Prevent diagonal corner cutting.
            if dx != 0 and dy != 0:
                if not self.is_safe_grid(x + dx, y):
                    continue

                if not self.is_safe_grid(x, y + dy):
                    continue

            yield ((nx, ny), cost)

    def heuristic(self, a, b):
        return math.hypot(b[0] - a[0], b[1] - a[1])

    def reconstruct_path(self, came_from, current):
        path = [current]

        while current in came_from:
            current = came_from[current]
            path.append(current)

        path.reverse()

        return path

    def world_to_grid(self, x, y):
        info = self.map_msg.info

        grid_x = int(math.floor((x - info.origin.position.x) / info.resolution))
        grid_y = int(math.floor((y - info.origin.position.y) / info.resolution))

        if grid_x < 0 or grid_x >= info.width:
            return None
        if grid_y < 0 or grid_y >= info.height:
            return None

        return (grid_x, grid_y)

    def grid_to_world(self, x, y):
        info = self.map_msg.info

        return (
            info.origin.position.x + (x + 0.5) * info.resolution,
            info.origin.position.y + (y + 0.5) * info.resolution,
        )

    def is_safe_grid(self, x, y):
        if self.safe_grid is None:
            return False

        info = self.map_msg.info

        if x < 0 or x >= info.width or y < 0 or y >= info.height:
            return False

        return self.safe_grid[y * info.width + x] and (x, y) not in self.planning_obstacles

    def find_nearest_safe_cell(self, cell, max_radius=30):
        if self.is_safe_grid(*cell):
            return cell

        origin_x, origin_y = cell

        for radius in range(1, max_radius + 1):
            candidates = []

            # Search only the outside ring.
            for dx in range(-radius, radius + 1):
                for dy in range(-radius, radius + 1):
                    if abs(dx) != radius and abs(dy) != radius:
                        continue

                    nx = origin_x + dx
                    ny = origin_y + dy

                    if self.is_safe_grid(nx, ny):
                        candidates.append((dx * dx + dy * dy, (nx, ny)))

            if candidates:
                candidates.sort(key=lambda item: item[0])
                return candidates[0][1]

        return None

    # ---------------------------------------------------------
    # SAFE path simplification
    # ---------------------------------------------------------

    def segment_is_safe(self, start, end):
        dx = end[0] - start[0]
        dy = end[1] - start[1]

        distance = math.hypot(dx, dy)

        resolution = self.map_msg.info.resolution

        # Sample much more densely than one cell.
        sample_spacing = max(resolution * 0.25, 0.02)

        samples = max(1, int(math.ceil(distance / sample_spacing)))

        previous_cell = None

        for i in range(samples + 1):
            ratio = float(i) / float(samples)

            x = start[0] + ratio * dx
            y = start[1] + ratio * dy

            cell = self.world_to_grid(x, y)

            if cell is None:
                return False
            if not self.is_safe_grid(*cell):
                return False

            # Extra protection against diagonal corner cuts.
            if previous_cell is not None and cell != previous_cell:
                px, py = previous_cell
                cx, cy = cell

                if px != cx and py != cy:
                    if not self.is_safe_grid(cx, py):
                        return False
                    if not self.is_safe_grid(px, cy):
                        return False

            previous_cell = cell

        return True

    def simplify_path(self, path):
        if len(path) <= 2:
            return path

        simplified = [path[0]]
        anchor_index = 0

        while anchor_index < len(path) - 1:
            # Start by attempting to connect directly to the destination.
            candidate_index = len(path) - 1
            while candidate_index > anchor_index + 1:
                if self.segment_is_safe(path[anchor_index], path[candidate_index]):
                    break
                candidate_index -= 1
            simplified.append(path[candidate_index])
            anchor_index = candidate_index

        return simplified

    def publish_path(self, path):
        self.path_pub.publish(self.make_path(path))

    def make_path(self, path):
        msg = Path()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = self.map_msg.header.frame_id or "map"

        for x, y in path:
            pose = PoseStamped()

            pose.header = msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = self.cruise_altitude
            pose.pose.orientation.w = 1.0

            msg.poses.append(pose)

        return msg


if __name__ == "__main__":
    rospy.init_node("astar_planner")
    AStarPlanner()
    rospy.spin()
