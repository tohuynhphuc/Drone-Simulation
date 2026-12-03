#!/usr/bin/env python2

import heapq
import math
import rospy

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path


class AStarPlanner:
    def __init__(self):
        self.map_msg = None
        self.pose_msg = None

        # Grid after adding extra planner-side clearance.
        self.safe_grid = None

        # Occupancy >= this value is considered blocked.
        self.max_occupancy = rospy.get_param(
            "~max_occupancy",
            50
        )

        # Usually unknown space should NOT be traversable.
        self.unknown_is_free = rospy.get_param(
            "~unknown_is_free",
            False
        )

        # Extra clearance around obstacles.
        #
        # Your Unity map already has some safety inflation,
        # so start with 0.5 m here.
        self.clearance_m = rospy.get_param(
            "~clearance_m",
            0.25
        )

        # Whether to reduce the raw A* path into fewer,
        # longer straight segments.
        self.enable_simplification = rospy.get_param(
            "~simplify_path",
            True
        )

        # Height used only for the published Path visualization.
        self.cruise_altitude = rospy.get_param(
            "~cruise_altitude",
            2.0
        )

        # ROS subscribers
        self.map_sub = rospy.Subscriber(
            "/map",
            OccupancyGrid,
            self.map_callback,
            queue_size=1
        )

        self.pose_sub = rospy.Subscriber(
            "/drone/pose",
            PoseStamped,
            self.pose_callback,
            queue_size=1
        )

        self.goal_sub = rospy.Subscriber(
            "/move_base_simple/goal",
            PoseStamped,
            self.goal_callback,
            queue_size=1
        )
        
        self.nav_goal_sub = rospy.Subscriber(
	    "/drone/nav_goal",
	    PoseStamped,
	    self.goal_callback,
	    queue_size=1,
	)

        # Only publish the planned path.
        # path_follower.py is responsible for following it.
        self.path_pub = rospy.Publisher(
            "/drone/astar_path",
            Path,
            queue_size=1,
            latch=True
        )

        rospy.loginfo(
            "A* planner started. clearance=%.2fm simplify=%s",
            self.clearance_m,
            self.enable_simplification
        )

    # ---------------------------------------------------------
    # ROS callbacks
    # ---------------------------------------------------------

    def map_callback(self, msg):
        self.map_msg = msg

        # Whenever Unity sends a new map, rebuild the
        # safe navigation grid.
        self.build_safe_grid()

    def pose_callback(self, msg):
        self.pose_msg = msg

    def goal_callback(self, msg):
        if self.map_msg is None:
            rospy.logwarn("A*: waiting for /map.")
            return

        if self.safe_grid is None:
            rospy.logwarn("A*: safety grid is not ready.")
            return

        if self.pose_msg is None:
            rospy.logwarn("A*: waiting for /drone/pose.")
            return

        # Current drone position in ROS map coordinates.
        start_world = (
            self.pose_msg.pose.position.x,
            self.pose_msg.pose.position.y
        )

        # Goal selected in RViz or later supplied automatically.
        goal_world = (
            msg.pose.position.x,
            msg.pose.position.y
        )

        start_grid = self.world_to_grid(*start_world)
        goal_grid = self.world_to_grid(*goal_world)

        if start_grid is None:
            rospy.logwarn(
                "A*: drone position is outside the map."
            )
            return

        if goal_grid is None:
            rospy.logwarn(
                "A*: requested goal is outside the map."
            )
            return

        original_start = start_grid
        original_goal = goal_grid

        # If the start/goal is too close to an obstacle,
        # move it to the nearest safe navigation cell.
        start_grid = self.find_nearest_safe_cell(start_grid)
        goal_grid = self.find_nearest_safe_cell(goal_grid)

        if start_grid is None:
            rospy.logwarn(
                "A*: unable to find a safe start cell."
            )
            return

        if goal_grid is None:
            rospy.logwarn(
                "A*: unable to find a safe goal cell."
            )
            return

        if start_grid != original_start:
            rospy.logwarn(
                "A*: start moved from %s to safe cell %s.",
                original_start,
                start_grid
            )

        if goal_grid != original_goal:
            rospy.logwarn(
                "A*: goal moved from %s to safe cell %s.",
                original_goal,
                goal_grid
            )

        rospy.loginfo(
            "A*: planning from %s to %s.",
            start_grid,
            goal_grid
        )

        # Run A*
        grid_path = self.plan(
            start_grid,
            goal_grid
        )

        if not grid_path:
            rospy.logwarn(
                "A*: no safe path found."
            )
            return

        # Convert grid cells to ROS world coordinates.
        raw_world_path = [
            self.grid_to_world(x, y)
            for x, y in grid_path
        ]

        # Safely simplify the route.
        if self.enable_simplification:
            final_path = self.simplify_path(
                raw_world_path
            )
        else:
            final_path = raw_world_path

        self.publish_path(final_path)

        rospy.loginfo(
            "A*: raw=%d waypoints -> final=%d waypoints.",
            len(raw_world_path),
            len(final_path)
        )

    # ---------------------------------------------------------
    # Create safe grid / obstacle inflation
    # ---------------------------------------------------------

    def build_safe_grid(self):
        if self.map_msg is None:
            return

        info = self.map_msg.info

        width = info.width
        height = info.height
        resolution = info.resolution

        blocked = [
            False
            for _ in range(width * height)
        ]

        # First determine the actual occupied cells.
        for y in range(height):
            for x in range(width):
                index = y * width + x

                occupancy = self.map_msg.data[index]

                if occupancy < 0:
                    is_blocked = not self.unknown_is_free
                else:
                    is_blocked = (
                        occupancy >= self.max_occupancy
                    )

                blocked[index] = is_blocked

        # Convert safety distance into grid cells.
        clearance_cells = int(
            math.ceil(
                self.clearance_m / resolution
            )
        )

        inflated = blocked[:]

        # Precompute circular offsets.
        offsets = []

        for dx in range(
            -clearance_cells,
            clearance_cells + 1
        ):
            for dy in range(
                -clearance_cells,
                clearance_cells + 1
            ):
                if (
                    dx * dx + dy * dy
                    <= clearance_cells * clearance_cells
                ):
                    offsets.append(
                        (dx, dy)
                    )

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

                        if (
                            0 <= nx < width
                            and 0 <= ny < height
                        ):
                            inflated[
                                ny * width + nx
                            ] = True

        # True means the drone is allowed to navigate there.
        self.safe_grid = [
            not value
            for value in inflated
        ]

        blocked_count = sum(
            1
            for value in inflated
            if value
        )

        rospy.loginfo(
            "A*: safety grid ready. "
            "clearance=%.2fm (%d cells), "
            "blocked=%d/%d.",
            self.clearance_m,
            clearance_cells,
            blocked_count,
            width * height
        )

    # ---------------------------------------------------------
    # A*
    # ---------------------------------------------------------

    def plan(self, start, goal):
        open_set = []

        heapq.heappush(
            open_set,
            (
                self.heuristic(start, goal),
                0.0,
                start
            )
        )

        came_from = {}

        g_score = {
            start: 0.0
        }

        closed_set = set()

        while open_set:
            _, current_g, current = heapq.heappop(
                open_set
            )

            if current in closed_set:
                continue

            if current == goal:
                return self.reconstruct_path(
                    came_from,
                    current
                )

            closed_set.add(current)

            for neighbor, movement_cost in self.neighbors(
                current
            ):
                if neighbor in closed_set:
                    continue

                tentative_g = (
                    current_g
                    + movement_cost
                )

                if tentative_g < g_score.get(
                    neighbor,
                    float("inf")
                ):
                    came_from[neighbor] = current

                    g_score[neighbor] = tentative_g

                    f_score = (
                        tentative_g
                        + self.heuristic(
                            neighbor,
                            goal
                        )
                    )

                    heapq.heappush(
                        open_set,
                        (
                            f_score,
                            tentative_g,
                            neighbor
                        )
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
            (1, 1, math.sqrt(2.0))
        ]

        for dx, dy, cost in directions:
            nx = x + dx
            ny = y + dy

            if not self.is_safe_grid(
                nx,
                ny
            ):
                continue

            # Prevent diagonal corner cutting.
            if dx != 0 and dy != 0:
                if not self.is_safe_grid(
                    x + dx,
                    y
                ):
                    continue

                if not self.is_safe_grid(
                    x,
                    y + dy
                ):
                    continue

            yield (
                (nx, ny),
                cost
            )

    def heuristic(self, a, b):
        return math.hypot(
            b[0] - a[0],
            b[1] - a[1]
        )

    def reconstruct_path(
        self,
        came_from,
        current
    ):
        path = [current]

        while current in came_from:
            current = came_from[current]
            path.append(current)

        path.reverse()

        return path

    # ---------------------------------------------------------
    # Grid / world conversions
    # ---------------------------------------------------------

    def world_to_grid(self, x, y):
        info = self.map_msg.info

        grid_x = int(
            math.floor(
                (
                    x
                    - info.origin.position.x
                )
                / info.resolution
            )
        )

        grid_y = int(
            math.floor(
                (
                    y
                    - info.origin.position.y
                )
                / info.resolution
            )
        )

        if (
            grid_x < 0
            or grid_x >= info.width
        ):
            return None

        if (
            grid_y < 0
            or grid_y >= info.height
        ):
            return None

        return (
            grid_x,
            grid_y
        )

    def grid_to_world(self, x, y):
        info = self.map_msg.info

        return (
            info.origin.position.x
            + (x + 0.5) * info.resolution,

            info.origin.position.y
            + (y + 0.5) * info.resolution
        )

    # ---------------------------------------------------------
    # Safety checks
    # ---------------------------------------------------------

    def is_safe_grid(self, x, y):
        if self.safe_grid is None:
            return False

        info = self.map_msg.info

        if (
            x < 0
            or x >= info.width
            or y < 0
            or y >= info.height
        ):
            return False

        return self.safe_grid[
            y * info.width + x
        ]

    def find_nearest_safe_cell(
        self,
        cell,
        max_radius=30
    ):
        if self.is_safe_grid(*cell):
            return cell

        origin_x, origin_y = cell

        for radius in range(
            1,
            max_radius + 1
        ):
            candidates = []

            # Search only the outside ring.
            for dx in range(
                -radius,
                radius + 1
            ):
                for dy in range(
                    -radius,
                    radius + 1
                ):
                    if (
                        abs(dx) != radius
                        and abs(dy) != radius
                    ):
                        continue

                    nx = origin_x + dx
                    ny = origin_y + dy

                    if self.is_safe_grid(
                        nx,
                        ny
                    ):
                        candidates.append(
                            (
                                dx * dx + dy * dy,
                                (nx, ny)
                            )
                        )

            if candidates:
                candidates.sort(
                    key=lambda item: item[0]
                )

                return candidates[0][1]

        return None

    # ---------------------------------------------------------
    # SAFE path simplification
    # ---------------------------------------------------------

    def segment_is_safe(
        self,
        start,
        end
    ):
        dx = end[0] - start[0]
        dy = end[1] - start[1]

        distance = math.hypot(
            dx,
            dy
        )

        resolution = (
            self.map_msg.info.resolution
        )

        # Sample much more densely than one cell.
        sample_spacing = max(
            resolution * 0.25,
            0.02
        )

        samples = max(
            1,
            int(
                math.ceil(
                    distance
                    / sample_spacing
                )
            )
        )

        previous_cell = None

        for i in range(
            samples + 1
        ):
            ratio = (
                float(i)
                / float(samples)
            )

            x = (
                start[0]
                + ratio * dx
            )

            y = (
                start[1]
                + ratio * dy
            )

            cell = self.world_to_grid(
                x,
                y
            )

            if cell is None:
                return False

            if not self.is_safe_grid(
                *cell
            ):
                return False

            # Extra protection against diagonal corner cuts.
            if (
                previous_cell is not None
                and cell != previous_cell
            ):
                px, py = previous_cell
                cx, cy = cell

                if (
                    px != cx
                    and py != cy
                ):
                    if not self.is_safe_grid(
                        cx,
                        py
                    ):
                        return False

                    if not self.is_safe_grid(
                        px,
                        cy
                    ):
                        return False

            previous_cell = cell

        return True

    def simplify_path(self, path):
        if len(path) <= 2:
            return path

        simplified = [
            path[0]
        ]

        anchor_index = 0

        while anchor_index < len(path) - 1:

            # Start by attempting to connect directly
            # to the destination.
            candidate_index = len(path) - 1

            while (
                candidate_index
                > anchor_index + 1
            ):
                if self.segment_is_safe(
                    path[anchor_index],
                    path[candidate_index]
                ):
                    break

                candidate_index -= 1

            simplified.append(
                path[candidate_index]
            )

            anchor_index = (
                candidate_index
            )

        return simplified

    # ---------------------------------------------------------
    # Publish path
    # ---------------------------------------------------------

    def publish_path(self, path):
        msg = Path()

        msg.header.stamp = (
            rospy.Time.now()
        )

        msg.header.frame_id = (
            self.map_msg.header.frame_id
            or "map"
        )

        for x, y in path:
            pose = PoseStamped()

            pose.header = msg.header

            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = (
                self.cruise_altitude
            )

            pose.pose.orientation.w = 1.0

            msg.poses.append(
                pose
            )

        self.path_pub.publish(
            msg
        )


if __name__ == "__main__":
    rospy.init_node(
        "astar_planner"
    )

    AStarPlanner()

    rospy.spin()
