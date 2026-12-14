import math


class TemporaryObstacleMap:

    def __init__(self, lifetime, altitude, height_tolerance, clearance):
        self.lifetime = max(0.1, lifetime)
        self.altitude = altitude
        self.height_tolerance = max(0.0, height_tolerance)
        self.clearance = max(0.0, clearance)
        self.cells = {}

    def clear(self):
        self.cells.clear()

    def observe(self, points, now, world_to_grid):
        observed = set()
        for point in points:
            if any(math.isnan(value) or math.isinf(value) for value in (point.x, point.y, point.z)):
                continue
            if abs(point.z - self.altitude) > self.height_tolerance:
                continue

            cell = world_to_grid(point.x, point.y)
            if cell is not None:
                observed.add(cell)

        for cell in observed:
            # Reprocessing the same stamped observation must not extend its lifetime.
            self.cells[cell] = max(self.cells.get(cell, 0.0), now + self.lifetime)

        return len(observed)

    def expire(self, now):
        expired = [cell for cell, deadline in self.cells.items() if deadline <= now]
        for cell in expired:
            del self.cells[cell]
        return len(expired)

    def occupied_cells(self, info):
        radius = int(math.ceil(self.clearance / info.resolution))
        occupied = set()

        for x, y in self.cells:
            for dx in range(-radius, radius + 1):
                for dy in range(-radius, radius + 1):
                    if dx * dx + dy * dy > radius * radius:
                        continue
                    nx, ny = x + dx, y + dy
                    if 0 <= nx < info.width and 0 <= ny < info.height:
                        occupied.add((nx, ny))

        return occupied
