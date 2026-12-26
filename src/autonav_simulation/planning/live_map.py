# Adds what the LiDAR sees now to the saved map, independent of ROS.
# A cell is (column, row), counted from the map's lower-left corner.

import math

from grid_planner import FREE, WALL_FROM, Cell
from occupancy_grid import OccupancyGridMap

# Scores from OccupancyGridMap: three hits make an obstacle, two misses make free floor.
OBSTACLE_SCORE = 2.0
FREE_SCORE = -0.8

# The robot's place is a few centimetres off, so a known wall can seem to move.
# Hits this close to a wall on the saved map are not new obstacles.
WALL_MARGIN_M = 0.15


class LiveMap:
    def __init__(
        self,
        saved: list[int],
        width: int,
        height: int,
        resolution_m: float,
        origin_x_m: float,
        origin_y_m: float,
    ) -> None:
        self.saved = list(saved)
        self.width = width
        self.grid = OccupancyGridMap(
            width, height, resolution_m, origin_x_m, origin_y_m
        )

        walls = {
            (index % width, index // width)
            for index, value in enumerate(self.saved)
            if value >= WALL_FROM
        }
        self.near_walls = grow(walls, WALL_MARGIN_M / resolution_m)

    def find_obstacles(self) -> set[Cell]:
        # Everything the LiDAR hits that is not on the saved map.
        obstacles = set()
        for index, score in enumerate(self.grid.scores):
            if score is None or score < OBSTACLE_SCORE:
                continue
            cell = (index % self.width, index // self.width)
            if cell not in self.near_walls:
                obstacles.add(cell)
        return obstacles

    def combine(self, obstacles: set[Cell]) -> list[int]:
        # The saved map, plus floor that was unknown and is now seen to be free,
        # plus the new obstacles.
        combined = [
            FREE if value < 0 and score is not None and score <= FREE_SCORE else value
            for value, score in zip(self.saved, self.grid.scores)
        ]
        for column, row in obstacles:
            combined[row * self.width + column] = 100
        return combined


def grow(cells: set[Cell], reach_cells: float) -> set[Cell]:
    # The given cells and all cells within this distance of them.
    reach = math.ceil(reach_cells)
    nearby = [
        (across, up)
        for across in range(-reach, reach + 1)
        for up in range(-reach, reach + 1)
        if math.hypot(across, up) <= reach_cells
    ]
    return {
        (column + across, row + up) for column, row in cells for across, up in nearby
    }
