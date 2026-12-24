# Occupancy grid built from LiDAR beams, independent of ROS.
# Each cell stores a score: above 0 means probably occupied, below 0 probably free.
# Positions are metres in the map's fixed frame; angles are radians.

import math

# One hit counts more than one miss, so thin walls are not erased by stray beams.
HIT_SCORE = 0.85
MISS_SCORE = -0.4

# Limits keep old evidence from becoming impossible to change.
MIN_SCORE = -4.0
MAX_SCORE = 4.0


class OccupancyGridMap:
    def __init__(
        self,
        width_cells: int,
        height_cells: int,
        resolution_m: float,
        origin_x_m: float,
        origin_y_m: float,
    ) -> None:
        self.width_cells = width_cells
        self.height_cells = height_cells
        self.resolution_m = resolution_m

        # Position of the grid's lower-left corner.
        self.origin_x_m = origin_x_m
        self.origin_y_m = origin_y_m

        # Row by row from the lower-left corner; None means never observed.
        self.scores: list[float | None] = [None] * (width_cells * height_cells)

    def to_cell(self, x_m: float, y_m: float) -> tuple[int, int]:
        column = math.floor((x_m - self.origin_x_m) / self.resolution_m)
        row = math.floor((y_m - self.origin_y_m) / self.resolution_m)
        return column, row

    def add_scan(
        self,
        sensor_x_m: float,
        sensor_y_m: float,
        sensor_yaw_rad: float,
        ranges: list[float],
        angle_min_rad: float,
        angle_increment_rad: float,
        range_min_m: float,
        range_max_m: float,
    ) -> None:
        start = self.to_cell(sensor_x_m, sensor_y_m)
        hits = set()
        misses = set()

        for index, distance_m in enumerate(ranges):
            # Beams without a usable return add no evidence in this first version.
            if not range_min_m <= distance_m <= range_max_m:
                continue

            # Robot heading plus beam angle gives the direction in the room.
            direction = sensor_yaw_rad + angle_min_rad + index * angle_increment_rad
            end = self.to_cell(
                sensor_x_m + distance_m * math.cos(direction),
                sensor_y_m + distance_m * math.sin(direction),
            )

            hits.add(end)
            misses.update(cells_between(start, end))

        # A cell hit by any beam in this scan is not also counted as free.
        for cell in misses - hits:
            self._add_score(cell, MISS_SCORE)
        for cell in hits:
            self._add_score(cell, HIT_SCORE)

    def _add_score(self, cell: tuple[int, int], change: float) -> None:
        column, row = cell
        if not (0 <= column < self.width_cells and 0 <= row < self.height_cells):
            return

        index = row * self.width_cells + column
        score = (self.scores[index] or 0.0) + change
        self.scores[index] = max(MIN_SCORE, min(MAX_SCORE, score))

    def to_ros_data(self) -> list[int]:
        # ROS uses -1 for unknown and 0 to 100 for the chance of being occupied.
        return [
            -1 if score is None else round(100.0 / (1.0 + math.exp(-score)))
            for score in self.scores
        ]


def cells_between(
    start: tuple[int, int],
    end: tuple[int, int],
) -> list[tuple[int, int]]:
    # Bresenham's line: the cells a beam crosses, excluding the end cell.
    column, row = start
    end_column, end_row = end

    column_distance = abs(end_column - column)
    row_distance = -abs(end_row - row)
    column_step = 1 if column < end_column else -1
    row_step = 1 if row < end_row else -1
    error = column_distance + row_distance

    cells = []
    while (column, row) != (end_column, end_row):
        cells.append((column, row))
        doubled_error = 2 * error
        if doubled_error >= row_distance:
            error += row_distance
            column += column_step
        if doubled_error <= column_distance:
            error += column_distance
            row += row_step

    return cells
