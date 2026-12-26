# Loads a saved map and answers one question: how far is a point from the nearest wall?
# Independent of ROS. Positions are metres in the map's frame.

import math
from pathlib import Path

import yaml

# Grey levels the mapper uses for occupied and free cells.
BLACK_OCCUPIED = 0
WHITE_FREE = 254

# Distances are capped here, so one bad beam cannot spoil the whole result.
MAX_DISTANCE_M = 0.5


class SavedMap:
    def __init__(self, yaml_file: Path) -> None:
        details = yaml.safe_load(yaml_file.read_text())
        self.resolution_m = details["resolution"]
        self.origin_x_m, self.origin_y_m, _ = details["origin"]

        # The picture is a short text header followed by one byte per cell.
        content = (yaml_file.parent / details["image"]).read_bytes()
        kind, width, height, _, pixels = content.split(maxsplit=4)
        self.width_cells = int(width)
        self.height_cells = int(height)
        if kind != b"P5" or len(pixels) != self.width_cells * self.height_cells:
            raise ValueError(f"Cannot read the map picture for {yaml_file}.")

        # The picture starts at the top row, but map rows count from the bottom.
        rows, columns = self.height_cells, self.width_cells
        self.walls = [
            (index % columns, rows - 1 - index // columns)
            for index, grey in enumerate(pixels)
            if grey == BLACK_OCCUPIED
        ]
        if not self.walls:
            raise ValueError("The saved map has no walls.")

        # The same cells for RViz, bottom row first: 100 wall, 0 free, -1 unknown.
        meaning = {BLACK_OCCUPIED: 100, WHITE_FREE: 0}
        self.ros_data = [
            meaning.get(grey, -1)
            for row in reversed(range(rows))
            for grey in pixels[row * columns : (row + 1) * columns]
        ]

        self.distances = self._measure_distances()

    def _measure_distances(self) -> list[float]:
        # Work out every cell's wall distance once, at the start. The search asks this
        # many thousands of times, so looking up a ready answer is much faster.
        distances = [MAX_DISTANCE_M] * (self.width_cells * self.height_cells)
        reach = round(MAX_DISTANCE_M / self.resolution_m)
        nearby = [
            (across, up, math.hypot(across, up) * self.resolution_m)
            for across in range(-reach, reach + 1)
            for up in range(-reach, reach + 1)
        ]

        for wall_column, wall_row in self.walls:
            for across, up, distance_m in nearby:
                column = wall_column + across
                row = wall_row + up
                if 0 <= column < self.width_cells and 0 <= row < self.height_cells:
                    index = row * self.width_cells + column
                    distances[index] = min(distances[index], distance_m)
        return distances

    def distance_to_wall(self, x_m: float, y_m: float) -> float:
        # Example: a point 1 m from the map's left edge is 1 / 0.05 = column 20.
        column = math.floor((x_m - self.origin_x_m) / self.resolution_m)
        row = math.floor((y_m - self.origin_y_m) / self.resolution_m)
        if 0 <= column < self.width_cells and 0 <= row < self.height_cells:
            return self.distances[row * self.width_cells + column]
        return MAX_DISTANCE_M
