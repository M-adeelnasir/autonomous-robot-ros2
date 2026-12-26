# Finds a short, safe path across a grid map, independent of ROS.
# A cell is (column, row), counted from the map's lower-left corner.

import heapq
import math

Cell = tuple[int, int]

# Map values: 0 is free floor, WALL_FROM and above is a wall, -1 is unknown.
FREE = 0
WALL_FROM = 65

# The eight neighbours of a cell, with the length of each step in cells.
STEPS = [
    (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
    (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)),
    (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2)),
]


def find_safe_cells(
    data: list[int], width: int, height: int, gap_cells: float
) -> set[Cell]:
    # Start with every cell that is known to be free floor.
    safe = {
        (index % width, index // width)
        for index, value in enumerate(data)
        if value == FREE
    }

    # Then remove all cells that are too close to a wall.
    reach = math.ceil(gap_cells)
    too_close = [
        (across, up)
        for across in range(-reach, reach + 1)
        for up in range(-reach, reach + 1)
        if math.hypot(across, up) <= gap_cells
    ]
    for index, value in enumerate(data):
        if value >= WALL_FROM:
            column, row = index % width, index // width
            safe.difference_update(
                (column + across, row + up) for across, up in too_close
            )
    return safe


def find_path(safe: set[Cell], start: Cell, goal: Cell) -> list[Cell]:
    # A* search. An empty list means there is no safe path.
    if start not in safe or goal not in safe:
        return []

    def distance_left(cell: Cell) -> float:
        # A straight line to the goal; the real path can never be shorter.
        return math.hypot(goal[0] - cell[0], goal[1] - cell[1])

    # Cells to look at next. The one with the shortest expected total comes first.
    waiting = [(distance_left(start), start)]
    walked = {start: 0.0}
    came_from = {}
    finished = set()

    while waiting:
        _, cell = heapq.heappop(waiting)
        if cell == goal:
            return walk_back(came_from, goal)
        if cell in finished:
            continue
        finished.add(cell)

        for across, up, length in STEPS:
            neighbour = (cell[0] + across, cell[1] + up)
            if neighbour not in safe:
                continue

            # Keep this route only if it is the shortest way to the neighbour so far.
            new_walked = walked[cell] + length
            if new_walked < walked.get(neighbour, math.inf):
                walked[neighbour] = new_walked
                came_from[neighbour] = cell
                expected_total = new_walked + distance_left(neighbour)
                heapq.heappush(waiting, (expected_total, neighbour))

    return []


def walk_back(came_from: dict[Cell, Cell], goal: Cell) -> list[Cell]:
    # Follow the remembered steps from the goal to the start, then turn them around.
    path = [goal]
    while path[-1] in came_from:
        path.append(came_from[path[-1]])
    path.reverse()
    return path
