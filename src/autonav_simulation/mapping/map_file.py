# Save an occupancy grid in the standard ROS map format, independent of ROS.
# A map is two files: a .pgm picture and a .yaml file that says how to read it.

from pathlib import Path

# Chance of being occupied, 0 to 100. One hit gives 70, so a wall needs two hits.
OCCUPIED_FROM = 75
FREE_UP_TO = 25

# Grey levels that ROS map tools expect.
BLACK_OCCUPIED = 0
WHITE_FREE = 254
GREY_UNKNOWN = 205


def to_grey(chance: int) -> int:
    if chance >= OCCUPIED_FROM:
        return BLACK_OCCUPIED
    if 0 <= chance <= FREE_UP_TO:
        return WHITE_FREE

    # Never seen (-1), or not enough evidence either way.
    return GREY_UNKNOWN


def save_map(
    path: Path,
    data: list[int],
    width_cells: int,
    height_cells: int,
    resolution_m: float,
    origin_x_m: float,
    origin_y_m: float,
) -> None:
    if len(data) != width_cells * height_cells:
        raise ValueError("The map data does not match its width and height.")

    path.parent.mkdir(parents=True, exist_ok=True)
    picture_file = path.with_suffix(".pgm")
    details_file = path.with_suffix(".yaml")

    # The grid starts at the bottom row, but a picture starts at the top row.
    pixels = bytearray()
    for row in reversed(range(height_cells)):
        start = row * width_cells
        pixels.extend(to_grey(chance) for chance in data[start:start + width_cells])

    # PGM is a tiny text header followed by one byte per pixel.
    header = f"P5\n{width_cells} {height_cells}\n255\n"
    picture_file.write_bytes(header.encode("ascii") + bytes(pixels))

    # Origin is the lower-left corner of the map: x [m], y [m], rotation [rad].
    details_file.write_text(
        f"image: {picture_file.name}\n"
        "mode: trinary\n"
        f"resolution: {resolution_m}\n"
        f"origin: [{origin_x_m}, {origin_y_m}, 0.0]\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.196\n"
    )
