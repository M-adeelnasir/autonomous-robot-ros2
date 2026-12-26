# Draws the two localization images used in the README files.
# It runs the project's real localization, planning and path-following code on the
# saved map. The LiDAR scans and the wheel error are simulated.
#
# Run it from the top folder of the repository:
#   python3 docs/images/make_localization_images.py

import math
import random
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap

ROOT = Path(__file__).resolve().parents[2]
for folder in ("localization", "planning", "following"):
    sys.path.insert(0, str(ROOT / "src" / "autonav_simulation" / folder))

from grid_planner import find_path, find_safe_cells
from pose_tracker import PoseTracker, add_poses
from pure_pursuit import PurePursuit
from saved_map import SavedMap
from scan_matcher import average_miss, find_pose, scan_to_points

# Walls and shelves of warehouse.wbt on the map: centre x, y and half sizes [m].
BOXES = [
    (5.0, 0.0, 0.05, 2.55), (-1.0, 0.0, 0.05, 2.55),
    (2.0, 2.5, 2.95, 0.05), (2.0, -2.5, 2.95, 0.05),
    (2.0, 1.0, 0.90, 0.25), (2.0, -1.0, 0.90, 0.25),
]
BEAM_STEP = math.radians(1.0)
FIRST_BEAM = -math.pi + BEAM_STEP / 2.0

# The wheels measure every distance and turn this much too long.
WHEEL_ERROR = 0.03

BACKGROUND = "#ffffff"
TEXT = "#191919"
QUIET_TEXT = "#666666"
BLUE = "#257de0"
ORANGE = "#f47230"
MAP_COLOURS = ListedColormap(["#e1e0d9", "#ffffff", "#666666"])


def beam_length(x_m, y_m, angle):
    # Distance from this point to the nearest box in this direction.
    across = math.cos(angle) or 1e-12
    up = math.sin(angle) or 1e-12
    nearest = math.inf
    for box_x, box_y, half_x, half_y in BOXES:
        x_hits = sorted(((box_x + side * half_x - x_m) / across) for side in (-1, 1))
        y_hits = sorted(((box_y + side * half_y - y_m) / up) for side in (-1, 1))
        enter = max(x_hits[0], y_hits[0])
        leave = min(x_hits[1], y_hits[1])
        if 0.0 < enter <= leave:
            nearest = min(nearest, enter)
    return nearest


def scan_points(pose):
    # A simulated scan with 1 cm noise, turned into points by the real function.
    x_m, y_m, heading = pose
    ranges = [
        beam_length(x_m, y_m, heading + FIRST_BEAM + i * BEAM_STEP)
        + random.gauss(0.0, 0.01)
        for i in range(360)
    ]
    return scan_to_points(ranges, FIRST_BEAM, BEAM_STEP, 0.12, 8.0)


def draw_map(axes, saved_map):
    width, height = saved_map.width_cells, saved_map.height_cells
    size = saved_map.resolution_m
    left, bottom = saved_map.origin_x_m, saved_map.origin_y_m
    rows = [
        [{-1: 0, 0: 1, 100: 2}[value] for value in
         saved_map.ros_data[row * width : (row + 1) * width]]
        for row in range(height)
    ]
    axes.imshow(
        rows, origin="lower", cmap=MAP_COLOURS, vmin=0, vmax=2,
        extent=(left, left + width * size, bottom, bottom + height * size),
    )


def tidy(axes, title, note):
    axes.set_xlim(-1.5, 5.5)
    axes.set_ylim(-3.0, 3.0)
    axes.set_aspect("equal")
    axes.set_xticks([])
    axes.set_yticks([])
    axes.set_facecolor(BACKGROUND)
    for side in axes.spines.values():
        side.set_visible(False)
    axes.set_title(title, loc="left", fontsize=12, color=TEXT, weight="bold", pad=26)
    axes.text(0, 1.03, note, transform=axes.transAxes, fontsize=10, color=QUIET_TEXT)


def draw_robot(axes, pose):
    x_m, y_m, heading = pose
    axes.plot(x_m, y_m, "o", color=TEXT, markersize=9, zorder=5)
    axes.plot(
        [x_m, x_m + 0.45 * math.cos(heading)], [y_m, y_m + 0.45 * math.sin(heading)],
        color=TEXT, linewidth=2.5, zorder=5,
    )


def draw_points(axes, points, pose):
    placed = [add_poses(pose, (forward, left, 0.0)) for forward, left in points]
    axes.plot(
        [p[0] for p in placed], [p[1] for p in placed],
        "o", color=BLUE, markersize=4, zorder=4,
    )


def draw_matching(saved_map, file):
    true_pose = (0.55, 0.15, math.radians(8.0))
    guess = add_poses(true_pose, (0.25, -0.25, math.radians(-15.0)))
    points = scan_points(true_pose)
    found, miss_m = find_pose(saved_map, points, guess)
    guess_miss_m = average_miss(saved_map, points, guess)
    error_cm = 100.0 * math.dist(found[:2], true_pose[:2])
    print(f"guess miss {guess_miss_m:.3f} m, found miss {miss_m:.3f} m, "
          f"pose error {error_cm:.1f} cm, "
          f"{math.degrees(abs(found[2] - true_pose[2])):.2f} deg")

    figure, panels = plt.subplots(1, 3, figsize=(15, 5), facecolor=BACKGROUND)
    tidy(panels[0], "1. The LiDAR measures distances",
         "Each dot is where one beam hit something")
    draw_points(panels[0], points, (0.55, 0.15, 0.0))
    draw_robot(panels[0], (0.55, 0.15, 0.0))

    tidy(panels[1], "2. Try a first guess on the map",
         f"Dots miss the walls by {guess_miss_m * 100:.0f} cm on average")
    draw_map(panels[1], saved_map)
    draw_points(panels[1], points, guess)
    draw_robot(panels[1], guess)

    tidy(panels[2], "3. Keep the pose that fits best",
         f"Dots miss by {miss_m * 100:.1f} cm; the robot is {error_cm:.0f} cm "
         "from its true place")
    draw_map(panels[2], saved_map)
    draw_points(panels[2], points, found)
    draw_robot(panels[2], found)

    figure.text(0.01, 0.015, "Real saved map and matching code; simulated LiDAR scan. "
                "Dark: walls and shelves. Grey: not seen while mapping.",
                fontsize=9.5, color=QUIET_TEXT)
    figure.subplots_adjust(left=0.01, right=0.99, top=0.84, bottom=0.05, wspace=0.04)
    figure.savefig(file, dpi=110, facecolor=BACKGROUND)
    plt.close(figure)


def drive_mission(saved_map):
    # Drive pickup, delivery and home, and note where each method puts the robot.
    size = saved_map.resolution_m
    left, bottom = saved_map.origin_x_m, saved_map.origin_y_m
    safe = find_safe_cells(
        saved_map.ros_data, saved_map.width_cells, saved_map.height_cells, 0.40 / size
    )

    def cell(x_m, y_m):
        return math.floor((x_m - left) / size), math.floor((y_m - bottom) / size)

    true_pose = odometry = (0.0, 0.0, 0.0)
    tracker = PoseTracker(saved_map, (0.0, 0.0, 0.0))
    travelled_m = 0.0
    log = []
    for goal in ((0.0, 1.75), (4.0, -1.75), (0.0, 0.0)):
        cells = find_path(safe, cell(*true_pose[:2]), cell(*goal))
        pursuit = PurePursuit(
            [(left + (c + 0.5) * size, bottom + (r + 0.5) * size) for c, r in cells]
        )
        while True:
            speed, turn = pursuit.command(*true_pose)
            if speed == 0.0 and turn == 0.0:
                break
            for _ in range(3):
                move = speed * 0.1
                angle = turn * 0.1
                true_pose = add_poses(true_pose, (move, 0.0, angle))
                odometry = add_poses(
                    odometry,
                    (move * (1 + WHEEL_ERROR), 0.0, angle * (1 + WHEEL_ERROR)),
                )
                travelled_m += move
                speed, turn = pursuit.command(*true_pose)
            pose, _, _ = tracker.update(scan_points(true_pose), odometry)
            log.append((travelled_m, true_pose, odometry, pose))
    return log


def draw_tracking(saved_map, file):
    log = drive_mission(saved_map)
    distance = [entry[0] for entry in log]
    wheel_cm = [100 * math.dist(entry[1][:2], entry[2][:2]) for entry in log]
    lidar_cm = [100 * math.dist(entry[1][:2], entry[3][:2]) for entry in log]
    print(f"{distance[-1]:.1f} m driven: wheels {max(wheel_cm):.0f} cm off at most, "
          f"LiDAR {max(lidar_cm):.1f} cm")

    figure, (left_axes, right_axes) = plt.subplots(
        1, 2, figsize=(15, 5.4), facecolor=BACKGROUND, width_ratios=(1.15, 1)
    )
    tidy(left_axes, "Where each method thinks the robot drove",
         "Start, pickup, delivery and home")
    draw_map(left_axes, saved_map)
    left_axes.plot([e[1][0] for e in log], [e[1][1] for e in log], color=TEXT,
                   linewidth=1.5, linestyle=(0, (2, 2)), zorder=6, label="True path")
    left_axes.plot([e[2][0] for e in log], [e[2][1] for e in log], color=ORANGE,
                   linewidth=2.5, zorder=4, label="Wheels only")
    left_axes.plot([e[3][0] for e in log], [e[3][1] for e in log], color=BLUE,
                   linewidth=3.5, zorder=5, label="Wheels corrected by LiDAR")
    left_axes.legend(loc="lower center", bbox_to_anchor=(0.5, -0.09), ncol=3,
                     frameon=False, fontsize=10, labelcolor=TEXT)

    right_axes.set_facecolor(BACKGROUND)
    right_axes.plot(distance, wheel_cm, color=ORANGE, linewidth=2.5)
    right_axes.plot(distance, lidar_cm, color=BLUE, linewidth=2.5)
    right_axes.text(distance[-1] + 0.2, wheel_cm[-1], "Wheels only", va="center",
                    fontsize=10, color=TEXT)
    right_axes.text(distance[-1] + 0.2, lidar_cm[-1] + 1.5, "Corrected\nby LiDAR",
                    va="center", fontsize=10, color=TEXT)
    right_axes.set_xlim(0, distance[-1] * 1.22)
    right_axes.set_ylim(0, None)
    right_axes.grid(axis="y", color="#e7e7e7", linewidth=1)
    right_axes.set_axisbelow(True)
    right_axes.tick_params(length=0, labelsize=10, labelcolor=QUIET_TEXT)
    right_axes.set_xlabel("Distance driven [m]", fontsize=10, color=QUIET_TEXT)
    for name, side in right_axes.spines.items():
        side.set_visible(name == "bottom")
        side.set_color("#c2c2c2")
    right_axes.set_title("Position error [cm]", loc="left", fontsize=12, color=TEXT,
                         weight="bold", pad=26)
    right_axes.text(0, 1.03, "Wheel error can grow; the LiDAR keeps it small",
                    transform=right_axes.transAxes, fontsize=10, color=QUIET_TEXT)

    figure.text(0.01, 0.015, "Simulated drive with 3% wheel error; real saved map and "
                "localization code.", fontsize=9.5, color=QUIET_TEXT)
    figure.subplots_adjust(left=0.01, right=0.985, top=0.85, bottom=0.14, wspace=0.05)
    figure.savefig(file, dpi=110, facecolor=BACKGROUND)
    plt.close(figure)


def main():
    random.seed(4)
    saved_map = SavedMap(ROOT / "maps" / "warehouse.yaml")
    images = ROOT / "docs" / "images"
    draw_matching(saved_map, images / "localization-matching.png")
    draw_tracking(saved_map, images / "localization-tracking.png")


if __name__ == "__main__":
    main()
