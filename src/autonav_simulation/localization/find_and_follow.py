# Finds the robot with the particle filter, then follows it with scan matching. When the
# scans stop fitting the map, somebody has probably moved the robot, so it searches again.
# Independent of ROS. A pose is (x [m], y [m], heading [rad]).

from particle_tracker import ParticleTracker
from pose_tracker import MAX_MISS_M, PoseTracker, add_poses, reverse_pose
from saved_map import SavedMap
from scan_matcher import Pose, find_pose

# On a recorded drive, scans missed the walls by at most 5 cm at the right place, and at a
# wrong place usually by more than 20 cm. With 30% of the beams blocked, the right place
# passes this limit too, but never for more than 6 scans in a row.
LOST_MISS_M = 0.15

# One bad scan can be a person walking past. This many in a row, about 2 s, cannot.
LOST_SCANS = 20


class FindAndFollow:
    # Has the same parts as PoseTracker, so the localizer can use it instead.
    def __init__(
        self,
        saved_map: SavedMap,
        start_correction: Pose,
        lost: bool = False,
        seed: int | None = None,
    ) -> None:
        self.saved_map = saved_map
        self.seed = seed
        self.follower = PoseTracker(saved_map, start_correction)
        self.searcher = None
        self.bad_scans = 0
        if lost:
            self.search()

    @property
    def is_lost(self) -> bool:
        return self.searcher is not None

    @property
    def correction(self) -> Pose:
        return self.follower.correction

    def search(self) -> None:
        # Forget the old place and put guesses all over the map.
        self.searcher = ParticleTracker(
            self.saved_map, self.correction, lost=True, seed=self.seed
        )
        self.bad_scans = 0

    def update(
        self, points: list[tuple[float, float]], odometry: Pose
    ) -> tuple[Pose, float, bool]:
        if self.is_lost:
            return self.find(points, odometry)

        pose, miss_m, accepted = self.follower.update(points, odometry)
        if points and self.is_bad(miss_m > LOST_MISS_M):
            self.search()
        return pose, miss_m, accepted

    def find(
        self, points: list[tuple[float, float]], odometry: Pose
    ) -> tuple[Pose, float, bool]:
        pose, miss_m, _ = self.searcher.update(points, odometry)
        if not points or not self.searcher.filter.is_found:
            return pose, miss_m, False

        # The guesses agree. Believe them only if the scan really fits there.
        pose, miss_m = find_pose(self.saved_map, points, pose)
        if miss_m <= MAX_MISS_M:
            correction = add_poses(pose, reverse_pose(odometry))
            self.follower = PoseTracker(self.saved_map, correction)
            self.searcher = None
            self.bad_scans = 0
            return pose, miss_m, True

        # They agree on a wrong place, so start again with new guesses.
        if self.is_bad(True):
            self.search()
        return pose, miss_m, False

    def is_bad(self, bad: bool) -> bool:
        # Counts bad scans in a row; one good scan starts the count again.
        self.bad_scans = self.bad_scans + 1 if bad else 0
        return self.bad_scans >= LOST_SCANS
