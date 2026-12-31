# Spreads the mistake of a loop over all poses of a drive, independent of ROS.
# A pose is x [m], y [m], heading [rad]. A link says how one pose was measured from
# another: (first pose number, second pose number, measured step, trust).
# Trust has three numbers, for forward, left and turn: 1 / (typical error squared).

import numpy as np

Link = tuple[int, int, np.ndarray, np.ndarray]

# The first pose never moves. Otherwise the whole map could slide away.
HOLD = 1e9

# Stop when no pose moves more than this in one round [m or rad].
SMALL_MOVE = 1e-5


def wrap(angle):
    # Bring an angle into the range -pi to pi, so 179 and -179 degrees are 2 apart.
    return np.arctan2(np.sin(angle), np.cos(angle))


def step_between(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    # Pose b as seen from pose a: forward, left, turn.
    c, s = np.cos(a[2]), np.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, wrap(b[2] - a[2])])


def take_step(a: np.ndarray, step: np.ndarray) -> np.ndarray:
    # The opposite of step_between: start at pose a and make this step.
    c, s = np.cos(a[2]), np.sin(a[2])
    return np.array(
        [
            a[0] + c * step[0] - s * step[1],
            a[1] + s * step[0] + c * step[1],
            wrap(a[2] + step[2]),
        ]
    )


def slopes(a: np.ndarray, b: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    # How the step from a to b changes when a (first table) or b (second) moves a little.
    c, s = np.cos(a[2]), np.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    A = np.array([[-c, -s, -s * dx + c * dy], [s, -c, -c * dx - s * dy], [0, 0, -1]])
    B = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])
    return A, B


def optimize(poses, links: list[Link], rounds: int = 10) -> np.ndarray:
    # Find the poses that fit all links best (least squares, Gauss-Newton).
    poses = np.array(poses, dtype=float)
    n = 3 * len(poses)

    for _ in range(rounds):
        # H says who is linked to whom; b says where the links pull.
        H, b = np.zeros((n, n)), np.zeros(n)
        H[:3, :3] = np.eye(3) * HOLD

        for i, j, measured, trust in links:
            mistake = step_between(poses[i], poses[j]) - measured
            mistake[2] = wrap(mistake[2])
            A, B = slopes(poses[i], poses[j])
            W = np.diag(trust)
            I, J = slice(3 * i, 3 * i + 3), slice(3 * j, 3 * j + 3)
            H[I, I] += A.T @ W @ A
            H[I, J] += A.T @ W @ B
            H[J, I] += B.T @ W @ A
            H[J, J] += B.T @ W @ B
            b[I] -= A.T @ W @ mistake
            b[J] -= B.T @ W @ mistake

        # cos and sin are curves, so solve with straight lines and repeat.
        moves = np.linalg.solve(H, b).reshape(-1, 3)
        poses += moves
        if np.abs(moves).max() < SMALL_MOVE:
            break

    poses[:, 2] = wrap(poses[:, 2])
    return poses
