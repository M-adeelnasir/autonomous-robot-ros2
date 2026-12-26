# Keeps track of a delivery trip, independent of ROS: where to go and what comes next.
# Places are metres on the map and times are seconds.

from dataclasses import dataclass
from enum import Enum


@dataclass(frozen=True)
class Stop:
    name: str
    x_m: float
    y_m: float
    wait_s: float


class State(Enum):
    DRIVING = "driving"
    WAITING = "waiting"
    DONE = "done"
    FAILED = "failed"


class DeliveryMission:
    def __init__(self, stops: list[Stop]) -> None:
        self.stops = stops
        self.index = 0
        self.state = State.DRIVING
        self.leave_at_s = 0.0

    @property
    def stop(self) -> Stop:
        return self.stops[self.index]

    def arrive(self, now_s: float) -> None:
        self.state = State.WAITING
        self.leave_at_s = now_s + self.stop.wait_s

    def fail(self) -> None:
        self.state = State.FAILED

    def leave_if_ready(self, now_s: float) -> bool:
        # Returns True when the robot should start driving to the next stop.
        if self.state is not State.WAITING or now_s < self.leave_at_s:
            return False

        if self.index + 1 == len(self.stops):
            self.state = State.DONE
            return False

        self.index += 1
        self.state = State.DRIVING
        return True
