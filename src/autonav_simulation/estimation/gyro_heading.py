# Turn gyro readings into a heading, independent of ROS.
# A gyro measures turning speed [rad/s], so heading is found by adding up small turns.
# Heading is radians, positive to the left, and starts at 0 when calibration ends.


class GyroHeading:
    def __init__(self, calibration_samples: int = 100) -> None:
        self.calibration_samples = calibration_samples
        self.still_readings: list[float] = []

        # The false turning speed the gyro reports at rest; None until measured.
        self.bias_rad_s: float | None = None

        # The raw heading ignores the bias, so the two can be compared.
        self.raw_heading_rad = 0.0
        self.corrected_heading_rad = 0.0

    @property
    def is_calibrated(self) -> bool:
        return self.bias_rad_s is not None

    def update(self, rate_rad_s: float, elapsed_s: float, is_still: bool) -> None:
        if self.bias_rad_s is None:
            self._calibrate(rate_rad_s, is_still)
            return

        # Turning speed times time gives the small turn made since the last reading.
        self.raw_heading_rad += rate_rad_s * elapsed_s
        self.corrected_heading_rad += (rate_rad_s - self.bias_rad_s) * elapsed_s

    def _calibrate(self, rate_rad_s: float, is_still: bool) -> None:
        # Movement would be mistaken for bias, so start counting again.
        if not is_still:
            self.still_readings.clear()
            return

        self.still_readings.append(rate_rad_s)
        if len(self.still_readings) == self.calibration_samples:
            self.bias_rad_s = sum(self.still_readings) / self.calibration_samples
