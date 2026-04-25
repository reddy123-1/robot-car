"""Movement primitives for differential-drive robot."""

from __future__ import annotations

import time

from config import CELL_TRAVEL_SEC, DEFAULT_SPEED_PERCENT, TURN_DURATION_SEC, TURN_SPEED_PERCENT
from motors.l298n_driver import L298NDriver


class MovementController:
    """Wraps low-level motor driver with timed movement actions."""

    def __init__(self, driver: L298NDriver) -> None:
        self.driver = driver

    def forward(self, duration_sec: float = CELL_TRAVEL_SEC, speed_percent: float = DEFAULT_SPEED_PERCENT) -> None:
        self.driver.forward(speed_percent)
        time.sleep(duration_sec)
        self.driver.stop()

    def turn_left(self, duration_sec: float = TURN_DURATION_SEC, speed_percent: float = TURN_SPEED_PERCENT) -> None:
        self.driver.turn_left(speed_percent)
        time.sleep(duration_sec)
        self.driver.stop()

    def turn_right(self, duration_sec: float = TURN_DURATION_SEC, speed_percent: float = TURN_SPEED_PERCENT) -> None:
        self.driver.turn_right(speed_percent)
        time.sleep(duration_sec)
        self.driver.stop()

    def stop(self) -> None:
        self.driver.stop()
