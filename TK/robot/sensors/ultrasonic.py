"""HC-SR04 ultrasonic sensor helpers with timeout protection."""

from __future__ import annotations

import time
from typing import Dict

import RPi.GPIO as GPIO

from config import INTER_SENSOR_DELAY_SEC, MAX_DISTANCE_CM, SENSOR_TIMEOUT_SEC


class UltrasonicSensor:
    """Represents a single HC-SR04 ultrasonic sensor."""

    def __init__(self, trig_pin: int, echo_pin: int, timeout_sec: float = SENSOR_TIMEOUT_SEC) -> None:
        self.trig_pin = trig_pin
        self.echo_pin = echo_pin
        self.timeout_sec = timeout_sec

        GPIO.setup(self.trig_pin, GPIO.OUT)
        GPIO.setup(self.echo_pin, GPIO.IN)
        GPIO.output(self.trig_pin, GPIO.LOW)
        time.sleep(0.05)

    def read_distance_cm(self) -> float:
        """
        Measure distance in cm.
        Returns MAX_DISTANCE_CM when a timeout happens.
        """
        # Ensure trigger is low, then emit a 10us pulse.
        GPIO.output(self.trig_pin, GPIO.LOW)
        time.sleep(0.000002)
        GPIO.output(self.trig_pin, GPIO.HIGH)
        time.sleep(0.00001)
        GPIO.output(self.trig_pin, GPIO.LOW)

        start_deadline = time.monotonic() + self.timeout_sec
        pulse_start = None
        while time.monotonic() < start_deadline:
            if GPIO.input(self.echo_pin) == GPIO.HIGH:
                pulse_start = time.monotonic()
                break

        if pulse_start is None:
            return MAX_DISTANCE_CM

        end_deadline = time.monotonic() + self.timeout_sec
        pulse_end = None
        while time.monotonic() < end_deadline:
            if GPIO.input(self.echo_pin) == GPIO.LOW:
                pulse_end = time.monotonic()
                break

        if pulse_end is None:
            return MAX_DISTANCE_CM

        pulse_duration = pulse_end - pulse_start
        # Speed of sound conversion:
        # distance (cm) = pulse_duration * 34300 / 2
        distance_cm = (pulse_duration * 34300.0) / 2.0
        return min(distance_cm, MAX_DISTANCE_CM)


class UltrasonicArray:
    """Sequentially reads left, center, right sensors to reduce interference."""

    def __init__(self, sensor_pins: Dict[str, Dict[str, int]]) -> None:
        self.sensors = {
            name: UltrasonicSensor(pins["trig"], pins["echo"])
            for name, pins in sensor_pins.items()
        }

    def read_all(self) -> Dict[str, float]:
        readings: Dict[str, float] = {}
        for name in ("left", "center", "right"):
            readings[name] = self.sensors[name].read_distance_cm()
            time.sleep(INTER_SENSOR_DELAY_SEC)
        return readings

    def read_one(self, name: str) -> float:
        """Read a single named sensor."""
        return self.sensors[name].read_distance_cm()
