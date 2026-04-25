"""L298N motor driver abstraction using RPi.GPIO."""

from __future__ import annotations

import RPi.GPIO as GPIO

from config import PWM_FREQUENCY_HZ


class L298NDriver:
    """Controls a differential-drive robot through an L298N module."""

    def __init__(
        self,
        left_in1: int,
        left_in2: int,
        left_en: int,
        right_in3: int,
        right_in4: int,
        right_en: int,
        default_speed_percent: float,
        invert_left: bool = False,
        invert_right: bool = False,
    ) -> None:
        self.left_in1 = left_in1
        self.left_in2 = left_in2
        self.left_en = left_en
        self.right_in3 = right_in3
        self.right_in4 = right_in4
        self.right_en = right_en
        self.default_speed_percent = float(default_speed_percent)
        self.invert_left = invert_left
        self.invert_right = invert_right

        GPIO.setup(self.left_in1, GPIO.OUT)
        GPIO.setup(self.left_in2, GPIO.OUT)
        GPIO.setup(self.left_en, GPIO.OUT)
        GPIO.setup(self.right_in3, GPIO.OUT)
        GPIO.setup(self.right_in4, GPIO.OUT)
        GPIO.setup(self.right_en, GPIO.OUT)

        self.left_pwm = GPIO.PWM(self.left_en, PWM_FREQUENCY_HZ)
        self.right_pwm = GPIO.PWM(self.right_en, PWM_FREQUENCY_HZ)
        self.left_pwm.start(0)
        self.right_pwm.start(0)

        self.stop()

    def set_speed(self, speed_percent: float | None = None) -> None:
        """Update PWM duty cycle for both motors."""
        speed = self.default_speed_percent if speed_percent is None else speed_percent
        speed = max(0.0, min(100.0, float(speed)))
        self.left_pwm.ChangeDutyCycle(speed)
        self.right_pwm.ChangeDutyCycle(speed)

    def forward(self, speed_percent: float | None = None) -> None:
        self.set_speed(speed_percent)
        if self.invert_left:
            GPIO.output(self.left_in1, GPIO.LOW)
            GPIO.output(self.left_in2, GPIO.HIGH)
        else:
            GPIO.output(self.left_in1, GPIO.HIGH)
            GPIO.output(self.left_in2, GPIO.LOW)

        if self.invert_right:
            GPIO.output(self.right_in3, GPIO.LOW)
            GPIO.output(self.right_in4, GPIO.HIGH)
        else:
            GPIO.output(self.right_in3, GPIO.HIGH)
            GPIO.output(self.right_in4, GPIO.LOW)

    def backward(self, speed_percent: float | None = None) -> None:
        self.set_speed(speed_percent)
        if self.invert_left:
            GPIO.output(self.left_in1, GPIO.HIGH)
            GPIO.output(self.left_in2, GPIO.LOW)
        else:
            GPIO.output(self.left_in1, GPIO.LOW)
            GPIO.output(self.left_in2, GPIO.HIGH)

        if self.invert_right:
            GPIO.output(self.right_in3, GPIO.HIGH)
            GPIO.output(self.right_in4, GPIO.LOW)
        else:
            GPIO.output(self.right_in3, GPIO.LOW)
            GPIO.output(self.right_in4, GPIO.HIGH)

    def turn_left(self, speed_percent: float | None = None) -> None:
        """Spin in place to the left."""
        self.set_speed(speed_percent)
        # Left wheel backward + right wheel forward.
        if self.invert_left:
            GPIO.output(self.left_in1, GPIO.HIGH)
            GPIO.output(self.left_in2, GPIO.LOW)
        else:
            GPIO.output(self.left_in1, GPIO.LOW)
            GPIO.output(self.left_in2, GPIO.HIGH)

        if self.invert_right:
            GPIO.output(self.right_in3, GPIO.LOW)
            GPIO.output(self.right_in4, GPIO.HIGH)
        else:
            GPIO.output(self.right_in3, GPIO.HIGH)
            GPIO.output(self.right_in4, GPIO.LOW)

    def turn_right(self, speed_percent: float | None = None) -> None:
        """Spin in place to the right."""
        self.set_speed(speed_percent)
        # Left wheel forward + right wheel backward.
        if self.invert_left:
            GPIO.output(self.left_in1, GPIO.LOW)
            GPIO.output(self.left_in2, GPIO.HIGH)
        else:
            GPIO.output(self.left_in1, GPIO.HIGH)
            GPIO.output(self.left_in2, GPIO.LOW)

        if self.invert_right:
            GPIO.output(self.right_in3, GPIO.HIGH)
            GPIO.output(self.right_in4, GPIO.LOW)
        else:
            GPIO.output(self.right_in3, GPIO.LOW)
            GPIO.output(self.right_in4, GPIO.HIGH)

    def stop(self) -> None:
        GPIO.output(self.left_in1, GPIO.LOW)
        GPIO.output(self.left_in2, GPIO.LOW)
        GPIO.output(self.right_in3, GPIO.LOW)
        GPIO.output(self.right_in4, GPIO.LOW)
        self.left_pwm.ChangeDutyCycle(0)
        self.right_pwm.ChangeDutyCycle(0)

    def cleanup(self) -> None:
        """Stop PWM channels. Global GPIO cleanup is done in main."""
        self.stop()
        self.left_pwm.stop()
        self.right_pwm.stop()
