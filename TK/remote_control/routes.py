"""Routes and control service for manual remote control mode."""

from __future__ import annotations

import os
import threading
from pathlib import Path
from typing import Callable

import RPi.GPIO as GPIO
from flask import Flask, jsonify, render_template

# Ensure imports resolve to existing robot modules without modifying them.
PROJECT_ROOT = Path(__file__).resolve().parent.parent
ROBOT_ROOT = PROJECT_ROOT / "robot"
if str(ROBOT_ROOT) not in os.sys.path:
    os.sys.path.insert(0, str(ROBOT_ROOT))

from config import DEFAULT_SPEED_PERCENT, GPIO_MODE, MOTOR_INVERT, MOTOR_PINS  # noqa: E402
from motors.l298n_driver import L298NDriver  # noqa: E402


class ModeLock:
    """Simple lock to prevent another control mode from starting."""

    def __init__(self, lock_path: Path, mode_name: str) -> None:
        self.lock_path = lock_path
        self.mode_name = mode_name
        self._locked = False

    def acquire(self) -> None:
        if self._locked:
            return
        flags = os.O_CREAT | os.O_EXCL | os.O_WRONLY
        try:
            fd = os.open(str(self.lock_path), flags)
            payload = f"{self.mode_name}:{os.getpid()}\n"
            os.write(fd, payload.encode("utf-8"))
            os.close(fd)
            self._locked = True
        except FileExistsError as exc:
            raise RuntimeError(
                "Another robot mode is already running. Stop it before starting remote control."
            ) from exc

    def release(self) -> None:
        if not self._locked:
            return
        try:
            self.lock_path.unlink(missing_ok=True)
        finally:
            self._locked = False


class RemoteMotorController:
    """Thread-safe adapter that maps HTTP commands to motor actions."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._setup_gpio()
        self._driver = L298NDriver(
            left_in1=MOTOR_PINS["left"]["in1"],
            left_in2=MOTOR_PINS["left"]["in2"],
            left_en=MOTOR_PINS["left"]["en"],
            right_in3=MOTOR_PINS["right"]["in3"],
            right_in4=MOTOR_PINS["right"]["in4"],
            right_en=MOTOR_PINS["right"]["en"],
            default_speed_percent=DEFAULT_SPEED_PERCENT,
            invert_left=MOTOR_INVERT["left"],
            invert_right=MOTOR_INVERT["right"],
        )

        self._commands: dict[str, Callable[[], None]] = {
            "forward": lambda: self._driver.forward(),
            "backward": lambda: self._driver.backward(),
            "left": lambda: self._driver.turn_left(),
            "right": lambda: self._driver.turn_right(),
            "stop": self._driver.stop,
        }

    @staticmethod
    def _setup_gpio() -> None:
        GPIO.setwarnings(False)
        if GPIO_MODE.upper() != "BCM":
            raise ValueError("Only BCM mode is supported by this project.")
        GPIO.setmode(GPIO.BCM)

    def execute(self, action: str) -> None:
        command = self._commands.get(action)
        if command is None:
            raise ValueError(f"Unsupported action: {action}")
        with self._lock:
            command()

    def shutdown(self) -> None:
        with self._lock:
            self._driver.stop()
            self._driver.cleanup()
            GPIO.cleanup()


def register_routes(app: Flask, controller: RemoteMotorController) -> None:
    """Register manual control endpoints."""

    @app.get("/")
    def index() -> str:
        return render_template("index.html")

    @app.post("/command/<action>")
    def command(action: str):
        try:
            controller.execute(action)
        except ValueError as exc:
            return jsonify({"ok": False, "error": str(exc)}), 400
        except Exception as exc:  # pragma: no cover - hardware/runtime guard
            return jsonify({"ok": False, "error": f"Command failed: {exc}"}), 500
        return jsonify({"ok": True, "action": action})
