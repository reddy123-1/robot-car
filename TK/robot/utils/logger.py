"""Simple console logger for robot debugging output."""

from datetime import datetime


def log(message: str) -> None:
    """Print a timestamped debug message."""
    now = datetime.now().strftime("%H:%M:%S")
    print(f"[{now}] {message}")
