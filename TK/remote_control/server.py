"""Flask entry point for manual remote control mode."""

from __future__ import annotations

import atexit
import os
import signal
from pathlib import Path

from flask import Flask

from routes import ModeLock, RemoteMotorController, register_routes


def create_app() -> tuple[Flask, RemoteMotorController, ModeLock]:
    """Create app, motor controller, and mode lock."""
    project_root = Path(__file__).resolve().parent.parent
    lock = ModeLock(project_root / ".robot_mode.lock", mode_name="remote_control")
    lock.acquire()

    app = Flask(__name__, template_folder="templates")
    controller = RemoteMotorController()
    register_routes(app, controller)
    return app, controller, lock


def main() -> None:
    app, controller, lock = create_app()

    def shutdown() -> None:
        controller.shutdown()
        lock.release()

    def handle_signal(signum: int, _frame: object) -> None:
        shutdown()
        raise SystemExit(f"Received signal {signum}, shutting down safely.")

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, handle_signal)

    atexit.register(shutdown)

    host = os.getenv("REMOTE_CONTROL_HOST", "0.0.0.0")
    port = int(os.getenv("REMOTE_CONTROL_PORT", "5000"))
    debug = os.getenv("REMOTE_CONTROL_DEBUG", "0") == "1"

    app.run(host=host, port=port, debug=debug)


if __name__ == "__main__":
    main()
