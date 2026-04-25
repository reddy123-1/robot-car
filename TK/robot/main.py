"""Main entry point for A* path-planning autonomous robot."""

from __future__ import annotations

import random
import time
from typing import List, Tuple

import RPi.GPIO as GPIO

from config import (
    BLOCK_RECHECKS,
    BLOCK_WAIT_MAX_SEC,
    BLOCK_WAIT_MIN_SEC,
    CELL_TRAVEL_SEC,
    DEFAULT_SPEED_PERCENT,
    EXAMPLE_GRID_10X10,
    FRONT_OBSTACLE_THRESHOLD_CM,
    GOAL_POS,
    GPIO_MODE,
    MAIN_LOOP_DELAY_SEC,
    MOTOR_INVERT,
    MOTOR_PINS,
    START_POS,
    ULTRASONIC_PINS,
)
from control.movement import MovementController
from motors.l298n_driver import L298NDriver
from navigation.grid_map import GridMap
from navigation.planner import PathPlanner
from sensors.ultrasonic import UltrasonicArray
from utils.logger import log

GridPos = Tuple[int, int]


def setup_gpio() -> None:
    GPIO.setwarnings(False)
    if GPIO_MODE.upper() != "BCM":
        raise ValueError("Only BCM mode is supported by this project.")
    GPIO.setmode(GPIO.BCM)


def rotate_heading(heading: str, move: str) -> str:
    directions = ["N", "E", "S", "W"]
    idx = directions.index(heading)
    if move == "turn_left":
        return directions[(idx - 1) % 4]
    if move == "turn_right":
        return directions[(idx + 1) % 4]
    return heading


def dynamic_block_handler(
    sensors: UltrasonicArray,
    movement: MovementController,
    planner: PathPlanner,
    grid_map: GridMap,
    current_pos: GridPos,
    heading: str,
) -> bool:
    """Return True if path should be replanned, False if movement can continue."""
    movement.stop()
    for _ in range(BLOCK_RECHECKS):
        wait_s = random.uniform(BLOCK_WAIT_MIN_SEC, BLOCK_WAIT_MAX_SEC)
        log(f"Obstacle detected ahead. Waiting {wait_s:.2f}s before recheck.")
        time.sleep(wait_s)
        center_cm = sensors.read_one("center")
        if center_cm >= FRONT_OBSTACLE_THRESHOLD_CM:
            log(f"Obstacle cleared ({center_cm:.1f} cm). Continuing original path.")
            return False

    front_cell = planner.next_front_cell(current_pos, heading)
    if grid_map.mark_obstacle(front_cell):
        log(f"Obstacle persisted. Marked grid cell {front_cell} as blocked and triggering replan.")
    else:
        log(f"Obstacle persisted but front cell {front_cell} is out of map bounds; replanning anyway.")
    return True


def execute_move_with_monitoring(sensors: UltrasonicArray, movement: MovementController) -> bool:
    """
    Move forward one cell while continuously checking center sensor.
    Returns True if completed cell move, False if interrupted by obstacle.
    """
    elapsed = 0.0
    movement.driver.forward(DEFAULT_SPEED_PERCENT)
    while elapsed < CELL_TRAVEL_SEC:
        center_cm = sensors.read_one("center")
        if center_cm < FRONT_OBSTACLE_THRESHOLD_CM:
            log(
                f"Front obstacle detected while moving ({center_cm:.1f} cm < "
                f"{FRONT_OBSTACLE_THRESHOLD_CM:.1f} cm)."
            )
            movement.stop()
            return False
        time.sleep(MAIN_LOOP_DELAY_SEC)
        elapsed += MAIN_LOOP_DELAY_SEC
    movement.stop()
    return True


def run_robot() -> None:
    setup_gpio()
    motor_driver = L298NDriver(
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
    movement = MovementController(motor_driver)
    sensors = UltrasonicArray(ULTRASONIC_PINS)
    grid_map = GridMap([row[:] for row in EXAMPLE_GRID_10X10])
    planner = PathPlanner(grid_map)

    current_pos: GridPos = START_POS
    goal_pos: GridPos = GOAL_POS
    heading = "N"
    path: List[GridPos] | None = planner.plan(current_pos, goal_pos)
    if not path:
        log("No path found from start to goal. Exiting.")
        return

    log(f"Robot start={current_pos}, goal={goal_pos}, heading={heading}")
    log(f"Initial path: {path}")

    try:
        while current_pos != goal_pos:
            path = planner.plan(current_pos, goal_pos)
            if not path or len(path) < 2:
                log("No valid path to goal after replanning. Stopping.")
                break

            log(f"Current position: {current_pos} | Planned path: {path}")
            moves = planner.to_moves(path, heading)
            waypoint_idx = 1
            replanning_required = False

            for move in moves:
                if move in ("turn_left", "turn_right"):
                    if move == "turn_left":
                        movement.turn_left()
                    else:
                        movement.turn_right()
                    heading = rotate_heading(heading, move)
                    log(f"Turned {move}. New heading={heading}")
                    continue

                if move == "forward":
                    completed = execute_move_with_monitoring(sensors, movement)
                    if not completed:
                        replanning_required = dynamic_block_handler(
                            sensors,
                            movement,
                            planner,
                            grid_map,
                            current_pos,
                            heading,
                        )
                        if replanning_required:
                            break
                        continue

                    current_pos = path[waypoint_idx]
                    waypoint_idx += 1
                    log(f"Reached waypoint {current_pos}")

                if current_pos == goal_pos:
                    break

            if current_pos == goal_pos:
                break
            if not replanning_required and current_pos != goal_pos:
                log("Refreshing path for remaining route.")

        movement.stop()
        if current_pos == goal_pos:
            log("Goal reached successfully.")
        else:
            log("Navigation ended before reaching goal.")
    except KeyboardInterrupt:
        log("KeyboardInterrupt received. Stopping robot.")
    finally:
        movement.stop()
        motor_driver.cleanup()
        GPIO.cleanup()
        log("GPIO cleanup complete. Robot stopped safely.")


if __name__ == "__main__":
    run_robot()
