"""Central configuration for autonomous path-planning robot."""

# GPIO mode
GPIO_MODE = "BCM"

# L298N motor pins (BCM numbering)
MOTOR_PINS = {
    "left": {"in1": 4, "in2": 17, "en": 18},
    "right": {"in3": 10, "in4": 9, "en": 11},
}

# Set True if a motor side direction is physically reversed.
MOTOR_INVERT = {"left": True, "right": True}

# PWM settings
PWM_FREQUENCY_HZ = 1000
DEFAULT_SPEED_PERCENT = 60
TURN_SPEED_PERCENT = 55

# Ultrasonic HC-SR04 pins (BCM numbering)
ULTRASONIC_PINS = {
    "left": {"trig": 23, "echo": 24},
    "center": {"trig": 25, "echo": 8},
    "right": {"trig": 5, "echo": 6},
}

# Sensor behavior
MAX_DISTANCE_CM = 400.0
SENSOR_TIMEOUT_SEC = 0.02
INTER_SENSOR_DELAY_SEC = 0.01
FRONT_OBSTACLE_THRESHOLD_CM = 30.0

# Motion timing (tune on real robot)
CELL_TRAVEL_SEC = 0.90
TURN_DURATION_SEC = 0.55
MAIN_LOOP_DELAY_SEC = 0.05

# Dynamic obstacle strategy
BLOCK_WAIT_MIN_SEC = 3.0
BLOCK_WAIT_MAX_SEC = 5.0
BLOCK_RECHECKS = 1

# Coordinate system:
# - Grid uses (x, y) where x is column, y is row.
# - map_data[y][x]
EXAMPLE_GRID_10X10 = [
    [1, 1, 1, 1, 1, 1, 1, 1, 1, 1],
    [1, 0, 0, 0, 1, 1, 1, 0, 0, 1],
    [1, 1, 1, 0, 1, 0, 1, 1, 1, 1],
    [0, 0, 1, 0, 1, 0, 1, 0, 1, 1],
    [1, 1, 1, 1, 1, 0, 1, 0, 1, 1],
    [1, 0, 0, 0, 1, 1, 1, 0, 1, 1],
    [1, 1, 1, 0, 1, 0, 0, 0, 1, 1],
    [1, 0, 1, 1, 1, 1, 1, 1, 1, 1],
    [1, 0, 1, 0, 0, 0, 0, 0, 1, 1],
    [1, 1, 1, 1, 1, 1, 1, 1, 1, 1],
]

START_POS = (0, 0)
GOAL_POS = (9, 9)
