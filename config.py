"""
Orion-Nav V2
Application configuration.

This file is the single source of truth for:
    - Application settings
    - ESP32 communication
    - Robot geometry
    - Encoder configuration
    - Velocity limits
    - LiDAR configuration
    - Mapping configuration
    - Localization configuration
    - GUI timing

Hardware values are based on the previous Orion-Nav prototype.
Calibration values should only be changed after physical testing.
"""


# ============================================================
# APPLICATION
# ============================================================

APP_NAME = "Orion-Nav V2"

APP_VERSION = "v2.0"

WINDOW_TITLE = "Orion-nav V2"


# ============================================================
# ESP32 NETWORK
# ============================================================

# No hardcoded robot address. The GUI stores the user-selected IPv4
# address per user using QSettings and passes it to RobotCommunicator.
ESP32_IP = None

# UDP port used by the ESP32.
ESP32_PORT = 5000

# Local UDP port used by the laptop.
LOCAL_PORT = 5001


# ============================================================
# COMMAND TRANSMISSION
# ============================================================

# How often velocity commands are transmitted.
#
# 100 ms = 10 commands/second.
COMMAND_INTERVAL_MS = 50

# Maximum time allowed between valid manual-control updates.
#
# If manual control stops updating for longer than this,
# the controller commands zero velocity.
#
# Unit:
#     milliseconds
MANUAL_CONTROL_TIMEOUT_MS = 250


# ============================================================
# COMMUNICATION
# ============================================================

# Maximum allowed time without receiving telemetry
# before the robot is considered disconnected.
TELEMETRY_TIMEOUT_SECONDS = 2.0


# ============================================================
# VELOCITY LIMITS
# ============================================================

# Manual keyboard-control linear velocity.
#
# Unit:
#     meters / second
MANUAL_LINEAR_VELOCITY = 0.075


# Maximum linear velocity allowed by autonomous navigation.
#
# Unit:
#     meters / second
AUTONOMOUS_MAX_LINEAR_VELOCITY = 0.075


# Maximum angular velocity allowed by navigation.
#
# Unit:
#     radians / second
MAX_ANGULAR_VELOCITY = 0.10


# Maximum linear acceleration allowed by navigation.
#
# Unit:
#     meters / second^2
MAX_LINEAR_ACCELERATION = 0.80


# Maximum angular acceleration allowed by navigation.
#
# Unit:
#     radians / second^2
MAX_ANGULAR_ACCELERATION = 3.00


# ============================================================
# ROBOT GEOMETRY
# ============================================================

# Wheel diameter.
#
# Unit:
#     meters
#
# Current hardware value from the prototype.
WHEEL_DIAMETER_M = 0.034

# Distance between the left and right wheel contact centers.
#
# Unit: meters
TRACK_WIDTH_M = 0.123


# Derived wheel circumference.
#
# This should normally NOT be changed manually.
WHEEL_CIRCUMFERENCE_M = (
    3.141592653589793 * WHEEL_DIAMETER_M
)


# ============================================================
# ENCODERS
# ============================================================

# Encoder counts per wheel revolution.
#
# The two motors use separate values.
LEFT_COUNTS_PER_REV = 1053.0
RIGHT_COUNTS_PER_REV = 1054.0


# ============================================================
# ROBOT BODY / NAVIGATION FOOTPRINT
# ============================================================

# Approximate physical diameter of the robot body.
#
# Unit:
#     meters
#
# This describes the actual robot body.
ROBOT_BODY_DIAMETER_M = 0.15


# Derived physical robot radius.
#
# Unit:
#     meters
#
# Normally this should NOT be changed manually.
ROBOT_BODY_RADIUS_M = (
    ROBOT_BODY_DIAMETER_M / 2.0
)


# Planning footprint diameter.
#
# This is intentionally slightly larger than the physical
# robot to provide navigation clearance.
#
# Current value:
#     0.18 m = 18 cm
ROBOT_PLANNING_DIAMETER_M = ROBOT_BODY_DIAMETER_M + 2.0 * 0.03


# Derived planning footprint radius.
#
# Unit:
#     meters
#
# Normally this should NOT be changed manually.
ROBOT_PLANNING_RADIUS_M = (
    ROBOT_PLANNING_DIAMETER_M / 2.0
)


# ============================================================
# DYNAMIC OBSTACLE SAFETY
# ============================================================

# Additional safety margin around the robot when evaluating
# temporary/dynamic obstacles.
#
# Unit:
#     meters
#
# Current value:
#     0.03 m = 3 cm
DYNAMIC_OBSTACLE_MARGIN_M = 0.03

# ============================================================
# GLOBAL PLANNER SAFETY
# ============================================================

# Additional safety margin used by the global A* planner
# around permanent/static obstacles.
#
# Unit:
#     meters
#
# Current value:
#     0.05 m = 5 cm
#
# IMPORTANT:
#     Keep this value unchanged for now.
#     It preserves the current A* behavior.
GLOBAL_PLANNER_SAFETY_MARGIN_M = 0.03


# ============================================================
# LIDAR
# ============================================================

# Maximum distance displayed/accepted by the navigation system.
#
# Unit:
#     millimeters
LIDAR_MAX_DISPLAY_DISTANCE_MM = 8000


# ============================================================
# MAPPING
# ============================================================

# Occupancy-grid resolution.
#
# Unit:
#     meters / cell
#
# 0.02 m = 2 cm per cell.
MAP_RESOLUTION_M = 0.02


# Maximum LiDAR distance used for mapping.
#
# Unit:
#     meters
#
# This is deliberately separated from the GUI display range.
MAP_MAX_DISTANCE_M = 6.0


# Default map width.
#
# Unit:
#     cells
#
# Physical size:
#     600 × 0.02 = 12 meters
MAP_WIDTH_CELLS = 600


# Default map height.
#
# Unit:
#     cells
#
# Physical size:
#     600 × 0.02 = 12 meters
MAP_HEIGHT_CELLS = 600

# ---------- Occupancy grid values ----------

MAP_UNKNOWN = -1
MAP_FREE = 0
MAP_OCCUPIED = 100

# ============================================================
# LOCAL COSTMAP
# ============================================================

# Size of the rolling local costmap.
#
# Unit:
#     meters
#
# The local costmap is centered on the robot.
LOCAL_COSTMAP_WIDTH_M = 3.0
LOCAL_COSTMAP_HEIGHT_M = 3.0


# Local costmap resolution.
#
# Unit:
#     meters / cell
#
# 0.02 m = 2 cm per cell.
LOCAL_COSTMAP_RESOLUTION_M = 0.02


# Local costmap cell values.
LOCAL_COSTMAP_UNKNOWN = -1
LOCAL_COSTMAP_FREE = 0
LOCAL_COSTMAP_OBSTACLE = 100

# Occupancy probability used for an initially unknown cell.
MAP_UNKNOWN_VALUE = 0.5


# Occupancy probability assigned to a cell when a LiDAR ray
# passes through it without detecting an obstacle.
MAP_FREE_VALUE = 0.0


# Occupancy probability assigned to a cell where a LiDAR
# measurement detects an obstacle.
MAP_OCCUPIED_VALUE = 1.0

# ============================================================
# LOCAL COSTMAP INFLATION
# ============================================================

# Distance around an obstacle over which the cost decreases
# from lethal to free.
#
# Unit:
#     meters
#
# This is intentionally larger than the robot planning radius.
LOCAL_COSTMAP_INFLATION_RADIUS_M = 0.06


# Minimum non-zero cost used at the outer edge of inflation.
LOCAL_COSTMAP_MIN_INFLATION_COST = 10

# ============================================================
# LOCAL COSTMAP FOOTPRINT
# ============================================================

# Distance between sampled points when checking the circular
# robot planning footprint.
#
# Unit:
#     meters
LOCAL_COSTMAP_FOOTPRINT_SAMPLE_M = 0.01

# ============================================================
# LOCALIZATION
# ============================================================

# Minimum number of valid LiDAR points required for scan
# matching.
LOCALIZATION_MIN_SCAN_POINTS = 30


# Maximum distance between corresponding scan points
# considered during scan matching.
#
# Unit:
#     meters
LOCALIZATION_MAX_MATCH_DISTANCE_M = 0.30


# Maximum translation correction allowed from one scan match.
#
# Unit:
#     meters
LOCALIZATION_MAX_TRANSLATION_CORRECTION_M = 0.20


# Maximum rotation correction allowed from one scan match.
#
# Unit:
#     radians
LOCALIZATION_MAX_ROTATION_CORRECTION_RAD = 0.35


# ============================================================
# SYSTEM UPDATE RATES
# ============================================================

# Main navigation/control update period.
#
# Unit:
#     milliseconds
NAVIGATION_UPDATE_INTERVAL_MS = 50


# LiDAR processing period.
#
# Unit:
#     milliseconds
LIDAR_UPDATE_INTERVAL_MS = 50


# Mapping update period.
#
# Unit:
#     milliseconds
MAPPING_UPDATE_INTERVAL_MS = 50


# Localization update period.
#
# Unit:
#     milliseconds
LOCALIZATION_UPDATE_INTERVAL_MS = 100


# ============================================================
# GUI
# ============================================================

WINDOW_WIDTH = 1500

WINDOW_HEIGHT = 900


# GUI refresh interval.
#
# 50 ms = approximately 20 GUI updates/second.
GUI_UPDATE_INTERVAL_MS = 50

# ============================================================
# Localization
# ============================================================

# Stage 1:
# Global X/Y LiDAR-to-map localization with fixed heading.

# Coarse global search resolution.
# Smaller = more accurate but slower.
LOCALIZATION_POSITION_SEARCH_STEP_M = 0.20

# Fine search resolution around the best coarse position.
LOCALIZATION_FINE_SEARCH_STEP_M = 0.02

# Maximum distance allowed between a LiDAR return and an
# occupied map cell for it to be considered a match.
LOCALIZATION_MAX_MATCH_DISTANCE_M = 0.30

# Minimum number of valid LiDAR points required before
# attempting to accept a localization result.
LOCALIZATION_MIN_VALID_POINTS = 40

# Minimum normalized matching score required for success.
LOCALIZATION_MIN_SCORE = 0.25
# RRTX local planning / dynamic safety (meters and seconds)
ROBOT_SAFETY_MARGIN_M = 0.03
ROBOT_COLLISION_CLEARANCE_M = ROBOT_BODY_RADIUS_M + ROBOT_SAFETY_MARGIN_M
RRTX_SCAN_TIMEOUT_S = 0.65
RRTX_PLAN_TIMEOUT_S = 1.6
RRTX_LOOKAHEAD_M = 0.70
RRTX_SLOW_DISTANCE_M = 0.65
RRTX_BRAKE_DISTANCE_M = 0.22
RRTX_CLEAR_CONFIRM_SCANS = 3
RRTX_REQUEST_MIN_INTERVAL_S = 0.22
RRTX_COMMIT_SECONDS = 1.8
RRTX_INFLATION_COLOR = "#E30B5D"
RRTX_DETOUR_COLOR = "#00BFFF"
